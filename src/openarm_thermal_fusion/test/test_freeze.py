from dataclasses import asdict
from pathlib import Path
from unittest.mock import Mock, patch
import zipfile

import cv2
import numpy as np
import pytest
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import Trigger
import yaml

from openarm_thermal_fusion.alignment import Calibration, RGB_K
from openarm_thermal_fusion.head_segmentation import Head
from openarm_thermal_fusion.node import Fusion


def test_freeze_redraws_same_frame_and_saves_only_valid_calibration(tmp_path):
    config = tmp_path / 'calibration.yaml'
    config.write_text(yaml.safe_dump(asdict(Calibration())))
    rclpy.init(args=['--ros-args', '-p', f'calibration_file:={config}', '-p', 'device:=CPU'])
    node = Fusion()
    try:
        with zipfile.ZipFile(Path(__file__).with_name('data') / 'camera-pair.zip') as pair:
            rgb = CompressedImage(format='jpeg', data=pair.read('rgb.jpg'))
        raw = np.full((192, 256), 360, np.int16)
        thermal = Image(encoding='16SC1', width=256, height=192, step=512, data=raw.tobytes())
        node.camera_info(CameraInfo(k=RGB_K.flatten().tolist()))
        node.receive(rgb, thermal)
        with patch.object(node.detector, 'detect', wraps=node.detector.detect) as detect, \
                patch.object(node.faces, 'publish') as faces:
            node.render()
            assert faces.call_args.args[0].faces[0].face_max_c == 36.0
            assert node.set_parameters_atomically([Parameter('freeze', value=True),
                                                   Parameter('tx_mm', value=3000.)]).successful
            node.receive(CompressedImage(), thermal)
            node.render()
            node.render()
            assert detect.call_count == 1 and faces.call_count == 2
            assert np.isnan(faces.call_args.args[0].faces[0].estimated_oral_c)
        assert not node.set_parameters_atomically([Parameter('distance_mm', value=-1.)]).successful
        assert node.save(Trigger.Request(), Trigger.Response()).success
        assert yaml.safe_load(config.read_text()) == asdict(Calibration(tx_mm=3000.))
    finally:
        node.destroy_node()
        rclpy.shutdown()


@pytest.fixture
def fusion_pair(tmp_path):
    config = tmp_path / 'calibration.yaml'
    config.write_text(yaml.safe_dump(asdict(Calibration())))
    rclpy.init(args=['--ros-args', '-p', f'calibration_file:={config}'])
    with patch('openarm_thermal_fusion.node.HeadSegmenter'):
        node = Fusion()
    try:
        assert node.rgb_faces.topic_name == '/thermal_fusion/rgb_faces/compressed'
        node.images, node.faces, node.rgb_faces = Mock(), Mock(), Mock()
        node.rgb_faces.get_subscription_count.return_value = 1
        node.camera_info(CameraInfo(k=RGB_K.flatten().tolist()))
        color = np.full((720, 1280, 3), (180, 60, 25), np.uint8)
        rgb = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', color)[1].tobytes())
        rgb.header.frame_id = 'rgb_optical'
        rgb.header.stamp.nanosec = 42_000_000
        raw = np.full((192, 256), 357, np.int16)
        thermal = Image(encoding='16SC1', width=256, height=192, step=512, data=raw.tobytes())
        yield node, rgb, thermal
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_only_committed_freeze_transitions_are_logged(fusion_pair):
    node, _, _ = fusion_pair
    freeze = Parameter('freeze', value=True)
    with patch.object(node.get_logger(), 'info') as info:
        assert not node.set_parameters_atomically([freeze, Parameter('rate_hz', value=0.)]).successful
        info.assert_not_called()
        assert node.set_parameters_atomically([freeze]).successful
        assert node.set_parameters_atomically([freeze]).successful
        info.assert_called_once()
        assert 'freeze=True' in info.call_args.args[0]


def test_rgb_faces_keep_color_and_remove_stale_temperature_on_freeze(fusion_pair):
    node, rgb, thermal = fusion_pair
    skin = np.zeros((720, 1280), np.uint8)
    skin[250:350, 400:480] = 1
    node.detector.detect.return_value = [Head((400, 250, 80, 100), 0.9, skin), Head((1200, 0, 80, 100), 0.8)]
    node.receive(rgb, thermal)
    with patch.object(cv2, 'putText', wraps=cv2.putText) as text:
        node.render()
        assert {call.args[1] for call in text.call_args_list} == {'#1  35.7 C', '#2'}
    message = node.rgb_faces.publish.call_args.args[0]
    assert message.format == 'jpeg'
    assert message.header == node.faces.publish.call_args.args[0].header == rgb.header
    image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
    assert image.shape == (720, 1280, 3)
    np.testing.assert_allclose(image[360, 640], (180, 60, 25), atol=4)
    assert image[300, 400, 1] > 180 and image[50, 1200, 1] > 180
    card = cv2.resize(image, (360, 203), interpolation=cv2.INTER_AREA)
    temperature = card[:70, 112:180]
    assert 12 <= (temperature[:, :, 2] > 160).any(axis=1).sum() <= 15
    assert temperature[:, :, 0].min() < 30
    rows, cols = np.where(image[:, 1000:, 2] > 200)
    assert rows.min() > 100 and cols.max() < 279

    assert node.set_parameters_atomically([Parameter('freeze', value=True),
                                           Parameter('tx_mm', value=3000.)]).successful
    node.receive(CompressedImage(), thermal)
    node.render()
    node.render()
    node.detector.detect.assert_called_once()
    assert node.rgb_faces.publish.call_count == 2
    frozen = node.rgb_faces.publish.call_args.args[0]
    assert frozen.header == rgb.header
    redrawn = cv2.imdecode(np.frombuffer(frozen.data, np.uint8), cv2.IMREAD_COLOR)
    assert redrawn[:245, 500:640, 2].max() < 80


def test_rgb_faces_skip_unused_encoding_and_forward_empty_scene(fusion_pair):
    node, rgb, thermal = fusion_pair
    node.rgb_faces.get_subscription_count.return_value = 0
    node.detector.detect.return_value = [Head((400, 250, 80, 100), 0.9)]
    node.receive(rgb, thermal)
    with patch.object(cv2, 'imencode', wraps=cv2.imencode) as encode:
        node.render()
        node.rgb_faces.publish.assert_not_called()
        encode.assert_called_once()

    node.rgb_faces.get_subscription_count.return_value = 1
    node.detector.detect.return_value = []
    node.receive(rgb, thermal)
    node.render()
    node.rgb_faces.publish.assert_called_once_with(rgb)
