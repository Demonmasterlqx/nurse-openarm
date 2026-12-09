from dataclasses import asdict
from pathlib import Path
from unittest.mock import patch
import zipfile

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_srvs.srv import Trigger
import yaml

from openarm_thermal_fusion.alignment import Calibration, RGB_K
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
