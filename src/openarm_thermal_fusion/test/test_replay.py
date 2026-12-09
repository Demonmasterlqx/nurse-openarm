import json
from pathlib import Path

import openvino as ov
import pytest

from openarm_thermal_fusion.replay import replay


@pytest.mark.parametrize('device', ['CPU', pytest.param('GPU', marks=pytest.mark.skipif(
    'GPU' not in ov.Core().available_devices, reason='Intel GPU not available'))])
def test_reference_portrait(device):
    data = Path(__file__).with_name('data')
    image, actual = replay(data / 'camera-pair.zip', device)
    expected = json.loads((data / 'expected.json').read_text())
    assert image.shape == (720, 1280, 3)
    assert actual['calibration'] == expected['calibration']
    assert actual['rgb_minus_thermal_ms'] == expected['rgb_minus_thermal_ms']
    for face, reference in zip(actual['heads'], expected['heads'], strict=True):
        assert list(face['bbox_xywh']) == reference['bbox_xywh']
        assert face['face_max_c'] == reference['face_max_c']
        assert face['estimated_oral_c'] == reference['estimated_oral_c']
