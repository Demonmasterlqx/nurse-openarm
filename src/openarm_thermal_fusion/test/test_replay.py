import hashlib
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
    for face in actual['heads']:
        face['bbox_xywh'] = list(face['bbox_xywh'])
    assert actual == expected
    assert image.shape == (720, 1280, 3)
    assert hashlib.sha256(image).hexdigest() == 'aa9a7fd0356517015cccadb176c6d6a2887aa91343470d3b9ab3188eaf1a3abe'
