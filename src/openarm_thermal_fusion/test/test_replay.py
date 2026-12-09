import json
from pathlib import Path

from openarm_thermal_fusion.replay import replay


def test_reference_portrait():
    data = Path(__file__).with_name('data')
    image, actual = replay(data / 'camera-pair.zip', 'CPU')
    expected = json.loads((data / 'expected.json').read_text())
    assert image.shape == (720, 1280, 3)
    assert json.loads(json.dumps(actual)) == expected
