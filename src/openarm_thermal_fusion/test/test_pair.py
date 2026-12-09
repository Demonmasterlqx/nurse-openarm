from message_filters import SimpleFilter
from sensor_msgs.msg import CompressedImage, Image

from openarm_thermal_fusion.node import paired


def test_matches_closest_queued_rgb_and_drops_excessive_skew():
    rgb, thermal = SimpleFilter(), SimpleFilter()
    matches = []
    paired(rgb, thermal, lambda color, heat: matches.append((color, heat)))
    for stamp in (35, 64, 98):
        color = CompressedImage()
        color.header.stamp.nanosec = stamp * 1_000_000
        rgb.signalMessage(color)
    heat = Image()
    heat.header.stamp.nanosec = 60_000_000
    thermal.signalMessage(heat)
    assert matches[0][0].header.stamp.nanosec == 64_000_000
    late = Image()
    late.header.stamp.sec = 1
    thermal.signalMessage(late)
    assert len(matches) == 1
