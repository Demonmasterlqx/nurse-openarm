import struct
import unittest
from unittest.mock import Mock

import numpy as np

from openarm_thermal_camera.ti2 import FrameParser, HEIGHT, TemperatureDecoder, WIDTH, read_version


def packet(index, data):
    body = struct.pack('<BBHH', 0xEE, 1, len(data) + 2, index) + data
    return body + bytes([-sum(body) & 0xFF])


def lzo_literal(data):
    # One long LZO1X literal run and its end marker. Keep the fixture independent
    # of the device and of the decompressor under test.
    zeros, tail = divmod(len(data) - 19, 255)
    return bytes(1 + zeros) + bytes([tail + 1]) + data + b'\x11\x00\x00'


class ThermalStreamTests(unittest.TestCase):
    def setUp(self):
        self.temperatures = (np.arange(WIDTH * HEIGHT) % 600 - 30).astype('<i2').reshape(HEIGHT, WIDTH)
        self.compressed = lzo_literal(self.temperatures.tobytes())
        image = lzo_literal(bytes(WIDTH * HEIGHT * 2))
        frame = (bytes(18) + struct.pack('<I', len(self.compressed)) + self.compressed
                 + struct.pack('<I', len(image)) + image)
        self.packets = [packet(n, frame[i:i + 500]) for n, i in enumerate(range(0, len(frame), 500))]

    def test_version_handshake_skips_stale_image_and_ignores_packet_padding(self):
        # Reply layout observed on the TI2. Padding is outside the checksum.
        payload = bytes.fromhex('0a 0a 0a 0e 03') + b'12345678'
        body = bytes.fromhex('ee 00 0d 00') + payload
        reply = (body + bytes([-sum(body) & 0xFF])).ljust(512, b'\xac')
        corrupt = bytearray(reply)
        corrupt[4] ^= 1
        device = Mock()
        device.write.return_value = 507
        device.read.side_effect = [self.packets[0], corrupt, reply]
        self.assertEqual(read_version(device), payload)
        device.write.assert_called_once_with(0x01, bytes.fromhex('ee 00 00 00 12').ljust(507, b'\0'), timeout=500)

    def test_split_usb_reads_restore_signed_temperature_plane(self):
        stream = b''.join(self.packets)
        parser = FrameParser()
        frames = [f for i in range(0, len(stream), 97) for f in parser.feed(stream[i:i + 97])]
        self.assertEqual(frames, [self.compressed])
        np.testing.assert_array_equal(TemperatureDecoder().decode(frames[0]), self.temperatures)

    def test_bad_checksum_or_missing_fragment_discards_only_that_frame(self):
        parser = FrameParser()
        bad = bytearray(self.packets[1])
        bad[-1] ^= 1
        corrupt = [self.packets[0], bad, *self.packets[2:]]
        missing = [self.packets[0], *self.packets[2:]]
        self.assertEqual(list(parser.feed(b''.join(corrupt + missing + self.packets))), [self.compressed])
