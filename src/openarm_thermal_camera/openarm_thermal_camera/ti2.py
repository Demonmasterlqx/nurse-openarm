"""ATK-TI2 desktop USB stream (distinct from the MCU UART/SPI interface)."""

import ctypes
import struct
import time

import numpy as np
import usb.core
import usb.util


WIDTH, HEIGHT = 256, 192
PLANE_BYTES = WIDTH * HEIGHT * 2
# Worst-case LZO1X size for two full planes, plus the statistics and lengths.
MAX_COMPRESSED = PLANE_BYTES + PLANE_BYTES // 16 + 67
MAX_FRAME = 26 + 2 * MAX_COMPRESSED


def send_command(device, kind, payload=b''):
    packet = struct.pack('<BBH', 0xEE, kind, len(payload)) + payload
    packet += bytes((-sum(packet) & 0xFF,))
    packet = packet.ljust(507, b'\0')
    if device.write(0x01, packet, timeout=500) != len(packet):
        raise OSError('TI2 命令未完整写入')


def read_version(device):
    # ATK TC Analyzer queries the version before enabling picture reports.
    # The device returns its reply in a padded 512-byte USB packet. On a
    # reconnect, image fragments from the previous session can precede it.
    send_command(device, 0x00)
    deadline = time.monotonic() + 1
    while time.monotonic() < deadline:
        try:
            reply = bytes(device.read(0x82, 512, timeout=200))
        except usb.core.USBTimeoutError:
            continue
        if len(reply) >= 5 and reply[:2] == b'\xee\x00':
            length = int.from_bytes(reply[2:4], 'little')
            end = 5 + length
            if length and end <= len(reply) and sum(reply[:end]) % 256 == 0:
                return reply[4:end - 1]
    raise OSError('TI2 已连接，但未收到有效的版本应答')


def set_stream(device, enabled):
    send_command(device, 0x81, bytes([int(enabled)]))


class FrameParser:
    """Reassemble indexed fragments across arbitrary USB read boundaries."""

    def __init__(self):
        self.pending = bytearray()
        self.frame = bytearray()
        self.next_index = None

    def feed(self, data):
        self.pending.extend(data)
        offset = 0
        while offset < len(self.pending):
            start = self.pending.find(b'\xee', offset)
            if start < 0:
                offset = len(self.pending)
                break
            offset = start
            if len(self.pending) - start < 4:
                break
            kind, length = struct.unpack_from('<BH', self.pending, start + 1)
            if kind not in (0x01, 0x81) or not 0 < length <= 8188:
                offset += 1
                continue
            end = start + length + 5
            if end > len(self.pending):
                break
            if sum(self.pending[start:end]) & 0xFF:
                offset += 1
                continue
            offset = end
            if kind != 0x01 or length < 2:
                continue
            index = struct.unpack_from('<H', self.pending, start + 4)[0]
            if index == 0:
                self.frame.clear()
                self.next_index = 0
            if index != self.next_index:
                self.next_index = None
                continue
            self.next_index += 1
            self.frame.extend(self.pending[start + 6:end - 1])
            if len(self.frame) < 22:
                continue
            # Three 6-byte statistics, then two length-prefixed LZO planes.
            temp_size = struct.unpack_from('<I', self.frame, 18)[0]
            if not 0 < temp_size <= MAX_COMPRESSED or len(self.frame) > MAX_FRAME:
                self.next_index = None
                continue
            image_offset = 22 + temp_size
            if len(self.frame) < image_offset + 4:
                continue
            image_size = struct.unpack_from('<I', self.frame, image_offset)[0]
            if not 0 < image_size <= MAX_COMPRESSED:
                self.next_index = None
                continue
            if len(self.frame) >= image_offset + 4 + image_size:
                self.next_index = None
                yield bytes(self.frame[22:image_offset])
        del self.pending[:offset]


class TemperatureDecoder:
    def __init__(self):
        self.decompress = ctypes.CDLL('liblzo2.so.2').lzo1x_decompress_safe
        self.decompress.argtypes = (ctypes.c_char_p, ctypes.c_size_t, ctypes.c_void_p,
                                    ctypes.POINTER(ctypes.c_size_t), ctypes.c_void_p)
        self.decompress.restype = ctypes.c_int

    def decode(self, compressed):
        temperature = np.empty((HEIGHT, WIDTH), dtype='<i2')
        size = ctypes.c_size_t(temperature.nbytes)
        result = self.decompress(compressed, len(compressed), temperature.ctypes.data,
                                 ctypes.byref(size), None)
        if result != 0 or size.value != temperature.nbytes:
            raise ValueError('TI2 测温矩阵解压失败')
        return temperature


def acquire(stop, now, publish):
    decoder = TemperatureDecoder()
    device = usb.core.find(idVendor=0x1A86, idProduct=0x9001)
    if device is None:
        raise OSError('未检测到 ATK-TI2（1a86:9001）')
    claimed = False
    streaming = False
    try:
        usb.util.claim_interface(device, 0)
        claimed = True
        if device.product != 'ATK-TI2':
            raise OSError(f'USB 设备型号为 {device.product}，需要 ATK-TI2')
        read_version(device)
        set_stream(device, True)
        streaming = True
        parser = FrameParser()
        last_frame = time.monotonic()
        while not stop.is_set():
            if time.monotonic() - last_frame > 4:
                raise OSError('TI2 未收到完整热像帧')
            try:
                data = device.read(0x82, 64 * 1024, timeout=180)
            except usb.core.USBTimeoutError:
                continue
            received = now()
            for plane in parser.feed(data):
                temperature = decoder.decode(plane)
                publish(received, temperature)
                last_frame = time.monotonic()
    except usb.core.USBError as exc:
        if exc.errno == 13:
            raise OSError('TI2 USB 权限不足，请按 README 安装 udev 规则') from exc
        if exc.errno == 16:
            raise OSError('TI2 正被占用，请关闭 ATK TC Analyzer 或其他采集程序') from exc
        raise
    finally:
        try:
            if claimed:
                try:
                    if streaming:
                        set_stream(device, False)
                finally:
                    usb.util.release_interface(device, 0)
        finally:
            usb.util.dispose_resources(device)
