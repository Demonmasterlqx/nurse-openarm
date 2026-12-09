import argparse
from dataclasses import asdict
import io
import json
from pathlib import Path
import zipfile

import cv2
import numpy as np

from .alignment import Calibration, analyze
from .head_segmentation import HeadSegmenter


def prepare(detector, jpeg, temperatures):
    rgb = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    if rgb is None:
        raise ValueError('彩色图解码失败')
    if temperatures.shape != (192, 256) or temperatures.dtype != np.int16:
        raise ValueError('TI2 温度矩阵应为 192×256 int16')
    return rgb, temperatures, detector.detect(rgb)


def replay(pair, device, config=None):
    with zipfile.ZipFile(pair) as archive:
        meta = json.loads(archive.read('pair.json'))
        skew = (meta['rgb']['received_ns'] - meta['thermal']['received_ns']) / 1e6
        if abs(skew) > 100:
            raise ValueError('图像对时间差超过 100 ms')
        calibration = config or Calibration.parse(meta.get('calibration', asdict(Calibration())))
        temperatures = np.load(io.BytesIO(archive.read('temperature.npy')), allow_pickle=False)
        sample = prepare(HeadSegmenter(device), archive.read('rgb.jpg'), temperatures)
    image, people = analyze(*sample, calibration, 0.45)
    return image, {'heads': people, 'rgb_minus_thermal_ms': skew, 'calibration': asdict(calibration)}


def main():
    parser = argparse.ArgumentParser(description='Replay a reference camera-pair.zip')
    parser.add_argument('pair', type=Path)
    parser.add_argument('--device', default='GPU')
    parser.add_argument('--calibration', type=Path, help='Reference calibration JSON')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    config = Calibration.parse(json.loads(args.calibration.read_text())) if args.calibration else None
    image, result = replay(args.pair, args.device, config)
    if not cv2.imwrite(str(args.output), image):
        parser.error('输出叠加图写入失败')
    print(json.dumps(result, ensure_ascii=False, indent=2))
