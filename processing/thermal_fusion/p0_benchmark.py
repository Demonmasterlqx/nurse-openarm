import argparse
import io
import json
import time
import zipfile
from pathlib import Path
from unittest.mock import patch

import cv2
import numpy as np
import openvino as ov

from alignment import Calibration, analyze
from head_segmentation import MODELS, HeadSegmenter


class Yolo:
    def __init__(self, model, names):
        self.request = model.create_infer_request()
        self.outputs = [model.output(name) for name in names]

    def run(self, _, inputs):
        result = self.request.infer(inputs)
        return [result[port] for port in self.outputs]


class Selfie:
    def __init__(self, model):
        self.request = model.create_infer_request()

    def set_tensor(self, _, crop):
        self.crop = crop

    def invoke(self):
        self.output = self.request.infer([self.crop])[0]

    def get_tensor(self, _):
        return self.output


def measure(operation):
    for _ in range(3):
        operation()
    samples = []
    cpu = time.process_time()
    wall = time.perf_counter()
    for _ in range(30):
        start = time.perf_counter()
        operation()
        samples.append((time.perf_counter() - start) * 1000)
    return {'median_ms': round(float(np.median(samples)), 2),
            'p95_ms': round(float(np.percentile(samples, 95)), 2),
            'cpu_percent': round(100 * (time.process_time() - cpu) / (time.perf_counter() - wall), 1)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('device', choices=['CPU', 'GPU'])
    parser.add_argument('pair', type=Path)
    args = parser.parse_args()
    core = ov.Core()
    detector = HeadSegmenter()
    names = [port.name for port in detector.yolo.get_outputs()]
    yolo = Yolo(core.compile_model(MODELS / 'yolov8-lite-t.onnx', args.device), names)
    selfie = Selfie(core.compile_model(MODELS / 'selfie_multiclass.tflite', args.device))
    with zipfile.ZipFile(args.pair) as archive:
        jpeg = np.frombuffer(archive.read('rgb.jpg'), np.uint8)
        thermal = np.load(io.BytesIO(archive.read('temperature.npy')), allow_pickle=False)
        calibration = Calibration.parse(json.loads(archive.read('pair.json'))['calibration'])

    def frame():
        rgb = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
        overlay, heads = analyze(rgb, thermal, detector.detect(rgb), calibration, 0.45)
        cv2.imencode('.jpg', overlay, [cv2.IMWRITE_JPEG_QUALITY, 86])
        return heads

    with patch.object(detector.yolo, 'run', wraps=detector.yolo.run) as boxes, \
         patch.object(detector.segmenter, 'set_tensor', wraps=detector.segmenter.set_tensor) as crops:
        reference = frame()
    errors = np.zeros(len(names))
    for call in boxes.call_args_list:
        expected = detector.yolo.run(*call.args)
        actual = yolo.run(*call.args)
        errors = np.maximum(errors, [np.abs(left - right).max() for left, right in zip(expected, actual, strict=True)])
    skin_errors = []
    for call in crops.call_args_list:
        for backend in (detector.segmenter, selfie):
            backend.set_tensor(*call.args)
            backend.invoke()
        skin_errors.append(float(np.abs(detector.segmenter.get_tensor(detector.dst) - selfie.output).max()))
    detector.yolo, detector.segmenter = yolo, selfie
    report = {'device': args.device, 'pair': args.pair.name, 'reference': reference, 'openvino': frame(),
              'yolo_max_abs': dict(zip(names, errors.tolist())), 'selfie_max_abs': max(skin_errors, default=None),
              'yolo': measure(lambda: yolo.run(*boxes.call_args_list[0].args)), 'frame': measure(frame)}
    if skin_errors:
        selfie.set_tensor(*crops.call_args_list[0].args)
        report['selfie'] = measure(selfie.invoke)
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
