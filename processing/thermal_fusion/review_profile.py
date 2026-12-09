"""Profile a 3 Hz replay without ROS, including CPU consumed between frames."""
import argparse
from collections import defaultdict
import io
import json
import time
from unittest.mock import patch
from zipfile import ZipFile

import cv2
import numpy as np
import openvino as ov

from openarm_thermal_fusion.alignment import Calibration, analyze
from openarm_thermal_fusion.head_segmentation import HeadSegmenter
from openarm_thermal_fusion.replay import prepare


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pair')
    parser.add_argument('--cv-threads', type=int)
    parser.add_argument('--precision', choices=['f16', 'f32'])
    parser.add_argument('--low-throttle', action='store_true')
    args = parser.parse_args()
    if args.cv_threads is not None:
        cv2.setNumThreads(args.cv_threads)
    with ZipFile(args.pair) as archive:
        jpeg = archive.read('rgb.jpg')
        raw = np.load(io.BytesIO(archive.read('temperature.npy')))
        config = Calibration.parse(json.loads(archive.read('pair.json'))['calibration'])
    properties = {}
    if args.precision:
        properties['INFERENCE_PRECISION_HINT'] = args.precision
    if args.low_throttle:
        properties['GPU_QUEUE_THROTTLE'] = 'LOW'
    compile_model = ov.Core.compile_model
    with patch.object(ov.Core, 'compile_model', lambda core, model, device: compile_model(core, model, device, properties)):
        detector = HeadSegmenter('GPU')
    samples = defaultdict(list)

    def timer(label, function):
        def measure(*args, **kwargs):
            wall, cpu = time.perf_counter(), time.process_time()
            result = function(*args, **kwargs)
            samples[label].append(((time.perf_counter() - wall) * 1000, (time.process_time() - cpu) * 1000))
            return result
        return measure

    for library, labels in [(cv2, ('imdecode', 'resize', 'rotate', 'warpAffine', 'normalize', 'applyColorMap',
                                   'warpPerspective', 'copyTo', 'addWeighted', 'imencode')),
                            (cv2.dnn, ('blobFromImage',)), (np.linalg, ('inv',))]:
        for label in labels:
            setattr(library, label, timer(label, getattr(library, label)))
    for label in ('yolo', 'segmenter'):
        request = getattr(detector, label)
        request.infer = timer(label, request.infer)

    def frame():
        overlay, _ = analyze(*prepare(detector, jpeg, raw), config, 0.45)
        cv2.imencode('.jpg', overlay, [cv2.IMWRITE_JPEG_QUALITY, 86])

    render = timer('frame', frame)
    idle = timer('idle', time.sleep)
    for index in range(21):
        if index == 3:
            samples.clear()
        start = time.perf_counter()
        render()
        idle(max(0, 1/3 - (time.perf_counter() - start)))
    print('stage: mean wall ms / process CPU ms per frame')
    for label, times in samples.items():
        print(label, np.round(np.sum(times, axis=0) / 18, 2))


if __name__ == '__main__':
    main()
