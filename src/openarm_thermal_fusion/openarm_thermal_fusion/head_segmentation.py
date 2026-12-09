"""Tiny YOLO face boxes with optional face-skin sampling for thermography."""

from dataclasses import dataclass
from ament_index_python.packages import get_package_share_path

import cv2
import numpy as np
import openvino as ov


MODELS = get_package_share_path('openarm_thermal_fusion') / 'models'


@dataclass
class Head:
    box: tuple
    score: float
    skin: np.ndarray | None = None


class HeadSegmenter:
    def __init__(self, device):
        core = ov.Core()
        if device.partition('.')[0] == 'GPU':
            core.set_property(device, {'GPU_QUEUE_THROTTLE': 'LOW', 'INFERENCE_PRECISION_HINT': 'f32'})
        self.yolo = core.compile_model(MODELS / 'yolov8-lite-t.onnx', device).create_infer_request()
        self.segmenter = core.compile_model(MODELS / 'selfie_multiclass.tflite', device).create_infer_request()

    def _faces(self, bgr):
        h, w = bgr.shape[:2]
        scale = 640 / max(w, h)
        sw, sh = round(w * scale), round(h * scale)
        x, y = (640 - sw) // 2, (640 - sh) // 2
        padded = np.zeros((640, 640, 3), np.uint8)
        padded[y:y + sh, x:x + sw] = cv2.resize(bgr, (sw, sh))
        blob = cv2.dnn.blobFromImage(padded, 1 / 255, swapRB=True)
        outputs = self.yolo.infer([blob]).values()
        boxes, scores = [], []
        for output in outputs:
            grid = output[0].transpose(1, 2, 0)
            stride = 640 // grid.shape[0]
            # Channel 64 is the single-class logit (0.5 probability at zero).
            rows, cols = np.nonzero(grid[:, :, 64] > 0)
            if not len(rows):
                continue
            selected = grid[rows, cols]
            logits = selected[:, :64].reshape(-1, 4, 16)
            probs = np.exp(logits - logits.max(axis=2, keepdims=True))
            distances = (probs @ np.arange(16, dtype=np.float32)) / probs.sum(axis=2)
            anchors = np.column_stack((cols, rows)) + 0.5
            xy1 = ((anchors - distances[:, :2]) * stride - [x, y]) * [w / sw, h / sh]
            xy2 = ((anchors + distances[:, 2:]) * stride - [x, y]) * [w / sw, h / sh]
            xy1 = np.clip(xy1, [0, 0], [w, h])
            xy2 = np.clip(xy2, [0, 0], [w, h])
            boxes.extend(np.column_stack((xy1, xy2 - xy1)).tolist())
            scores.extend((1 / (1 + np.exp(-selected[:, 64]))).tolist())
        indices = np.asarray(cv2.dnn.NMSBoxes(boxes, scores, 0.5, 0.4)).flatten()
        return [(boxes[i], scores[i]) for i in indices if min(boxes[i][2:]) >= 12]

    def _skin(self, upright, box):
        x, y, w, h = box
        # Include the hair and shoulders around the face. Keep square input
        # geometry even when the crop runs past the edge of the sensor.
        side = max(w * 2.1, h * 2.0)
        left, top = x + w / 2 - side / 2, y + h * 0.55 - side / 2
        crop_to_image = np.float32([[side / 256, 0, left], [0, side / 256, top]])
        crop = cv2.warpAffine(upright, crop_to_image, (256, 256), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        rgb = cv2.cvtColor(crop, cv2.COLOR_BGR2RGB).astype(np.float32)
        labels = self.segmenter.infer([(rgb / 127.5 - 1)[None]])[0][0].argmax(axis=2)
        face = (labels == 3).astype(np.uint8)
        # Retain the component with the most facial skin inside this detection.
        _, components = cv2.connectedComponents((face | (labels == 1)).astype(np.uint8))
        x0, y0, x1, y1 = np.clip(np.array([x-left, y-top, x+w-left, y+h-top]) * (256/side), 0, 256).astype(int)
        roi = np.s_[y0:y1, x0:x1]
        ids = components[roi][face[roi] != 0]
        if len(ids) < 12:
            return None
        selected = face & (components == np.bincount(ids).argmax())
        size = (upright.shape[1], upright.shape[0])
        return cv2.warpAffine(selected, crop_to_image, size, flags=cv2.INTER_NEAREST)

    def detect(self, image, *, include_skin=True):
        h, w = image.shape[:2]
        # Under this table-mounted rig a person can enter from either side.
        views = [image, cv2.rotate(image, cv2.ROTATE_180)]
        candidates, original_boxes, scores = [], [], []
        for flipped, view in enumerate(views):
            for box, score in self._faces(view):
                x, y, bw, bh = box
                original_boxes.append([w - x - bw, h - y - bh, bw, bh] if flipped else box)
                candidates.append((flipped, box))
                scores.append(score)
        result = []
        for i in np.asarray(cv2.dnn.NMSBoxes(original_boxes, scores, 0.5, 0.4)).flatten():
            flipped, box = candidates[i]
            x, y, bw, bh = original_boxes[i]
            x0, y0, x1, y1 = map(round, (x, y, x + bw, y + bh))
            skin = self._skin(views[flipped], box) if include_skin else None
            if skin is not None:
                if flipped:
                    skin = cv2.flip(skin, -1)
                skin[:y0] = 0
                skin[y1:] = 0
                skin[:, :x0] = 0
                skin[:, x1:] = 0
            result.append(Head((x0, y0, x1 - x0, y1 - y0), scores[i], skin))
        return result
