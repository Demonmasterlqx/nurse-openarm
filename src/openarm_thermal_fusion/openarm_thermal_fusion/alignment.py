"""Planar TI2-to-Gemini projection and temperature sampling on native pixels."""
from dataclasses import asdict, dataclass
import json
import math
from ament_index_python.packages import get_package_share_path

import cv2
import numpy as np


THERMAL_SIZE = (256, 192)
# Factory intrinsics read from the attached Gemini 335 at 1280 x 720.
RGB_K = np.array([[689.312866, 0, 639.890259], [0, 689.160034, 360.881226], [0, 0, 1.]])
THERMAL_K = np.array([[128 / math.tan(math.radians(56.2 / 2)), 0, 127.5],
                      [0, 96 / math.tan(math.radians(42.2 / 2)), 95.5], [0, 0, 1.]])
THERMAL_K_INV = np.linalg.inv(THERMAL_K)
ORAL = json.loads((get_package_share_path('openarm_thermal_fusion') / 'models/oral_estimate.json').read_text())


@dataclass(frozen=True)
class Calibration:
    angle_deg: float = 0
    tx_mm: float = 0
    ty_mm: float = 0
    tz_mm: float = 0
    distance_mm: float = 800

    @classmethod
    def parse(cls, data):
        if not isinstance(data, dict) or set(data) != set(asdict(cls())):
            raise ValueError('标定参数字段不完整')
        try:
            values = cls(**{k: float(v) for k, v in data.items()})
        except (ValueError, TypeError) as exc:
            raise ValueError('标定参数需要有限数值') from exc
        if not all(math.isfinite(v) for v in asdict(values).values()):
            raise ValueError('标定参数需要有限数值')
        if values.distance_mm <= 0 or values.distance_mm + values.tz_mm <= 0:
            raise ValueError('参考平面必须在两台相机前方')
        return values

    def thermal_to_rgb(self, rgb_size, rgb_k=None):
        # +X right, +Y up, +Z out from the mounting plane towards the scene.
        # Camera pixel v increases downwards, hence both sign conversions.
        a = math.radians(self.angle_deg)
        c, s = math.cos(a), math.sin(a)
        d = self.distance_mm
        plane = np.array([[c, s, self.tx_mm / d], [-s, c, -self.ty_mm / d],
                          [0, 0, 1 + self.tz_mm / d]])
        w, h = rgb_size
        if rgb_k is None:
            rgb_k = np.diag([w / 1280, h / 720, 1]) @ RGB_K
        return rgb_k @ plane @ THERMAL_K_INV


def temperatures(skin, raw, transform, coverage_map):
    # Pull the RGB face mask into the detector plane. Each temperature sample
    # is a real TI2 pixel, irrespective of the overlay zoom or transparency.
    size = (raw.shape[1], raw.shape[0])
    native = cv2.warpPerspective(skin, transform, size, flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP)
    # Estimate what fraction of the face is inside the TI2 field of view in RGB.
    coverage = np.count_nonzero(coverage_map & skin) / max(1, np.count_nonzero(skin))
    # Discard a one-pixel boundary where small alignment errors mix surfaces.
    native = cv2.erode(native, np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT, borderValue=0)
    values = raw[native != 0]
    info = {'pixels': int(values.size), 'coverage': round(coverage, 3), 'face_max_c': None,
            'estimated_oral_c': None, 'reason': ''}
    if coverage < 0.7 or len(values) < 16:
        info['reason'] = '热像覆盖不足'
        return info
    peak = float(values.max()) / 10
    info['face_max_c'] = peak
    low, high = ORAL['surface_range_c']
    if low <= peak <= high:
        info['estimated_oral_c'] = round(ORAL['slope'] * peak + ORAL['intercept'], 2)
    else:
        info['reason'] = '面温超出回归训练范围'
    return info


def analyze(rgb, raw, heads, calibration, alpha, rgb_k=None):
    h, w = rgb.shape[:2]
    transform = calibration.thermal_to_rgb((w, h), rgb_k)
    image = rgb.copy()
    if raw is not None:
        gray = cv2.normalize(raw, None, 0, 255, cv2.NORM_MINMAX, cv2.CV_8U)
        color = cv2.applyColorMap(gray, cv2.COLORMAP_INFERNO)
        overlay = cv2.warpPerspective(color, transform, (w, h))
        valid = cv2.warpPerspective(np.ones(raw.shape, np.uint8), transform, (w, h), flags=cv2.INTER_NEAREST)
        cv2.copyTo(cv2.addWeighted(rgb, 1-alpha, overlay, alpha, 0), valid, image)
    people = []
    for i, head in enumerate(heads, start=1):
        x, y, width, height = head.box
        cv2.rectangle(image, (x, y), (x + width - 1, y + height - 1), (100, 245, 130), 2, cv2.LINE_AA)
        if raw is not None and head.skin is not None:
            reading = temperatures(head.skin, raw, transform, valid)
        else:
            reading = {'face_max_c': None, 'estimated_oral_c': None, 'pixels': 0, 'coverage': 0,
                       'reason': '等待配对热像' if raw is None else '未识别到面部皮肤'}
        people.append(dict(id=i, bbox_xywh=head.box, confidence=round(head.score, 3), **reading))
        label = f'#{i}'
        if reading['face_max_c'] is not None:
            label += f"  {reading['face_max_c']:.1f} C"
        anchor = (max(4, x), max(24, y-7))
        cv2.putText(image, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (10, 10, 10), 4, cv2.LINE_AA)
        cv2.putText(image, label, anchor, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
    return image, people
