import unittest
from unittest.mock import patch

import cv2
import numpy as np

from openarm_thermal_fusion.alignment import Calibration, RGB_K, THERMAL_K, analyze
from openarm_thermal_fusion.head_segmentation import Head, HeadSegmenter


class ProjectionTests(unittest.TestCase):
    def point(self, config, xy):
        target = config.thermal_to_rgb((1280, 720)) @ [*xy, 1]
        return target[:2] / target[2]

    def test_positive_xyz_and_angle(self):
        center = THERMAL_K[:2, 2]
        principal = RGB_K[:2, 2]
        np.testing.assert_allclose(self.point(Calibration(), center), principal)
        shift = self.point(Calibration(tx_mm=40, ty_mm=20, tz_mm=100, distance_mm=400), center)
        np.testing.assert_allclose(shift, principal + [RGB_K[0, 0]*40/500, -RGB_K[1, 1]*20/500])
        right = center + [10, 0]
        rotated = self.point(Calibration(angle_deg=90), right)
        self.assertAlmostEqual(rotated[0], principal[0]); self.assertLess(rotated[1], principal[1])

    def test_box_survives_missing_skin_and_matches_rgb_coordinates(self):
        image = np.zeros((120, 160, 3), np.uint8)
        detector = HeadSegmenter.__new__(HeadSegmenter)
        # A box detected in the upside-down view is drawn in the original RGB view.
        with patch.object(detector, '_faces', side_effect=[[], [([10, 20, 40, 30], 0.85)]]), \
                patch.object(detector, '_skin', return_value=None):
            heads = detector.detect(image)
        raw = np.zeros((192, 256), np.int16)
        output, (record,) = analyze(image, raw, heads, Calibration(), 0)
        self.assertEqual(record['bbox_xywh'], (110, 70, 40, 30))
        self.assertIsNone(record['face_max_c'])
        self.assertIsNone(record['estimated_oral_c'])
        self.assertGreater(output[99, 130].max(), 0)
        self.assertEqual(output[85, 130].max(), 0)

    def test_sampling_uses_native_face_pixels_and_excludes_hot_background(self):
        rgb = np.zeros((720, 1280, 3), np.uint8)
        raw = np.full((192, 256), 235, np.int16)
        raw[50:100, 90:135] = 357
        raw[0, 0] = 900
        config = Calibration(angle_deg=24, tx_mm=42, ty_mm=-19, tz_mm=37)
        skin = cv2.warpPerspective((raw == 357).astype(np.uint8), config.thermal_to_rgb((1280,720)),
                                   (1280, 720), flags=cv2.INTER_NEAREST)
        head = Head((400, 200, 80, 100), 0.9, skin)
        _, (person,) = analyze(rgb, raw, [head], config, 0.5)
        self.assertEqual(person['face_max_c'], 35.7)
        self.assertAlmostEqual(person['estimated_oral_c'], 36.97, places=2)
        self.assertGreater(person['pixels'], 100)
        _, (outside,) = analyze(rgb, raw, [head], Calibration(tx_mm=3000), 0.5)
        self.assertIsNone(outside['estimated_oral_c'])
        _, (hot,) = analyze(rgb, np.full_like(raw, 600), [head], config, 0)
        self.assertIsNone(hot['estimated_oral_c'])
