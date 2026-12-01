import unittest

import numpy as np

from Scripts import prepare_tau_hdr_catalog as catalog


class PrepareTauHdrCatalogTest(unittest.TestCase):
    def test_full_resolution_localizer_uses_coherent_cluster(self):
        rgb = np.zeros((700, 700, 3), dtype=np.uint8)
        yy, xx = np.ogrid[:700, :700]
        rgb[(xx - 365) ** 2 + (yy - 330) ** 2 <= 13 ** 2] = 250
        rgb[180:186, 180:186] = 255

        x, y, count, error, sensitivity = catalog.localize_full_resolution(rgb, (350, 340))

        self.assertAlmostEqual(x, 365, delta=1)
        self.assertAlmostEqual(y, 330, delta=1)
        self.assertGreater(count, 300)
        self.assertAlmostEqual(error, np.hypot(15, -10), delta=1)
        self.assertLess(sensitivity, 2)

    def test_temporal_track_replaces_bad_cloud_centroid(self):
        candidates = [
            {"capture_id": "G1000001"},
            {"capture_id": "G1010001"},
            {"capture_id": "G1020001"},
        ]
        coarse = [
            {"capture_id": "G1000001", "camera_time": "2025-01-01T10:00:00-05:00", "x": "1000", "y": "1000"},
            {"capture_id": "G1010001", "camera_time": "2025-01-01T11:00:00-05:00", "x": "3000", "y": "3000"},
            {"capture_id": "G1020001", "camera_time": "2025-01-01T12:00:00-05:00", "x": "1200", "y": "1200"},
        ]

        predictions = catalog.smooth_burst_predictions(candidates, coarse)

        self.assertEqual(predictions["G101"], (1100.0, 1100.0))

    def test_burst_cohort_rejects_impossible_center_jump(self):
        rows = [
            {"capture_id": "G1010001", "camera_time": "2025-01-01T10:00:00-05:00", "sun_x_px": 100.0, "sun_y_px": 100.0, "localized": True, "eligible": True},
            {"capture_id": "G1010002", "camera_time": "2025-01-01T10:00:03-05:00", "sun_x_px": 101.0, "sun_y_px": 100.0, "localized": True, "eligible": True},
            {"capture_id": "G1010003", "camera_time": "2025-01-01T10:00:06-05:00", "sun_x_px": 102.0, "sun_y_px": 101.0, "localized": True, "eligible": True},
            {"capture_id": "G1010004", "camera_time": "2025-01-01T10:00:09-05:00", "sun_x_px": 160.0, "sun_y_px": 100.0, "localized": True, "eligible": True},
        ]

        catalog.stabilize_burst_centers(rows, maximum_deviation_px=20)

        self.assertLess(rows[0]["sun_x_px"], rows[2]["sun_x_px"])
        self.assertFalse(rows[-1]["eligible"])
        self.assertIn("burst cohort", rows[-1]["exclusion_reason"])


if __name__ == "__main__":
    unittest.main()
