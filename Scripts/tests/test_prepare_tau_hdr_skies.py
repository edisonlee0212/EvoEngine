import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import prepare_tau_hdr_skies as skies


class PrepareTauHdrSkiesTest(unittest.TestCase):
    def setUp(self):
        self.zenith = skies.ZENITH
        self.radius = skies.HORIZON_RADIUS

    def tearDown(self):
        skies.ZENITH = self.zenith
        skies.HORIZON_RADIUS = self.radius

    def test_sun_centroid_uses_cluster_not_single_bright_pixel(self):
        image = np.zeros((500, 600, 3), dtype=np.uint8)
        skies.ZENITH = (300, 250)
        skies.HORIZON_RADIUS = 240
        image[190:210, 390:410] = 250
        image[250, 300] = 255
        x, y, count = skies.sun_centroid(image)
        self.assertAlmostEqual(x, 399.5, delta=1)
        self.assertAlmostEqual(y, 199.5, delta=1)
        self.assertGreater(count, 100)

    def test_angles_use_existing_converter_longitude_without_flip(self):
        skies.ZENITH = (100, 100)
        skies.HORIZON_RADIUS = 100
        elevation, longitude = skies.sun_angles(100, 50)
        self.assertAlmostEqual(elevation, 45)
        self.assertAlmostEqual(longitude, 180)
        self.assertAlmostEqual(skies.sun_angles(150, 100)[1], 90)

    def test_rotation_maps_source_to_target_with_verified_shader_sign(self):
        source, target = 310, 120
        rotation = skies.rotation_for(source, target)
        world_azimuth = (source - rotation) % 360
        self.assertAlmostEqual(world_azimuth, target)

    def test_elevation_is_primary_selection_key(self):
        target = {"elevation_deg": "50", "azimuth_deg": "220"}
        sources = [
            {"sky_id": "afternoon", "elevation_deg": 49, "morning": False},
            {"sky_id": "morning", "elevation_deg": 49.8, "morning": True},
        ]
        self.assertEqual(skies.choose_source(target, sources)["sky_id"], "morning")


if __name__ == "__main__":
    unittest.main()
