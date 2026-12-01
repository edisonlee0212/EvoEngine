import sys
from pathlib import Path
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import plot_hdr_sky_catalog as catalog


class PlotHdrSkyCatalogTest(unittest.TestCase):
    def test_rotation_maps_source_longitude_to_world_target(self):
        source, target = 223.269, 99.286
        rotation = source - target
        self.assertAlmostEqual(float(catalog.local_longitude(target, rotation)), source)
        self.assertAlmostEqual(catalog.world_azimuth(source, rotation), target)

    def test_north_up_east_right_disk_geometry(self):
        north = catalog.disk_xy(0, 0, 100, (120, 120))
        east = catalog.disk_xy(90, 0, 100, (120, 120))
        zenith = catalog.disk_xy(217, 90, 100, (120, 120))
        self.assertEqual(tuple(round(v) for v in north), (120, 20))
        self.assertEqual(tuple(round(v) for v in east), (220, 120))
        self.assertEqual(tuple(round(v) for v in zenith), (120, 120))

    def test_latlong_sampling_wraps_without_reflection(self):
        hdr = np.zeros((2, 4, 3), dtype=np.float32)
        hdr[:, :, 0] = np.arange(4)
        east = catalog.bilinear_latlong(hdr, np.array(90.0), np.array(45.0))[0]
        west = catalog.bilinear_latlong(hdr, np.array(270.0), np.array(45.0))[0]
        self.assertGreater(east, west)

    def test_angular_distance_handles_longitude_wrap(self):
        self.assertAlmostEqual(catalog.angular_distance(359, 45, 1, 45), 2**0.5, delta=.01)


if __name__ == "__main__":
    unittest.main()
