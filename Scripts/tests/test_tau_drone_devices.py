import json
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from fit_tau_drone_devices import DATA, FLIGHTS, bar_frame, panel_pose


class DroneDeviceTest(unittest.TestCase):
    def test_fitted_axes_and_board_normals(self):
        data = json.loads((DATA/'drone_devices.json').read_text())
        for flight, row in FLIGHTS.values():
            for rig in data[flight].values():
                for level in ('top', 'middle'):
                    target = rig[level]
                    m = bar_frame(target)
                    np.testing.assert_allclose(m.T @ m, np.eye(3), atol=1.e-10)
                    self.assertAlmostEqual(np.linalg.det(m), 1)
                    self.assertAlmostEqual(np.degrees(np.arctan2(m[2, 0], m[0, 0])), target['angle_to_rows_deg'])
                    self.assertAlmostEqual(np.degrees(np.arcsin(m[1, 0])), target['tilt_positive_east_up_deg'])
                    self.assertLess(m[1, 2], -.99)
                panel = rig['panel']
                face, m = panel_pose(panel, np.zeros(3), row)
                np.testing.assert_allclose(m.T @ m, np.eye(3), atol=1.e-10)
                self.assertAlmostEqual(np.linalg.det(m), 1)
                self.assertAlmostEqual(face[1], panel['height_above_bar_m'])
                self.assertAlmostEqual(np.degrees(np.arctan2(m[2, 0], m[0, 0])) + row, panel['long_axis_grid_deg'])
                self.assertAlmostEqual((np.degrees(np.arctan2(m[2, 1], m[0, 1])) + row) % 360,
                                       panel['facing_azimuth_grid_deg'])
                self.assertAlmostEqual(np.degrees(np.arccos(m[1, 1])), panel['tilt_deg'])
                self.assertEqual(m[1, 0] < 0, flight == '2021-09-20' and rig is data[flight]['Pawaga'])
