import importlib.util
import sys
from pathlib import Path
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
spec = importlib.util.spec_from_file_location('tau', Path(__file__).resolve().parents[1] / 'run_tau_diurnal.py')
tau = importlib.util.module_from_spec(spec)
spec.loader.exec_module(tau)


class TauSummaryTest(unittest.TestCase):
    def test_station_rows_and_historical_replay(self):
        self.assertEqual(tau.GENOTYPES[4:12], ['BTX'] * 4 + ['Pawaga'] * 4)
        self.assertEqual(tau.ARCHIVED_GENOTYPES[4:12], ['BTX'] * 4 + ['Pawaga'] * 3 + ['BTX'])
        for rows in (tau.GENOTYPES, tau.ARCHIVED_GENOTYPES):
            self.assertEqual((len(rows), rows.count('BTX'), rows.count('Pawaga')), (17, 8, 9))

    def records(self):
        return [SimpleNamespace(cultivar=g, sensor_bar_level=level, energy=SimpleNamespace(x=value,y=value,z=value))
                for g in ('BTX', 'Pawaga') for level in ('top', 'middle', 'bottom')
                for value in ([2.] * 50 if level == 'top' else [0., 1.] * 25)]

    def test_ratio_of_panel_means_and_cv(self):
        result = tau.summarize(self.records())
        self.assertEqual(result['BTX_tau'], .25)
        self.assertEqual(result['Pawaga_bottom_cv'], 1.)

    def test_legacy_brightness_matches_previous_binding_without_changing_rgb(self):
        # RGB/scalar pairs captured from the previous compiled PARBAR binding.
        cases = [
            ((1.1221299171447754,1.5905978679656982,2.1614227294921875),1.5322152376174927),
            ((1.3453922271728516,1.850699782371521,2.480156660079956),1.7887182235717773),
            ((1.608895182609558,2.071331024169922,2.599079132080078),2.011120557785034),
        ]
        for rgb, expected in cases:
            energy = SimpleNamespace(**dict(zip('xyz',rgb)))
            self.assertEqual(tau.legacy_illumination_scalar(energy),expected)
            self.assertEqual(tuple(vars(energy).values()),rgb)

    def test_incomplete_panel_is_rejected(self):
        with self.assertRaises(ValueError):
            tau.summarize(self.records()[:-1])

    def test_invalid_reference_or_probe_is_rejected(self):
        for value in (0., float('nan'), -1.):
            records = self.records()
            for r in records:
                if r.sensor_bar_level == 'top':
                    r.energy = SimpleNamespace(x=value,y=value,z=value)
            with self.assertRaises(ValueError):
                tau.summarize(records)


if __name__ == '__main__':
    unittest.main()
