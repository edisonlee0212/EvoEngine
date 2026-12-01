from pathlib import Path
import subprocess
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from diagnose_tau_hemisphere import selected_indices


class HemisphereSamplingTest(unittest.TestCase):
    def test_ten_times_cover_both_complete_valid_windows(self):
        for count in [25, 27]:
            indices = selected_indices(count)
            self.assertEqual(len(set(indices)), 10)
            self.assertEqual(indices[0], 0)
            self.assertEqual(indices[-1], count-1)
            self.assertEqual(indices, sorted(indices))
            self.assertLessEqual(max(b-a for a,b in zip(indices,indices[1:])), 3)

    def test_insufficient_window_is_rejected(self):
        with self.assertRaises(ValueError):
            selected_indices(9)

    def test_daily_cli_rejects_nonpositive_directions_before_loading_engine(self):
        script = Path(__file__).resolve().parents[1]/'run_tau_diurnal.py'
        for value in ['0', '-1']:
            result = subprocess.run([sys.executable,str(script),'--hemisphere-samples',value],
                                    capture_output=True,text=True,timeout=10)
            self.assertEqual(result.returncode, 2)
            self.assertIn('hemisphere samples must be positive',result.stderr)


if __name__ == '__main__':
    unittest.main()
