import sys
import unittest
from pathlib import Path

import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from plot_tau_baseline_bars import sensitivity


class BarWeightComparisonTest(unittest.TestCase):
    def test_weights_cancel_only_for_proportional_change_within_a_stand(self):
        rows = [(7101, "middle", 1, 1.2), (7102, "top", 4, 5),
                (7101, "top", 2, 2.4), (7102, "middle", 2, 2)]
        bars = pd.DataFrame(rows, columns=["seed", "level", "legacy", "equal_rgb"])
        bars = bars.assign(date="2021-07-26", time_mst="12:30", genotype="Pawaga")
        result = sensitivity(bars).query("level == 'middle'").set_index("seed")
        self.assertAlmostEqual(result.loc[7101, "delta_ratio"], 0)
        self.assertAlmostEqual(result.loc[7102, "delta_ratio"], -.1)
