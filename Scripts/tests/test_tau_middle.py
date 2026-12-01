import sys
from pathlib import Path
import unittest

import numpy as np
import pandas as pd

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from analyze_tau_middle import minute_values, ratios


class MiddleProcessingTest(unittest.TestCase):
    def test_ratio_of_channel_medians_and_segments(self):
        raw=pd.DataFrame(dict(timestamp=pd.to_datetime(['2021-07-26 10:00:00','2021-07-26 10:00:01',
            '2021-07-26 10:00:02','2021-07-26 10:02:00']),top=[100.,1000.,200.,50.],
            middle=[80.,100.,180.,100.],bottom=[20.,30.,40.,10.]))
        result=ratios(minute_values(raw))
        self.assertEqual(result.iloc[0].middle_top,.5)
        self.assertEqual(result.iloc[1].middle_top,2.)
        self.assertEqual(result.segment_index.tolist(),[0,1])

    def test_reciprocal_and_nonpositive_denominators(self):
        result=ratios(pd.DataFrame(dict(top=[100.,0.,20.],middle=[150.,10.,0.],bottom=[10.,1.,2.])))
        self.assertEqual(result.middle_top.iloc[0],1.5)
        self.assertAlmostEqual(result.top_middle.iloc[0],2/3)
        self.assertTrue(np.isnan(result.middle_top.iloc[1]))
        self.assertTrue(np.isnan(result.top_middle.iloc[2]))


if __name__=='__main__':
    unittest.main()
