import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_tau_paired_pilots import reduce_probes, wide
from run_tau_paired_pilots import G, LEVELS, half_above_ground


class PairedPilotsTest(unittest.TestCase):
    def test_above_ground_height_ignores_subsoil_leaves_and_uses_each_planting_point(self):
        plants = [dict(name='a',genotype='BTX',seed=1,position=[0,.1,0]),
                  dict(name='b',genotype='BTX',seed=2,position=[0,-.1,0]),
                  dict(name='p',genotype='Pawaga',seed=3,position=[0,.05,0])]
        bounds = {p['name']: dict(genotype=p['genotype'],seed=p['seed'],min_y=-2,max_y=y)
                  for p,y in zip(plants,[1.1,1.3,.85])}
        np.testing.assert_allclose(list(half_above_ground(plants,bounds).values()),[.6,.4])
        bounds['p']['seed'] = 4
        with self.assertRaises(ValueError):
            half_above_ground(plants,bounds)

    def test_bar_means_precede_ratios_and_photon_weights_follow_wavelength(self):
        rows = []
        for g in G:
            for level in LEVELS:
                for column in range(2):
                    rgb = np.array([column + 1., 0., 0.] if level == 'top' else [0., 0., 1.], dtype='float32')
                    scalar = np.sum(rgb * np.array([.2126,.7152,.0722], dtype='float32'))
                    rows.append(('08:15',g,level,column,0.,0.,0.,*rgb.astype(float),float(scalar),2))
        p = pd.DataFrame(rows, columns=['time_mst','cultivar','level','column','x','y','z',
                                       'energy_r','energy_g','energy_b','scalar','count'])
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'probes.csv'
            p.to_csv(path,index=False)
            bars = reduce_probes(path,[2],['08:15'],True)
            np.testing.assert_allclose(wide(bars,'equal','equal').low_top,1/1.5)
            np.testing.assert_allclose(wide(bars,'photon','photon').middle_top,450/(650*1.5))
            p.iloc[:-1].to_csv(path,index=False)
            with self.assertRaises(AssertionError):
                reduce_probes(path,[2],['08:15'])
