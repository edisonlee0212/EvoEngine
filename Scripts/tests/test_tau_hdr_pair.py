import csv
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from analyze_tau_hdr_pair import field_agreement, reduce_probes, summarize_diagnostic, summarize_primary, verify_sky_assignments
from run_tau_hdr_pair import (EXPECTED_SLOTS, G, LEVELS, PROBES, expected_time_grid, load_sky_table,
                              parse_seeds, validate_archived_plants)


class TauHdrPairTest(unittest.TestCase):
    def test_sky_table_requires_complete_unique_clear_slots_and_resolves_hdrs(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            rows = []
            for date, times in expected_time_grid().items():
                for index, time_mst in enumerate(times):
                    hdr = root / f"sky_{date}_{index}.hdr"
                    hdr.write_bytes(b"hdr")
                    rows.append({"date": date, "time_mst": time_mst,
                                 "hdr_file": hdr.name, "rotation_deg": index, "elevation_error_deg": .2,
                                 "sky_id": "reused-sky", "match_status": "matched" if index else "closest_available"})
            table = root / "skies.csv"
            with table.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
            loaded = load_sky_table(table)
            self.assertEqual(len(loaded), 52)
            self.assertTrue(Path(loaded[0]["hdr_file"]).is_absolute())
            self.assertEqual(len(loaded[0]["hdr_sha256"]), 64)
            rows.pop()
            with table.open("w", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=rows[0])
                writer.writeheader()
                writer.writerows(rows)
            with self.assertRaises(ValueError):
                load_sky_table(table)

    def test_raw_rgb_reduces_after_bar_mean_and_preserves_pairing(self):
        rows = []
        for mode, importance in [("uniform", False), ("importance", True)]:
            multiplier = 1 if mode == "uniform" else 2
            for cultivar in G:
                for level_index, level in enumerate(LEVELS, 1):
                    for column in range(PROBES):
                        rgb = np.array([multiplier * level_index, 0, 0], dtype="float32")
                        scalar = float(rgb[0] * np.float32(.2126))
                        rows.append(["2021-07-26", "09:00", "sky", "matched", 0, 0,
                                     7101, 1, mode, importance, cultivar, level, column, column, 1, 2,
                                     *rgb.astype(float), scalar])
        columns = ["date", "time_mst", "sky_id", "match_status", "rotation_deg", "elevation_error_deg",
                   "field_seed", "ray_seed", "mode", "hdr_importance_sampling",
                   "cultivar", "level", "column", "x", "y", "z", "energy_r", "energy_g", "energy_b", "scalar"]
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "probes.csv"
            pd.DataFrame(rows, columns=columns).to_csv(path, index=False)
            values = reduce_probes(path)
        self.assertEqual(len(values), 4)
        scheduled = pd.DataFrame([dict(date="2021-07-26", time_mst="09:00", sky_id="sky", match_status="matched",
                                       rotation_deg=0, elevation_error_deg=0)])
        verify_sky_assignments(values, scheduled)
        with self.assertRaisesRegex(ValueError, "sky assignments"):
            verify_sky_assignments(values, scheduled.assign(rotation_deg=1.0))
        np.testing.assert_allclose(values.middle_top, 2)
        np.testing.assert_allclose(values.bottom_top, 3)
        ranges, paired = summarize_primary(values)
        self.assertEqual(len(ranges), 20)
        np.testing.assert_allclose(paired[paired.measure == "top"].relative_delta, 1)

    def test_diagnostic_reports_importance_to_uniform_noise_ratio(self):
        rows = []
        for ray_seed in range(101, 109):
            for mode, scale in [("uniform", 2.), ("importance", 1.)]:
                row = {"date": "2021-07-26", "time_mst": "09:00", "sky_id": "sky", "match_status": "matched",
                       "rotation_deg": 0, "elevation_error_deg": 0, "field_seed": 7101,
                       "ray_seed": ray_seed, "mode": mode, "cultivar": "BTX"}
                for measure in ["top", "middle", "bottom", "middle_top", "bottom_top"]:
                    row[measure] = 10 + scale * (ray_seed - 104.5)
                rows.append(row)
        noise, comparison = summarize_diagnostic(pd.DataFrame(rows))
        self.assertEqual(set(noise.ray_seeds), {8})
        np.testing.assert_allclose(comparison.sd_ratio_importance_uniform, .5)

    def test_seed_ranges_are_restricted_to_established_pilots(self):
        self.assertEqual(parse_seeds("7101,7103-7105"), [7101, 7103, 7104, 7105])
        with self.assertRaises(Exception):
            parse_seeds("7000")

    def test_archived_plant_validation_allows_reordering_and_new_fields(self):
        archived = [{"name": "a", "seed": 1, "leaf_count": 4}, {"name": "b", "seed": 2, "leaf_count": 5}]
        current = [{"name": "b", "seed": 2, "leaf_count": 5, "new_state": 9},
                   {"name": "a", "seed": 1, "leaf_count": 4, "new_state": 8}]
        validate_archived_plants(current, archived)
        current[0]["leaf_count"] = 6
        with self.assertRaises(RuntimeError):
            validate_archived_plants(current, archived)

    def test_real_field_agreement_excludes_closest_available_skies(self):
        with tempfile.TemporaryDirectory() as temporary:
            tau = Path(temporary) / "tau_current"
            out = tau / "hdr_clear_paired"
            field_dir = tau / "middle_bar_processing_20261121"
            field_dir.mkdir(parents=True)
            pd.DataFrame([
                {"date": "2021-07-26", "minute": "2021-07-26 09:00", "genotype": "BTx623",
                 "middle_top": .4, "bottom_top": .2},
                {"date": "2021-07-26", "minute": "2021-07-26 09:15", "genotype": "BTx623",
                 "middle_top": .5, "bottom_top": .3},
            ]).to_csv(field_dir / "field_minutes_used.csv", index=False)
            ranges = pd.DataFrame([
                {"date": "2021-07-26", "time_mst": time, "cultivar": "BTX", "measure": "middle_top",
                 "match_status": status, "mode": "uniform", "median": .4, "minimum": .3, "maximum": .5}
                for time, status in [("09:00", "matched"), ("09:15", "closest_available")]
            ])
            agreement = field_agreement(ranges, out)
            self.assertEqual(agreement.time_mst.tolist(), ["09:00"])


if __name__ == "__main__":
    unittest.main()
