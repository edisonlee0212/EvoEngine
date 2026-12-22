"""Run with CTest or with the build's python directory on PYTHONPATH."""

import re
import unittest

import numpy as np

import soybean
from generate import lstring


class SoybeanTests(unittest.TestCase):
    def test_reference_stages(self):
        # Measurements from the DN251 shoot generator at detail 0.
        for day, modules, vertices, leaves, pods, beans in [
            (2.5, 15, 2258, 2, 0, 0),
            (37.7, 211, 66688, 36, 0, 0),
            (63, 654, 211266, 90, 74, 124),
            (88, 702, 209844, 84, 75, 202),
            (123, 478, 185316, 0, 75, 202),
        ]:
            with self.subTest(day=day):
                s = soybean.generate(day, points=0, mesh=True)
                self.assertEqual(len(s["ids"]), modules)
                self.assertEqual(len(s["vertices"]), vertices)
                self.assertEqual([s["symbols"].count(c) for c in "LOB"], [leaves, pods, beans])
                self.assertEqual(s["points"].shape, (0, 3))
                self.assertTrue(np.isfinite(s["vertices"]).all())
        np.testing.assert_allclose(s["parameters"][0, 4:7], [0.006809253, 0.03580726, 0.005275892], atol=1e-7)

    def test_word_and_parameters_round_trip(self):
        seen = set()
        for day in (10, 42, 88):
            s = soybean.generate(day, 318, coarse=True)
            self.assertEqual(len(set(s["ids"])), len(s["symbols"]))
            self.assertEqual(s["word"].replace("[", "").replace("]", ""), s["symbols"])
            stack, parents = [], []
            current = -1
            for token in s["word"]:
                if token == "[":
                    stack.append(current)
                elif token == "]":
                    current = stack.pop()
                else:
                    parents.append(current)
                    current = len(parents) - 1
            self.assertFalse(stack)
            np.testing.assert_array_equal(s["parents"], parents)
            pairs = re.findall(r"([A-Z])\(([^)]*)\)", lstring(s))
            self.assertEqual(len(pairs), len(s["ids"]))
            for i, (symbol, text) in enumerate(pairs):
                seen.add(symbol)
                self.assertEqual(symbol, s["symbols"][i])
                n = s["counts"][i]
                self.assertEqual(n, len(soybean.parameter_names[symbol]))
                values = np.fromstring(text, sep=",", dtype=np.float32)
                np.testing.assert_array_equal(values, s["parameters"][i, :n])
                self.assertTrue(np.isfinite(values).all())
                self.assertFalse(s["parameters"][i, n:].any())
        self.assertEqual(seen, set(soybean.parameter_names))

    def test_point_owners(self):
        for day, coarse in [(10, False), (42, True), (88, False)]:
            s = soybean.generate(day, points=8192, mesh=True, coarse=coarse)
            faces = s["point_triangle"]
            owners = s["triangle_module"][faces]
            np.testing.assert_array_equal(owners, s["point_module"])
            self.assertTrue(((owners >= 0) & (owners < len(s["symbols"]))).all())
            self.assertNotIn("B", {s["symbols"][i] for i in owners})
            tri = s["vertices"][s["triangles"][faces]]
            self.assertTrue((s["points"] >= tri.min(axis=1) - 1e-6).all())
            self.assertTrue((s["points"] <= tri.max(axis=1) + 1e-6).all())
            # The axis includes both end caps. Each internode owns nine strips.
            for i, symbol in enumerate(s["symbols"]):
                if symbol == "I":
                    n = np.count_nonzero(s["triangle_module"] == i)
                    self.assertIn(n, (216, 226, 236))
        s = soybean.generate(123, include_beans=True, points=8192)
        self.assertIn("B", {s["symbols"][i] for i in s["point_module"]})

    def test_seed_and_resolution(self):
        a = soybean.generate(63, 251, coarse=True)
        b = soybean.generate(63, 251, coarse=True)
        for key in a:
            np.testing.assert_array_equal(a[key], b[key])
        for change in ({"sample_seed": 1, "coarse": True}, {"coarse": False}):
            b = soybean.generate(63, 251, **change)
            self.assertFalse(np.array_equal(a["points"], b["points"]))
            for key in ("word", "parents", "ids", "parameters"):
                np.testing.assert_array_equal(a[key], b[key])
        self.assertFalse(np.array_equal(a["points"], soybean.generate(63, 318, coarse=True)["points"]))

    def test_shape_and_persistent_ids(self):
        a = soybean.generate(37.7)
        b = soybean.generate(37.7, blade_scale=0.56)
        leaf = a["symbols"].index("L")
        k = soybean.parameter_names["L"].index("length_m")
        self.assertAlmostEqual(a["parameters"][leaf, k] / 2, b["parameters"][leaf, k])
        pod = "A0.5/raceme/0"
        self.assertIn(pod + "/flower", a["ids"])
        self.assertIn(pod + "/pod", soybean.generate(88)["ids"])

    def test_input_bounds(self):
        for kwargs in (dict(day=1), dict(day=np.nan), dict(day=126), dict(day=50, points=-1),
                       dict(day=63, seed=1000001), dict(day=63, axis_scale=0), dict(day=20, lift=np.inf)):
            with self.assertRaises(ValueError):
                soybean.generate(**kwargs)


if __name__ == "__main__":
    unittest.main()
