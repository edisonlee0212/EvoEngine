"""Run with CTest or with the build's python directory on PYTHONPATH."""

import re
import unittest

import numpy as np

import soybean
import sequence


class InterpreterTests(unittest.TestCase):
    @staticmethod
    def leaves():
        # Two hand-authored blades. The second grows from the first blade.
        p = np.zeros((2, 23), dtype=np.float32)
        p[:, 8:13] = (0, 0.2, 0.1, 0.04, 1)
        p[:, 22] = 1
        p[1, 1:4] = (0.1, 0.02, 0)
        return p

    def test_prediction_without_reference(self):
        p = self.leaves()
        expected = soybean.interpret("L[L]", p, points=256, sample_seed=8)
        np.testing.assert_array_equal(expected["parents"], [-1, 0])
        np.testing.assert_array_equal(expected["symbol_codes"], [76, 76])
        np.testing.assert_array_equal(expected["status"], [0, 0])
        self.assertEqual(set(expected["point_module"]), {0, 1})
        np.testing.assert_array_equal(expected["triangle_module"][expected["point_triangle"]], expected["point_module"])
        for dtype in (np.uint8, np.int32, np.int64):
            tokens = np.array(list(b"L[L]"), dtype=dtype)
            r = soybean.interpret(tokens, p.ravel(), points=256, sample_seed=8)
            for name, a in expected.items():
                np.testing.assert_array_equal(r[name], a)
                if isinstance(a, np.ndarray):
                    self.assertTrue(a.flags.c_contiguous)
                    self.assertEqual(a.dtype, np.float32 if name in ("points", "vertices")
                                     else np.uint8 if name in ("symbol_codes", "status") else np.int32)
        p[1, 10] *= 2
        changed = soybean.interpret("L[L]", p)["vertices"]
        self.assertGreater(changed[:, 0].max(), expected["vertices"][:, 0].max() + 0.08)

    def test_layouts_and_units(self):
        plant = soybean.generate(40, 5239, points=0)
        word, p = plant["word"], plant["parameters"]
        packed = np.concatenate([row[:n] for row, n in zip(p, plant["counts"])])
        r = soybean.interpret(word, packed, coarse=True)
        for alt in [soybean.interpret(sequence.lstring(plant), coarse=True),
                    soybean.interpret(word, p, coarse=True)]:
            np.testing.assert_array_equal(r["vertices"], alt["vertices"])
        z = soybean.normalize_parameters(word, packed)
        self.assertEqual(z.shape, packed.shape)
        self.assertTrue(np.all((0 <= z) & (z <= 1)))
        np.testing.assert_allclose(soybean.denormalize_parameters(word, z), packed, atol=1e-5)
        for symbol, names in soybean.parameter_names.items():
            bounds = soybean.parameter_bounds[symbol]
            self.assertEqual(bounds.shape, (len(names), 2))
            self.assertTrue((bounds[:, 0] < bounds[:, 1]).all())
            values = np.full(len(names), 0.35, np.float32)
            raw = soybean.denormalize_parameters(symbol, values)
            disc = soybean.parameter_discrete[symbol]
            self.assertTrue(np.all(raw[disc] == np.round(raw[disc])))
            np.testing.assert_allclose(raw[~disc], (bounds[:, 0] + 0.35 * (bounds[:, 1] - bounds[:, 0]))[~disc],
                                       atol=1e-6)

    def test_rebuilt_surfaces(self):
        seen = set()
        for day, coarse in [(2.5, False), (40, False), (63, True)]:
            p = soybean.generate(day, 5239, mesh=True, points=0, coarse=coarse)
            seen.update(p["symbols"])
            word = p["word"]
            for normalized in [False, True]:
                a = p["parameters"]
                r = soybean.interpret(word, soybean.normalize_parameters(word, a) if normalized else a,
                                      normalized=normalized, coarse=coarse)
                for name in ["counts", "parents"]:
                    np.testing.assert_array_equal(r[name], p[name])
                # The two builders emit organs in different orders.
                def faces(mesh):
                    order = np.argsort(mesh["triangle_module"], kind="stable")
                    return mesh["vertices"][mesh["triangles"][order]]
                np.testing.assert_array_equal(np.sort(r["triangle_module"]), np.sort(p["triangle_module"]))
                np.testing.assert_allclose(faces(r), faces(p), rtol=0, atol=3e-6)
        self.assertEqual(seen, set(soybean.parameter_names))

    def test_best_effort(self):
        p = self.leaves()
        z = soybean.normalize_parameters("LL", p)
        z[0, 11] = 2
        z[1, 10] = np.nan
        r = soybean.interpret("]L[L", z, normalized=True, points=128, mesh=False)
        self.assertEqual((r["unmatched_closes"], r["open_branches"]), (1, 1))
        np.testing.assert_array_equal(r["status"], [1, 2])
        self.assertNotIn("vertices", r)
        self.assertEqual(r["points"].shape, (128, 3))
        self.assertTrue(np.isfinite(r["points"]).all())
        self.assertTrue((r["point_module"] == 0).all())
        p[0, 10] = 0
        p[1, 11] *= -1
        r = soybean.interpret("LL", p, points=32)
        np.testing.assert_array_equal(r["status"], [4, 0])
        self.assertTrue((r["point_module"] == 1).all())
        for word, a in [("", p[:0]), ("L", p[:1])]:
            r = soybean.interpret(word, a, points=50)
            self.assertEqual(r["points"].shape, (0, 3))
            self.assertEqual(r["triangles"].shape, (0, 3))

    def test_coincident_endpoints(self):
        z = np.full((3, 23), 0.5, np.float32)
        r = soybean.interpret("I[P]O", z, normalized=True, points=256)
        np.testing.assert_array_equal(r["status"], [8, 8, 8])
        self.assertEqual(set(r["triangle_module"]), {0, 1, 2})
        self.assertTrue(np.isfinite(r["points"]).all())
        self.assertEqual(len(r["points"]), 256)

    def test_unreadable_input(self):
        p = self.leaves()
        for bad in [p.astype(np.float64), p[::-1], p.tolist()]:
            with self.assertRaises(TypeError):
                soybean.interpret("LL", bad)
        for word, bad in [("L?", p), ("L", p), ("LL", p.ravel()[:-1]), ("LL", p.T),
                          (np.array([76, -1]), p), ("L(0)", None)]:
            with self.assertRaises(ValueError):
                soybean.interpret(word, bad)
        with self.assertRaises(ValueError):
            soybean.interpret("LL", p, points=-1)


class SoybeanTests(unittest.TestCase):
    def test_all_prefixes(self):
        for day, seed, coarse in [(2.5, 5239, False), (43, 5239, True), (125, 318, False)]:
            plant = soybean.generate(day, seed, coarse=coarse, points=64, sample_seed=27, mesh=True)
            render = soybean.PrefixRenderer(plant)
            word = plant["word"]
            rows = 0
            prev = render("", points=64, sample_seed=27)
            self.assertEqual(prev["points"].shape, (0, 3))
            self.assertEqual(prev["point_module"].shape, (0,))
            for k, token in enumerate(word, 1):
                rows += token not in "[]"
                cloud = render(word[:k], points=64, sample_seed=27)
                self.assertEqual(cloud["points"].shape, (64, 3))
                owners = cloud["point_module"]
                self.assertTrue(((0 <= owners) & (owners < rows)).all())
                faces = cloud["point_triangle"]
                self.assertTrue(np.array_equal(plant["triangle_module"][faces], owners))
                corners = plant["vertices"][plant["triangles"][faces]]
                self.assertTrue((cloud["points"] >= corners.min(axis=1) - 1e-6).all())
                self.assertTrue((cloud["points"] <= corners.max(axis=1) + 1e-6).all())
                if token in "[]":
                    self.assertTrue(np.array_equal(cloud["points"], prev["points"]))
                prev = cloud
            for key in prev:
                np.testing.assert_array_equal(prev[key], plant[key])

    def test_prefix_parameters(self):
        plant = soybean.generate(45, seed=251, points=0, mesh=True)
        render = soybean.PrefixRenderer(plant)
        word = plant["word"]
        encoded = sequence.lstring(plant)
        end = word.index("L") + 1
        partial = encoded[:encoded.index(")", encoded.index("L(")) + 1]
        plain = soybean.render_prefix(plant, word[:end], points=512)
        for prefix, reference in [(partial, plain), (encoded, render(word, points=512))]:
            actual = render(prefix, points=512)
            for key in actual:
                np.testing.assert_array_equal(actual[key], reference[key])
        self.assertEqual(render("I", points=0)["points"].shape, (0, 3))
        self.assertFalse(np.array_equal(render("I")["points"], render("I", sample_seed=9)["points"]))
        for bad in ["B", "I]", word + "I", "I(", "I(0)", partial[:-1], partial.replace("I(0,", "I(1,", 1)]:
            with self.assertRaises(ValueError):
                render(bad)
        with self.assertRaises(ValueError):
            render("I", points=-1)
        with self.assertRaises(ValueError):
            soybean.PrefixRenderer(soybean.generate(10))
        for field in ("triangles", "triangle_module"):
            bad = plant[field].copy()
            bad[0] = -1
            with self.assertRaises(ValueError):
                soybean.PrefixRenderer({**plant, field: bad})

    def test_prefix_area_and_replay(self):
        x = sequence.generate(5239, [10, 45], points=256, coarse=True, overrides={"branches": 0})
        render = sequence.prefix_renderer(x, 1)
        state = sequence.frame(x, 1)
        full = render(state["word"], points=256, sample_seed=int(x["sample_seed"][1]))
        for key in ("points", "point_module"):
            np.testing.assert_array_equal(full[key], state[key])
        x["parameters"][1, 0, 0] += 1
        with self.assertRaises(ValueError):
            sequence.prefix_renderer(x, 1)

        # A partial cloud is a fresh area-weighted sample, even with no source points.
        plant = soybean.generate(10, 5239, mesh=True, points=0)
        tri = plant["vertices"][plant["triangles"]]
        area = np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]), axis=1)
        weights = np.bincount(plant["triangle_module"], area)[:3]
        cloud = soybean.render_prefix(plant, plant["word"][:plant["word"].index("I", 1)], points=30000)
        actual = np.bincount(cloud["point_module"], minlength=3) / 30000
        np.testing.assert_allclose(actual, weights / weights.sum(), atol=0.012)

    def test_population(self):
        self.assertEqual(len(soybean.population), 77)
        seeds = list(range(142, 190))
        settings = [soybean.sample_traits(s) for s in seeds]
        self.assertGreater(len(set(t["main_nodes"] for t in settings)), 5)
        self.assertGreater(len(set(t["branches"] for t in settings)), 4)
        for name, spec in soybean.population.items():
            values = np.array([s[name] for s in settings])
            self.assertTrue(((values >= spec["low"]) & (values <= spec["high"])).all(), name)
            self.assertGreater(np.std(values), 0, name)
            if spec["unit"] == "count":
                np.testing.assert_array_equal(values, np.rint(values))
        self.assertEqual(soybean.sample_traits(seeds[0]), settings[0])
        self.assertEqual(soybean.sample_traits(25, 0)["main_nodes"], 15)
        with self.assertRaises(ValueError):
            soybean.sample_traits(251, overrides={"unknown": 1})
        with self.assertRaises(ValueError):
            soybean.sample_traits(251, overrides={"main_nodes": 12.5})

    def test_one_pod_module(self):
        self.assertNotIn("B", soybean.parameter_names)
        self.assertNotIn("seed_count", soybean.parameter_names["O"])
        for k in [251, 318, 4900]:
            s = soybean.generate(125, k, mesh=True, points=2048)
            self.assertNotIn("L", s["symbols"])
            self.assertNotIn("B", s["symbols"])
            self.assertIn("O", s["symbols"])
            self.assertFalse(any("/seed" in name for name in s["ids"]))
            parents = set(s["parents"])
            for i, symbol in enumerate(s["symbols"]):
                if symbol == "O":
                    self.assertNotIn(i, parents)
                    self.assertEqual(s["symbols"][s["parents"][i]], "D")
                    self.assertGreater(s["parameters"][i, 8], 0)
            self.assertIn("O", {s["symbols"][i] for i in s["point_module"]})

    def test_time_series(self):
        ages = [2.5, 13, 26.5, 35, 42, 55, 75, 99.5, 125]
        x = sequence.generate(251, ages, coarse=True, points=128)
        self.assertTrue(np.take_along_axis(x["active"], x["point_track"], axis=1).all())
        for t, day in enumerate(ages):
            s = sequence.frame(x, t)
            direct = soybean.generate(day, seed=251, sample_seed=int(x["sample_seed"][t]), coarse=True, points=128)
            for key in direct:
                np.testing.assert_array_equal(direct[key], s[key])
        self.assertTrue(np.any(x["active"][:-1] & ~x["active"][1:]))
        self.assertTrue(np.any(x["active"][1:] & ~x["active"][:-1]))

    def test_overrides(self):
        fixed = soybean.sample_traits(720)
        direct = soybean.generate(63, 720)
        replay = soybean.generate(63, 720, diversity=0, overrides=fixed)
        for k, v in direct.items():
            np.testing.assert_array_equal(v, replay[k])
        for n in [0, 8]:
            sample = soybean.generate(125, seed=251, overrides={"branches": n, "main_nodes": 10}, points=0)
            self.assertEqual(sample["symbols"].count("A"), n + 1)
            self.assertEqual(sum(i.startswith("A0.") and "/" not in i for i in sample["ids"]), 10)

    def test_word_and_parameters_round_trip(self):
        seen = set()
        for day in (10, 35, 42, 48, 88):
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
            pairs = re.findall(r"([A-Z])\(([^)]*)\)", sequence.lstring(s))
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
        for name in set(a["ids"]) & set(b["ids"]):
            i = a["ids"].index(name)
            j = b["ids"].index(name)
            self.assertEqual(a["symbols"][i], b["symbols"][j])

    def test_input_bounds(self):
        for kwargs in (dict(day=1), dict(day=np.nan), dict(day=126), dict(day=50, points=-1),
                       dict(day=33, diversity=np.nan), dict(day=63, overrides={"retention": 2}),
                       dict(day=63, seed=1000001), dict(day=63, axis_scale=0), dict(day=20, lift=np.inf)):
            with self.assertRaises(ValueError):
                soybean.generate(**kwargs)


if __name__ == "__main__":
    unittest.main()
