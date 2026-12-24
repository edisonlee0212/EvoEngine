"""Installed OptiX integration test. Set EVOENGINE_BTF_TEST_PROJECT to a compact PARbar .eveproj."""
import base64
import json
import math
import os
from pathlib import Path
import shutil
import struct
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "Scripts"))
from run_tau_diurnal import GENOTYPES, SCENE


def write_fixture(assets, name, handle, luminance, *, hdr=False, skip_hdr_srgb=False, divide_rgb_by_256=True):
    """One spatial texel with constant color at every angle, encoded in the native BTF tables."""
    coordinates = dict(use_cos_beta=False, beta_size=3, alpha_size=3, alpha_step=90.,
                       theta_size=2, theta_step=90., phi_size=1, phi_step=360., use_btf_flag=False)
    if hdr:
        coordinates["hdr_flag"] = True
        if skip_hdr_srgb:
            coordinates["skip_hdr_srgb"] = True
    angular = dict(pdf2d_size=1, slice_length=2, pdf1d=dict(pdf1d_size=1, beta_size=3),
                   index_ab=dict(index_size=1, beta_size=3, vector_color=dict(channel_size=2, color_size=1)))
    for part in ("color", "luminance"):
        angular[part + ".pdf2d_size"] = 1
        angular[part + ".alpha_size"] = 3
    polar = dict(pdf3d_size=1, theta_size=2, pdf2d=angular)
    spatial = dict(row_size=1, column_size=1, row_offset=0, column_offset=0, color_size=3,
                   pdf4d=dict(pdf4d_size=1, phi_size=1, phi_step=360., pdf3d=polar))
    asset = dict(btf_base=dict(shared_coordinates=coordinates, pdf6d=spatial, gamma=1., tex_coord_multiplier=1.))
    if not divide_rgb_by_256:
        asset["btf_base"]["divide_rgb_by_256"] = False
    tables = dict(shared_coordinates_beta_angles=[-90., 0., 90.], pdf6d=[1], pdf6d_scales=[1.],
                  pdf4d=[0], pdf4d_scales=[1.], pdf3d=[0, 0], pdf3d_scales=[1., 1.],
                  luminance_color_indices=[0, 0], pdf2d_colors=[0]*3, pdf2d=[0]*3, pdf2d_scales=[1.]*3,
                  index_ab=[0]*3, pdf1d=[luminance]*3, vector_color=[128., 128.])
    for key, values in tables.items():
        fmt = "f" if isinstance(values[0], float) else "i"
        asset[key] = base64.b64encode(struct.pack(f"<{len(values)}{fmt}", *values)).decode()
    write_asset(assets, name, handle, "BtfMaterial", asset)


def write_asset(assets, name, handle, kind, content):
    path = assets / name
    path.write_text(json.dumps(content))
    Path(str(path) + ".evefilemeta").write_text(json.dumps(dict(
        asset_extension_=path.suffix, asset_file_name_=path.stem, asset_type_name_=kind, asset_handle_=handle)))


@unittest.skipUnless(os.environ.get("EVOENGINE_BTF_TEST_PROJECT"), "requires an installed CUDA PARbar project")
class SorghumLeafBtfTest(unittest.TestCase):
    def test_installed_probe_path(self):
        source = Path(os.environ["EVOENGINE_BTF_TEST_PROJECT"]).resolve()
        runtime = ROOT / "out/install/vs2026-x64/python"
        original_cwd = Path.cwd()
        with tempfile.TemporaryDirectory() as tmp, os.add_dll_directory(str(runtime)), os.add_dll_directory(str(runtime/"Packages")):
            project = Path(tmp) / "field" / source.name
            shutil.copytree(source.parent, project.parent)
            assets = project.parent / "Assets"
            write_fixture(assets, "dark.cbtf", 998761101, 16.)
            write_fixture(assets, "bright.btf", 998761102, 200.)
            write_fixture(assets, "hdr_legacy.cbtf", 998761108, 1., hdr=True)
            write_fixture(assets, "hdr_linear.cbtf", 998761109, 1., hdr=True, skip_hdr_srgb=True)
            write_fixture(assets, "hdr_unscaled.cbtf", 998761110, 1., hdr=True, divide_rgb_by_256=False)
            refs = [dict(asset_handle_=h, type_name_="BtfMaterial") for h in (998761101, 998761102)]
            write_asset(assets, "pair.cbtfgroup", 998761103, "CBTFGroup", dict(btfs=refs))
            write_asset(assets, "empty.cbtfgroup", 998761104, "CBTFGroup", dict(btfs=[]))
            invalid = json.loads((assets / "dark.cbtf").read_text())
            invalid["pdf6d"] = base64.b64encode(struct.pack("<i", 2)).decode()
            write_asset(assets, "invalid.cbtf", 998761105, "BtfMaterial", invalid)
            write_asset(assets, "incomplete.cbtfgroup", 998761106, "CBTFGroup",
                        dict(btfs=[refs[0], dict(asset_handle_=998761107, type_name_="BtfMaterial")]))
            sys.path.insert(0, str(runtime))
            os.chdir(runtime)
            import PyDigitalAgriculture as evo
            try:
                self.assertTrue(evo.RunLSystemSorghumProject(str(project), str(runtime/"Packages"), SCENE))
                descriptors = {"BTX": "ManualAssets/Descriptors/TauSeasonal/BTX623_20210726_v6.sorghumls",
                               "Pawaga": "ManualAssets/Descriptors/TauSeasonal/Pawaga_20210726_v8.sorghumls"}
                self.assertEqual(evo.ConfigureSorghumLsPlantingGrid(GENOTYPES, 12, .3, 1., 0., 4.), 204)
                self.assertEqual(evo.InstantiateSorghumLsPlantsFromPlantingMarkers(), 204)
                with self.assertRaises(ValueError):
                    evo.EnsureIlluminationSoilContext(-1.)
                self.assertTrue(evo.EnsureIlluminationSoilContext(10.))
                self.assertTrue(evo.EnsureIlluminationSoilContext(0.))
                core = evo.GetIlluminationGroundState()
                self.assertNotIn("extended_world_corners", core)
                self.assertTrue(evo.EnsureIlluminationSoilContext())
                expanded = evo.GetIlluminationGroundState()
                self.assertEqual(expanded["world_corners"], core["world_corners"])
                self.assertEqual(expanded["roots_outside"], 0)
                for i in (1, 2):
                    inner = core["world_corners"]
                    outer = expanded["extended_world_corners"]
                    self.assertAlmostEqual(math.dist(outer[0], outer[i]) - math.dist(inner[0], inner[i]), 200., places=3)
                self.assertEqual(evo.ConformSorghumLsPlantsToGroundMesh(), 204)
                seeds = {p["name"]: p["seed"] for p in evo.GetSorghumLsFieldState()}
                replay = {name: 7000 + 2 * i for i, name in enumerate(sorted(seeds))}
                invalid_seeds = replay.copy()
                invalid_seeds["unknown"] = invalid_seeds.pop(max(seeds))
                with self.assertRaises(ValueError):
                    evo.SetSorghumLsPlantSeeds(invalid_seeds)
                self.assertEqual({p["name"]: p["seed"] for p in evo.GetSorghumLsFieldState()}, seeds)
                self.assertEqual(evo.SetSorghumLsPlantSeeds(replay), 204)
                self.assertEqual({p["name"]: p["seed"] for p in evo.GetSorghumLsFieldState()}, replay)
                self.assertEqual(evo.SetSorghumLsPlantSeeds(seeds), 204)
                self.assertEqual(evo.SetSorghumLsGenotypeDescriptors(descriptors, False, 7101), 204)
                self.assertEqual(evo.ConfigureSorghumLsLeafMeshQuality(.02, 4, False, True, False), 204)
                self.assertEqual(evo.GrowSorghumLsPlantsToAdulthood(7101, "", False, True), 204)
                self.assertEqual(set(evo.GetSorghumLsBladeBendMeasurements()), set(seeds))
                self.assertTrue(evo.WaitForProjectIdle())
                sun = evo.Vec3()
                sun.x, sun.y, sun.z = 62., 75., 0.
                evo.SetSunDirection(sun)
                probes = evo.CreateParbarTopFaceSensorGroup(50)

                def measure(depth):
                    evo.EstimatePARSensors(probes, 128, depth, .001, 18, 1)
                    records = evo.GetParbarTopFaceSensorResults(probes, 50)
                    values = [x for r in records for x in (r.energy.x, r.energy.y, r.energy.z)]
                    self.assertEqual(len(values), 900)
                    self.assertTrue(all(math.isfinite(v) and v >= 0 for v in values))
                    return values

                ordinary, visibility = measure(4), measure(0)
                self.assertEqual(evo.SetSorghumLeafBtf("pair.cbtfgroup", "BTX", 42), 96)
                first = evo.GetSorghumLeafBtfState("BTX")
                self.assertEqual(set(first.values()), {"dark.cbtf", "bright.btf"})
                self.assertEqual(set(evo.GetSorghumLeafBtfState("Pawaga").values()), {None})
                self.assertEqual(evo.SetSorghumLeafBtf("pair.cbtfgroup", "BTX", 42), 96)
                self.assertEqual(first, evo.GetSorghumLeafBtfState("BTX"))
                for bad in ("empty.cbtfgroup", "absent.btf", "invalid.cbtf", "incomplete.cbtfgroup"):
                    with self.assertRaises((RuntimeError, ValueError)):
                        evo.SetSorghumLeafBtf(bad)
                    self.assertEqual(first, evo.GetSorghumLeafBtfState("BTX"))
                    self.assertEqual(set(evo.GetSorghumLeafBtfState("Pawaga").values()), {None})
                self.assertEqual(evo.SetSorghumLeafBtf("dark.cbtf"), 204)
                self.assertEqual(visibility, measure(0))
                dark = measure(4)
                self.assertEqual(evo.SetSorghumLeafBtf("bright.btf"), 204)
                bright = measure(4)
                self.assertGreater(sum(bright), sum(dark))
                self.assertNotEqual(ordinary, bright)
                self.assertEqual(evo.SetSorghumLeafBtf("hdr_legacy.cbtf"), 204)
                encoded = measure(4)
                self.assertEqual(evo.SetSorghumLeafBtf("hdr_linear.cbtf"), 204)
                self.assertGreater(sum(encoded), sum(measure(4)))
                self.assertEqual(evo.SetSorghumLeafBtf("hdr_unscaled.cbtf"), 204)
                self.assertGreater(sum(measure(4)), sum(encoded))
                self.assertEqual(evo.ClearSorghumLeafBtf(), 204)
                self.assertEqual(evo.ClearSorghumLeafBtf(), 0)
                self.assertEqual(set(evo.GetSorghumLeafBtfState().values()), {None})
                self.assertEqual(ordinary, measure(4))
                self.assertEqual(evo.SetSorghumLeafBtf("bright.btf"), 204)
                self.assertTrue(evo.WaitForProjectIdle())
                before = {p["name"]: p["position"] for p in evo.GetSorghumLsFieldState()}
                self.assertGreaterEqual(evo.ReleaseSorghumLsFieldGeometry(), 2 * len(before))
                self.assertEqual(evo.ReleaseSorghumLsFieldGeometry(), 0)
                cleared = list(evo.GetSorghumLsFieldState())
                self.assertEqual(before, {p["name"]: p["position"] for p in cleared})
                self.assertFalse(any(p["has_geometry"] for p in cleared))
                self.assertEqual(evo.GrowSorghumLsPlantsToAdulthood(7101, "", True, True), 204)
                self.assertTrue(evo.WaitForProjectIdle())
                self.assertEqual(evo.SetSorghumLeafBtf("bright.btf"), 204)
                self.assertLessEqual(max(abs(a-b) for a,b in zip(bright, measure(4))), 2e-6)
                print(f"Installed binding {evo.__file__}; synthetic bright/dark maximum probe RGB difference "
                      f"{max(abs(b-d) for b,d in zip(bright, dark)):.6f}", flush=True)
                evo.DeleteRuntimeAsset(probes)
            finally:
                evo.Terminate()
                os.chdir(original_cwd)
                sys.path.remove(str(runtime))


if __name__ == "__main__":
    unittest.main()
