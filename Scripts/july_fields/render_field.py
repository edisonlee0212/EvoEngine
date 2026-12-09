"""Grow one stand in a separate native engine process."""
import ctypes
import hashlib
import json
import os
from pathlib import Path
import sys
import traceback

from PIL import Image, ImageStat

HERE = Path(__file__).absolute().parent
sys.path.insert(0, str(HERE.parent))
from render_sorghum_c_2x10_mobile_comparison import evo_vec3
from run_tau_diurnal import GENOTYPES, SCENE


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def signature(items):
    return hashlib.sha256(json.dumps(items).encode()).hexdigest()


def render(evo, runtime, run, name):
    recipe = json.loads((run / "recipe.json").read_text())
    field = recipe["fields"][name]
    seed = recipe["seed"]
    count = field["plants"]
    project = run / "project"
    output = run / name
    output.mkdir()
    require(evo.RunLSystemSorghumProject(str(project / "field.eveproj"), str(runtime / "Packages"), SCENE),
            "Could not load the PARBAR scene")
    require(evo.ConfigureSorghumLsPlantingGrid(GENOTYPES, 26, .18, 1., 0., 4.) == count, "Grid count changed")
    require(evo.InstantiateSorghumLsPlantsFromPlantingMarkers() == count, "Planting markers missing")
    require(evo.EnsureIlluminationSoilContext() and evo.ConformSorghumLsPlantsToGroundMesh() == count,
            "Could not place all plants on the ground")
    require(evo.SetSorghumLsGenotypeDescriptors(field["descriptors"], False, seed) == count, "Descriptor mismatch")
    require(evo.ConfigureSorghumLsLeafMeshQuality(.02, 4, False, True, False) == count, "Leaf mesh setup failed")
    planting_scene = f"GeneratedAssets/Scenes/July_{name}_planting.evescene"
    require(evo.SaveCurrentSceneAs(planting_scene), "Could not save the planted field")
    require(evo.GrowSorghumLsPlantsToAdulthood(seed, "", False, True) == count and evo.WaitForProjectIdle(),
            "Mature geometry did not finish")
    plants = sorted(evo.GetSorghumLsFieldState(), key=lambda plant: plant["name"])
    require(len(plants) == count and all(p["textures_loaded"] and not p["pending_geometry_updates"] for p in plants),
            "Plant textures or geometry are incomplete")
    planted = [[p["name"], p["position"], p["seed"], p["leaf_count"]] for p in plants]
    headings = evo.GetSorghumLsInitialLeafAzimuths()
    bends = evo.GetSorghumLsBladeBendMeasurements()
    measured = [(key, headings[key], [row[:3] for row in bends[key]]) for key in sorted(bends)]
    geometry = dict(plant_signature=signature(planted), traits_signature=signature(measured),
                    triangles=sum(p["published_triangles"] for p in plants))
    for key, actual in geometry.items():
        require(actual == field[key], f"{name} {key}: expected {field[key]}, got {actual}")
    (output / "plants.json").write_text(json.dumps(plants, indent=2) + "\n")
    sun = field["sun"]
    vec = lambda xyz: evo_vec3(evo, xyz)
    require(evo.ConfigureRayTracerSkydome(vec((float(sun["elevation_deg"]), 270 - float(sun["azimuth_deg"]), 0)),
            field["sun_diameter_rad"], field["sun_strength"], vec(field["sun_rgb"]), field["sky_strength"],
            field["ambient_strength"], 2.2), "Sun setup failed")
    images = {}
    for view, (eye, target, up, fov, width, height) in field["views"].items():
        require(evo.SetMainCameraLookAt(vec(eye), vec(target), vec(up), fov), "Camera setup failed")
        image = output / (view + ".png")
        require(evo.CaptureCurrentSceneCuda(width, height, str(image), 64, 4, 2.2, 0.), f"Capture failed for {view}")
        with Image.open(image) as frame:
            require(frame.size == (width, height) and max(ImageStat.Stat(frame.convert("RGB")).stddev) > 10,
                    f"Invalid {view} image")
        digest = hashlib.sha256(image.read_bytes()).hexdigest()
        images[view] = dict(sha256=digest, matches_reference=digest == field["reference_png"][view])
    report = dict(field=name, planting_scene=planting_scene, seed=seed, plants=count, **geometry, images=images)
    (output / "verification.json").write_text(json.dumps(report, indent=2) + "\n")
    print(f"{name}: {count} plants, {geometry['triangles']:,} triangles", flush=True)


if __name__ == "__main__":
    runtime, run = (Path(arg).absolute() for arg in sys.argv[1:3])
    sys.path.insert(0, str(runtime))
    dll_dirs = [os.add_dll_directory(str(p)) for p in (runtime, runtime / "Packages")]
    os.chdir(runtime)
    import PyDigitalAgriculture as evo

    try:
        render(evo, runtime, run, sys.argv[3])
    except BaseException:
        traceback.print_exc()
        exit_code = 1
    else:
        exit_code = 0
    # The captures and scene are synchronous and all files have been closed.
    # End this dedicated worker without running conflicting Vulkan/CUDA DLL detach handlers.
    sys.stdout.flush()
    sys.stderr.flush()
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    if not kernel.TerminateProcess(ctypes.c_void_p(-1), exit_code):
        raise ctypes.WinError(ctypes.get_last_error())
