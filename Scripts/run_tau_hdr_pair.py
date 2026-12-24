"""Run paired uniform/importance HDR PARbar measurements on matched Tau fields."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time
from collections import Counter
from pathlib import Path

import numpy as np

from run_tau_diurnal import ARCHIVED_GENOTYPES, SCENE
from run_tau_paired_pilots import BASE, DATES, G, LEVELS, RGB, SEEDS, baseline
from tau_probe_processing import legacy_illumination_scalar

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_OUT = ROOT / "out/tau_current/hdr_clear_paired"
MODULE_DIR = ROOT / "out/install/vs2026-x64/python"
EXPECTED_SLOTS = {"2021-07-26": 25, "2021-09-21": 27}
MODES = (("uniform", False), ("importance", True))
PROBES = 400
DIAGNOSTIC_SEED = 7101
DIAGNOSTIC_RAY_SEEDS = tuple(range(101, 109))


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def save_json(path: Path, value) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temporary.replace(path)


def parse_seeds(value: str) -> list[int]:
    result = []
    for part in value.split(","):
        ends = part.split("-")
        if len(ends) == 1:
            result.append(int(part))
        elif len(ends) == 2:
            result.extend(range(int(ends[0]), int(ends[1]) + 1))
        else:
            raise argparse.ArgumentTypeError(f"Invalid seed selection: {part}")
    if not result or len(result) != len(set(result)) or not set(result) <= set(SEEDS):
        raise argparse.ArgumentTypeError("Seeds must be unique members of 7101-7130")
    return result


def expected_time_grid() -> dict[str, list[str]]:
    result = {}
    for date in DATES:
        metadata = read_json(baseline(date, DIAGNOSTIC_SEED) / "run.json")
        with Path(metadata["sun_csv"]).open(newline="", encoding="utf-8-sig") as stream:
            result[date] = [row["time_mst"] for row in csv.DictReader(stream) if row["valid"] == "True"]
        if len(result[date]) != EXPECTED_SLOTS[date] or len(result[date]) != len(set(result[date])):
            raise ValueError(f"Archived time grid is invalid for {date}")
    return result


def load_sky_table(path: Path) -> list[dict]:
    required = {"date", "time_mst", "hdr_file", "rotation_deg", "elevation_error_deg", "sky_id", "match_status"}
    with path.open(newline="", encoding="utf-8-sig") as stream:
        rows = list(csv.DictReader(stream))
    if not rows or not required <= set(rows[0]):
        raise ValueError(f"Sky CSV must contain {sorted(required)}")
    resolved = []
    for row in rows:
        if row["date"] not in DATES:
            raise ValueError(f"Unsupported sky date: {row['date']}")
        if row["match_status"] not in {"matched", "closest_available"}:
            raise ValueError(f"Invalid match_status for {row['sky_id']}")
        hdr = Path(row["hdr_file"])
        if not hdr.is_absolute():
            hdr = path.parent / hdr
        hdr = hdr.resolve()
        if hdr.suffix.lower() != ".hdr" or not hdr.is_file():
            raise FileNotFoundError(f"Missing HDR for {row['sky_id']}: {hdr}")
        rotation = float(row["rotation_deg"])
        elevation_error = float(row["elevation_error_deg"])
        if not np.isfinite([rotation, elevation_error]).all():
            raise ValueError(f"Non-finite sky metadata for {row['sky_id']}")
        resolved.append({**row, "hdr_file": str(hdr), "rotation_deg": rotation,
                         "elevation_error_deg": elevation_error, "hdr_sha256": digest(hdr)})
    keys = [(r["date"], r["time_mst"]) for r in resolved]
    if len(keys) != len(set(keys)):
        raise ValueError("Sky CSV has duplicate date/time rows")
    counts = Counter(r["date"] for r in resolved)
    if counts != Counter(EXPECTED_SLOTS):
        raise ValueError(f"Expected every clear-sky slot {EXPECTED_SLOTS}; found {dict(counts)}")
    grids = expected_time_grid()
    for date, times in grids.items():
        actual = [r["time_mst"] for r in resolved if r["date"] == date]
        if sorted(actual) != sorted(times):
            raise ValueError(f"Sky CSV does not match the exact archived time grid for {date}")
    return sorted(resolved, key=lambda r: (r["date"], r["time_mst"]))


def prepare_projects(out: Path) -> dict[str, str]:
    projects = {}
    for date in DATES:
        source = Path(read_json(baseline(date, DIAGNOSTIC_SEED) / "run.json")["project"])
        destination_dir = out / "projects" / date
        destination = destination_dir / source.name
        if not destination_dir.exists():
            shutil.copytree(source.parent, destination_dir)
        for relative in [Path(source.name), Path("Assets") / SCENE]:
            if digest(destination_dir / relative) != digest(source.parent / relative):
                raise ValueError(f"Private project differs from archived input: {destination_dir / relative}")
        projects[date] = str(destination)
    return projects


def prepare(out: Path, sky_csv: Path, intensity: float) -> None:
    if not np.isfinite(intensity) or intensity <= 0:
        raise ValueError("HDR intensity must be finite and positive")
    skies = load_sky_table(sky_csv)
    out.mkdir(parents=True, exist_ok=True)
    projects = prepare_projects(out)
    config_path = out / "configuration.json"
    proposed = {
        "dates": DATES, "seeds": list(SEEDS), "expected_slots": EXPECTED_SLOTS,
        "samples": 128, "hemisphere_samples": 1, "bounces": 4, "sensors_per_bar": PROBES,
        "sensor_count_rationale": "400/bar is the documented common density satisfying the 2 cm spatial-profile criterion",
        "modes": {name: flag for name, flag in MODES}, "hdr_intensity": intensity,
        "sky_csv": str(sky_csv), "sky_csv_sha256": digest(sky_csv), "skies": skies,
        "baseline": str(BASE), "module_dir": str(MODULE_DIR), "projects": projects,
        "scripts": {str(path): digest(path) for path in [Path(__file__),
                    Path(__file__).with_name("analyze_tau_hdr_pair.py"),
                    Path(__file__).with_name("tau_probe_processing.py")]},
    }
    if config_path.exists():
        if read_json(config_path) != proposed:
            raise ValueError(f"Existing configuration differs: {config_path}")
        return
    save_json(config_path, proposed)


def load_engine():
    global _dll_directories
    _dll_directories = [os.add_dll_directory(str(p)) for p in (MODULE_DIR, MODULE_DIR / "Packages")]
    sys.path.insert(0, str(MODULE_DIR))
    os.chdir(MODULE_DIR)
    import PyDigitalAgriculture as evo
    if Path(evo.__file__).resolve().parent != MODULE_DIR:
        raise RuntimeError(f"Unexpected Python binding: {evo.__file__}")
    return evo


def grow(evo, project: Path, metadata: dict, seed: int) -> list[dict]:
    if not evo.RunLSystemSorghumProject(str(project), str(MODULE_DIR / "Packages"), SCENE):
        raise RuntimeError("Project initialization failed")
    checks = [
        (evo.ConfigureSorghumLsPlantingGrid(ARCHIVED_GENOTYPES, 12, .3, 1., 0., 4.), 204, "planting grid"),
        (evo.InstantiateSorghumLsPlantsFromPlantingMarkers(), 204, "plant instantiation"),
    ]
    if any(actual != expected for actual, expected, _ in checks):
        raise RuntimeError(f"Field setup failed: {checks}")
    if not evo.EnsureIlluminationSoilContext() or not evo.ValidateIlluminationContext():
        raise RuntimeError("Soil illumination context is invalid")
    if evo.ConformSorghumLsPlantsToGroundMesh() != 204:
        raise RuntimeError("Ground conformance failed")
    if evo.SetSorghumLsGenotypeDescriptors(metadata["descriptors"], False, seed) != 204:
        raise RuntimeError("Descriptor assignment failed")
    if evo.ConfigureSorghumLsLeafMeshQuality(.02, 4, False, True, False) != 204:
        raise RuntimeError("Leaf mesh configuration failed")
    if evo.GrowSorghumLsPlantsToAdulthood(seed, "", False, True) != 204 or not evo.WaitForProjectIdle():
        raise RuntimeError("Plant growth failed")
    if not evo.ValidateIlluminationContext():
        raise RuntimeError("Grown field illumination context is invalid")
    return json.loads(json.dumps(list(evo.GetSorghumLsFieldState())))


def validate_archived_plants(current: list[dict], archived: list[dict]) -> None:
    actual = {plant["name"]: plant for plant in current}
    expected = {plant["name"]: plant for plant in archived}
    if len(actual) != len(current) or len(expected) != len(archived) or set(actual) != set(expected):
        raise RuntimeError("Current and archived stands have different plant names")
    for name, old in expected.items():
        new = actual[name]
        for key, value in old.items():
            if key not in new or new[key] != value:
                raise RuntimeError(f"Current stand differs from archived plant {name!r} at {key!r}")


def worker(out: Path, date: str, seed: int) -> None:
    config = read_json(out / "configuration.json")
    skies = [r for r in config["skies"] if r["date"] == date]
    reference = baseline(date, seed)
    metadata = read_json(reference / "run.json")
    if metadata["status"] != "complete" or metadata["samples"] != 128 or metadata["bounces"] != 4:
        raise ValueError(f"Invalid matched baseline: {reference}")
    project = Path(config["projects"][date])
    folder = out / "runs" / date / f"s{seed}"
    complete = folder / "complete.json"
    if complete.exists():
        return
    folder.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    evo = load_engine()
    handle = None
    manifest = {"status": "running", "date": date, "field_seed": seed}
    try:
        plants = grow(evo, project, metadata, seed)
        growth_seconds = time.monotonic() - start
        validate_archived_plants(plants, read_json(reference / "plants.json"))
        handle = evo.CreateParbarTopFaceSensorGroup(PROBES)
        initial = list(evo.GetParbarTopFaceSensorResults(handle, PROBES))
        if len(initial) != 6 * PROBES:
            raise RuntimeError("Incomplete PARbar sensor layout")
        streams = [("primary", (folder / "probes.csv").open("w", newline="", encoding="utf-8"))]
        if seed == DIAGNOSTIC_SEED:
            streams.append(("diagnostic", (folder / "diagnostic_probes.csv").open("w", newline="", encoding="utf-8")))
        header = ["date", "time_mst", "sky_id", "match_status", "rotation_deg", "elevation_error_deg",
                             "field_seed", "ray_seed", "mode",
                             "hdr_importance_sampling", "cultivar", "level", "column", "x", "y", "z",
                             "energy_r", "energy_g", "energy_b", "scalar"]
        writers = {name: csv.writer(stream) for name, stream in streams}
        for writer in writers.values():
            writer.writerow(header)
        measurement_start = time.monotonic()
        binding_seconds = primary_seconds = diagnostic_seconds = 0.
        try:
            for slot, sky in enumerate(skies, 1):
                bind_start = time.monotonic()
                if not evo.ConfigureCurrentSceneCudaEnvironmentMapForCapture(
                        sky["hdr_file"], config["hdr_intensity"], sky["rotation_deg"], 1.):
                    raise RuntimeError(f"Failed to bind HDR {sky['sky_id']}")
                binding_seconds += time.monotonic() - bind_start
                batches = [("primary", slot)]
                if seed == DIAGNOSTIC_SEED:
                    batches.extend(("diagnostic", ray_seed) for ray_seed in DIAGNOSTIC_RAY_SEEDS)
                for destination, ray_seed in batches:
                    batch_start = time.monotonic()
                    for mode, importance in MODES:
                        evo.EstimatePARSensors(handle, 128, 4, .001, ray_seed, 1, importance)
                        records = list(evo.GetParbarTopFaceSensorResults(handle, PROBES))
                        if len(records) != 6 * PROBES:
                            raise RuntimeError(f"Incomplete results for {sky['sky_id']} {mode}")
                        for record in records:
                            energy = [record.energy.x, record.energy.y, record.energy.z]
                            if not np.isfinite(energy).all() or min(energy) < 0:
                                raise ValueError("Invalid probe RGB")
                            writers[destination].writerow([
                                date, sky["time_mst"], sky["sky_id"], sky["match_status"],
                                sky["rotation_deg"], sky["elevation_error_deg"], seed,
                                ray_seed, mode, importance, record.cultivar, record.sensor_bar_level, record.column,
                                record.position.x, record.position.y, record.position.z, *energy,
                                legacy_illumination_scalar(record.energy)])
                        dict(streams)[destination].flush()
                    elapsed = time.monotonic() - batch_start
                    if destination == "primary":
                        primary_seconds += elapsed
                    else:
                        diagnostic_seconds += elapsed
                print(date, seed, f"{slot}/{len(skies)}", sky["time_mst"], flush=True)
        finally:
            for _, stream in streams:
                stream.close()
        inputs = [Path(evo.__file__), project, project.parent / "Assets" / SCENE,
                  reference / "run.json", reference / "plants.json", Path(__file__),
                  Path(__file__).with_name("tau_probe_processing.py")]
        manifest.update(status="complete", slots=len(skies), modes=[m for m, _ in MODES],
                        probe_rows=len(skies) * len(MODES) * 6 * PROBES, matched_plants=len(plants),
                        samples=128, hemisphere_samples=1, bounces=4, sensors_per_bar=PROBES,
                        diagnostic_ray_seeds=list(DIAGNOSTIC_RAY_SEEDS) if seed == DIAGNOSTIC_SEED else [],
                        diagnostic_probe_rows=(len(skies) * len(MODES) * len(DIAGNOSTIC_RAY_SEEDS) * 6 * PROBES
                                               if seed == DIAGNOSTIC_SEED else 0),
                        primary_probe_bytes=(folder / "probes.csv").stat().st_size,
                        diagnostic_probe_bytes=((folder / "diagnostic_probes.csv").stat().st_size
                                                if seed == DIAGNOSTIC_SEED else 0),
                        input_hashes={str(path): digest(path) for path in inputs},
                        hdr_hashes={r["hdr_file"]: r["hdr_sha256"] for r in skies},
                        growth_seconds=growth_seconds,
                        measurement_seconds=time.monotonic() - measurement_start,
                        hdr_binding_seconds=binding_seconds, primary_measurement_seconds=primary_seconds,
                        diagnostic_measurement_seconds=diagnostic_seconds,
                        elapsed_seconds=time.monotonic() - start)
    except BaseException as error:
        manifest.update(status="failed", error=str(error), elapsed_seconds=time.monotonic() - start)
        raise
    finally:
        save_json(folder / ("complete.json" if manifest["status"] == "complete" else "failed.json"), manifest)
        if handle is not None:
            evo.DeleteRuntimeAsset(handle)
        evo.Terminate()


def run(out: Path, dates: list[str], seeds: list[int]) -> None:
    if any(seed != DIAGNOSTIC_SEED for seed in seeds):
        missing = [date for date in dates if not (out / "runs" / date / f"s{DIAGNOSTIC_SEED}" / "complete.json").exists()]
        if missing:
            raise RuntimeError(f"Run the seed-{DIAGNOSTIC_SEED} pilot first for: {missing}")
    for date in dates:
        for seed in seeds:
            folder = out / "runs" / date / f"s{seed}"
            if (folder / "complete.json").exists():
                continue
            folder.mkdir(parents=True, exist_ok=True)
            command = [sys.executable, str(Path(__file__).resolve()), "worker", "--out", str(out),
                       "--date", date, "--seed", str(seed)]
            with (folder / "worker.log").open("a", encoding="utf-8") as log:
                subprocess.run(command, stdout=log, stderr=subprocess.STDOUT, check=True, timeout=10800)
            print("complete", date, seed, flush=True)


def write_cost_projection(out: Path, dates: list[str]) -> None:
    records = [read_json(out / "runs" / date / f"s{DIAGNOSTIC_SEED}" / "complete.json") for date in dates]
    elapsed = sum(r["elapsed_seconds"] for r in records)
    primary_seconds = sum(r["growth_seconds"] + r["hdr_binding_seconds"] +
                          r["primary_measurement_seconds"] for r in records)
    save_json(out / "pilot_cost_projection.json", {
        "pilot_dates": dates, "pilot_field_seed": DIAGNOSTIC_SEED, "pilot_elapsed_seconds": elapsed,
        "diagnostic_ray_seeds": list(DIAGNOSTIC_RAY_SEEDS),
        "estimated_primary_seconds_per_two_date_seed": primary_seconds,
        "estimated_remaining_29_seed_hours": primary_seconds * 29 / 3600,
        "basis": "measured stand-growth time plus measurement time divided by nine paired ray-seed batches",
    })


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["prepare", "pilot", "run", "worker", "analyze"])
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--sky-csv", type=Path)
    parser.add_argument("--intensity", type=float, default=1.)
    parser.add_argument("--dates", nargs="+", choices=DATES, default=list(DATES))
    parser.add_argument("--seeds", type=parse_seeds, default=list(SEEDS), metavar="LIST")
    parser.add_argument("--date", choices=DATES)
    parser.add_argument("--seed", type=int)
    args = parser.parse_args()
    out = args.out.resolve()
    if args.action in {"prepare", "pilot", "run"}:
        if args.sky_csv is not None:
            prepare(out, args.sky_csv.resolve(), args.intensity)
        elif not (out / "configuration.json").exists():
            parser.error("--sky-csv is required for a new experiment")
    if args.action == "prepare":
        return
    if args.action == "worker":
        if args.date is None or args.seed is None:
            parser.error("worker requires --date and --seed")
        worker(out, args.date, args.seed)
    elif args.action == "pilot":
        run(out, args.dates, [DIAGNOSTIC_SEED])
        write_cost_projection(out, args.dates)
    elif args.action == "run":
        run(out, args.dates, args.seeds)
    else:
        subprocess.run([sys.executable, str(Path(__file__).with_name("analyze_tau_hdr_pair.py")),
                        "--out", str(out), "--dates", *args.dates, "--seeds",
                        ",".join(map(str, args.seeds))], check=True)


if __name__ == "__main__":
    main()
