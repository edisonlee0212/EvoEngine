"""OOM-bounded execution layer for the paired Tau HDR experiment.

Each worker binds only a small, deterministic chunk of consecutive sky slots.
The stand is replayed from its archived seed in every fresh process; merged output
uses the standard runner's schema so the standard analysis remains authoritative.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

import run_tau_hdr_pair as base
from tau_probe_processing import legacy_illumination_scalar

DEFAULT_OUT = base.ROOT / "out/tau_current/hdr_catalog_paired_20261123"
DEFAULT_MAX_UNIQUE_HDRS = 4
DEFAULT_GPU_STOP_FRACTION = .92
HEADER = ["date", "time_mst", "sky_id", "match_status", "rotation_deg", "elevation_error_deg",
          "field_seed", "ray_seed", "mode", "hdr_importance_sampling", "cultivar", "level", "column",
          "x", "y", "z", "energy_r", "energy_g", "energy_b", "scalar"]


def canonical_hash(value) -> str:
    data = json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")
    return hashlib.sha256(data).hexdigest()


def make_chunks(skies: list[dict], maximum_unique_hdrs: int) -> list[dict]:
    if maximum_unique_hdrs <= 0:
        raise ValueError("maximum_unique_hdrs must be positive")
    path_order = list(dict.fromkeys(sky["hdr_file"] for sky in skies))
    chunks = []
    for begin in range(0, len(path_order), maximum_unique_hdrs):
        paths = set(path_order[begin:begin + maximum_unique_hdrs])
        # A path belongs to exactly one process even when the archived slots are non-consecutive.
        chunks.append([(slot, sky) for slot, sky in enumerate(skies, 1) if sky["hdr_file"] in paths])
    return [{"chunk": index, "global_slots": [slot for slot, _ in rows],
             "times": [sky["time_mst"] for _, sky in rows],
             "unique_hdr_files": sorted({sky["hdr_file"] for _, sky in rows}),
             "unique_hdr_sha256": sorted({sky["hdr_sha256"] for _, sky in rows})}
            for index, rows in enumerate(chunks)]


def prepare(out: Path, sky_csv: Path, intensity: float, maximum_unique_hdrs: int,
            gpu_stop_fraction: float) -> None:
    if not .5 < gpu_stop_fraction < 1:
        raise ValueError("gpu_stop_fraction must be between .5 and 1")
    base.prepare(out, sky_csv, intensity)
    config = base.read_json(out / "configuration.json")
    plan = {
        "status": "prepared", "strategy": "fresh process per whole-date HDR-path group",
        "maximum_unique_hdrs_per_process": maximum_unique_hdrs,
        "gpu_memory_stop_fraction": gpu_stop_fraction,
        "configuration_sha256": base.digest(out / "configuration.json"),
        "runner_sha256": base.digest(Path(__file__)),
        "standard_runner_sha256": base.digest(Path(base.__file__)),
        "dates": {date: make_chunks([sky for sky in config["skies"] if sky["date"] == date], maximum_unique_hdrs)
                  for date in base.DATES},
    }
    path = out / "chunked_execution.json"
    if path.exists() and base.read_json(path) != plan:
        raise ValueError(f"Existing chunk plan differs: {path}")
    base.save_json(path, plan)


def verify_plan(out: Path) -> tuple[dict, dict]:
    config = base.read_json(out / "configuration.json")
    plan = base.read_json(out / "chunked_execution.json")
    if base.digest(out / "configuration.json") != plan["configuration_sha256"]:
        raise ValueError("Configuration changed after chunk planning")
    if base.digest(Path(__file__)) != plan["runner_sha256"]:
        raise ValueError("Chunk runner changed after planning")
    if base.digest(Path(base.__file__)) != plan["standard_runner_sha256"]:
        raise ValueError("Standard runner changed after planning")
    for date, chunks in plan["dates"].items():
        slots = [slot for chunk in chunks for slot in chunk["global_slots"]]
        if sorted(slots) != list(range(1, base.EXPECTED_SLOTS[date] + 1)) or len(slots) != len(set(slots)):
            raise ValueError(f"Chunk plan does not preserve the global grid for {date}")
        if any(len(chunk["unique_hdr_files"]) > plan["maximum_unique_hdrs_per_process"] for chunk in chunks):
            raise ValueError(f"Chunk exceeds HDR limit for {date}")
    return config, plan


def chunk_rows(config: dict, plan: dict, date: str, chunk_index: int) -> list[tuple[int, dict]]:
    skies = [sky for sky in config["skies"] if sky["date"] == date]
    chunk = plan["dates"][date][chunk_index]
    return [(slot, skies[slot - 1]) for slot in chunk["global_slots"]]


def worker(out: Path, date: str, seed: int, chunk_index: int) -> None:
    config, plan = verify_plan(out)
    rows = chunk_rows(config, plan, date, chunk_index)
    execution_rows = sorted(rows, key=lambda item: (item[1]["hdr_file"], item[0]))
    reference = base.baseline(date, seed)
    metadata = base.read_json(reference / "run.json")
    project = Path(config["projects"][date])
    folder = out / "chunks" / date / f"s{seed}" / f"c{chunk_index:02}"
    if (folder / "complete.json").exists():
        return
    folder.mkdir(parents=True, exist_ok=True)
    start = time.monotonic()
    evo, handle = base.load_engine(), None
    manifest = {"status": "running", "date": date, "field_seed": seed, "chunk": chunk_index}
    try:
        plants = base.grow(evo, project, metadata, seed)
        growth_seconds = time.monotonic() - start
        archived = base.read_json(reference / "plants.json")
        base.validate_archived_plants(plants, archived)
        plant_hash = canonical_hash(sorted(plants, key=lambda plant: plant["name"]))
        handle = evo.CreateParbarTopFaceSensorGroup(base.PROBES)
        if len(list(evo.GetParbarTopFaceSensorResults(handle, base.PROBES))) != 6 * base.PROBES:
            raise RuntimeError("Incomplete PARbar sensor layout")
        binding_seconds = primary_seconds = diagnostic_seconds = 0.
        for global_slot, sky in execution_rows:
            slot_folder = folder / "slots" / f"{global_slot:03}"
            slot_folder.mkdir(parents=True, exist_ok=True)
            streams = [("primary", (slot_folder / "probes.csv").open("w", newline="", encoding="utf-8"))]
            if seed == base.DIAGNOSTIC_SEED:
                streams.append(("diagnostic", (slot_folder / "diagnostic_probes.csv").open(
                    "w", newline="", encoding="utf-8")))
            writers = {name: csv.writer(stream) for name, stream in streams}
            for writer in writers.values():
                writer.writerow(HEADER)
            try:
                bind_start = time.monotonic()
                if not evo.ConfigureCurrentSceneCudaEnvironmentMapForCapture(
                        sky["hdr_file"], config["hdr_intensity"], sky["rotation_deg"], 1.):
                    raise RuntimeError(f"Failed to bind sky at {date} {sky['time_mst']}")
                binding_seconds += time.monotonic() - bind_start
                batches = [("primary", global_slot)]
                if seed == base.DIAGNOSTIC_SEED:
                    batches.extend(("diagnostic", ray_seed) for ray_seed in base.DIAGNOSTIC_RAY_SEEDS)
                for destination, ray_seed in batches:
                    batch_start = time.monotonic()
                    for mode, importance in base.MODES:
                        evo.EstimatePARSensors(handle, 128, 4, .001, ray_seed, 1, importance)
                        records = list(evo.GetParbarTopFaceSensorResults(handle, base.PROBES))
                        if len(records) != 6 * base.PROBES:
                            raise RuntimeError(f"Incomplete results for {date} {sky['time_mst']} {mode}")
                        for record in records:
                            energy = [record.energy.x, record.energy.y, record.energy.z]
                            if not np.isfinite(energy).all() or min(energy) < 0:
                                raise ValueError("Invalid probe RGB")
                            writers[destination].writerow([
                                date, sky["time_mst"], sky["sky_id"], sky["match_status"], sky["rotation_deg"],
                                sky["elevation_error_deg"], seed, ray_seed, mode, importance, record.cultivar,
                                record.sensor_bar_level, record.column, record.position.x, record.position.y,
                                record.position.z, *energy, legacy_illumination_scalar(record.energy)])
                        dict(streams)[destination].flush()
                    elapsed = time.monotonic() - batch_start
                    if destination == "primary":
                        primary_seconds += elapsed
                    else:
                        diagnostic_seconds += elapsed
                print(date, seed, f"chunk {chunk_index} slot {global_slot}", sky["time_mst"], flush=True)
            finally:
                for _, stream in streams:
                    stream.close()
        inputs = [Path(evo.__file__), project, project.parent / "Assets" / base.SCENE,
                  reference / "run.json", reference / "plants.json", Path(__file__), Path(base.__file__),
                  Path(__file__).with_name("tau_probe_processing.py"), out / "configuration.json",
                  out / "chunked_execution.json"]
        manifest.update(
            status="complete", global_slots=[slot for slot, _ in rows], times=[sky["time_mst"] for _, sky in rows],
            execution_global_slots=[slot for slot, _ in execution_rows],
            unique_hdr_sha256=sorted({sky["hdr_sha256"] for _, sky in rows}), plant_state_sha256=plant_hash,
            unique_hdr_files=sorted({sky["hdr_file"] for _, sky in rows}),
            archived_plants_sha256=base.digest(reference / "plants.json"), slots=len(rows),
            probe_rows=len(rows) * len(base.MODES) * 6 * base.PROBES,
            diagnostic_probe_rows=(len(rows) * len(base.MODES) * len(base.DIAGNOSTIC_RAY_SEEDS) * 6 * base.PROBES
                                   if seed == base.DIAGNOSTIC_SEED else 0),
            primary_probe_bytes=sum((folder / "slots" / f"{slot:03}" / "probes.csv").stat().st_size
                                    for slot, _ in rows),
            diagnostic_probe_bytes=(sum((folder / "slots" / f"{slot:03}" / "diagnostic_probes.csv").stat().st_size
                                        for slot, _ in rows) if seed == base.DIAGNOSTIC_SEED else 0),
            input_hashes={str(path): base.digest(path) for path in inputs},
            hdr_hashes={sky["hdr_file"]: sky["hdr_sha256"] for _, sky in rows},
            growth_seconds=growth_seconds, hdr_binding_seconds=binding_seconds,
            primary_measurement_seconds=primary_seconds, diagnostic_measurement_seconds=diagnostic_seconds,
            elapsed_seconds=time.monotonic() - start)
    except BaseException as error:
        manifest.update(status="failed", error=str(error), elapsed_seconds=time.monotonic() - start)
        raise
    finally:
        base.save_json(folder / ("complete.json" if manifest["status"] == "complete" else "failed.json"), manifest)
        if handle is not None:
            evo.DeleteRuntimeAsset(handle)
        evo.Terminate()


def append_csv(destination, parts: list[Path]) -> None:
    temporary = destination.with_suffix(destination.suffix + ".tmp")
    with temporary.open("wb") as target:
        for index, part in enumerate(parts):
            with part.open("rb") as source:
                header = source.readline()
                if header.decode("utf-8").rstrip("\r\n").split(",") != HEADER:
                    raise ValueError(f"Unexpected chunk CSV schema: {part}")
                if index == 0:
                    target.write(header)
                while block := source.read(8 * 1024 * 1024):
                    target.write(block)
    temporary.replace(destination)


def ordered_slot_parts(chunk_folders: list[Path], manifests: list[dict], expected_slots: list[int],
                       filename: str) -> list[Path]:
    slot_folders = {slot: folder / "slots" / f"{slot:03}"
                    for folder, manifest in zip(chunk_folders, manifests)
                    for slot in manifest["global_slots"]}
    if sorted(slot_folders) != expected_slots:
        raise ValueError("Slot parts do not cover the archived order")
    return [slot_folders[slot] / filename for slot in expected_slots]


def merge(out: Path, date: str, seed: int) -> None:
    config, plan = verify_plan(out)
    run = out / "runs" / date / f"s{seed}"
    if (run / "complete.json").exists():
        return
    run.mkdir(parents=True, exist_ok=True)
    chunks, manifests = [], []
    for chunk in plan["dates"][date]:
        folder = out / "chunks" / date / f"s{seed}" / f"c{chunk['chunk']:02}"
        manifest = base.read_json(folder / "complete.json")
        if manifest["status"] != "complete" or manifest["global_slots"] != chunk["global_slots"]:
            raise ValueError(f"Incomplete or mismatched chunk: {folder}")
        skies = [sky for sky in config["skies"] if sky["date"] == date]
        if manifest["times"] != [skies[slot - 1]["time_mst"] for slot in chunk["global_slots"]]:
            raise ValueError(f"Chunk times differ from archive order: {folder}")
        for path, expected in manifest["input_hashes"].items():
            if base.digest(Path(path)) != expected:
                raise ValueError(f"Chunk input changed: {path}")
        chunks.append(folder)
        manifests.append(manifest)
    expected_slots = list(range(1, base.EXPECTED_SLOTS[date] + 1))
    merged_slots = [slot for manifest in manifests for slot in manifest["global_slots"]]
    if sorted(merged_slots) != expected_slots or len(merged_slots) != len(set(merged_slots)):
        raise ValueError("Chunk merge does not cover the global slots exactly once")
    if len({manifest["plant_state_sha256"] for manifest in manifests}) != 1:
        raise ValueError("Deterministic stand replay differs among chunks")
    append_csv(run / "probes.csv", ordered_slot_parts(chunks, manifests, expected_slots, "probes.csv"))
    if seed == base.DIAGNOSTIC_SEED:
        append_csv(run / "diagnostic_probes.csv",
                   ordered_slot_parts(chunks, manifests, expected_slots, "diagnostic_probes.csv"))
    # Use the standard reduction as an independent schema/completeness check before publishing completion.
    from analyze_tau_hdr_pair import reduce_probes
    primary = reduce_probes(run / "probes.csv")
    if len(primary) != base.EXPECTED_SLOTS[date] * len(base.MODES) * len(base.G):
        raise ValueError("Merged primary output is incomplete")
    expected_ray_seeds = {sky["time_mst"]: slot for slot, sky in enumerate(skies, 1)}
    actual_ray_seeds = dict(primary[["time_mst", "ray_seed"]].drop_duplicates().itertuples(index=False, name=None))
    if actual_ray_seeds != expected_ray_seeds:
        raise ValueError("Merged primary ray seeds do not match the global archived slots")
    if seed == base.DIAGNOSTIC_SEED:
        diagnostic = reduce_probes(run / "diagnostic_probes.csv")
        if len(diagnostic) != (base.EXPECTED_SLOTS[date] * len(base.MODES) * len(base.G) *
                               len(base.DIAGNOSTIC_RAY_SEEDS)):
            raise ValueError("Merged diagnostic output is incomplete")
    reference = base.baseline(date, seed)
    input_hashes = {}
    hdr_hashes = {}
    for manifest in manifests:
        input_hashes.update(manifest["input_hashes"])
        hdr_hashes.update(manifest["hdr_hashes"])
    base.save_json(run / "complete.json", {
        "status": "complete", "execution": "OOM-bounded chunked replay", "date": date, "field_seed": seed,
        "chunks": len(chunks), "maximum_unique_hdrs_per_process": plan["maximum_unique_hdrs_per_process"],
        "global_slots": expected_slots, "slots": base.EXPECTED_SLOTS[date], "modes": [mode for mode, _ in base.MODES],
        "probe_rows": sum(m["probe_rows"] for m in manifests), "matched_plants": 204,
        "samples": 128, "hemisphere_samples": 1, "bounces": 4, "sensors_per_bar": base.PROBES,
        "diagnostic_ray_seeds": list(base.DIAGNOSTIC_RAY_SEEDS) if seed == base.DIAGNOSTIC_SEED else [],
        "diagnostic_probe_rows": sum(m["diagnostic_probe_rows"] for m in manifests),
        "primary_probe_bytes": (run / "probes.csv").stat().st_size,
        "diagnostic_probe_bytes": ((run / "diagnostic_probes.csv").stat().st_size
                                   if seed == base.DIAGNOSTIC_SEED else 0),
        "plant_state_sha256": manifests[0]["plant_state_sha256"],
        "archived_plants_sha256": base.digest(reference / "plants.json"), "input_hashes": input_hashes,
        "hdr_hashes": hdr_hashes, "growth_seconds": sum(m["growth_seconds"] for m in manifests),
        "hdr_binding_seconds": sum(m["hdr_binding_seconds"] for m in manifests),
        "primary_measurement_seconds": sum(m["primary_measurement_seconds"] for m in manifests),
        "diagnostic_measurement_seconds": sum(m["diagnostic_measurement_seconds"] for m in manifests),
        "measurement_seconds": sum(m["hdr_binding_seconds"] + m["primary_measurement_seconds"] +
                                   m["diagnostic_measurement_seconds"] for m in manifests),
        "elapsed_seconds": sum(m["elapsed_seconds"] for m in manifests),
    })


def monitored_command(command: list[str], monitor_path: Path, stop_fraction: float, timeout: float = 10800) -> None:
    start = time.monotonic()
    with monitor_path.with_suffix(".log").open("a", encoding="utf-8") as log:
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT)
        samples, peak, high_samples = [], None, 0
        while process.poll() is None:
            if time.monotonic() - start > timeout:
                process.kill()
                raise subprocess.TimeoutExpired(command, timeout)
            try:
                result = subprocess.run(
                    ["nvidia-smi", "--query-gpu=memory.used,memory.total", "--format=csv,noheader,nounits"],
                    capture_output=True, text=True, timeout=10, check=True)
                values = [[int(value.strip()) for value in line.split(",")] for line in result.stdout.splitlines()]
                used = max((value[0] for value in values), default=0)
                total = max((value[1] for value in values), default=0)
                peak = max(peak or 0, used)
                fraction = used / total if total else 0
                samples.append({"elapsed_seconds": time.monotonic() - start, "maximum_gpu_memory_used_mib": used,
                                "maximum_gpu_memory_total_mib": total, "maximum_gpu_memory_fraction": fraction})
                high_samples = high_samples + 1 if fraction >= stop_fraction else 0
                if high_samples >= 2:
                    process.kill()
                    process.wait()
                    base.save_json(monitor_path, {
                        "status": "stopped_before_oom", "stop_fraction": stop_fraction,
                        "peak_gpu_memory_used_mib": peak, "samples": samples})
                    raise RuntimeError(f"Stopped chunk after GPU memory remained above {stop_fraction:.0%}")
            except (FileNotFoundError, subprocess.SubprocessError, ValueError):
                pass
            time.sleep(5)
        if process.returncode:
            base.save_json(monitor_path, {"status": "worker_failed", "return_code": process.returncode,
                                          "elapsed_seconds": time.monotonic() - start,
                                          "stop_fraction": stop_fraction,
                                          "peak_gpu_memory_used_mib": peak, "samples": samples})
            raise subprocess.CalledProcessError(process.returncode, command)
    base.save_json(monitor_path, {"status": "complete", "elapsed_seconds": time.monotonic() - start,
                                  "stop_fraction": stop_fraction,
                                  "peak_gpu_memory_used_mib": peak, "samples": samples})


def run_one(out: Path, date: str, seed: int) -> None:
    _, plan = verify_plan(out)
    for chunk in plan["dates"][date]:
        folder = out / "chunks" / date / f"s{seed}" / f"c{chunk['chunk']:02}"
        if (folder / "complete.json").exists():
            continue
        folder.mkdir(parents=True, exist_ok=True)
        command = [sys.executable, str(Path(__file__).resolve()), "worker", "--out", str(out), "--date", date,
                   "--seed", str(seed), "--chunk", str(chunk["chunk"])]
        monitored_command(command, folder / "resource_monitor.json", plan["gpu_memory_stop_fraction"])
    merge(out, date, seed)


def run(out: Path, dates: list[str], seeds: list[int]) -> None:
    if any(seed != base.DIAGNOSTIC_SEED for seed in seeds):
        missing = [date for date in dates
                   if not (out / "runs" / date / f"s{base.DIAGNOSTIC_SEED}" / "complete.json").exists()]
        if missing:
            raise RuntimeError(f"Complete and inspect the seed-{base.DIAGNOSTIC_SEED} chunked pilot first: {missing}")
    for date in dates:
        for seed in seeds:
            run_one(out, date, seed)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["prepare", "pilot", "run", "worker", "merge", "analyze"])
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--sky-csv", type=Path)
    parser.add_argument("--intensity", type=float, default=1.)
    parser.add_argument("--max-unique-hdrs", type=int, default=DEFAULT_MAX_UNIQUE_HDRS)
    parser.add_argument("--gpu-memory-stop-fraction", type=float, default=DEFAULT_GPU_STOP_FRACTION)
    parser.add_argument("--dates", nargs="+", choices=base.DATES, default=list(base.DATES))
    parser.add_argument("--seeds", type=base.parse_seeds, default=list(base.SEEDS))
    parser.add_argument("--date", choices=base.DATES)
    parser.add_argument("--seed", type=int)
    parser.add_argument("--chunk", type=int)
    args = parser.parse_args()
    out = args.out.resolve()
    if args.action == "prepare":
        if args.sky_csv is None:
            parser.error("prepare requires --sky-csv")
        prepare(out, args.sky_csv.resolve(), args.intensity, args.max_unique_hdrs,
                args.gpu_memory_stop_fraction)
    elif args.action == "worker":
        if args.date is None or args.seed is None or args.chunk is None:
            parser.error("worker requires --date, --seed and --chunk")
        worker(out, args.date, args.seed, args.chunk)
    elif args.action == "merge":
        if args.date is None or args.seed is None:
            parser.error("merge requires --date and --seed")
        merge(out, args.date, args.seed)
    elif args.action == "pilot":
        run(out, args.dates, [base.DIAGNOSTIC_SEED])
        base.write_cost_projection(out, args.dates)
    elif args.action == "run":
        run(out, args.dates, args.seeds)
    else:
        subprocess.run([sys.executable, str(Path(base.__file__).with_name("analyze_tau_hdr_pair.py")),
                        "--out", str(out), "--dates", *args.dates, "--seeds",
                        ",".join(map(str, args.seeds))], check=True)


if __name__ == "__main__":
    main()
