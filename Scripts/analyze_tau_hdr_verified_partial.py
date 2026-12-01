"""Reduce the completed, frozen subset of the paired Tau HDR experiment."""
from __future__ import annotations

import argparse
import hashlib
from datetime import datetime, timezone
from pathlib import Path

import pandas as pd
from PIL import Image, ImageDraw, ImageFont

from analyze_tau_hdr_pair import (aggregate_scope, field_agreement, plots, reduce_probes,
                                   summarize_diagnostic, summarize_primary, verify_sky_assignments)
from run_tau_hdr_pair import (DIAGNOSTIC_RAY_SEEDS, EXPECTED_SLOTS, G, MODES, PROBES,
                              digest, read_json, save_json)

SEEDS = {"2021-07-26": list(range(7101, 7131)), "2021-09-21": list(range(7101, 7108))}
MODULE_NAME = "PyDigitalAgriculture.cp312-win_amd64.pyd"


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def label_plots(folder: Path) -> None:
    for path in folder.glob("*.png"):
        date = next((date for date in SEEDS if date in path.name), None)
        sample = f"{date}: n={len(SEEDS[date])}" if date else "July n=30; September n=7"
        image = Image.open(path).convert("RGB")
        labeled = Image.new("RGB", (image.width, image.height + 42), "white")
        labeled.paste(image, (0, 42))
        ImageDraw.Draw(labeled).text((18, 12), f"VERIFIED PARTIAL | {sample} | historical frozen runs",
                                     fill="#7a2438", font=ImageFont.load_default(size=18))
        labeled.save(path)


def analyze(root: Path) -> None:
    destination = root / "verified_partial"
    destination.mkdir(exist_ok=False)
    config = read_json(root / "configuration.json")
    primary, diagnostic, source_rows = [], [], []
    module_hashes, raw_rows, raw_bytes = set(), 0, 0
    non_module_inputs = hdr_inputs = 0

    for date, seeds in SEEDS.items():
        for seed in seeds:
            folder = root / "runs" / date / f"s{seed}"
            manifest_path = folder / "complete.json"
            manifest = read_json(manifest_path)
            if (manifest["status"], manifest["date"], manifest["field_seed"]) != ("complete", date, seed):
                raise ValueError(f"Wrong completion manifest: {manifest_path}")
            if (manifest["matched_plants"], manifest["sensors_per_bar"]) != (204, PROBES):
                raise ValueError(f"Wrong plant or sensor count: {manifest_path}")
            if manifest.get("global_slots") != list(range(1, EXPECTED_SLOTS[date] + 1)):
                raise ValueError(f"Incomplete slot order: {manifest_path}")
            if manifest.get("archived_plants_sha256") != next(
                    value for path, value in manifest["input_hashes"].items() if path.endswith("plants.json")):
                raise ValueError(f"Archived plant hash mismatch: {manifest_path}")
            module = [(Path(path), expected) for path, expected in manifest["input_hashes"].items()
                      if Path(path).name == MODULE_NAME]
            if len(module) != 1:
                raise ValueError(f"Missing historical module identity: {manifest_path}")
            module_hashes.add(module[0][1])
            for path, expected in manifest["input_hashes"].items():
                source = Path(path)
                if source.name == MODULE_NAME:
                    continue
                if digest(source) != expected:
                    raise ValueError(f"Frozen non-module input changed: {source}")
                non_module_inputs += 1
            for path, expected in manifest["hdr_hashes"].items():
                if digest(Path(path)) != expected:
                    raise ValueError(f"Frozen HDR changed: {path}")
                hdr_inputs += 1
            values = reduce_probes(folder / "probes.csv")
            if len(values) != EXPECTED_SLOTS[date] * len(MODES) * len(G):
                raise ValueError(f"Wrong reduced row count: {folder}")
            if set(values.field_seed) != {seed}:
                raise ValueError(f"Wrong field seed in raw probes: {folder}")
            primary.append(values)
            raw_rows += manifest["probe_rows"]
            raw_bytes += manifest["primary_probe_bytes"]
            source_rows.append({
                "date": date, "field_seed": seed, "status": manifest["status"],
                "complete_manifest": str(manifest_path.resolve()),
                "complete_manifest_sha256": sha256(manifest_path),
                "complete_manifest_mtime_utc": datetime.fromtimestamp(
                    manifest_path.stat().st_mtime, timezone.utc).isoformat(),
                "probes": str((folder / "probes.csv").resolve()),
                "probe_rows": manifest["probe_rows"], "probe_bytes": manifest["primary_probe_bytes"],
                "historical_module_sha256": module[0][1],
            })
        diagnostic_folder = root / "runs" / date / "s7101"
        repeats = reduce_probes(diagnostic_folder / "diagnostic_probes.csv")
        expected = EXPECTED_SLOTS[date] * len(MODES) * len(G) * len(DIAGNOSTIC_RAY_SEEDS)
        if len(repeats) != expected or set(repeats.ray_seed) != set(DIAGNOSTIC_RAY_SEEDS):
            raise ValueError(f"Incomplete diagnostic probes: {diagnostic_folder}")
        diagnostic.append(repeats)

    if len(module_hashes) != 1:
        raise ValueError(f"Completed runs used different historical modules: {module_hashes}")
    primary = pd.concat(primary, ignore_index=True)
    diagnostic = pd.concat(diagnostic, ignore_index=True)
    scheduled = pd.DataFrame(config["skies"])
    verify_sky_assignments(primary, scheduled)
    verify_sky_assignments(diagnostic, scheduled)
    primary.to_csv(destination / "bar_and_ratio_values.csv", index=False)
    ranges, paired = summarize_primary(primary)
    ranges.to_csv(destination / "stand_ranges.csv", index=False)
    paired.to_csv(destination / "paired_mode_deltas.csv", index=False)
    aggregate_scope(paired, False).to_csv(destination / "paired_effect_summary.csv", index=False)
    diagnostic.to_csv(destination / "diagnostic_bar_and_ratio_values.csv", index=False)
    noise, comparison = summarize_diagnostic(diagnostic)
    noise.to_csv(destination / "ray_seed_noise.csv", index=False)
    comparison.to_csv(destination / "ray_seed_noise_comparison.csv", index=False)
    aggregate_scope(comparison, True).to_csv(destination / "ray_seed_noise_summary.csv", index=False)
    field = field_agreement(ranges[ranges.measure.isin(["middle_top", "bottom_top"])], root)
    field.to_csv(destination / "field_agreement_matched_times.csv", index=False)
    pd.DataFrame(source_rows).to_csv(destination / "source_runs.csv", index=False)
    plots(destination, ranges, field, comparison)
    label_plots(destination)
    completion_times = pd.to_datetime(pd.DataFrame(source_rows)["complete_manifest_mtime_utc"], utc=True)
    save_json(destination / "validation.json", {
        "status": "verified_partial", "partial": True,
        "dates": list(SEEDS), "field_seeds_by_date": SEEDS,
        "field_seed_count_by_date": {date: len(seeds) for date, seeds in SEEDS.items()},
        "unequal_n_warning": "July n=30; September n=7. Do not interpret cross-date band width as equal-n.",
        "historical_module_sha256": next(iter(module_hashes)),
        "historical_run_completion_utc": {"first": completion_times.min().isoformat(),
                                          "last": completion_times.max().isoformat()},
        "historical_binary_note": "Hash is copied from frozen run manifests. The old binary was not revalidated against the current installation.",
        "current_installation_used": False, "gpu_executed": False,
        "checks": {
            "complete_manifests": len(source_rows), "raw_probe_rows": raw_rows,
            "raw_probe_bytes": raw_bytes, "non_module_input_hash_checks": non_module_inputs,
            "hdr_hash_checks": hdr_inputs, "archived_plant_hash_and_count": "passed",
            "paired_sensor_geometry_and_metadata": "passed by reduce_probes",
            "raw_rgb_finite_nonnegative_and_scalar_identity": "passed by reduce_probes",
            "frozen_sky_schedule": "passed", "field_agreement_matched_slots_only": True,
        },
        "slots_by_date": {date: EXPECTED_SLOTS[date] for date in SEEDS},
        "diagnostic_ray_seeds": list(DIAGNOSTIC_RAY_SEEDS), "matched_field_points": len(field),
        "source_configuration": str((root / "configuration.json").resolve()),
        "source_configuration_sha256": sha256(root / "configuration.json"),
        "analysis_script": str(Path(__file__).resolve()), "analysis_script_sha256": sha256(Path(__file__)),
        "algorithm_source_sha256": sha256(Path(__file__).with_name("analyze_tau_hdr_pair.py")),
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True, type=Path)
    analyze(parser.parse_args().root.resolve())
