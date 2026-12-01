"""Validate, summarize and plot the paired Tau HDR field experiment."""
from __future__ import annotations

import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter, MultipleLocator
import numpy as np
import pandas as pd

from run_tau_hdr_pair import (DIAGNOSTIC_RAY_SEEDS, EXPECTED_SLOTS, G, LEVELS, MODES, PROBES,
                              RGB, digest, read_json, save_json, parse_seeds)

NAMES = {"BTX": "BTx623", "Pawaga": "Pawaga"}
MEASURES = ["top", "middle", "bottom", "middle_top", "bottom_top"]
KEY = ["date", "time_mst", "sky_id", "match_status", "rotation_deg", "elevation_error_deg",
       "field_seed", "ray_seed", "mode", "cultivar"]
COLORS = {"uniform": "#565b65", "importance": "#087f8c"}


def reduce_probes(path: Path) -> pd.DataFrame:
    probes = pd.read_csv(path, float_precision="round_trip", low_memory=False, dtype={
        "date": "category", "time_mst": "category", "sky_id": "category", "match_status": "category",
        "mode": "category", "cultivar": "category", "level": "category", "field_seed": "int32",
        "ray_seed": "int32", "column": "int32", "x": "float32", "y": "float32", "z": "float32",
    })
    index = KEY + ["level", "column"]
    if probes.duplicated(index).any():
        raise ValueError(f"Duplicate probes: {path}")
    if set(probes["mode"]) != {name for name, _ in MODES} or set(probes["cultivar"]) != set(G):
        raise ValueError(f"Incomplete modes or cultivars: {path}")
    if any(probes.loc[probes["mode"].eq(mode), "hdr_importance_sampling"].astype(bool).ne(flag).any()
           for mode, flag in MODES):
        raise ValueError(f"Mode/importance flag mismatch: {path}")
    if set(probes["level"]) != set(LEVELS) or probes["column"].min() != 0 or probes["column"].max() != PROBES - 1:
        raise ValueError(f"Incomplete sensor layout: {path}")
    numeric = [*RGB, "scalar", "x", "y", "z", "rotation_deg", "elevation_error_deg"]
    if not np.isfinite(probes[numeric]).all().all() or probes[RGB].min().min() < 0:
        raise ValueError(f"Invalid numeric probe data: {path}")
    r, g, b = probes[RGB].to_numpy(dtype="float32").T
    np.testing.assert_array_equal(probes["scalar"], r * np.float32(.2126) + g * np.float32(.7152) + b * np.float32(.0722))
    group_keys = KEY + ["level"]
    sizes = probes.groupby(group_keys, sort=False, observed=True).size()
    if not sizes.eq(PROBES).all():
        raise ValueError(f"Expected {PROBES} probes in every bar: {path}")
    # The paired modes must differ only in ray sampling, never in sensor placement or sky metadata.
    pair = ["date", "time_mst", "sky_id", "field_seed", "ray_seed"]
    metadata = probes.groupby(pair, sort=False, observed=True)[["rotation_deg", "elevation_error_deg"]].nunique()
    if metadata.to_numpy().max() != 1:
        raise ValueError(f"Mode-paired HDR metadata differs: {path}")
    positions = probes.groupby([k for k in index if k != "mode"], sort=False, observed=True)[["x", "y", "z"]].nunique()
    if positions.to_numpy().max() != 1:
        raise ValueError(f"Mode-paired sensor positions differ: {path}")
    bars = probes.groupby(group_keys, sort=False, observed=True)[["scalar", *RGB]].mean().reset_index()
    wide = bars.pivot(index=KEY, columns="level", values="scalar").reset_index()
    if wide[list(LEVELS)].isna().any().any() or (wide["top"] <= 0).any():
        raise ValueError(f"Missing or nonpositive top bars: {path}")
    wide["middle_top"] = wide["middle"] / wide["top"]
    wide["bottom_top"] = wide["bottom"] / wide["top"]
    return wide


def summarize_primary(values: pd.DataFrame) -> tuple[pd.DataFrame, pd.DataFrame]:
    tidy = values.melt(id_vars=KEY, value_vars=MEASURES, var_name="measure")
    group = ["date", "time_mst", "sky_id", "match_status", "mode", "cultivar", "measure"]
    ranges = tidy.groupby(group).value.agg(minimum="min", median="median", maximum="max", mean="mean", sd="std", n="size").reset_index()
    pair_key = ["date", "time_mst", "sky_id", "match_status", "field_seed", "ray_seed", "cultivar", "measure"]
    paired = tidy.pivot(index=pair_key, columns="mode", values="value").reset_index()
    paired["delta_importance_minus_uniform"] = paired["importance"] - paired["uniform"]
    paired["relative_delta"] = paired["importance"] / paired["uniform"] - 1
    return ranges, paired


def summarize_diagnostic(values: pd.DataFrame) -> tuple[pd.DataFrame, pd.DataFrame]:
    tidy = values.melt(id_vars=KEY, value_vars=MEASURES, var_name="measure")
    group = ["date", "time_mst", "sky_id", "match_status", "mode", "cultivar", "measure"]
    noise = tidy.groupby(group).value.agg(ray_mean="mean", ray_sd="std", ray_min="min", ray_max="max", ray_seeds="size").reset_index()
    noise["ray_cv"] = noise["ray_sd"] / noise["ray_mean"].abs()
    keys = ["date", "time_mst", "sky_id", "match_status", "cultivar", "measure"]
    comparison = noise.pivot(index=keys, columns="mode", values=["ray_sd", "ray_cv"]).reset_index()
    comparison.columns = ["_".join(part for part in col if part) if isinstance(col, tuple) else col for col in comparison.columns]
    comparison["sd_ratio_importance_uniform"] = comparison["ray_sd_importance"] / comparison["ray_sd_uniform"]
    comparison["cv_ratio_importance_uniform"] = comparison["ray_cv_importance"] / comparison["ray_cv_uniform"]
    return noise, comparison


def aggregate_scope(frame: pd.DataFrame, diagnostic: bool) -> pd.DataFrame:
    rows = []
    for scope, data in [("all_slots", frame), ("matched_only", frame[frame.match_status.eq("matched")])]:
        if data.empty:
            continue
        group = ["date", "cultivar", "measure"]
        if diagnostic:
            summary = data.groupby(group).agg(
                median_sd_ratio=("sd_ratio_importance_uniform", "median"),
                mean_sd_ratio=("sd_ratio_importance_uniform", "mean"),
                importance_lower_sd_fraction=("sd_ratio_importance_uniform", lambda x: (x < 1).mean()),
                slots=("sky_id", "size")).reset_index()
        else:
            summary = data.groupby(group).agg(
                median_paired_delta=("delta_importance_minus_uniform", "median"),
                mean_paired_delta=("delta_importance_minus_uniform", "mean"),
                median_relative_delta=("relative_delta", "median"),
                pairs=("field_seed", "size")).reset_index()
        rows.append(summary.assign(scope=scope))
    return pd.concat(rows, ignore_index=True)


def field_agreement(ranges: pd.DataFrame, out: Path) -> pd.DataFrame:
    path = out.parents[0] / "middle_bar_processing_20261121/field_minutes_used.csv"
    if not path.exists():
        return pd.DataFrame()
    field = pd.read_csv(path)
    field = field.assign(time_mst=field.minute.str.slice(11, 16), cultivar=field.genotype.map({v: k for k, v in NAMES.items()}))
    field = field.melt(id_vars=["date", "time_mst", "cultivar"], value_vars=["middle_top", "bottom_top"],
                       var_name="measure", value_name="field_value")
    # Closest-available skies remain useful for comparing samplers, but are not physical field validation.
    common = ranges[ranges.match_status.eq("matched")].merge(
        field, on=["date", "time_mst", "cultivar", "measure"], how="inner", validate="many_to_one")
    common["absolute_error"] = (common["median"] - common["field_value"]).abs()
    common["field_in_stand_range"] = common["field_value"].between(common["minimum"], common["maximum"])
    return common


def plots(folder: Path, ranges: pd.DataFrame, field: pd.DataFrame, noise_comparison: pd.DataFrame) -> None:
    def minutes(series):
        return series.str.slice(0, 2).astype(int) * 60 + series.str.slice(3, 5).astype(int)
    def format_clock(ax):
        ax.xaxis.set_major_locator(MultipleLocator(60))
        ax.xaxis.set_major_formatter(FuncFormatter(lambda t, _: f"{int(t) // 60:02d}:{int(t) % 60:02d}"))
    def shade_mismatch(ax, data, label=False):
        slots = data[["time_mst", "match_status"]].drop_duplicates().sort_values("time_mst")
        values = sorted(minutes(slots[slots.match_status.eq("closest_available")].time_mst).tolist())
        groups = []
        for value in values:
            if not groups or value - groups[-1][-1] > 15:
                groups.append([value])
            else:
                groups[-1].append(value)
        for index, group in enumerate(groups):
            ax.axvspan(group[0] - 7.5, group[-1] + 7.5, color="#d8d8d8", alpha=.45, linewidth=0,
                       label="Closest sky; pair test only" if label and index == 0 else None, zorder=0)
    for date in sorted(ranges.date.unique()):
        fig, axes = plt.subplots(3, 2, figsize=(11, 8), sharex=True, layout="constrained")
        for row, measure in enumerate(LEVELS):
            for column, cultivar in enumerate(G):
                ax = axes[row, column]
                shade_mismatch(ax, ranges[ranges.date.eq(date)], label=row == 0 and column == 0)
                for mode, _ in MODES:
                    data = ranges[(ranges.date == date) & (ranges.cultivar == cultivar) &
                                  (ranges.measure == measure) & (ranges["mode"] == mode)].sort_values("time_mst")
                    x = minutes(data.time_mst)
                    ax.fill_between(x, data.minimum, data.maximum, color=COLORS[mode], alpha=.12, linewidth=0)
                    ax.plot(x, data["median"], color=COLORS[mode], label=mode.title(), lw=1.5)
                ax.set(title=NAMES[cultivar], ylabel=f"{measure.title()} RGB score", xlabel="Time (MST)")
                format_clock(ax)
                ax.grid(axis="y", alpha=.2)
        fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="outside lower center", ncol=2, frameon=False)
        fig.suptitle(f"Paired HDR bar means · {date} · median and min–max over stands")
        fig.savefig(folder / f"paired_bar_means_{date}.png", dpi=160)
        plt.close(fig)

        fig, axes = plt.subplots(2, 2, figsize=(11, 6.6), sharex=True, layout="constrained")
        for row, measure in enumerate(["middle_top", "bottom_top"]):
            for column, cultivar in enumerate(G):
                ax = axes[row, column]
                shade_mismatch(ax, ranges[ranges.date.eq(date)], label=row == 0 and column == 0)
                for mode, _ in MODES:
                    data = ranges[(ranges.date == date) & (ranges.cultivar == cultivar) &
                                  (ranges.measure == measure) & (ranges["mode"] == mode)].sort_values("time_mst")
                    x = minutes(data.time_mst)
                    ax.fill_between(x, data.minimum, data.maximum, color=COLORS[mode], alpha=.12, linewidth=0)
                    ax.plot(x, data["median"], color=COLORS[mode], label=mode.title(), lw=1.5)
                real = field[(field.date == date) & (field.cultivar == cultivar) &
                             (field.measure == measure)].drop_duplicates(["time_mst", "field_value"])
                if not real.empty:
                    ax.scatter(minutes(real.time_mst), real.field_value, color="#9b3d51", label="Matched field",
                               s=12, zorder=3)
                ax.set(title=NAMES[cultivar], ylabel=measure.replace("_", " / "), xlabel="Time (MST)")
                format_clock(ax)
                ax.grid(axis="y", alpha=.2)
        fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="outside lower center", ncol=3, frameon=False)
        fig.suptitle(f"Paired HDR sampling · {date} · median and min–max over stands")
        fig.savefig(folder / f"paired_ratios_{date}.png", dpi=160)
        plt.close(fig)
    fig, axes = plt.subplots(3, 2, figsize=(11, 8), sharex=True, layout="constrained")
    for row, measure in enumerate(["top", "middle_top", "bottom_top"]):
        for column, cultivar in enumerate(G):
            ax = axes[row, column]
            for date, color in zip(sorted(noise_comparison.date.unique()), ["#375a9e", "#a45325"]):
                data = noise_comparison[(noise_comparison.date == date) &
                                        (noise_comparison.cultivar == cultivar) &
                                        (noise_comparison.measure == measure)].sort_values("time_mst")
                ax.plot(minutes(data.time_mst), data.sd_ratio_importance_uniform, color=color, label=date, lw=1.2)
            ax.axhline(1, color="#777777", lw=.8, ls="--")
            ax.set(title=NAMES[cultivar], ylabel=f"{measure}\nSD ratio", xlabel="Time (MST)")
            format_clock(ax)
            ax.grid(axis="y", alpha=.2)
    fig.legend(*axes[0, 0].get_legend_handles_labels(), loc="outside lower center", ncol=2, frameon=False)
    fig.suptitle("Importance / uniform Monte Carlo SD · eight paired ray seeds")
    fig.savefig(folder / "ray_seed_noise_comparison.png", dpi=160)
    plt.close(fig)


def verify_sky_assignments(measured: pd.DataFrame, scheduled: pd.DataFrame) -> None:
    columns = ["date", "time_mst", "sky_id", "match_status", "rotation_deg", "elevation_error_deg"]
    order = ["date", "time_mst"]
    observed = measured[columns].drop_duplicates().sort_values(order)
    expected = scheduled[columns].sort_values(order)
    if observed.to_dict("records") != expected.to_dict("records"):
        raise ValueError("Measured sky assignments differ from the frozen manifest")


def analyze(out: Path, dates: list[str], seeds: list[int]) -> None:
    config = read_json(out / "configuration.json")
    if digest(Path(config["sky_csv"])) != config["sky_csv_sha256"]:
        raise ValueError("Sky CSV changed after preparation")
    for path, expected in config["scripts"].items():
        source = Path(path)
        if source == Path(__file__).resolve() and digest(source) != expected:
            # Keep the original analyzer verifiable when a later reporting fix is applied.
            source = out / "analysis_versions" / f"{expected}.py"
        if digest(source) != expected:
            raise ValueError(f"Experiment script changed after preparation: {path}")
    for sky in config["skies"]:
        if digest(Path(sky["hdr_file"])) != sky["hdr_sha256"]:
            raise ValueError(f"HDR changed after preparation: {sky['hdr_file']}")
    primary, diagnostic = [], []
    raw_rows = diagnostic_rows = raw_bytes = diagnostic_bytes = 0
    for date in dates:
        for seed in seeds:
            folder = out / "runs" / date / f"s{seed}"
            manifest = read_json(folder / "complete.json")
            if manifest["status"] != "complete" or manifest["sensors_per_bar"] != PROBES:
                raise ValueError(f"Incomplete run: {folder}")
            for path, expected in manifest["input_hashes"].items():
                if digest(Path(path)) != expected:
                    raise ValueError(f"Run input changed: {path}")
            for path, expected in manifest["hdr_hashes"].items():
                if digest(Path(path)) != expected:
                    raise ValueError(f"Run HDR changed: {path}")
            values = reduce_probes(folder / "probes.csv")
            if len(values) != EXPECTED_SLOTS[date] * len(MODES) * len(G):
                raise ValueError(f"Wrong primary summary size: {folder}")
            primary.append(values)
            raw_rows += manifest["probe_rows"]
            raw_bytes += manifest["primary_probe_bytes"]
        diagnostic_folder = out / "runs" / date / "s7101"
        diagnostic_manifest = read_json(diagnostic_folder / "complete.json")
        repeats = reduce_probes(diagnostic_folder / "diagnostic_probes.csv")
        if (len(repeats) != EXPECTED_SLOTS[date] * len(MODES) * len(G) * len(DIAGNOSTIC_RAY_SEEDS)
                or set(repeats.ray_seed) != set(DIAGNOSTIC_RAY_SEEDS)):
            raise ValueError(f"Wrong diagnostic ray seeds: {diagnostic_folder}")
        diagnostic.append(repeats)
        diagnostic_rows += diagnostic_manifest["diagnostic_probe_rows"]
        diagnostic_bytes += diagnostic_manifest["diagnostic_probe_bytes"]
    primary = pd.concat(primary, ignore_index=True)
    diagnostic = pd.concat(diagnostic, ignore_index=True)
    scheduled = pd.DataFrame(config["skies"])
    scheduled = scheduled[scheduled.date.isin(dates)]
    verify_sky_assignments(primary, scheduled)
    verify_sky_assignments(diagnostic, scheduled)
    folder = out / "results"
    folder.mkdir(parents=True, exist_ok=True)
    primary.to_csv(folder / "bar_and_ratio_values.csv", index=False)
    ranges, paired = summarize_primary(primary)
    ranges.to_csv(folder / "stand_ranges.csv", index=False)
    paired.to_csv(folder / "paired_mode_deltas.csv", index=False)
    aggregate_scope(paired, False).to_csv(folder / "paired_effect_summary.csv", index=False)
    diagnostic.to_csv(folder / "diagnostic_bar_and_ratio_values.csv", index=False)
    noise, comparison = summarize_diagnostic(diagnostic)
    noise.to_csv(folder / "ray_seed_noise.csv", index=False)
    comparison.to_csv(folder / "ray_seed_noise_comparison.csv", index=False)
    aggregate_scope(comparison, True).to_csv(folder / "ray_seed_noise_summary.csv", index=False)
    real = field_agreement(ranges[ranges.measure.isin(["middle_top", "bottom_top"])], out)
    real.to_csv(folder / "field_agreement_matched_times.csv", index=False)
    plots(folder, ranges, real, comparison)
    save_json(folder / "validation.json", {
        "status": "passed", "dates": dates, "field_seeds": seeds, "field_seed_count": len(seeds),
        "slots_by_date": {date: EXPECTED_SLOTS[date] for date in dates}, "modes": [m for m, _ in MODES],
        "sensors_per_bar": PROBES, "samples": 128, "hemisphere_samples": 1, "bounces": 4,
        "primary_raw_probe_rows": raw_rows, "diagnostic_raw_probe_rows": diagnostic_rows,
        "primary_raw_bytes": raw_bytes, "diagnostic_raw_bytes": diagnostic_bytes,
        "diagnostic_ray_seeds": list(DIAGNOSTIC_RAY_SEEDS), "matched_field_points": len(real),
        "field_agreement_scope": "matched slots only; closest_available slots are excluded",
        "scope_note": "all-slot and matched-only summaries are separate; min-max bands are descriptive across stands",
        "configuration_sha256": __import__("hashlib").sha256((out / "configuration.json").read_bytes()).hexdigest(),
        "analysis_sha256": __import__("hashlib").sha256(Path(__file__).read_bytes()).hexdigest(),
        "runner_sha256": __import__("hashlib").sha256(Path(__file__).with_name("run_tau_hdr_pair.py").read_bytes()).hexdigest(),
    })


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--dates", nargs="+", default=list(EXPECTED_SLOTS), choices=EXPECTED_SLOTS)
    parser.add_argument("--seeds", type=parse_seeds, default=list(range(7101, 7131)))
    args = parser.parse_args()
    analyze(args.out.resolve(), args.dates, args.seeds)
