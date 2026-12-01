"""Plot the two frozen RGB baseline dates from saved measurements, offline."""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
import numpy as np
import pandas as pd


ROOT = Path(__file__).resolve().parents[1] / "out/tau_current"
BASE = ROOT / "panicle50_rgb_campaign_20261108"
MIDDLE = ROOT / "middle_bar_processing_20261121"
DATES = {"2021-07-26": "july_panicle50", "2021-09-21": "september_panicle100"}
RGB = ["energy_r", "energy_g", "energy_b"]
LEVELS = ["top", "middle", "bottom"]
LABELS = ["Top", "Middle", "Low"]
CULTIVARS = ["BTX", "Pawaga"]
NAMES = {"BTX": "BTx623", "Pawaga": "Pawaga"}
COLORS = {"BTX": "#146888", "Pawaga": "#ad501b"}
SEEDS = range(7101, 7371)


def summarize_date(date, field, old, output):
    field_times = [set(group.minute.dt.strftime("%H:%M")) for _, group in field.groupby("genotype")]
    times = sorted(old.time_mst.unique())
    assert len(field_times) == 2 and all(set(times) <= group for group in field_times)
    keys = ["time_mst", "cultivar", "level", "column"]
    grid = pd.MultiIndex.from_product([times, CULTIVARS, LEVELS, range(50)], names=keys)
    bar_grid = grid.droplevel("column").unique()
    legacy = np.empty((len(SEEDS), len(grid)))
    bars = []
    for i, seed in enumerate(SEEDS):
        file = BASE / DATES[date] / "runs" / date / f"s{seed}" / "probes.csv"
        probes = pd.read_csv(file, float_precision="round_trip").set_index(keys)
        assert probes.index.is_unique and len(probes) == len(grid)
        probes = probes.loc[grid]
        rgb = probes[RGB].to_numpy()
        saved = probes.scalar.to_numpy()
        assert np.isfinite(rgb).all() and np.isfinite(saved).all()
        r, g, b = rgb.astype(np.float32).T
        np.testing.assert_array_equal(saved, r*np.float32(.2126) + g*np.float32(.7152) + b*np.float32(.0722))
        legacy[i] = saved
        if i == 0:
            coordinates = probes[["x", "y", "z"]].copy()
            probes.assign(date=date, seed=seed, equal_rgb=rgb.mean(axis=1)).to_csv(output / f"{date}_probes_s7101.csv")
        else:
            np.testing.assert_allclose(probes[["x", "y", "z"]], coordinates, atol=1e-6, rtol=0)
        means = pd.DataFrame(rgb.reshape(-1, 50, 3).mean(axis=1), index=bar_grid, columns=RGB)
        means["equal_rgb"] = means[RGB].mean(axis=1)
        means["legacy"] = saved.reshape(-1, 50).mean(axis=1)
        bars.append(means.assign(seed=seed).reset_index())
    readings = pd.concat(bars, ignore_index=True).assign(date=date)
    readings["genotype"] = readings.cultivar.map(NAMES)
    previous = old.melt(id_vars=["seed","genotype","time_mst"], value_vars=LEVELS, var_name="level")
    paired = readings.merge(previous, on=["seed","genotype","time_mst","level"], validate="one_to_one")
    assert len(paired) == len(readings) == len(previous)
    np.testing.assert_allclose(paired.legacy, paired.value, rtol=0, atol=1e-12)
    profiles = coordinates.assign(date=date, seed7101=legacy[0], minimum=legacy.min(axis=0),
                                  median=np.median(legacy,axis=0), maximum=legacy.max(axis=0)).reset_index()
    return readings, profiles


def sensitivity(bars):
    top = bars[bars.level.eq("top")]
    comparison = bars.merge(top, on=["date","time_mst","genotype","seed"], suffixes=("","_top"), validate="many_to_one")
    assert (comparison[["legacy_top", "equal_rgb_top"]] > 0).all().all()
    comparison["legacy_ratio"] = comparison.legacy / comparison.legacy_top
    comparison["equal_ratio"] = comparison.equal_rgb / comparison.equal_rgb_top
    comparison["delta_ratio"] = comparison.equal_ratio - comparison.legacy_ratio
    comparison["bar_change_pct"] = 100 * (comparison.equal_rgb / comparison.legacy - 1)
    return comparison[[*bars.columns,"bar_change_pct","legacy_ratio","equal_ratio","delta_ratio"]]


def minute_number(times):
    return np.asarray([int(t[:2])*60 + int(t[3:]) for t in times])


def plot_bars(field, ranges, output):
    fig, axes = plt.subplots(3, 4, figsize=(14, 7.4), sharex=True, layout="constrained")
    scale_field = field[LEVELS].max().max()
    scale_sim = ranges.maximum.max()
    for col, date in enumerate(DATES):
        for row, (level, label) in enumerate(zip(LEVELS, LABELS)):
            left, right = axes[row, 2*col:2*col+2]
            for cultivar in CULTIVARS:
                real = field[(field.date == date) & (field.genotype == NAMES[cultivar])].sort_values("minute")
                left.plot(real.minute.dt.hour*60 + real.minute.dt.minute, real[level], color=COLORS[cultivar], lw=1.4)
                sim = ranges[(ranges.date == date) & (ranges.level == level) & (ranges.cultivar == cultivar)].sort_values("time_mst")
                time = minute_number(sim.time_mst)
                right.fill_between(time, sim.minimum, sim.maximum, color=COLORS[cultivar], alpha=.15, linewidth=0)
                right.plot(time, sim["median"], color=COLORS[cultivar], lw=1.7)
            if row == 0:
                left.set_title(f"{date[5:]}  ·  Field")
                right.set_title(f"{date[5:]}  ·  Simulation")
            left.set(ylabel=f"{label}  ·  PPFD\n(µmol m⁻² s⁻¹)", ylim=(0, scale_field*1.05))
            right.set(ylabel=f"{label}  ·  RGB score", ylim=(0, scale_sim*1.05))
            for ax in (left, right):
                ax.grid(axis="y", alpha=.18)
                ax.set_xticks([540,660,780,900], ["09:00","11:00","13:00","15:00"])
                if row == 2:
                    ax.set_xlabel("Local time (MST)")
    fig.suptitle("PARbar readings by height", fontsize=18)
    handles = [Line2D([],[],color=COLORS[c], label=NAMES[c]) for c in CULTIVARS]
    handles.append(Patch(facecolor=".8", label="Simulation: median line and min–max band (270 stands)"))
    fig.legend(handles=handles, loc="outside lower center", ncol=3, frameon=False)
    fig.savefig(output/"bar_levels.png", dpi=155)
    plt.close(fig)


def plot_simulated_heights(ranges, output):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharey=True, layout="constrained")
    for row, date in enumerate(DATES):
        for col, cultivar in enumerate(CULTIVARS):
            ax = axes[row, col]
            selected = ranges[(ranges.date == date) & (ranges.cultivar == cultivar)]
            medians = selected.pivot(index="time_mst", columns="level", values="median").sort_index()
            time = minute_number(medians.index)
            for level, color in zip(LEVELS, ["#333333", "#2474ad", "#d17a29"]):
                ax.plot(time, medians[level], ".-", color=color, lw=1.7, label=level.title())
            ax.set(title=f"{date} | {NAMES[cultivar]}", xlabel="Local time (MST, UTC−7)",
                   ylabel="Simulated RGB score", xlim=(420, 1080), ylim=(0, ranges["median"].max()*1.05))
            ax.set_xticks(range(480, 1081, 120), ["08:00","10:00","12:00","14:00","16:00","18:00"])
            ax.grid(alpha=.17)
            ax.legend(frameon=False)
    fig.suptitle("Simulated PARbar readings · median across 270 stands", fontsize=17)
    fig.savefig(output/"simulation_three_heights.png", dpi=160)
    plt.close(fig)


def plot_profiles(profiles, output):
    vmax = profiles[["seed7101", "median"]].max().max()
    for date, day in profiles.groupby("date"):
        for measure, title in [("seed7101","Field seed 7101"), ("median","Median across 270 stands")]:
            fig, axes = plt.subplots(3, 2, figsize=(9,7.8), sharex=True, sharey=True, layout="constrained")
            for i, (level, label) in enumerate(zip(LEVELS, LABELS)):
                for j, cultivar in enumerate(CULTIVARS):
                    ax = axes[i,j]
                    values = day[(day.level == level) & (day.cultivar == cultivar)].pivot(
                        index="time_mst", columns="column", values=measure).sort_index()
                    img = ax.imshow(values, vmin=0, vmax=vmax, cmap="viridis", interpolation="nearest",
                                    origin="lower", aspect="auto")
                    ticks = np.unique([0, *range(4, len(values)-2, 4), len(values)-1])
                    ax.set_yticks(ticks, values.index[ticks])
                    ax.set_xticks([0,10,20,30,40,49])
                    if i == 0:
                        ax.set_title(NAMES[cultivar])
                    if j == 0:
                        ax.set_ylabel(f"{label}  ·  MST")
            fig.colorbar(img, ax=axes, label="Simulated RGB score", shrink=.83)
            fig.suptitle(f"{date}   |   {title}", fontsize=16)
            fig.supxlabel("Sensor position along bar (column 0–49)", fontsize=11)
            fig.savefig(output/f"{date}_sensors_{measure}.png", dpi=145)
            plt.close(fig)


def main(output):
    output.mkdir(parents=True, exist_ok=True)
    field = pd.read_csv(MIDDLE/"field_minutes_used.csv", parse_dates=["minute"])
    old = pd.read_csv(MIDDLE/"simulation_seed_values.csv")
    bars, profiles = [], []
    for date in DATES:
        readings, sensors = summarize_date(date, field[field.date == date], old[old.date == date], output)
        bars.append(readings)
        profiles.append(sensors)
    bars, profiles = pd.concat(bars), pd.concat(profiles)
    ranges = bars.groupby(["date","time_mst","cultivar","level"]).legacy.agg(
        minimum="min", median="median", maximum="max").reset_index()
    pairs = sensitivity(bars)
    summary = pairs.groupby(["date","genotype","level"]).agg(
        n=("seed","size"), median_bar_change_pct=("bar_change_pct","median"),
        mean_delta_ratio=("delta_ratio","mean"), mean_abs_delta_ratio=("delta_ratio",lambda s: s.abs().mean()),
        max_abs_delta_ratio=("delta_ratio",lambda s: s.abs().max())).reset_index()
    pairs.to_csv(output/"bar_rgb_and_weight_comparison.csv", index=False)
    summary.to_csv(output/"weight_sensitivity.csv", index=False)
    profiles.to_csv(output/"sensor_distribution.csv", index=False)
    ranges.to_csv(output/"bar_time_ranges.csv", index=False)
    plot_bars(field, ranges, output)
    plot_simulated_heights(ranges, output)
    plot_profiles(profiles, output)
    print(summary.to_string(index=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=ROOT/"parbar_visualizations_20261121")
    main(parser.parse_args().output)
