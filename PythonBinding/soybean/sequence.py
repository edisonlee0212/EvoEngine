"""NumPy reader and optional generator for time-resolved EvoEngine soybean samples."""
from pathlib import Path
import argparse
import csv
import json

import numpy as np

SETTINGS = dict(points=4096, coarse=False, axis_scale=0.975, petiole_scale=1.09,
                blade_scale=1.12, lift=-0.225, diversity=1.0, overrides={})


def load(file):
    """Materialize one trajectory, with fixed organ columns across all ages."""
    with np.load(file, allow_pickle=False) as data:
        return {key: data[key] for key in data.files}


def frame(data, t):
    """Restore the native active rows and local indices at step t (zero-based)."""
    order = data["track_order"][t]
    tracks = order[order >= 0]
    inverse = np.full(len(data["ids"]) + 1, -1, dtype=np.int32)
    inverse[tracks] = np.arange(len(tracks))
    return dict(
        word=str(data["word"][t]), symbols="".join(data["symbols"][tracks]),
        ids=data["ids"][tracks].tolist(), counts=data["counts"][tracks],
        parents=inverse[data["parents"][tracks]], parameters=data["parameters"][t, tracks],
        points=data["points"][t], point_module=inverse[data["point_track"][t]],
    )


def prefix_renderer(data, t):
    """Recreate a saved frame's mesh once for symbol-by-symbol training."""
    import soybean
    settings = json.loads(str(data["settings"]))
    settings.update(points=0, mesh=True)
    plant = soybean.generate(float(data["day"][t]), int(data["seed"]), **settings)
    order = data["track_order"][t]
    tracks = order[order >= 0]
    if (plant["word"] != str(data["word"][t]) or plant["ids"] != data["ids"][tracks].tolist()
            or not np.allclose(plant["parameters"], data["parameters"][t, tracks], rtol=1e-5, atol=1e-6)):
        raise ValueError("Saved frame does not match this generator and its settings.")
    return soybean.PrefixRenderer(plant)


def lstring(sample):
    """Format just one frame's L-string with round-trippable float32 parameters."""
    rows = iter(zip(sample["parameters"], sample["counts"]))
    out = []
    for token in sample["word"]:
        out.append(token)
        if token not in "[]":
            values, n = next(rows)
            out.append("(" + ",".join(format(x, ".9g") for x in values[:n]) + ")")
    return "".join(out)


def generate(seed, days, **options):
    """Create one trajectory. Only generation requires the compiled soybean extension."""
    import soybean
    settings = {**SETTINGS, **options}
    days = np.asarray(days, dtype=np.float32)
    if days.ndim != 1 or not len(days) or not (np.diff(days) > 0).all():
        raise ValueError("Use a strictly increasing list of ages.")
    # Each plant and half day has its own repeatable draw of surface points.
    sample_seeds = np.random.SeedSequence([seed, 20261222]).generate_state(len(days))
    samples = [soybean.generate(float(day), seed, sample_seed=int(draw), **settings)
               for day, draw in zip(days, sample_seeds)]
    lookup = {}
    table = []
    for sample in samples:
        for i, name in enumerate(sample["ids"]):
            parent = sample["parents"][i]
            info = (sample["symbols"][i], -1 if parent < 0 else lookup[sample["ids"][parent]],
                    int(sample["counts"][i]))
            if name not in lookup:
                lookup[name] = len(table)
                table.append(info)
            elif table[lookup[name]] != info:
                raise ValueError(f"Changing identity at {seed} / {name}")
    symbols, parents, counts = zip(*table)
    shape = len(days), len(table)
    values = np.zeros((*shape, samples[0]["parameters"].shape[1]), np.float32)
    active = np.zeros(shape, bool)
    order = np.full(shape, -1, np.int32)
    owners = np.empty((len(days), settings["points"]), np.int32)
    for t, s in enumerate(samples):
        idx = np.asarray([lookup[key] for key in s["ids"]], np.int32)
        order[t, :len(idx)] = idx
        active[t, idx] = True
        values[t, idx] = s["parameters"]
        owners[t] = idx[s["point_module"]]
    return dict(
        day=days, seed=np.int32(seed), sample_seed=sample_seeds, ids=np.array(list(lookup)),
        symbols=np.asarray(symbols), parents=np.asarray(parents, np.int32), counts=np.asarray(counts, np.int32),
        active=active, parameters=values, track_order=order, word=np.asarray([s["word"] for s in samples]),
        points=np.stack([s["points"] for s in samples]), point_track=owners,
        parameter_names=json.dumps(soybean.parameter_names), settings=json.dumps(settings), format_version=2,
        traits=json.dumps(soybean.sample_traits(seed, settings["diversity"], settings["overrides"])),
    )


def write_batch(folder, seeds=range(251, 261), **options):
    """Save one file per plant plus a table of states and an organ lifetime index."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=False)
    with (folder / "states.csv").open("w", newline="") as sf, (folder / "organs.csv").open("w", newline="") as of:
        states, organs = csv.writer(sf), csv.writer(of)
        states.writerow(["seed", "step", "model_day", "sample_seed", "points", "active_organs",
                         "organs_with_points", "internodes", "blades", "flowers", "pods"])
        organs.writerow(["seed", "track", "organ_id", "symbol", "parent_track", "parent_id",
                         "first_sample_day", "last_sample_day", "active_steps", "steps_with_points"])
        for seed in seeds:
            data = generate(seed, np.arange(2.5, 125.25, 0.5), **options)
            np.savez_compressed(folder / f"plant_{seed}.npz", **data)
            seen = np.zeros_like(data["active"])
            for t, day in enumerate(data["day"]):
                seen[t, data["point_track"][t]] = True
                letters = data["symbols"][data["active"][t]]
                states.writerow([seed, t, day, data["sample_seed"][t], len(data["points"][t]),
                                 len(letters), seen[t].sum(), *[(letters == c).sum() for c in "ILFO"]])
            for j, name in enumerate(data["ids"]):
                parent = data["parents"][j]
                use = data["day"][data["active"][:, j]]
                organs.writerow([seed, j, name, data["symbols"][j], parent, data["ids"][parent] if parent >= 0 else "",
                                 use[0], use[-1], len(use), seen[:, j].sum()])
            print(seed, len(data["ids"]), "tracks,", data["active"].sum(), "active rows", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--first-seed", type=int, default=251)
    parser.add_argument("--count", type=int, default=10)
    parser.add_argument("--diversity", type=float, default=1.0)
    parser.add_argument("--generate", type=Path, help="Create a new folder for the generated sequences")
    parser.add_argument("--file", type=Path)
    args = parser.parse_args()
    if args.generate:
        if args.count < 1 or not 0 <= args.first_seed <= 1_000_001 - args.count:
            parser.error("Use a positive count and valid seeds.")
        if not 0 <= args.diversity <= 3:
            parser.error("Use diversity in [0, 3].")
        write_batch(args.generate, range(args.first_seed, args.first_seed + args.count), diversity=args.diversity)
    else:
        path = args.file or next(iter(sorted((Path(__file__).parent / "data").glob("plant_*.npz"))), None)
        if path is None:
            parser.error("Pass --file path/to/plant_251.npz or --generate new_folder.")
        x = load(path)
        print("Seed", x["seed"], "points", x["points"].shape, "targets", x["parameters"].shape)
        for t in np.linspace(0, len(x["day"]) - 1, 6).astype(int):
            s = frame(x, t)
            print("Day", x["day"][t], "modules", len(s["symbols"]), "pods", s["symbols"].count("O"))
        print("Final word with parameters (excerpt)", lstring(s)[:180])
