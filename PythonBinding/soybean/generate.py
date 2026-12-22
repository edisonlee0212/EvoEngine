"""Write paired soybean examples, or time the same calls without disk I/O."""

import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np

import soybean


def lstring(sample):
    """Write the derived word with float32 parameters and no padding."""
    rows = iter(zip(sample["parameters"], sample["counts"]))
    pieces = []
    for symbol in sample["word"]:
        pieces.append(symbol)
        if symbol not in "[]":
            values, count = next(rows)
            pieces.append("(" + ",".join(format(x, ".9g") for x in values[:count]) + ")")
    return "".join(pieces)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--day", type=float, default=63)
    parser.add_argument("--seed", type=int, default=251, help="First plant seed")
    parser.add_argument("--count", type=int, default=1, help="Number of consecutive seeds")
    parser.add_argument("--points", type=int, default=4096)
    parser.add_argument("--coarse", action="store_true")
    parser.add_argument("--out", type=Path, help="New directory for one NPZ per plant. Omit to time only.")
    args = parser.parse_args()
    if args.count < 1 or not 0 <= args.seed <= 1_000_001 - args.count:
        parser.error("Use a positive count with every seed in [0, 1000000].")
    if not 2.5 <= args.day <= 125 or not 0 <= args.points <= 10_000_000:
        parser.error("Check day [2.5, 125] and point count [0, 10000000].")
    if args.out:
        args.out.mkdir(parents=True, exist_ok=False)
    start = perf_counter()
    for seed in range(args.seed, args.seed + args.count):
        recipe = dict(day=args.day, seed=seed, points=args.points, sample_seed=seed, coarse=args.coarse)
        sample = soybean.generate(**recipe)
        if args.out:
            np.savez(
                args.out / f"plant_{seed}.npz",
                **sample,
                lstring=lstring(sample),
                recipe=json.dumps(recipe),
                parameter_names=json.dumps(soybean.parameter_names),
            )
    elapsed = perf_counter() - start
    print(f"{args.count} plants in {elapsed:.3f} s ({args.count / elapsed:.1f} plants/s)")
    print(f"Last plant has {len(sample['symbols'])} modules and {len(sample['points'])} points")
    print(sample["word"][:100])


if __name__ == "__main__":
    main()
