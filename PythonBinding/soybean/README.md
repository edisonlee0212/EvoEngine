# Developmental soybean training examples

Call `soybean.generate(day, seed)` in a Python worker to get a point cloud and a parameterized L-system word for the same shoot. The C++ model grows the plant in memory. The extension builds independently with the repository's GLM and pybind11 submodules. It needs no editor, private assets, GPU, Vulkan SDK or installed EvoEngine build. See the [repository license](../../LICENSE) for usage terms.

**Format 2** uses a population of plants. Each pod is one `O` with 21 numeric fields, including the shell and beak. There is no `B` token or `include_beans` option. The same seed now grows a different plant. Keep [603698f6](https://github.com/edisonlee0212/EvoEngine/tree/603698f6a33a4247c3874ab0841eec623a22e991/PythonBinding/soybean) for the original model and labels. Rebuild the extension and regenerate targets together when switching versions.

## Build once

Run these commands from the root of this branch with a C++17 compiler, CMake 3.18+, Python with development headers and NumPy in the training environment. The Windows build was tested with Python 3.13, NumPy 2.3 and Visual Studio 2026.

```sh
git submodule update --init Extern/3rdParty/glm/glm Extern/3rdParty/pybind11/pybind11
cmake -S PythonBinding/soybean -B build/soybean -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
cmake --build build/soybean --config Release --parallel
ctest --test-dir build/soybean -C Release --output-on-failure
```

Check the Python path printed by CMake. To select a different interpreter, pass `-DPython_EXECUTABLE=/path/to/python` at configure time. Add the built module directory to the worker's Python path. In PowerShell use

```powershell
$env:PYTHONPATH = "$PWD/build/soybean/python;$PWD/PythonBinding/soybean;$env:PYTHONPATH"
```

In a POSIX shell use

```sh
export PYTHONPATH="$PWD/build/soybean/python:$PWD/PythonBinding/soybean:$PYTHONPATH"
```

## Generate an example

```python
import numpy as np
import soybean

s = soybean.generate(63, seed=251, points=4096, sample_seed=123, coarse=True)
print(s["points"].shape, s["word"][:60])
i = s["symbols"].index("L")
print(s["ids"][i], dict(zip(soybean.parameter_names["L"], s["parameters"][i])))
mask = np.arange(s["parameters"].shape[1]) < s["counts"][:, None]
leaf_points = s["points"][s["point_module"] == i]
```

Call the extension directly during training. It releases the Python interpreter lock while growing and sampling. Each call is independent. To write examples or time generation, run

```sh
python PythonBinding/soybean/generate.py --day 63 --seed 251 --count 8 --coarse --out build/examples
python PythonBinding/soybean/generate.py --day 63 --seed 251 --count 100 --coarse
```

The first command needs a new output directory. Each NPZ contains the arrays, a full text `lstring` such as `I(...)[S(...)][S(...)]I(...)`, `format_version`, and JSON strings for `recipe`, `traits` and `parameter_names`. Load with `np.load(path, allow_pickle=False)`. The second command times consecutive seeds without file output. Measure again with your training pipeline to account for batching and model costs.

## Read a sample

| Field | Meaning |
| --- | --- |
| `points`, `point_module` | Float32 XYZ positions in metres with Y up and a zero-based module row per point. |
| `word`, `symbols` | The bracketed word and its letters in the same order. Brackets push and restore the current parent. Only letters get rows. |
| `parameters`, `counts` | One float32 row per letter. Keep the first `counts[i]` entries. Remaining zeros are padding. The names for row i are `soybean.parameter_names[s["symbols"][i]]`. |
| `parents`, `ids` | Parent row, with -1 for the root, and organ identifiers. Use IDs across ages of the same seed because rows shift. The current tip is named after its supporting internode. |
| `mesh=True` | Adds `vertices`, `triangles`, `triangle_module` and `point_triangle`. `triangle_module[point_triangle]` equals `point_module`. |

All modules begin with birth day, base XYZ, tip XYZ and the legacy representative radius. Radius zero means this field was omitted by the original model. Extra fields contain the shape parameters. Angles use radians. The blade's radius is half its planned width. The turn and asymmetry fields give the signed coefficients used in its surface equations.

| Symbols | Organs and selected additional fields |
| --- | --- |
| I, A | Internode and terminal bud. Axis, rank, chord length, bend and radii. |
| C, S | Cotyledon and stipule. Orientation, width and thickness. |
| P, H, U, L | Petiole, rachis, pulvinus and individual blade. Stalk arches, length, width, opening, sag, twist, roll, fold and senescence. |
| R, D, F | Raceme, pedicel with sepals and flower. Insertion, slot, retention and flower opening. |
| O | Pod attached to a pedicel. Chord length, across direction, half width, half thickness, bow, taper, relief, growth, drying, plumpness and beak length. |

## Render a prefix for next-symbol training

Prepare a reference plant once at a fixed age. Use its bracketed `word` to choose which organs to include. The renderer samples the original triangles for those organs by surface area. You can set `points=0` during generation if you only need prefix clouds.

```python
import soybean

plant = soybean.generate(45, seed=5239, mesh=True, points=0)
word = plant["word"]
prefix = word[:word.index("L") + 1]  # through the first blade, with branches still open
cloud = soybean.render_prefix(plant, prefix, points=4096, sample_seed=7)
xyz = cloud["points"]
```

For repeated calls, prepare the mesh once and reuse the callable. Prefixes can be requested in any order.

```python
render = soybean.PrefixRenderer(plant)
for k, next_token in enumerate(word):
    partial = render(word[:k], points=4096, sample_seed=7)
    # Train on partial["points"] with next_token as the target.
```

- Cut after any letter or bracket in `word`. Brackets do not add points or consume parameter rows. An empty prefix returns an empty `(0, 3)` cloud. Nonempty prefixes return the requested number of points, even if the original sample had none on those organs.
- The result also contains `point_module` and `point_triangle`, indexed into the original plant. Using the full word with the original point count and sampling seed reproduces the original cloud. Partial calls resample and do not preserve point indices.
- Parameterized text from `sequence.lstring` also works. Cut after a complete `)` or bracket. The renderer checks symbols, brackets and supplied float32 values against the reference. A mismatch raises `ValueError`. Use plain word slices in the training loop to avoid parsing numbers repeatedly.
- This API builds targets for prefixes of a known plant. It does not synthesize a different plant from edited parameters or a guessed continuation.

For a saved trajectory, use the current `sequence.py` and compiled extension to recreate the reference mesh at one step. No dataset conversion is needed.

```python
import sequence

data = sequence.load("build/trajectories/plant_251.npz")
t = 80
render = sequence.prefix_renderer(data, t)
prefix = str(data["word"][t])[:12]
xyz = render(prefix)["points"]
```

## Control population diversity

Keep `seed` (0 to 1,000,000), settings and build fixed across ages. Change `sample_seed` to resample the same surface. Split training and validation by plant seed to keep one plant's ages together.

```python
import soybean

print(soybean.population["branch_angle"])
traits = soybean.sample_traits(5188)  # one draw for the whole plant
a = soybean.generate(70, 5188, diversity=1.0)
b = soybean.generate(70, 5188, overrides={"branches": 0})
c = soybean.generate(70, 5188, diversity=0, overrides=traits)  # replays a
```

- Start with `diversity=1.0` for a wide population. Try 0.55 for tighter variation or 0 for the central plant with local variation. Values up to 3 are available for stress testing. A larger number need not improve transfer to scans.
- [All 77 controls](PARAMETERS.md) have units, bounds and a short explanation. They include developmental intervals, branch counts, angles and organ dimensions. For a controlled comparison, vary one override at fixed day, seed and diversity.
- The optional global multipliers `axis_scale=0.975`, `petiole_scale=1.09`, `blade_scale=1.12` and angle adjustment `lift=-0.225` apply in addition to the plant draw. The override named `petiole_scale` controls the plant-specific multiplier.
- Sampling weights triangles by area. Tiny organs may have zero points. All surfaces are eligible regardless of visibility. Scanner noise and occlusion are absent. `coarse=True` reduces triangles on stalks and small organs while preserving the label rows.

## Follow a plant through growth

Use fractional model days in [2.5, 125]. At the same day, one plant may be flowering while another already carries pods.

```python
import sequence

x = sequence.generate(5239, [10, 30, 42.5, 63, 100, 125], points=4096)
s = sequence.frame(x, 2)  # same active rows and local indices as soybean.generate
print(sequence.lstring(s)[:160])
j = list(x["ids"]).index("A0.3/raceme/4/pod")
print(x["day"][x["active"][:, j]])  # sampled ages with this pod
print(x["points"][2, x["point_track"][2] == j])
```

For a batch of ten plants with labels every half day, choose a new directory.

```sh
python PythonBinding/soybean/sequence.py --generate build/trajectories --count 10 --first-seed 251 --diversity 1
python PythonBinding/soybean/sequence.py --file build/trajectories/plant_251.npz
```

Read the saved files with NumPy and `sequence.load(path)`. Only generation needs the extension. The NPZ holds one plant. The CSV files summarize the sampled states and organ lifetimes.

- Each track is a stable column in `ids`, `symbols`, `parents` and `counts`. Parent -1 denotes the root. At step t, use `active[t]` before reading `parameters[t]`. Use `counts` to mask padded fields. The first eight fields describe birth day, base, tip and representative radius. The recorded birth time can precede the first sampled surface.
- `track_order[t]` lists active track indices in word order, padded with -1. `point_track[t]` maps points to track indices. Individual points are resampled over time. `sequence.frame` converts track indices to active row numbers.
- The JSON strings `settings`, `traits` and `parameter_names` document the inputs and schema. The traits include future development. Keep them and future track information out of the input for prediction from a single scan.

The word describes active shoot organs. It omits roots, shed organs, surface hairs and materials. [Model.hpp](Model.hpp) grows the axes, foliage, flowers and pods. These synthetic priors do not establish predictive accuracy.
