# Developmental soybean training examples

Call `soybean.generate(day, seed)` in a Python worker to get a point cloud and a parameterized L-system word for the same shoot. The C++ model grows the plant in memory. The extension builds independently with the repository's GLM and pybind11 submodules. It needs no editor, private assets, GPU, Vulkan SDK or installed EvoEngine build. See the [repository license](../../LICENSE) for usage terms.

**Format 2** uses a population of plants. Each pod is one `O` with 21 numeric fields, including the shell and beak. There is no `B` token or `include_beans` option. The same seed now grows a different plant. Keep [603698f6](https://github.com/edisonlee0212/EvoEngine/tree/603698f6a33a4247c3874ab0841eec623a22e991/PythonBinding/soybean) for the original model and labels. Rebuild the extension and regenerate targets together when switching versions.

For predicted words and parameters, see [Interpret a prediction](#interpret-a-prediction).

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

## Interpret a prediction

Use `soybean.interpret` for a new plant or a partial prediction. Supply the bracketed word and the current parameter rows. No seed, day, reference mesh or growth simulation is needed. The 12 letters and their field order are the same as in `generate`. Use `render_prefix` below when you want the triangles of a *specific known plant*.

```python
import numpy as np
import soybean

# One stem and a blade, authored directly in metres and radians.
tokens = np.frombuffer(b"I[L]", dtype=np.uint8)
p = np.zeros((2, 23), dtype=np.float32)
p[0, 5] = 0.18                         # internode tip Y
p[0, 10] = 0.18                        # chord length
p[0, 14:16] = 0.003, 0.002             # start and end radii
p[1, 2] = 0.18                         # blade base Y
p[1, 8:13] = 0.3, 0.4, 0.11, 0.05, 1  # azimuth, pitch, length, width, opening
p[1, 22] = 1                           # ripple scale
mesh = soybean.interpret(tokens, p.ravel())
vertices, triangles = mesh["vertices"], mesh["triangles"]

# Encode training targets once. At inference, supply the network's own [0, 1] output.
targets = soybean.normalize_parameters(tokens, p)
out = soybean.interpret(tokens, targets, normalized=True, points=4096, coarse=True)
```

### Passing CPU tensors

```python
import torch
import soybean

def render_prediction(tokens, predicted):
    # Both tensors must already be contiguous on CPU. Pass one plant at a time.
    out = soybean.interpret(tokens.detach().numpy(), predicted.detach().numpy(),
                            normalized=True, coarse=True, points=4096, mesh=False)
    return torch.from_numpy(out["points"]), torch.from_numpy(out["point_module"])
```

The extension reads the input buffers in place and releases the GIL during meshing and sampling. Keep the inputs unchanged until it returns. The output arrays own or retain the native storage. `torch.from_numpy` shares it even after the dictionary goes away. Moving to or from CUDA, changing dtypes and making a non-contiguous tensor contiguous require separate work. This CPU call has no autograd backward pass. Use it for feedback, targets or evaluation. A loss that needs derivatives with respect to the predicted parameters needs a separate gradient path.

### Flat input contract

- `tokens` is a 1-D array of ASCII codes (`uint8`, `int32` or `int64`) or a string like `"I[L]"`. Brackets are 91 and 93. They save and restore the current parent and consume no parameter row. Map vocabulary indices to ASCII before calling. With no separate parameters, pass complete numeric text in the format produced by `sequence.lstring`.
- `parameters` is native `float32`. For N letters, pass a flat array of N × 23 floats, shape `(N, 23)`, or a packed 1-D array with only each letter's active fields concatenated in order. Padding is ignored. Both arrays must be aligned, C-contiguous NumPy arrays. Wrong dtypes, sizes, unknown symbols and incomplete numeric fields raise an exception.
- For letter `c`, `soybean.parameter_names[c]` gives the ordered fields and `len(...)` gives the packed width. `parameter_bounds[c]` has shape `(width, 2)` with low and high per field. `parameter_discrete[c]` is a boolean rounding mask. These describe the compiled table in [Interpreter.hpp](Interpreter.hpp).
- Raw model units are the default. With `normalized=True`, decode each field as `low + clip(x, 0, 1) * (high - low)`. Round discrete fields to the nearest integer, with ties away from zero. Azimuths can span many turns. `normalize_parameters(tokens, raw)` clips the inverse mapping to [0, 1]. `denormalize_parameters(tokens, z)` decodes it. Both return a new array with the original shape and zeroed padding. They reject nonfinite active fields. Use raw values for exact input precision or values outside these training ranges.

### How the model uses a prediction

Positions are absolute in metres, Y up. A parent identifies topology. Changing a parent does not move the child's coordinates. The interpreter accepts unusual connections such as `L[L]`, multiple roots and open branches, so a training rule loss can score them. Extra closing brackets are ignored and counted. There is no biological validity test.

| Letters | Geometry inputs |
| --- | --- |
| `I` | Endpoints, bend and radii. Consecutive touching internodes on the same axis can share a ring. |
| `A C S` | Bud direction from endpoints, azimuth and radius. Cotyledons and stipules use endpoints, across vector, dimensions and any bow. |
| `P H U` | Endpoints, arch and radii. For a petiole the endpoints take precedence over angles and length. |
| `L` | Base, angles, dimensions, opening, phase, twist, roll, sag, fold, turn, asymmetry, simple flag and ripple. These determine the blade tip. |
| `R D F` | Endpoints and azimuth, plus growth and radii for a raceme, size, arch and radii for a pedicel, or size and opening for a flower. |
| `O` | Endpoints, across vector, half dimensions, bow, taper, relief, growth and beak. |

Other fields describe growth or duplicate measurements, including birth day and the common radius. They stay in the training rows. The interpreter does not simulate aging, enforce connectivity or infer missing organs. Surface order and random point indices can differ from `generate`. Small rounding changes near a geometry cutoff can add or remove tiny faces.

### What comes back

All arrays are C-contiguous. Use `.reshape(-1)` for a flat view. Indices are zero-based. Let V, F and P be vertex, face and returned point counts.

| Key | Dtype and shape | Meaning |
| --- | --- | --- |
| `symbol_codes`, `status` | uint8 [N] | Letters without brackets and flags per row |
| `counts`, `parents` | int32 [N] | Active field counts and parent rows, with -1 for roots |
| `vertices`, `triangles` | float32 [V, 3], int32 [F, 3] | Positions and vertex indices |
| `triangle_module` | int32 [F] | Module row per face |
| `points`, `point_module` | float32 [P, 3], int32 [P] | Area-weighted samples and their module rows |
| `point_triangle` | int32 [P] | Face index per point |

`open_branches` and `unmatched_closes` are integer counts. `points=0` skips sampling by default. Set `sample_seed` to choose a repeatable draw. With no usable area the point arrays are empty. `mesh=False` omits vertices, triangles, triangle_module and point_triangle but still builds the sampling surface. `coarse=True` reduces tessellation.

`status` is a bit mask. Zero means no flag. Bit 1 means a normalized value was clipped. Bit 2 means the row was skipped because an active field was nonfinite or a raw magnitude exceeded 10,000. Bit 4 means the row emitted no faces. Bit 8 means coincident endpoints were separated using the supplied length. Internodes extend up, petioles use their angles and pods extend down. Later rows keep their indices. Negative dimensions use their magnitude and pod taper has a 0.001 minimum. Zero-area faces may exist and receive no samples.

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
