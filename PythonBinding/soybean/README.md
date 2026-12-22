# Developmental soybean training examples

Call `soybean.generate(day, seed)` in a Python worker to get a point cloud and a parameterized L-system word for the same shoot. The C++ model grows the plant in memory. The extension builds independently with the repository's GLM and pybind11 submodules. It needs no editor, private assets, GPU, Vulkan SDK or installed EvoEngine build. See the [repository license](../../LICENSE) for usage terms.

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
$env:PYTHONPATH = "$PWD/build/soybean/python;$env:PYTHONPATH"
```

In a POSIX shell use

```sh
export PYTHONPATH="$PWD/build/soybean/python:$PYTHONPATH"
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

The first command needs a new output directory. Each NPZ contains the arrays, a full text `lstring` such as `I(...)[S(...)][S(...)]I(...)`, and JSON strings for `recipe` and `parameter_names`. Load with `np.load(path, allow_pickle=False)`. The second command times consecutive seeds without file output. Measure again with your training pipeline to account for batching and model costs.

## Read a sample

| Field | Meaning |
| --- | --- |
| `points`, `point_module` | Float32 XYZ positions in metres with Y up and a zero-based module row per point. |
| `word`, `symbols` | The bracketed word and its letters in the same order. Brackets push and restore the current parent. Only letters get rows. |
| `parameters`, `counts` | One float32 row per letter. Keep the first `counts[i]` entries. Remaining zeros are padding. The names for row i are `soybean.parameter_names[s["symbols"][i]]`. |
| `parents`, `ids` | Parent row, with -1 for the root, and organ identifiers. Use IDs across ages of the same seed because rows shift. The current tip is named after its supporting internode. |
| `mesh=True` | Adds `vertices`, `triangles`, `triangle_module` and `point_triangle`. They include faces for internal seeds. `triangle_module[point_triangle]` equals `point_module`. |

All modules begin with birth day, base XYZ, tip XYZ and the legacy representative radius. Radius zero means this field was omitted by the original model. Extra fields contain the shape parameters. Angles use radians. The blade's radius is half its planned width. The turn and asymmetry fields give the signed coefficients used in its surface equations.

| Symbols | Organs and selected additional fields |
| --- | --- |
| I, A | Internode and terminal bud. Axis, rank, chord length, bend and radii. |
| C, S | Cotyledon and stipule. Orientation, width and thickness. |
| P, H, U, L | Petiole, rachis, pulvinus and individual blade. Stalk arches, length, width, opening, sag, twist, roll, fold and senescence. |
| R, D, F | Raceme, pedicel with sepals and flower. Insertion, slot, retention and flower opening. |
| O, B | Pod with beak and individual bean. Wall shape, seed count, fill and drying. |

## Tune the generator

- Use model days 2.5 through 125, including fractional days. Try 10 for early leaves, 37.7 for flowers, 63 for pods, 88 for seed fill and 123 for leaf loss.
- `seed` ranges from 0 through 1,000,000. Seed 251 uses the fitted DN251 example. Other seeds change shape and reproductive outcomes within the same growth rules. Keep the seed fixed for a time series. Split train and test by plant seed to avoid leakage across ages.
- `sample_seed` changes only point sampling. Sampling weights triangles by area and skips bean surfaces unless `include_beans=True`. The targets still include the beans. Tiny or hidden organs may have no points. This is a full synthetic surface sample with no scanner occlusion or measurement noise.
- The fitted controls are `axis_scale=0.975`, `petiole_scale=1.09`, `blade_scale=1.12` and `lift=-0.225` radians. The default mesh follows the measurement model. `coarse=True` reduces triangles on stalks and small organs while preserving the module labels and blade grid.
- Edit [Model.hpp](Model.hpp) to change formation times or rules. `grow` advances the main and lateral axes. `foliage` and `lamina` develop and shed leaves. `raceme` generates flowers, pods and seeds. Rebuild after edits.

The word describes active shoot organs at the requested day. It omits shed organs, roots, surface hairs and materials. It is a derived state. The growth rules live in C++, and the API does not interpret arbitrary predicted words. Keep time, seed, settings and code revision to reproduce a sample. The single fitted example does not establish population variability or predictive accuracy.
