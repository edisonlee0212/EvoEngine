# Python Bindings

[Back to README](../README.md)

`PythonBinding` builds pybind11 modules for automation workflows.

`PyEvoEngine` exposes the general engine API. `PyDigitalAgriculture` also exposes that API and adds sorghum, prefab field, and illumination bindings. Field creation, field measurement, and voxel illumination functions and their result classes are registered only in `PyDigitalAgriculture`. Build it with the DigitalAgriculture and DatasetGeneration runtime packages enabled.

The older `sorghum_field_illumination_estimation.py` workflow still needs its historical coordinate-field and PAR-sensor functions (`InstantiateSorghumField`, `SetPARSensors`, and related result APIs) ported to the current package interfaces before it can run unchanged.

Example scripts live in `PythonBinding`. `PyEcoSysLab` remains disabled while its Python bindings are migrated to runtime packages.

Build and install output is documented in [building.md](building.md). Local render tests that exercise Python capture workflows are documented in [testing.md](testing.md).

## OptiX clouds from Python

Both CUDA-enabled modules expose the same cloud controls as **Ray Tracer Layer**. After starting a
project with a ray tracer layer, read the settings, edit the copy, and apply it to the running layer.
`RunLSystemSorghumProject` starts this layer automatically. For `RunWindowless`, call `PushRayTracerLayer()` first.

```python
import PyDigitalAgriculture as evo

# With the project running:
clouds = evo.GetRayTracerCloudSettings()
clouds.ApplyPreset(evo.CloudFormation.BroadBank)
clouds.enabled = True
clouds.affect_illumination_probes = True
clouds.primary_step_count = 192
clouds.fine_step_scale = 0.15
evo.SetRayTracerCloudSettings(clouds)
```

The next triangle, voxel or PAR measurement uses the applied settings. To compare the same probe
under clear sky, set `clouds.enabled = False`, call the setter again and repeat with the same seed.
`affect_illumination_probes` independently controls the measurement and defaults to false.
For a Python camera capture with the layer's clouds, pass `use_layer_clouds=True` to
`CaptureCurrentSceneCuda`. This option defaults to false. The cloud buffer resolution and
temporal reprojection settings apply to the camera. Probes sample the cloud along their own rays.

`BroadBank` and `Scattered` apply the same five formation fields as the editor. Apply a preset before
individual overrides. The snapshot exposes all 31 cloud settings, including `coverage`, `density`,
`extinction_scale`, `bottom_altitude`, `top_altitude`, and `wind_direction` (an X/Z pair).
The setter uses the engine's range limits and normalizes the wind direction. Call the getter again
to read the effective values. These settings belong to the running layer and should be reapplied in a new run.

The [sorghum field PAR data note](sorghum-field-par-data.md) maps the 2021 ceptometer CSVs to plot positions and lists the measurement dates and calibration caveats.

The [Position-Y PARbar workflow](tau-diurnal-current-engine.md) adds L-system field generation and bar sensor APIs
under `PyDigitalAgriculture`, using the current CUDA measurement implementation and the collaborator's scene layout.

`GetParbarTopFaceSensorResults(handle, 50)` returns each probe's `cultivar`,
`sensor_bar_level`, `column`, `position`, `normal`, and raw RGB `energy` (`x/y/z`).
`ParbarProbeRecord.scalar` has been removed: brightness weighting belongs to Python
post-processing, not the measurement API. The shared
`Scripts/tau_probe_processing.py::legacy_illumination_scalar(record.energy)` reproduces
the earlier float32 RGB weighting for existing plots; it is not a PPFD conversion.
The daily and diagnostic writers retain raw RGB plus this derived `scalar` in CSV.

L-system `.sorghumls` descriptors can set `randomize_initial_leaf_azimuth: false`
and `initial_leaf_azimuth_degrees: 0` to fix the initial main-axis phyllotaxis phase.
Random initialization remains the default. This preserves the random draws used
by other traits; leaf roll and tiller jitter still follow their original distributions.
`PyDigitalAgriculture.GetSorghumLsInitialLeafAzimuths()` returns the actual initial
phase in degrees keyed by plant name, for verifying an experiment after growth.

`PyDigitalAgriculture.GetSorghumLsVegetativeYBounds(include_culm=True)` reads
grown plant geometry and returns a `(min_y, max_y)` pair in world metres for
each plant name. It includes leaves and optionally the culm. Panicle geometry
is excluded. For above-ground height, subtract the plant's world planting-point
Y from `max_y`. A leaf tip below the planting point can lower `min_y`.

For bounded uniform initialization, keep `randomize_initial_leaf_azimuth: true`,
set `initial_leaf_azimuth_degrees` to the arc start, and set
`initial_leaf_azimuth_range_degrees` to its total width (default 360).
The sampled angle is `(start + original_uniform_draw * width) mod 360`.
For example, start 315 and width 90 represent a circular interval centered
on 0 degrees with limits -45 to +45. The start and width are clamped to
0-360 degrees when loaded; random mode with width 0 also produces a fixed angle.

The matched-scene [soybean HDR rerun](soybean-hdr-rerun.md) documents selecting a Scene HDR through
`ConfigureCurrentSceneCudaEnvironmentMapForCapture` while reusing the original plant library and experimental cases.

## Measured BTF materials on L-system sorghum leaves

Grow the field, call `WaitForProjectIdle()`, then assign the material before calling
`EstimatePARSensors`. The asset path resolves under the active project's `Assets`
directory. Both `.btf` and `.cbtf` use the engine's serialized BtfMaterial
format. A `.cbtfgroup` references these assets by handle, so copy their
`.evefilemeta` files with them.

```python
import PyDigitalAgriculture as evo

count = evo.SetSorghumLeafBtf("BTFGroup.cbtfgroup", seed=7101)
plant_materials = evo.GetSorghumLeafBtfState()
evo.EstimatePARSensors(probes, samples=128, bounces=4, seed=18)
evo.ClearSorghumLeafBtf()
```

Each plant has one combined leaf mesh. Groups select one material per plant in
plant-name order from a local seeded generator. All three functions accept an
optional `cultivar` such as `"BTX"` or `"Pawaga"`. The state maps each plant to
its selected material path or `None`. Apply the assignment again after a growth
operation that recreates the leaf entities. The CPU and raster leaf mesh keeps its
ordinary material. OptiX uses the BTF for reflection and the original leaf alpha
for visibility. The existing BTF tables return RGB.

`Scripts/run_tau_diurnal.py --leaf-btf BTFGroup.cbtfgroup` applies the group after
growth and records the plant assignments and asset hashes in the run manifest.
Omit the option to run the ordinary leaf-material baseline. To reproduce the
GPU integration check, set `EVOENGINE_BTF_TEST_PROJECT` to a July PARbar project
file and run `python Scripts/tests/test_sorghum_leaf_btf.py -v`. The test copies
the project and compares synthetic BTFs using the same plants and probe rays.

For matched HDR decoding experiments, set
`btf_base.shared_coordinates.skip_hdr_srgb: true` in a copy of the material
to skip the sRGB curve after the XYZ-to-RGB conversion. Independently, set
`btf_base.divide_rgb_by_256: false` to skip the final RGB division at ray hits.
Omitting both fields selects the original behavior. The material's HDR divisor
and gamma are applied in both experiments.

## Hemisphere directions per illumination sample

`PyDigitalAgriculture.EstimatePARSensors(handle, samples=128, bounces=4,
push_normal_distance=0.001, seed=1, hemisphere_samples=1, hdr_importance_sampling=False)`
accepts a positive direction count and an optional HDR importance-sampling switch.
`RayProperties::hemisphere_samples` controls the same CUDA probe estimator.
The triangle and PARSensorGroup inspectors expose it as Hemisphere directions
per sample. Camera pixel sampling does not use this setting.

Each outer sample draws one surface position, averages M uniform-hemisphere
path contributions `L * cos(theta) / pdf` with `pdf = 1/(2*pi)`, then adds one
direct-sun visibility contribution. Only the hemisphere sum is divided by M.
The final result still averages the outer samples and enabled receiving faces.
The first hemisphere path retains the legacy RNG sequence. Extra directions
use a separate per-position stream, so changing M preserves position and
direct-sun samples. M=1 remains the default. Fixed PARbar probes keep their
position for every outer sample. RGB results remain unconverted in the API.

With a bound HDR scene environment, `hdr_importance_sampling=True` draws half
the directions in expectation from the environment's brightness distribution
and half uniformly from the receiving hemisphere. Each ray uses the combined
density per steradian, evaluated at its direction with the same map rotation
as the lighting lookup. The total number of directions remains M per outer
sample. The switch requires an active environment map with a sampling table.
An HDR that includes the sun supplies its light through the environment lookup.

`Scripts/run_tau_diurnal.py --hemisphere-samples M` records the count in
`run.json`. The old ensemble runner rejects reusing a run with M other than 1
in its default cohort.
