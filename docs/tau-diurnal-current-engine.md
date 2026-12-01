# Position-Y PARbar workflow in the current engine

This ports the field layout and sensor placement from the collaborator's
`tau_seasonal_agreement_handoff` into `PyDigitalAgriculture`. It uses the current
checkout's `CudaModule::EstimateIlluminationRayTracing` with `PARSensorGroup` probes. No historical
ray-generation, hemispherical integration, or material shader implementation is copied.

The current glTF material compatibility path retains legacy scalar roughness/metallic
factors and binds base-color, normal and AO maps. Separate grayscale roughness and
metallic images are not automatically packed into glTF's shared G/B texture slot.
Current L-system material generation also retains its existing material handling.
Thus importing the same assets does not promise identical shading to the old fork.

## Setup

Build with DigitalAgriculture, DatasetGeneration, LSystem, CUDA and
`PythonBinding-PyDigitalAgriculture` enabled. Import the handoff into the resource project:

```powershell
python Scripts/install_tau_scene_assets.py --bundle D:/path/to/tau_seasonal_agreement_handoff
cmake --build out/build/vs2026-x64 --config RelWithDebInfo --target PyDigitalAgriculture --parallel 8
cmake --install out/build/vs2026-x64 --config RelWithDebInfo
```

The importer preserves source scene asset handles and refuses to overwrite differing real
assets. Missing files and Git LFS pointer stubs are replaced. It also derives the supported
PARbar scene described below (requires NumPy). The imported files live
in the `Resources/DigitalAgricultureProject` submodule; retain these resource changes
alongside the engine changes. Leaf/stem textures referenced by the descriptors must
already be available in that resource project: the original handoff omits them.
The runner checks that the albedo, normal and roughness maps resolve before measuring.
It also waits for L-system mesh publication after GPU uploads, then checks that every
plant's rendered triangle count equals its generated geometry snapshot. Merely having
a CPU geometry snapshot does not mean that the plant is present in the ray-traced scene.

### Raised top-bar supports

The runner loads `ManualAssets/Scenes/Sorghum_PositionY_PARBAR45_Supported.evescene`.
`fit_tau_parbar_supports.py` derives it from the two unmodified imported scenes. It
recovers each top bar's upward displacement relative to the original 4x10 model,
after accounting for the Position-Y rig's scale and placement. For BTX the rise is
0.794059 m; for Pawaga it is 0.637988 m.

The uppermost pole segment, its upper coupler and the solar panel are raised
in each rig. The pole segment is extended upward with its bottom and diameter fixed;
the panel and upper coupler are translated by the bar's rise. This preserves their
original vertical offsets relative to the bar without stretching the solar panel.
Each complete rig is then rotated 180 degrees about world Y around the horizontal
midpoint of its top and bottom bar centers. With +X north, this puts low, middle,
top in south-to-north order, as required by the field protocol. Bar heights,
within-rig distances, upward faces and the undirected 45-degree bar axis are preserved.
Plants and ground are not rotated. The source scenes and shared mesh assets remain intact. Rebuilding the
derived scene is deterministic and retains its separate asset handle.

For an existing installation, generate the scene without importing assets again:

```powershell
python Scripts/fit_tau_parbar_supports.py
```

The importer also performs this step and writes a separate support-fit report next
to its import manifest. Being above the canopy does not imply zero instrument
self-shading: the retained pole and panel can still occlude the reference bar.
Low and top heights are retained by agreement. Both middle bar sampling faces are
set to world Y=0.8 m (relative to the scene's nominal ground plane, not a pointwise
terrain clearance). This is a fixed user-selected setting, not a measured field
height, and does not vary with seed. The existing middle poles reach about 0.97 m
and support the raised bars without extension. Middle XZ positions, bar geometry
and sampling spans are retained.
The protocol and PPT give no numerical pole/bar spacing. Existing spacing is retained
as a scene assumption, not a measured field dimension. PPT slide 13 describes the
three sampling levels as well below, just below the top of, and above the canopy.
No illumination results have yet been rerun for this corrected scene.

### No-panicle preview

The `BTX623_20210726_v6_no_panicle.sorghumls` and
`Pawaga_20210726_v8_no_panicle.sorghumls` descriptor variants add only
`enable_panicle: false` to the fixed base descriptors. They have separate asset
handles, preserving the original descriptors. The preview uses seed 7101 and
the supported scene with middle bars at Y=0.8 m. It renders the field without
running the daily illumination sweep. The runner's original descriptor defaults
remain unchanged; select these variants explicitly with `--btx-descriptor` and
`--pawaga-descriptor` when a no-panicle measurement is wanted.

### Ground coverage correction

The inherited ground mesh was about 24 × 24 m but offset toward negative Z; its
positive-Z edge reached only about 4.5 m while the full field extends to Z=12 m.
Consequently, 96 of the 204 planting points were outside its rectangular footprint.
Resource loading checks alone did not detect this.

Confirmed by rendering the collaborator's separate compiled fork at commit
`a58976c5574a26510487bb651234494b0b03b7d7` with its own binding and original full-field
setup: 96/204 actual plant roots are outside the original terrain footprint.
Both scene and terrain asset hashes match the shipped handoff. The same-view image,
plant coordinates and binary provenance are in `out/tau_fork_repro/mary_ground_check`.
No presentation ground extension or soil correction was used in that capture.
The fork saved the image and coordinate/provenance files successfully, then hit an
access violation during `Terminate` (process exit 1, recorded in capture metadata
and `out/tau_fork_repro/mary_ground_capture.log`). No fork shutdown fix was attempted.

After creating the plants, call `EnsureIlluminationSoilContext` **before**
`ConformSorghumLsPlantsToGroundMesh`. It recenters the existing terrain beneath the
field in the terrain's local XZ plane, preserving terrain relief, orientation, scale
and texture density. It requires room for a 3 m margin around the field bounds and
returns false if the ground is too small. Plant XZ coordinates and PARbar transforms
stay fixed; root Y coordinates are then sampled from the corrected terrain location.

`ValidateIlluminationContext` now checks both plant roots and published canopy mesh
bounds against the footprint of this rectangular ground asset. Conforming uncovered
plants fails instead of silently clamping them to an edge sample. Run it again after
growth. `GetIlluminationGroundState` reports terrain corners, outside-root count and
minimum field margin; the runner saves states before and after fitting in `run.json`.

This is a runtime scene correction; the original handoff asset remains intact.
Existing measurement results predate this correction. The user deferred rerunning
illumination, so their numbers must not be presented as measurements of the corrected
ground configuration.

Scene-only verification used `C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe`
with `-X faulthandler out/tau_current/capture_field.py` (exit 0). It verified original
coverage rejection, 96-to-0 outside roots, repeated fitting within 1e-5 m, unchanged
plant XZ/geometry statistics and PARbar probe layout. The grown canopy bounds have a
minimum ground-edge margin of 3.044246 m. Corrected screenshots and metadata are in
`out/tau_current/field_photos_s7101_soil_fixed`. The binding build and three focused
Python tests passed. Installation via `cmake --install out/build/vs2026-x64 --config RelWithDebInfo`
returned 0 (log: `out/tau_current/ground_fix_install.log`). No illumination sweep was rerun.

## One complete valid-window run

Use Python 3.12 matching the built `.pyd`, from the repository root:

```powershell
python Scripts/run_tau_diurnal.py --seed 7101 --output out/tau_current/july26_s7101
```

Defaults are the installed binding at `out/install/vs2026-x64/python`, the
`test_lsystem_sorghum.eveproj` resource project, the Position-Y scene, and July 26
BTx623 v6/Pawaga v8 descriptors. Use `--module-dir`, `--project`, `--sun-csv`,
`--btx-descriptor`, and `--pawaga-descriptor` to override them. The descriptor
filenames resolve under `Assets/ManualAssets/Descriptors/TauSeasonal`.

### Current experiment: fixed base descriptors

For all three dates (July 26, August 22, September 21), use the same default pair:
`BTX623_20210726_v6.sorghumls` and `Pawaga_20210726_v8.sorghumls`.
Change only `--sun-csv` and the output directory when selecting a date; keep the
same seed when comparing dates for the same generated stand. Each run generates
its stand once and keeps it fixed throughout the day. Random differences among
plants and seeds remain; no time-dependent leaf-width or VPD adjustments are applied.
The chosen descriptor paths and `descriptor_schedule: fixed_for_day` are recorded
in `run.json`.

The run uses 17 rows × 12 plants (96 BTx623, 108 Pawaga), row spacing 1 m and
plant spacing 0.3 m. It generates one stand for the whole solar sweep, with leaf
mesh subdivisions 0.02 m / 4, 50 probes on each of six bars, 128 samples per probe,
4 bounces, and 0.001 m normal offset. July's complete **valid window** is 08:15–14:15
MST at 15-minute intervals (25 times), not a 24-hour simulation. The solar table
comes unchanged from the handoff; valid means elevation >30° and azimuth <245°.
The engine skydome defaults are retained; the sun orientation is updated each time.

Outputs:

- `tau.csv`: full-precision top/bottom means, bottom coefficient of variation and
  `tau = mean(bottom probes) / mean(top probes)` for each genotype and time.
- `probes.csv`: all per-probe readings and positions, including middle bars (7,500 rows for the 25-time July day). New runs also retain raw RGB as `energy_r`, `energy_g`, `energy_b`, alongside `scalar`.
- `plants.json`: actual plant names, positions, genotype, seeds and generation checks.
  Includes pending publication counts and generated/rendered triangle counts.
- `run.json`: binding hash/path, input hashes, settings, checked sensor geometry,
  completion status, counts and elapsed time.

The scalar is RGB luminance of the engine's illumination result. It is not an
absolute calibration to photon PAR units. Tau is dimensionless. Numerical equality
to the collaborator's fork is not a migration criterion, because the current
measurement implementation includes subsequent changes.

All three solar tables are included. The imported August width-level descriptors
remain available as reference assets; they are unused by the current base-descriptor
experiment. August results from this fixed-canopy experiment must be identified
separately from the collaborator's original VPD-adjusted August results.

## Python interface

The new functions are registered only in `PyDigitalAgriculture`, when LSystem and
CUDA are enabled:

- Project: `RunLSystemSorghumProject`, `WaitForProjectIdle`.
- Field: `ConfigureSorghumLsPlantingGrid`, `InstantiateSorghumLsPlantsFromPlantingMarkers`,
  `ConformSorghumLsPlantsToGroundMesh`, `SetSorghumLsGenotypeDescriptors`,
  `ConfigureSorghumLsLeafMeshQuality`, `GrowSorghumLsPlantsToAdulthood`, `GetSorghumLsFieldState`.
- Context: `EnsureIlluminationSoilContext`, `ValidateIlluminationContext`,
  `GetIlluminationGroundState`, `SetSunDirection`, `ConfigureRayTracerSkydome`.
- Sensors: `CreateParbarTopFaceSensorGroup`, `EstimatePARSensors`,
  `GetParbarTopFaceSensorResults`, `ParbarProbeRecord`.

`ConfigureRayTracerSkydome` forwards to the current CUDA lighting configuration.
`EstimatePARSensors` calls the current CUDA service from the binding that owns the
ray-tracing layer, avoiding a separate static CUDA instance inside the runtime package.
`WaitForProjectIdle` drains pending L-system publications as well as asset/GPU uploads.
Probe placement is computed from scene meshes and checked against the collaborator's
verified bar centers and spans after applying the explicit north-order rotation
and 0.8 m middle-height adjustment to the reference. The original `measured_bars.json` is preserved. Probes are not
hardcoded as disconnected points.

Focused CPU checks:

```powershell
python -m unittest discover -s Scripts/tests -p test_tau_diurnal.py -v
```

## Historical verified run (2026-10-21, before ground coverage correction)

The installed current-engine binding completed seed 7101 for all 25 July 26 valid
times, with exit code 0 and clean runtime-package unloading:

```powershell
& 'C:\Users\sdjkl\miniconda3\envs\evoengine\python.exe' -X faulthandler Scripts/run_tau_diurnal.py --seed 7101 --output out/tau_current/july26_s7101_final
```

Loaded module: `D:/Sorghum-Vulkan/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.
The run contains 204 plants, 8,206,780 published plant mesh triangles, 300 probes,
and 7,500 readings. Every plant has zero pending publications and matching snapshot /
rendered triangle counts. Independently recomputing all summary values from probe
rows gives a maximum difference of 2.23e-16. All recorded input/binary hashes match.
The three focused Python tests also pass.

| Time (MST) | BTx623 tau | Pawaga tau |
| --- | ---: | ---: |
| 08:15 | 0.157873 | 0.222377 |
| 12:00 | 0.221949 | 0.413483 |
| 14:15 | 0.271539 | 0.486123 |

Final data, validation record and PNG/PDF curves are under
`out/tau_current/july26_s7101_final`. The log is
`out/tau_current/july26_s7101_final.log`. Earlier diagnostic folders are not the
accepted output; `july26_s7101_current/run.json` is explicitly marked invalid.

The current editor, launcher, agriculture application and core binding were built
successfully. After the final LSystem/binding rebuild, all enabled applications and
runtime payloads were installed successfully (exit 0) using:

```powershell
cmake --install out/build/vs2026-x64 --config RelWithDebInfo
```

Installed applications are `EvoEngineEditor.exe`, `EvoEngineLauncher.exe` and
`DigitalAgricultureApp.exe` under `D:/Sorghum-Vulkan/out/install/vs2026-x64/bin`.
The integration test used the Python executable shown above; GUI interaction was
not part of this test. Build/install logs are in `out/tau_fork_repro/current_field_*.log`.
# July/September no-panicle ensemble

## Extension to 1000 seeds and September panicles (2026-10-23)

The completed campaign is `out/tau_current/tau_1000_campaign`. Its two sequential
conditions are July/September without panicles, followed by September with
panicles. Each condition has a 1000-seed cap (7101–8100); the two-date condition
uses a joint stability check, while the September panicle condition stops
independently. Both retain the previously agreed 30-seed minimum, 10-seed
checkpoints, strict 0.01 threshold for every pointwise quantile and three
consecutive passing checks. All other scene, leaf mesh and illumination settings
remain fixed. The with-panicle condition selects the original July base
descriptors, whose default `enable_panicle` is true.

The first condition copies and validates the prior 100 completed paired seeds
before generating seed 7201 onward. The original 100-seed directory is preserved.
Reuse requires matching descriptors, settings, inputs, daily runner and runtime
hashes. The new ensemble controller itself is allowed to differ. Paired plant
states are compared for each seed. Results and figures are refreshed every 10
seeds; a completed `validation.json` is written only on successful completion.

```powershell
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/run_tau_ensemble.py --max-seeds 1000 --project out/tau_current/ensemble_project_minimal/test_lsystem_sorghum.eveproj --reuse out/tau_current/july_september_no_panicle --output out/tau_current/tau_1000_campaign/july_september_no_panicle
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/run_tau_ensemble.py --max-seeds 1000 --dates 2021-09-21 --panicles --project out/tau_current/ensemble_project_minimal/test_lsystem_sorghum.eveproj --output out/tau_current/tau_1000_campaign/september_with_panicle
```

The saved `run_campaign.ps1` executes these in order, stops on an error and records
its live state in `campaign.json`. Each daily subprocess has a 1800-second timeout;
failures are retained and are not automatically retried. Each condition has its
own raw run directories, command log, ensemble manifest, checkpoints, seed table,
quantiles, field-minute copy and figures. Current progress is in `ensemble.json`;
the legacy field `completed_pairs` means seeds completed across all selected dates,
including the single-date condition. `completed_day_runs` is the actual day count.

Twelve focused tests passed. No engine source changes or new engine build were
needed for this controller extension. `cmake --install out/build/vs2026-x64
--config RelWithDebInfo` succeeded; the installed binding and recorded runtime
DLL hashes still match the original experiment. The Python executable is
`C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe`, loading
`out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.

### Material Passport

- Origin Skill / Mode: experiment-agent / run.
- Origin Date: 2026-10-23.
- Verification Status: ANALYZED; campaign complete and September comparison independently checked.
- Version Label: tau_1000_campaign_v1.

### Completed campaign and September comparison

The user-selected final presentation (2026-10-24) is July 26 without panicles and
September 21 with panicles, each using its completed 270-seed ensemble. Separate
two-genotype figures are in `out/tau_current/tau_1000_campaign/final_results`:
`july26_no_panicles` and `september21_with_panicles`, each in PNG, PDF and SVG.
The folder also contains the selected quantiles, field-minute tables, input hashes
in `selection.json`, and `plot_final.py` for figure-only regeneration. The same
axis limits, colors, screening and pointwise intervals are used in both figures.
The September no-panicle outputs remain as a comparison condition. This selection
does not change the fixed July base descriptors or introduce seasonal growth.
Final figures and exported field-minute tables now use the intersection of the
real and simulated valid time windows: July 08:15–14:15 (361 real minutes per
genotype) and September 09:00–15:30 (391 minutes per genotype). The native one-minute
real cadence and 15-minute simulation cadence are retained; there is no value
interpolation or reduction of real measurements to the simulation sampling grid.
Both current valid windows are contiguous, checked by the plotting script. The
source measurement tables remain unchanged; `final_results/selection.json` records
the original and selected counts and common endpoints.
At the user's request, the final figures now shade the pointwise minimum–maximum
range across all 270 seeds, retaining the median curve. The final exported
quantile tables include `minimum` and `maximum` alongside the original quantiles;
both figures use the same expanded y limits to avoid clipping extrema. Titles,
legends and axis labels are retained, while sample-count annotations and footer
prose are omitted. This is a plotting change: the completed experiments stopped
using 2.5%/50%/97.5% quantile stability, and min/max stability was not tested.

Both conditions stopped at 270 seeds after passing the 250, 260 and 270 seed
checks. The paired-date no-panicle condition completed 540 day runs in 13,222.594
seconds (including reuse of the original 200 runs); the September panicle condition
completed 270 day runs in 14,601.734 seconds. The campaign ended on 2026-10-23 at
21:59 EDT. Final maximum checkpoint changes were 0.007031 without panicles and
0.008167 with panicles. These satisfy the specified empirical stability rule.

`september_panicle_comparison/compare.py` reconstructs both September seed tables
from 540 daily tau files, checks low/top ratios, recomputes the 54 quantile groups
per condition, and compares identical seed IDs 7101–7370. All exported plant
names, genotypes, seeds, positions and leaf counts agree between conditions;
this does not establish identical full leaf/stem geometry. The real-minute tables
are identical. Outputs include an overlaid PNG/PDF/SVG, `summary.csv`,
`time_quantiles_comparison.csv`, `paired_seed_differences.csv` and
`comparison_validation.json` with source hashes. The comparison script exited 0
and the overlaid figure was visually checked on 2026-10-24.

For BTx623, the mean of the 27 timepoint medians changes from 0.241961 without
panicles to 0.236212 with panicles (-2.38%); for Pawaga, 0.242746 to 0.235755
(-2.88%). These are equal-weight summaries of sampled times, not integrated daily
transmittances. Median tau decreases at all 27 times for both genotypes. Average
pointwise interval widths decrease by 2.27% and 2.31%, respectively. The largest
median decreases occur at 14:00: 0.011255 for BTx623 and 0.014404 for Pawaga.

## July 12:30 fixed-stand sampling diagnosis (2026-10-28)

Selected July no-panicle stands by BTx623 tau: minimum seed 7212 (0.109813),
nearest-median seed 7127 (0.359377), maximum seed 7155 (0.704053). The experiment
uses the same installed binding, SDK/package DLLs and scene/descriptor hashes as
the archived campaign, and the same 204-plant layout, ground, 300 probes and sun
angles. Exported plant states match the archived runs exactly and remain unchanged
through all measurements and captures. Repeating the original 128-sample ray seed
18 reproduces both genotypes' archived tau exactly for all three stands.

`Scripts/diagnose_tau_sampling.py` runs 128, 512 and 2048 samples with ray seeds
1001–1010, retaining four bounces and the 0.001 m offset. Each stand is grown once
and held in memory throughout the 30 repetitions and baseline measurement. Three
matching CUDA views show the low-bar surroundings, the view along the solar
direction and the sky seen just above the low-bar center. Camera images are
qualitative views, not hemispherical gap-fraction measurements.

| BTx623 stand | 128-sample repeat mean | 512-sample repeat mean | 2048-sample repeat mean | 2048 repeat min–max |
|---|---:|---:|---:|---:|
| Low: 7212 | 0.112090 | 0.112332 | 0.112490 | 0.111646–0.114091 |
| Middle: 7127 | 0.358457 | 0.358275 | 0.358435 | 0.356035–0.360432 |
| High: 7155 | 0.693416 | 0.697492 | 0.698966 | 0.695887–0.702143 |

At 2048 samples the high-minus-low mean difference is 0.586477, versus a maximum
within-stand repeat SD of 0.002253 and repeat range of 0.006256. The largest mean
change from 128 to 2048 samples is 0.005550. This supports plant-configuration
dependent light paths as the dominant source of the selected low/high separation,
rather than ray-sampling variability. It is not a population variance decomposition
and does not establish that the descriptor variability matches the real field.

At 2048 samples, 0/50, 16/50 and 45/50 low-bar points respectively have mean
normalized readings above 0.5 (each point divided by its run's mean top reading).
The low stand's point means span 0.066–0.158; the high stand is bright over most
of the bar. Upward views show the solar region obscured by leaves in the low
stand and an opening in the high stand. This is consistent with local canopy
occlusion; the contribution of individual organs or direct/diffuse light was
not separately measured.

Outputs: `out/tau_current/july1230_sampling_diagnostic`, including per-stand
`measurements.csv`, `probes.csv`, `plants.json`, `run.json`, three PNG captures,
combined summaries, comparison images and `validation.json`. All 93 measurements
and 27,900 probe rows were checked; tau was independently reconstructed from the
probe values. All three worker processes and the analysis script exited 0.

Commands used (with the corresponding label/seed/output for each stand):

```powershell
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/diagnose_tau_sampling.py --seed 7212 --label low --output out/tau_current/july1230_sampling_diagnostic/low_s7212
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' out/tau_current/july1230_sampling_diagnostic/analyze.py
cmake --install out/build/vs2026-x64 --config RelWithDebInfo
```

The existing verified binary was deliberately reused; no engine source changed.
Executable: `C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe`; binding:
`out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.
Python syntax validation and 12 existing focused tests passed. Installation logs
are in the diagnosis directory.

### Material Passport

- Origin Skill / Mode: experiment-agent / run and validate.
- Origin Date: 2026-10-28.
- Verification Status: VERIFIED for archived baseline reproduction; ANALYZED for sampling diagnosis.
- Version Label: july1230_sampling_diagnostic_v1.

## Original 100-seed experiment results

Run the corrected field for 2021-07-26 and 2021-09-21 with matched plant seeds,
fixed July base descriptors with `enable_panicle: false`, 128 samples and 4 bounces:

```powershell
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/run_tau_ensemble.py --project out/tau_current/ensemble_project_minimal/test_lsystem_sorghum.eveproj --output out/tau_current/july_september_no_panicle
```

This creates a new output directory and preserves each day's raw probes, per-time
tau, plant state, manifest and process log. Seeds start at 7101 and stop at 7200
at the latest. Each seed is generated separately for both dates with the same
descriptor and layout settings. Solar tables retain their 15-minute sampling.

The isolated project copies the current project file, all `Assets/ManualAssets`
files and the referenced `Assets/GeneratedAssets/Materials` leaf/stem textures,
including their metadata sidecars, with byte-identical SHA-256 verification
in `asset_snapshot.json`. These contain the imported scene dependencies and the
current corrected scene and descriptors. It avoids scanning unrelated generated
soybean assets at each startup. The initial attempt against the full project was
stopped during asset scanning, before producing any measurement; its log is kept
under `out/tau_current/july_september_no_panicle_100` and is excluded from analysis.
An intermediate isolated attempt (`july_september_no_panicle_100_isolated`) was
rejected by the pre-measurement texture completeness check; it is also excluded.
The completed snapshot contains 197 verified files.

At every 10 seeds, calculate linear 2.5%, 50%, and 97.5% sample quantiles at every
date/genotype/time. Starting at 30 seeds, compare against the preceding checkpoint
(30 vs 20, 40 vs 30, etc.). A check passes only when every absolute change is
strictly below 0.01 tau. Stop after three consecutive passing checks (earliest 50
seeds); otherwise run all 100. This is an empirical stability rule, not proof of
distributional convergence or a confidence interval for the mean. The stopping
criterion does not use agreement with the field data.

`ensemble.json` records input hashes, commands, completed seed pairs and all
checks. `quantiles_nNNN.csv` preserves checkpoints; `simulation_seed_values.csv`
and `simulation_time_quantiles.csv` contain the final ensemble and pointwise band.
The comparison figure reuses `out/tau_fork_repro/diurnal_comparison/field_minutes_screening.csv`
without changing screening, normalization, smoothing, or scaling. A copy of the
selected valid real minutes is saved with the outputs. Plotting connects the
simulation samples for display; it does not create measurements between them.

## Completed ensemble: 2026-10-23

### Material Passport

- Origin Skill / Mode: experiment-agent / run.
- Origin Date: 2026-10-23.
- Verification Status: ANALYZED; execution, output consistency and quantile recomputation checked.
- Version Label: july_september_no_panicle_v1.

The command above completed with exit code 0 in 7,932 seconds (2 h 12 min 12 s).
It ran all 100 matched seeds (7101–7200): 200 complete daily runs, 10,400 genotype/time
tau values, and 1,560,000 individual probe records. The final comparison uses the
same 1,558 screened genotype/minute field observations as the previous processing
for these two dates. The independently reconstructed quantiles match the saved
outputs. All paired plant-state exports are identical across the two dates;
runtime and input hashes are consistent across all runs. Every field has 204
plants, loaded leaf/stem textures, covered planting points and middle probes at
0.8 m. See `out/tau_current/july_september_no_panicle/validation.json`.

**The run stopped at the 100-seed cap, not because the band met the stability rule.**
None of the eight checks passed. The last check (100 vs 90 seeds) has maximum
changes of 0.029712 for the lower endpoint, 0.010313 for the median and 0.019413
for the upper endpoint. The worst last-check change is July BTx623 at 13:00,
lower endpoint. These results are an empirical 100-stand distribution; they do
not establish convergence or physical validity of the model.

| Seeds | Maximum absolute change in tau | Pass (<0.01 everywhere) |
|---|---:|---|
| 30 | 0.059502 | No |
| 40 | 0.054230 | No |
| 50 | 0.053542 | No |
| 60 | 0.028237 | No |
| 70 | 0.039483 | No |
| 80 | 0.029471 | No |
| 90 | 0.029865 | No |
| 100 | 0.029712 | No |

Final artifacts in `out/tau_current/july_september_no_panicle/`:

- `diurnal_comparison.png`, `.pdf`, `.svg`: two dates by two genotypes; minute field
  curves, seed medians and pointwise 2.5–97.5% bands. Visually inspected.
- `simulation_seed_values.csv`: individual seed/date/time/genotype tau.
- `simulation_time_quantiles.csv`: 104 time/genotype groups, each with 100 seeds.
- `field_minutes_used.csv`: unchanged selected real minute observations.
- `convergence_history.csv`, `convergence.png`: all recorded checkpoint changes.
- `ensemble.json`, `validation.json`, `verification.log`: provenance and checks.
- `runs/<date>/s<seed>/`: raw `probes.csv`, `tau.csv`, `plants.json`, `run.json`.

The earlier `preview_n010/` figure is explicitly an interim 10-seed check.
Use the root-level comparison figure for the final result.

Validation command (exit 0):

```powershell
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' out/tau_current/verify_tau_ensemble.py
```

Ten focused tests passed with `python -m unittest discover -s Scripts/tests -p 'test_tau*.py'`.
Before this batch, the current runtime was built and all configured applications
installed successfully (both commands exit 0):

```powershell
cmake --build out/build/vs2026-x64 --config RelWithDebInfo --target PyDigitalAgriculture --parallel 1 -- /p:BuildProjectReferences=false /p:TrackFileAccess=false /nr:false
cmake --install out/build/vs2026-x64 --config RelWithDebInfo
```

Executable used: `C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe`.
Binding used: `D:/Sorghum-Vulkan/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.
Build/install logs: `out/tau_current/ensemble_build.log` and `ensemble_install.log`.

## Descriptor dispersion sensitivity (2026-10-28)

This diagnostic tests whether reducing the existing L-system descriptor dispersion
narrows the July 26 12:30 transmittance distribution. It does not change production
descriptors, the field layout, sun, PARbars, materials or the CUDA integrator.
The separate output root is `out/tau_current/july1230_variance_diagnostic/`.

### Generator audit

The measured plants use `SorghumLSDescriptor` and `SorghumGrowthModel`, rather than
the separate DigitalAgriculture `SorghumGenerator` class. Each base no-panicle
descriptor explicitly contains 26 distributions with nonzero standard deviations.
`SampleDistribution` and `SamplePlotted` in `LSystemRuleHelpers.hpp` use normal
distributions; `deviation` means standard deviation, not variance. Plotted values
are the interpolation of `min_value` and `max_value` using the rank-dependent
curve, not simply the stored `max_value`.

Representative nominal input distributions, before organ-specific clamps,
flag-leaf scaling, tiller scaling and basal-internode adjustments:

| Parameter | BTx623 | Pawaga |
|---|---|---|
| Blade length | Mean 27.6–92 cm by rank; SD 10 cm | Mean 27.6–92 cm; SD 9.5 cm |
| Maximum blade width | Mean 2.21–9.7 cm; SD 0.9 cm | Mean 1.94–8.5 cm; SD 0.765 cm |
| Basal internode length (rank fraction 0) | Mean 1.06 cm; SD 1.71 cm | Mean 1.035 cm; SD 1.54 cm |
| Upper internode length (rank fraction 1) | Mean 7.875 cm; SD 6.108 cm | Mean 7.689 cm; SD 5.5 cm |
| Upper leaf-sheath length (rank fraction 1) | Mean 19.05 cm; SD 11.19 cm | Mean 14.89 cm; SD 15.27 cm |
| Leaf roll offset about the culm | SD 11.92–16 degrees | SD 11.92–16 degrees |
| Main-culm lean | Mean 6.8 degrees; SD 4 degrees | Same |
| Main phytomer count | Mean 14; SD 1, rounded | Same |
| Tiller count | Mean 2.25; SD 0.5, rounded and clamped to 1–3 | Mean 2; SD 0.5, same limits |

Some length dispersions are large relative to their means. This is a source-code
and configuration finding, not a claim that they exceed measured biological
variation. The actual trait distributions have not been calibrated here.
`parameter_profiles.csv` and `parameter_summary.csv` evaluate all 26 explicitly
nonzero distributions per genotype. Rank profiles describe nominal inputs, not
exported final organ dimensions.

The code also retains randomness outside descriptor deviations:

- `SorghumGrowthModel::Initialize` chooses a uniform 0–360 degree main-axis
  phyllotaxis phase per plant.
- Leaf rules sample twist amplitude uniformly between 0 and the configured
  maximum (currently 30 degrees, whose descriptor deviation is zero), along with
  random twist phase and frequency.
- Static wind azimuth, leaf waviness phases/amplitude jitter, atlas variant and
  small tint variation remain seed dependent.

Reducing descriptor SD therefore does not eliminate all plant randomness.
Also, positive-length clamping and integer count rounding can change realized
trait means when SD changes, despite unchanged descriptor means. For example,
the nominal expected rounded/clamped BTx623 tiller count is approximately 2.242,
2.157 and 2.023 for SD scales 1, 0.5 and 0.25 respectively (normal-distribution
calculation, not a measured plant statistic).

### Controlled experiment

- Thirty predetermined field seeds: 7101 through 7362 inclusive, step 9. These
  were selected before observing sensitivity results, independently of tau.
- Each seed uses SD scales 1, 0.5 and 0.25 for both genotypes; input variance
  scales are 1, 0.25 and 0.0625. Only explicitly serialized `deviation` scalars or
  their plotted min/max values change. All means and curve shapes stay unchanged.
- A complete private copy of the archived minimal project keeps the production
  assets and previous experiment inputs unchanged. Omitted fields retain inline
  defaults, including unused panicle distributions; panicles remain disabled.
- 204 plants, identical plant-name/seed/position assignments, six bars with 50
  probes each, original soil, July 26 12:30 sun, 2048 samples, four bounces,
  push distance 0.001 m and ray seed 18 for every primary measurement.
- Each original-parameter stand first repeats 128 samples/ray seed 18 and checks
  both genotypes against the archived result, then measures at 2048 samples.
- Every condition uses a fresh process. The initial attempt to replace multiple
  canopies in one process exhausted CUDA memory; its partial results remain in
  `attempt_shared_process/` and are excluded from analysis.
- The range comparison always uses the same 30 field seeds per condition, not
  30 treated stands against all 270 original stands. Report full min–max width,
  SD, median/mean and central 95% width together.

Same field seeds do not guarantee identical leaf orientations after a parameter
change: rounded phytomer counts can change the random-number consumption sequence.
Consecutive field-seed assignments also reuse overlapping individual plant seeds.
This is a descriptive sensitivity test, not an independent-sample inferential
test or an organ-by-organ variance decomposition. One time/date does not establish
the behavior of the full diurnal or seasonal band.

Commands (preparation uses the base Python's installed `ruamel.yaml`; measurement
and analysis use the existing `evoengine` environment):

```powershell
python Scripts/diagnose_tau_variance.py prepare
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/diagnose_tau_variance.py run
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/analyze_tau_variance.py
```

Material Passport: local source and descriptor audit ANALYZED; numerical reproduction
and output integrity VERIFIED. The following sensitivity interpretation is descriptive,
limited to the specified date/time, descriptors and 30 field seeds.



### Completed results

All 90 primary measurements completed successfully. All 30 additional original-parameter
128-sample baselines reproduced both archived genotype tau values exactly (maximum error 0).
All 36,000 probe rows were reconciled with the ratio-of-panel-means summaries.
Production input hashes, private project input hashes and worker script hashes matched.

| Genotype | Descriptor SD scale | Mean tau | Median tau | Tau SD | Full range | Range width |
|---|---:|---:|---:|---:|---|---:|
| BTX | 1 | 0.4128 | 0.3906 | 0.1307 | 0.2207–0.6991 | 0.4783 |
| Pawaga | 1 | 0.3728 | 0.3598 | 0.1031 | 0.1819–0.5956 | 0.4138 |
| BTX | 0.5 | 0.4713 | 0.5054 | 0.1115 | 0.2330–0.6687 | 0.4358 |
| Pawaga | 0.5 | 0.3735 | 0.3432 | 0.1248 | 0.1695–0.6263 | 0.4569 |
| BTX | 0.25 | 0.4758 | 0.4631 | 0.1289 | 0.2367–0.7231 | 0.4864 |
| Pawaga | 0.25 | 0.4151 | 0.4084 | 0.1380 | 0.1384–0.7330 | 0.5947 |

BTx623 full-range width fell 8.9% at half SD, but rose 1.7% at quarter SD;
its tau SD fell 14.7% and 1.4% respectively. Pawaga full-range width increased
10.4% and 43.7%; its tau SD increased 21.0% and 33.8%. Thus the experiment does
not show a consistent or monotonic reduction in tau dispersion from shrinking
all serialized descriptor deviations.

The intervention did reduce one observed morphological dispersion: per-plant
total leaf-count SD fell from 7.77 to 5.05 to 2.10 for BTx623, and from 7.53 to
2.97 to 0.67 for Pawaga. These statistics pool the exported plants and describe
them; they do not treat reused individual plant seeds as independent samples.
The top-reference coefficient of variation stayed between 0.089% and 0.121%
across the six groups. The widened ranges are therefore not explained by a
near-zero or highly variable top reference.

The means also moved: BTx623 mean tau was 0.4128 / 0.4713 / 0.4758 and Pawaga
0.3728 / 0.3735 / 0.4151. Unchanged input means do not imply unchanged realized
canopy means under rounding/clamping. Intrinsic random orientation remains,
and small geometry changes can move a local bar between a leaf shadow and a gap.
These are verified implementation features and plausible mechanisms, not an
isolated attribution of the measured changes to a particular random source.
A narrower simulation band alone would not establish better biological fidelity.

Artifacts: `variance_comparison.png` / `.pdf`, `range_summary.csv`,
`all_measurements.csv`, `plant_leaf_count_summary.csv`, `parameter_summary.csv`,
`parameter_profiles.csv`, `descriptor_audit.json`, `experiment.json`,
`validation.json`, `analysis.log`, and `runs/s<seed>/<condition>/` raw data.
The comparison image was visually checked. It shows all seeds, seed-paired
lines and the median with full min–max range; it is not a confidence interval.

Fourteen focused Python tests passed. No C++ engine source was changed or rebuilt;
measurements used `C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe` and
`D:/Sorghum-Vulkan/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.
The existing applications were installed with
`cmake --install out/build/vs2026-x64 --config RelWithDebInfo` (exit 0; `install.log`).
Archived runtime and input hashes still matched after installation.## Fixed initial leaf azimuth sensitivity (2026-10-28)This separate diagnostic uses the original no-panicle descriptor distributions,not the reduced-SD variants. It changes only the initial main-axis phyllotaxisphase from its original uniform 0–360 degrees to a fixed local phase of 0 degrees.Per-leaf roll, branch/tiller azimuth jitter, twist, wind and size distributionsremain unchanged. This does not make every final leaf point in exactly the sameworld-space direction, and 0 degrees is an experimental condition rather thanan inferred field orientation.The generator now exposes two descriptor fields:```yamlrandomize_initial_leaf_azimuth: falseinitial_leaf_azimuth_degrees: 0```Omitting them retains the original random behavior. The apex's `node_random`draw is retained even in fixed mode, so other stochastic trait draws stay aligned.The selected initial phase is stored on the growth model and can be inspectedthrough `PyDigitalAgriculture.GetSorghumLsInitialLeafAzimuths()`, which returns aplant-name-to-degrees dictionary. The existing field-state API schema is unchanged.Descriptor serialization and the editor inspector support both settings.Thirty existing seeds (7101–7362, step 9) are run at July 26 12:30, with bothoriginal random phase and fixed 0-degree phase in the newly built runtime.Each primary measurement uses 2048 samples, four bounces, ray seed 18 and theunchanged field/PARbar/soil/sun setup. Original-mode workers also repeat the old128-sample result. A fresh process handles each condition to avoid accumulatingmultiple canopy allocations in CUDA memory.Output root: `out/tau_current/july1230_fixed_phase_diagnostic/`.It includes a private project copy, the complete pre-change Python runtime in`runtime_before_change/`, and the preceding variance worker source in`variance_worker_before_change.py`. Fixed-mode descriptor files are exactly theoriginal file bytes with the two explicit phase settings prepended. Existingexperiment assets are not modified. Runtime hashes necessarily change with thenew option; numerical original-mode reproduction is checked separately.Commands:```powershell& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/diagnose_tau_initial_azimuth.py prepare& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/diagnose_tau_initial_azimuth.py run& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/analyze_tau_initial_azimuth.py```The related 30 C++ tests passed, including RNG/trait preservation and descriptorround-trip/legacy-default tests. Both new tests also passed through CTest underthe `lsystem` label. Fourteen Python tau tests passed.Build and test logs are in the output root. Measurements use`C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe` and the installed`D:/Sorghum-Vulkan/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.The C++ test executable is`D:/Sorghum-Vulkan/out/build/vs2026-x64/EvoEngine_Tests/RelWithDebInfo/EvoEngine_Tests.exe`.The changed targets were built successfully with:```powershellcmake --build out/build/vs2026-x64 --config RelWithDebInfo --target LSystemPackage PyDigitalAgriculture PyEvoEngine EvoEngine_Tests DigitalAgricultureApp --parallel 2 -- /p:BuildProjectReferences=false /p:TrackFileAccess=false /nr:falsecmake --install out/build/vs2026-x64 --config RelWithDebInfo```Both commands completed with exit code 0. The install log is `install.log` inthe experiment output root; the successful target build log is`build_targets_full_access.log`.All 60 paired configurations completed (30 field seeds, two initial-phaseconditions). The 30 additional 128-sample baseline measurements bring the totalto 90 measurements and 27,000 probe rows. Both the archived 128-sample baselinesand the preceding experiment's 2048-sample originals reproduced with maximumabsolute tau error 0. All 6,120 fixed-mode plants reported phase 0 degrees;paired names, seeds, positions and leaf counts matched. Runtime and projecthashes remained unchanged throughout the run.| Genotype | Initial phase | Mean tau | Tau SD | Minimum | Maximum | Full range width || --- | --- | ---: | ---: | ---: | ---: | ---: || BTx623 | Random | 0.412771 | 0.130744 | 0.220716 | 0.699062 | 0.478346 || BTx623 | Fixed 0 deg | 0.200007 | 0.066212 | 0.098288 | 0.372293 | 0.274005 || Pawaga | Random | 0.372819 | 0.103133 | 0.181865 | 0.595648 | 0.413784 || Pawaga | Fixed 0 deg | 0.198306 | 0.059439 | 0.094612 | 0.297993 | 0.203381 |The observed full range narrowed by 42.7% for BTx623 and 50.8% for Pawaga;tau SD decreased by 49.4% and 42.4%, respectively. Mean transmission also fellsubstantially, so this intervention changes the illumination/occlusion patternas well as the absolute spread. It supports initial phyllotaxis phase as aninfluential input under this tested sun direction and field setup. It does notestimate a fraction of total variance explained, prove convergence of thesample extrema, or establish the correct orientation for the real field.`initial_phase_comparison.png` and `.pdf` show all paired seeds, medians andfull min-max ranges. `all_measurements.csv`, `range_summary.csv`,`initial_leaf_azimuths.csv`, per-run raw probes, `experiment.json`, and`validation.json` retain the results and verification evidence. The PNG wasvisually inspected for labels, legend placement and clipping.Material Passport: implementation, tests and experiment VERIFIED.This is a paired descriptive sensitivity comparison at one fixed phase and time,not a demonstration that the fixed phase matches the real field.### Initial azimuth width and center comparison (2026-10-28)Material Passport: implementation, tests and experiment VERIFIED.The follow-up retains July 26 12:30 MST, the same 30 field seeds (7101-7362,step 9), no panicles, original trait distributions, 204 plants, existing scene,sun, PARbars, 2048 samples, four bounces and ray seed 18. It adds five conditionsto the preceding full-circle random and fixed-0 results:| Condition | Center | Total width | Descriptor arc start || --- | ---: | ---: | ---: || Original full circle (reused) | Not applicable | 360 | 0 || Fixed 0 (reused) | 0 | 0 | 0 || c0_w180 | 0 | 180 | 270 || c0_w90 | 0 | 90 | 315 || c0_w30 | 0 | 30 | 345 || c90_w0 | 90 | 0 | 90 || c90_w90 | 90 | 90 | 45 |Angles are local initial main-axis phyllotaxis phases in degrees, wrappedto [0,360). They are not measured compass bearings. The new descriptor widthfield `initial_leaf_azimuth_range_degrees` defaults to 360. In random mode,`initial_leaf_azimuth_degrees` specifies the start of the uniform arc. Samplinguses `(start + apex.node_random * width) mod 360` with the original uniform draw;all other random draws and descriptor distributions remain unchanged.The full-circle original retains its original start of 0 degrees; the boundedarcs share a centered quantile mapping with each other. Fixed mode is unchanged.Before running the 150 new configurations, the new runtime repeats original andfixed-0 conditions at seeds 7101, 7155 and 7362. Their plant states, actual phases,and measurements must match the prior files exactly. The other 60 comparisonconfigurations are reused from the verified previous experiment. All reused rawinputs are hashed, as are the current runtime and private project. Each freshworker checks 204 phases against the mapping of saved original phases to within0.0001 degrees (float roundoff), plus plant names, seeds, positions and leaf counts.Output root: `out/tau_current/july1230_azimuth_ranges/`. It includes a privateproject and pre-change runtime/worker backups, per-configuration measurements,raw probes, plant states, actual phases, execution logs and provenance manifest.The runner uses a fresh process per configuration with a 600-second timeout.```powershell& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/diagnose_tau_azimuth_ranges.py prepare& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/diagnose_tau_azimuth_ranges.py run& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/analyze_tau_azimuth_ranges.py```The related 31 C++ tests and 14 Python tau tests passed. The C++ executable was`D:/Sorghum-Vulkan/out/build/vs2026-x64/EvoEngine_Tests/RelWithDebInfo/EvoEngine_Tests.exe`.The measurement executable is the Python executable above, loading`D:/Sorghum-Vulkan/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.The affected targets were built with the same explicit target command in thepreceding section. `cmake --install out/build/vs2026-x64 --config RelWithDebInfo`completed with exit code 0; logs are `build.log`, `install.log`, `tests.log` and`python_tests.log` in the new output root.Analysis is descriptive: sample min-max ranges, means, medians and SDs. Theoverlapping per-plant seed sequences do not support treating all field seeds asindependent observations. This is a single-time sensitivity experiment and doesnot determine real-field orientation or prove convergence of full-range extrema.All 150 new configurations completed. Combined with 60 reused configurations,the comparison contains 210 primary measurements; including the old 128-samplechecks gives 240 measurements and 72,000 probe records. All six fresh runtimecontrols matched exactly. The 42,840 plant-phase records matched the requestedarc mappings (maximum angular difference 0.00001653 degrees); paired names,plant seeds, positions and leaf counts matched. Input hashes remained unchanged.| Initial azimuth | BTx623 mean | BTx623 full range width | Pawaga mean | Pawaga full range width || --- | ---: | ---: | ---: | ---: || Full circle | 0.412771 | 0.478346 | 0.372819 | 0.413784 || 0 +/- 90 deg | 0.324937 | 0.473547 | 0.317320 | 0.340256 || 0 +/- 45 deg | 0.243514 | 0.456376 | 0.227448 | 0.246905 || 0 +/- 15 deg | 0.200448 | 0.291666 | 0.200625 | 0.295812 || Fixed 0 deg | 0.200007 | 0.274005 | 0.198306 | 0.203381 || 90 +/- 45 deg | 0.505170 | 0.389961 | 0.466941 | 0.464979 || Fixed 90 deg | 0.563363 | 0.395505 | 0.568383 | 0.289814 |At center 0, narrowing to +/-90 and +/-45 degrees reduced BTx623 range widthby only 1.0% and 4.6%; narrowing to +/-15 reduced it by 39.0%. Pawaga reductionswere 17.8%, 40.3% and 28.5%, respectively, so its full range did not decreasemonotonically with angular width. With center 90 and width 90, Pawaga's rangewas 12.4% larger than the full-circle reference. Fixed 90 produced mean tauaround 0.56-0.57, compared with about 0.20 at fixed 0. Both angular dispersionand center affect illumination; a smaller angular range alone does not ensurea smaller output range or a better match to the real field. Absolute spreadalso changes alongside the mean. `range_summary.csv` includes tau CV to makerelative spread inspectable, plus SD, median and exact extrema.`azimuth_width_comparison.png/.pdf` and `azimuth_center_comparison.png/.pdf`show all seeds, means, medians and full min-max ranges; both PNGs were visuallyinspected. `all_measurements.csv`, `initial_leaf_azimuths.csv`, `validation.json`and per-run raw data retain the numerical evidence. The statistical claims aredescriptive; no p-values, variance-explained fractions, population-confidenceintervals or claims of an optimal real-field orientation are inferred.A logging-only issue was found during execution: the arc start variableshadowed the monotonic timer, making the new per-run `elapsed_seconds` invalid.Numerical sampling and measurement did not use that timing value. The actualexecuted sources are preserved as `worker_used.py` and `driver_used.py`; theirhashes are checked by analysis. The helper's local variable was renamed aftercompletion, and Python checks passed again. Raw run manifests retain theiroriginal values and `validation.json` flags the invalid timing field; usefilesystem timestamps for this campaign's timing. The current helper's sourcehash consequently differs from the executed snapshot, and the runner's hashguard intentionally rejects resuming this completed campaign with changed code.Interpretation audit: 11/11 checks covered. Genotypes are reported separately(Simpson's paradox); conclusions stay at field-output level (ecologicalfallacy); seeds were predetermined rather than selected by tau (Berkson'sselection bias and regression to the mean); no outcome-dependent covariateswere conditioned on (collider bias); diagnostic base rates are not applicable;all planned configurations completed and are included (survivorship bias);all seven conditions are reported without significance testing (look-elsewhereeffect); widths, centers and seeds were fixed before execution (forking paths);the intervention supports effects within this simulation only, with no claimof validated real-field causation; the direction is explicit configuration tomeasurement rather than reverse causality. The main practical limits remainshared plant seeds, one time point, sample extrema and unmeasured real orientation.### Full July descriptor SD comparison (2026-10-28)

Material Passport: experiment and analysis VERIFIED (2026-10-29).

This expands the earlier 30-seed, single-noon SD pilot to the original July
trend's complete scale: 270 field seeds (7101-7370), all 25 valid solar times
08:15-14:15 MST at 15-minute intervals, 128 samples, four bounces and ray seeds
1-25 in time order. Plants are generated once per day/seed, with no panicles and
unchanged layout, PARbars, soil, textures and base descriptors. The exact pilot
descriptor variants (all explicitly serialized deviations scaled by 0.5 or 0.25,
means/curves preserved) are reused. Initial azimuth retains full-circle random
initialization. This does not lock downstream random outcomes across altered
rounded counts/topology, as documented for the earlier pilot.

Each reduced-SD group runs all 270 full days, without early stopping, for 540 new
days. The 270 original days are reused after checking their complete time grids,
raw probe counts, tau ratios and agreement with the archived seed-value table.
New-runtime full-day controls at seeds 7101, 7235 and 7370 reproduced archived
plant states and every tau/probe CSV value exactly. The latter two controls ran
concurrently; 70.4 seconds for two controls versus 67.0 seconds for the serial
control supported using two worker processes. Each day has a 600-second timeout.
On failure queued jobs are cancelled, completed data retained, and the error
recorded. A resume validates and reuses completed day files without overwriting.

The output root is `out/tau_current/july_full_sd_comparison/`. Its `project/`
and `runtime/` are private snapshots, protecting the long run from later changes
to the installed engine or project. Input and source hashes are recorded in
`experiment.json`; executed worker/driver sources are saved. Progress is updated
after each full day. Individual runs retain `tau.csv`, `probes.csv`, `plants.json`
and `run.json`, with separate process logs.

```powershell
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/run_tau_full_sd_comparison.py prepare
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/run_tau_full_sd_comparison.py controls
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/run_tau_full_sd_comparison.py run
& 'C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe' Scripts/analyze_tau_full_sd_comparison.py
```

The unchanged measurement worker is `Scripts/run_tau_diurnal.py`. The actual
executable is `C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe`, loading
`D:/Sorghum-Vulkan/out/tau_current/july_full_sd_comparison/runtime/PyDigitalAgriculture.cp312-win_amd64.pyd`.
No C++ engine or raytracer changes are required for this expansion. Sixteen
Python tau tests passed, including checks that incomplete paired grids, duplicate
measurements and nonfinite values cannot produce a comparison band.

Installation was checked with `cmake --install out/build/vs2026-x64 --config
RelWithDebInfo` (exit code 0; `install.log`). Measurement keeps using the private
runtime snapshot. Both first reduced-SD days exactly matched the corresponding
pilot plant states; all 50 time-point tau values were independently recomputed
from their 15,000 probes before leaving the campaign running.

The completed analysis validated all 810 full days, recomputed tau from
6,075,000 probe records, verified all 90 matching plant states from the old noon
pilot, and reproduced the original min/median/max curves. It reused the original
722 screened real-data minutes (361 per genotype) and the original intersection
of valid time windows unchanged. Three individual plots and an overlaid
comparison use common axis limits, pointwise full min-max ranges and medians.
No observations are interpolated onto a different cadence; plotted lines and
bands connect the existing sampled times.

All 540 new full days completed without early stopping in 22,276 seconds
(6 h 11 min). Analysis exited 0 and verified 6,075,000 probe records,
40,500 seed/genotype/time records, all 90 matching pilot plant states,
unchanged input hashes and all 722 retained real-data minutes.

| Genotype | SD scale | Original mean band width | Mean band width | Change | Narrower time points / 25 | Mean median shift |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| BTx623 | 0.5 | 0.385999 | 0.432114 | +11.95% | 4 | +0.043430 |
| BTx623 | 0.25 | 0.385999 | 0.423152 | +9.63% | 6 | +0.073301 |
| Pawaga | 0.5 | 0.385969 | 0.431450 | +11.78% | 2 | +0.023748 |
| Pawaga | 0.25 | 0.385969 | 0.448538 | +16.21% | 0 | +0.046166 |

Mean band width is the arithmetic mean of the 25 pointwise max-minus-min
widths, not the range pooled over the entire day. Reduced descriptor SD did
not narrow the average band in any comparison. Some individual times narrowed,
while Pawaga at quarter SD widened at all 25 times. Median transmission shifted
upward on average. Plant leaf-count SD nevertheless decreased: BTx623
7.7634 -> 5.0399 -> 2.1164; Pawaga 7.5458 -> 2.9796 -> 0.6681.
These results support reduced variability in that structural trait, but do not
identify a single cause of the wider transmission bands.

The same 270 seeds ensure matched replication and time grids. SD scaling can
change rounded topology and subsequent random draws; per-plant orientations
were not locked. These pointwise min-max bands are not confidence intervals for
the mean, and their extrema are sample-dependent. This expansion changed only
experiment/analysis scripts, not the engine or measurement implementation.

Outputs are `july26_original`, `july26_half_sd`, `july26_quarter_sd`, and
`july26_sd_trend_comparison` as PNG/PDF/SVG; `simulation_seed_values.csv`,
`simulation_time_summary.csv`, `field_minutes_used.csv`,
`plant_leaf_count_summary.csv`, `range_comparison.csv`, and `validation.json`
retain the numerical results. `analysis.log` records successful validation.
The overlay and independent plots were visually inspected; the plotting margin
was increased to preserve the last time tick, without changing measurements.
Completion is reported in this chat; heartbeat 7 is removed after reporting
preparation to prevent duplicate notifications.

## Optional per-plant panicle probability

A `.sorghumls` descriptor can select panicles independently for each generated plant:

```yaml
enable_panicle: true
panicle_probability: 0.5
```

`panicle_probability` is a scalar from 0 to 1. It defaults to 1 when omitted,
so existing descriptors retain their behavior. `enable_panicle: false` always
suppresses panicles; a probability of 0 also suppresses them. A probability of
0.5 produces approximately half with panicles across seeds, not an exact quota
within a field. The editor exposes this under Panicle Probability.

The decision is made once during descriptor sampling, using a private seeded
random stream without advancing the existing trait/growth RNG. The same plant
seed and descriptor reproduce the decision. Selected plants still follow the
normal panicle development rules. Set the probability separately in the BTx623
and Pawaga descriptors if different probabilities are desired. Existing July
(no panicles) and September (all panicles enabled) experiment inputs and archived
results are unchanged; no lighting experiment is rerun by this feature.

Validation (2026-11-08): 35 focused sorghum/LS-system tests passed, including
probability endpoints, disabled override, legacy file loading, RNG preservation,
and mature panicle topology. At probability 0.5, 501 of 1,024 plant seeds selected
panicles. Tests ran from
`out/build/vs2026-x64/EvoEngine_Tests/RelWithDebInfo/EvoEngine_Tests.exe`.
The affected packages, both Python modules and all three applications built
successfully; the build used process-local `_CL_='/Z7 /Y-'` to avoid the local
MSVC shared-PDB issue without changing project compiler settings.

Installation succeeded with
`cmake --install out/build/vs2026-x64 --config RelWithDebInfo`.
The three application binaries and affected installed packages match the build
artifacts, and both installed Python modules import successfully. Build, test,
install and import logs are retained under `out/panicle_probability/`.


## Raw RGB probe export

New runs of `Scripts/run_tau_diurnal.py` append `energy_r`, `energy_g`, and
`energy_b` to `probes.csv`, after the existing `scalar` column. These are the
unaltered `record.energy.x/y/z` values returned by the engine, before RGB
brightness weighting. No normalization, clamping, display transform or physical
unit conversion is applied during export. `scalar`, `tau.csv` and the existing
ratio calculation remain unchanged.

Archived CSVs retain their original scalar-only schema; RGB cannot be recovered
from those files. No historical measurement is rerun or overwritten. Ensemble
readers accept both schemas, and full-day baseline checks compare every column
present in the reference file so additional RGB columns do not invalidate an
otherwise identical legacy result.

Validation: 17 tau Python tests passed, including legacy/new probe-schema
compatibility. A synthetic-backend check exercised the actual daily CSV writer
for 600 probe rows: raw RGB round-tripped exactly and all prior fields and
`tau.csv` matched the previous writer. No illumination experiment was run.
The local application install command
`cmake --install out/build/vs2026-x64 --config RelWithDebInfo` succeeded.


## PARBAR API returns raw energy

`ParbarProbeRecord.scalar` and the C++ `IlluminationScalar` conversion are removed.
The measurement API still returns each probe's identifiers, position, normal and
RGB `energy`; no brightness or photon-response weighting is applied by the API.

`Scripts/tau_probe_processing.py` contains `legacy_illumination_scalar(energy)`,
used by the daily runner and the sampling/variance diagnostic writers. It keeps
the previous luminance weights and float32 operation order so old scalar/tau
comparisons remain valid. This helper is a plotting/data-processing convention,
not physical PAR calibration. CSVs retain `scalar` alongside unmodified
`energy_r`, `energy_g`, `energy_b`. Pipeline manifests record the processing
source hash; full-day experiment preparation also snapshots this helper.

Existing scripts that read `record.scalar` must instead compute their chosen
derived quantity from `record.energy`. CSV analysis of the retained `scalar`
column needs no change. Historical outputs and private runtime snapshots are
left intact.

Validation: 18 tau Python tests passed. Before/after smoke measurements with the
installed binding returned the same 300 probe RGB values and metadata exactly;
only the old binding exposed `scalar`. The Python helper reproduced all 300 old
scalar values exactly, and panel means, CVs and tau were unchanged. Executing
the three actual CSV writer blocks on the new raw records verified 300 rows per
writer, with exact RGB and scalar round trips. Evidence: `out/parbar_raw_api/`.

Built `PyDigitalAgriculture` in RelWithDebInfo, then installed successfully with
`cmake --install out/build/vs2026-x64 --config RelWithDebInfo`. Runtime checks used
`C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe` loading
`D:/Sorghum-Vulkan/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.
This was a single-setup API smoke check (8 samples, 1 bounce), not a full field
experiment. The ray tracer and archived measurements were not changed.

## Raw RGB baseline: July 50% panicles / September all panicles (2026-11-08)

The user designated `out/tau_current/panicle50_rgb_campaign_20261108` as the new
baseline for later BRDF, HDR-sky and sampling ablations. Both dates are freshly
measured to retain per-probe RGB energy. July 26 uses the unchanged base BTX and
Pawaga descriptors with only `panicle_probability: 0.5` prepended. September 21
retains the all-panicle descriptor bytes unchanged (default probability 1.0).
The probability is per plant; each stand need not have exactly half with panicles.
All other trait distributions, orientation rules, scene, ground, PARbars, time
grids and light settings remain as in the current pipeline.

Each date starts at seed 7101 and permits at most 1000 seeds, independently
using the existing 30-minimum / 10-seed checkpoints / tau 0.01 / three-consecutive
passes rule on the 2.5%, median and 97.5% quantiles. This is not a fixed 270-seed
experiment. Measurement remains 128 samples, four bounces and 300 probes per
time (25 July times; 27 September times). `probes.csv` retains energy_r/g/b plus
Python-derived legacy scalar; the scalar is not a calibrated PPFD value.

The campaign has frozen copies of the scripts, installed runtime and two private
projects, with hashes in `configuration.json`; `source_worktree.patch` records
tracked changes relative to the recorded Git revision. Two ensembles run in
parallel under `run_campaign.py`. On completion `validate_and_plot.py` checks
all RGB rows and input hashes and generates separate min-max figures using the
existing valid-time intersection and clean title/legend/axis formatting.
Progress is in `campaign.json` and the per-condition `ensemble.json` files.
Historical runs are not modified or reused.

For a quick field comparison, use the same 30 field seeds (7101 through 7130 inclusive)
for each setting on each date. Compare each seed at all valid times for July 26 and
September 21 with its saved baseline readings. Use a fixed count of 30 for the pilot.

Future ablations should match the completed baseline seed cohorts, per-seed
plants, time grid and processing, changing one factor at a time. More spatial or
directional samples are assessed for convergence and cost; material/sky changes
are assessed through per-layer readings and field agreement. Those additional
experiments are not part of this baseline run.

Installation completed successfully with
`cmake --install out/build/vs2026-x64 --config RelWithDebInfo`; log: campaign
`install.log`. Execution uses `C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe`
and the frozen binding at
`D:/Sorghum-Vulkan/out/tau_current/panicle50_rgb_campaign_20261108/frozen/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.

First-day verification passed for seed 7101: July 7,500 raw RGB rows and
September 8,100, all finite with exact legacy scalar derivation. All 204 July
plant states exactly match either their archived all-panicle or no-panicle
counterparts: 40/96 BTX and 55/108 Pawaga have panicle geometry (95/204 total).
September tau matches the prior same-seed complete day exactly (maximum error
0). Evidence: `first_day_validation.json`.


Completed and verified on 2026-11-09. Both dates independently stopped at 270
seeds (7101-7370), after checkpoints 250, 260 and 270 all passed. This count was
not predetermined. The maximum changes at those checkpoints were:

| Condition | n=250 | n=260 | n=270 |
| --- | ---: | ---: | ---: |
| July, 50% panicle probability | 0.006506 | 0.007247 | 0.006459 |
| September, all panicles | 0.007793 | 0.007942 | 0.008167 |

All 540 full-day runs and 4,212,000 raw probe RGB records passed verification:
2,025,000 July rows and 2,187,000 September rows, with exact float32-derived
legacy scalar values. Frozen input and runtime hashes remained unchanged.
The paired seed/genotype/time tables contain 28,080 tau values. Final plots
retain all 25/27 simulation times and 722/782 valid field minutes respectively,
using the prior intersection rule and full min-max bands. The stopping rule
checks quantiles, not convergence of min-max extrema or confidence intervals.

Final PNG/PDF/SVG files are `final_results/july26_panicle50.*` and
`final_results/september21_panicle100.*`; both PNGs were visually inspected.
Raw records remain in each condition
`runs/<date>/s<seed>/probes.csv`, including cultivar, top/middle/bottom level,
probe column/position, energy_r/g/b and derived scalar. Per-seed plants, tau
and run manifests are retained alongside them. `validation.json`,
`completion_review.json` and `final_results/selection.json` record the checks.
Total wall time including analysis was 17,684.587 s (4 h 54 min 45 s).

Across all 14,580 September seed/genotype/time values, the maximum absolute tau
difference from the archived all-panicle campaign was 0. Future ablations
should use these completed baseline cohorts and frozen settings. No additional
ablation has been launched. Completion monitoring was removed after delivery.


Comparison with prior final results (2026-11-09): `previous_comparison/` contains
a July overlay, `summary.csv`, `per_time_changes.csv` and analysis provenance.
Identical field data and 270-seed/time grids were checked. Across the 25 July
times, mean median tau changed from 0.258619 to 0.256487 for BTx623 (-0.82%)
and 0.263131 to 0.259421 for Pawaga (-1.41%). Mean pointwise min-max width
changed from 0.385999 to 0.381984 (-1.04%) and 0.385969 to 0.379515 (-1.67%).
Widths narrowed at 17/25 and 16/25 times respectively, not at every time.
Median-vs-field MAE at the 25 exactly coincident times changed from 0.040813
to 0.039491 and 0.043135 to 0.041141; range coverage was 20/25 to 20/25 and
24/25 to 25/25. These are descriptive matched-time results, not all-minute
coverage estimates or significance claims. September summaries are identical
to the prior all-panicle results.

## Hemisphere direction-count ablation (2026-11-09)

Material Passport: VERIFIED. Implementation, baseline controls, all primary
measurements, raw RGB processing and final plots validated. Descriptive
fixed-canopy numerical sampling evidence; no field-accuracy claim.

The user authorized a fixed-canopy numerical sampling test before a larger
270-stand comparison. Use the completed RGB baseline inputs: July per-plant
50% panicle probability and September 100%, field seed 7101 on both dates,
unchanged descriptors/layout/PARbars/sun/mesh/materials, 128 outer samples and
four bounces. Test M = 1, 4, 16, 64, 256, 1024 hemisphere directions per outer
sample. Select ten approximately equally spaced valid solar rows per date,
including both endpoints. Use the same ten ray seeds 1001-1010 for every
condition. This gives 1,200 primary measurements, with 300 raw RGB probes each.
The direct-sun ray remains one per outer sample.

`Scripts/diagnose_tau_hemisphere.py` prepares isolated projects/runtime/scripts,
checks frozen-input hashes and regenerated plant states, and first verifies
M=1 against archived RGB at all twenty selected times. Default/explicit M=1
and invalid counts are also checked. A short six-count timing sweep per date
precedes the full run. Workers run sequentially to avoid GPU contention in
wall-time comparisons. Within each time and repeat, M order rotates to reduce
confounding by warmup/order. Each worker has a four-hour hard timeout.

`Scripts/analyze_tau_hemisphere.py` verifies all probe records, recomputes the
Python scalar/bar means/tau, and reports per-time repeat SD/range, per-bar RGB
statistics, and median call duration. M=1024 is a high-sampling reference, not
ground truth. Bands represent ten measurement seeds on a fixed canopy, not
the 270-canopy ensemble or a confidence interval. No real-field accuracy
improvement is inferred solely from reduced numerical noise.

Validation passed: 21 Python tau tests and three actual CUDA/OptiX tests. The
GPU tests cover point/triangle constant-radiance normalization, unchanged
direct-sun energy across M, and invalid-count rejection. The test executable
was `D:/Sorghum-Vulkan/out/build/vs2026-x64/EvoEngine_App/RelWithDebInfo/EvoEngine_IlluminationTests.exe`.
Affected services/packages/bindings and editor/launcher/agriculture applications
were rebuilt. `cmake --install out/build/vs2026-x64 --config RelWithDebInfo`
succeeded. Build/install/test logs and matching installed-binary hashes are in
`out/hemisphere_sampling`.

Experiment directory: `out/tau_current/hemisphere_sampling_quick_20261109`.
Both frozen stands match archived plant states. All twenty selected-time M=1
controls match archived per-probe RGB exactly (maximum error 0), and implicit
and explicit M=1 match. July selected times are 08:15, 09:00, 09:30, 10:15,
11:00, 11:30, 12:15, 13:00, 13:30, 14:15 MST; September times are 09:00,
09:45, 10:30, 11:15, 12:00, 12:30, 13:15, 14:00, 14:45, 15:30 MST.
The primary experiment finished successfully in 14,299.97 seconds
(3 h 58 min 20 s), including sequential initialization and shutdown.
Each date completed all 600 planned calls without changing the frozen inputs.

Commands (from the repository root, using
`C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe` as `python`):

```powershell
python Scripts/diagnose_tau_hemisphere.py prepare --output out/tau_current/hemisphere_sampling_quick_20261109
python Scripts/diagnose_tau_hemisphere.py checks --output out/tau_current/hemisphere_sampling_quick_20261109
python out/tau_current/hemisphere_sampling_quick_20261109/Scripts/diagnose_tau_hemisphere.py run --output out/tau_current/hemisphere_sampling_quick_20261109
# After experiment.json reports complete:
python Scripts/analyze_tau_hemisphere.py --output out/tau_current/hemisphere_sampling_quick_20261109
```

Do not restart an existing run or modify its frozen inputs. Raw per-probe RGB,
derived scalar, per-call bar readings and duration are saved under
`runs/<condition>/`. All 360,000 probe rows are finite; the Python scalar
reproduces the saved values and recomputed bar ratios agree within 1e-12.
The 20 baseline RGB controls remain exact. Analysis output is in `analysis/`,
with `validation.json`, `analysis_provenance.json`, `sampling_summary.csv`,
`tau_time_summary.csv`, `bar_readings.csv`, `bar_time_summary.csv`, and
`bar_rgb_comparison.csv`. Both PNG/PDF figures were visually checked.
No measurement reruns or frozen-input edits were needed during analysis.


Observed results (the SD metric is the RMS of the within-time SDs across
10 ray seeds, over the ten selected times; it excludes diurnal variation):

| Date / genotype | SD at M=1 | SD at M=64 | SD at M=1024 | SD reduction, M=1 to 64 | Mean tau, M=1 to 1024 |
| --- | ---: | ---: | ---: | ---: | ---: |
| July / BTx623 | 0.004727 | 0.000885 | 0.000657 | 81.27% | 0.301878 to 0.301815 |
| July / Pawaga | 0.004079 | 0.000610 | 0.000388 | 85.04% | 0.194811 to 0.194753 |
| September / BTx623 | 0.005238 | 0.000762 | 0.000561 | 85.45% | 0.315919 to 0.316278 |
| September / Pawaga | 0.003640 | 0.000741 | 0.000508 | 79.64% | 0.185194 to 0.184607 |

The maximum absolute change in a time-specific mean tau between M=1 and
M=1024 is 0.002493, across all four date/genotype groups. Their overall
mean curves almost overlap. Increasing M reduces repeat variability in
all four groups, with diminishing returns: from M=256 to 1024, the SD
metric falls by only 0.70%, 8.54%, 4.67%, and 8.14%, respectively.

Median measurement durations (one call includes all 300 probes):

| M | July seconds | September seconds |
| ---: | ---: | ---: |
| 1 | 0.0686 | 0.0726 |
| 4 | 0.2231 | 0.2326 |
| 16 | 0.8330 | 0.8649 |
| 64 | 3.2649 | 3.3906 |
| 256 | 12.9684 | 13.4947 |
| 1024 | 51.7876 | 53.8232 |

At each date/genotype/layer, the ten-time mean of every raw RGB channel
changes by less than 0.40% from M=1 to M=1024. This averages times and must
not be interpreted as a per-time bound: the largest individual time/channel
relative change is 2.31%. Raw RGB repeat SD reductions range from 81.34%
to 92.30% at bottom bars, 88.77% to 94.26% at middle bars, and 94.12% to
96.90% at top bars. Detailed date/genotype/layer/channel changes are in
`bar_rgb_comparison.csv`; no spectral or physical-unit conversion is implied.

M=16 or M=64 are useful candidates when lower numerical noise is needed;
this experiment does not establish an optimal choice at equal ray count
or equal wall time. Increasing M increases the total tracing budget. It
does not eliminate between-canopy uncertainty, change plant geometry,
or show that the real-field discrepancy has improved. The small remaining
variation at high M is not isolated by this experiment. No default count
was changed from M=1.

Interpretation audit: date/genotype/time strata are retained (Simpson);
bar readings do not identify individual-plant effects (ecological);
field seed and time selection preceded results (Berkson and regression
to the mean); no outcome-dependent filtering was used (collider);
base-rate classification is not applicable; all 1,200 planned calls are
retained (survivorship); all six M values are reported without significance
selection (look-elsewhere); settings were frozen before running (forking
paths); causal claims are restricted to numerical sampling under this
fixed setup, not field realism; the intervention precedes the output
(reverse causality). Ten ray seeds and one canopy per date limit the
precision and generalizability of these descriptive estimates.


## Middle-bar processing and rig geometry audit (2026-11-21)

Material Passport: ANALYZED from existing measurements; processing checks passed.
No illumination simulation, engine change, scene edit or new plant generation.
The user confirmed the main ratio is middle/top, retaining the transmittance
convention. Output: `out/tau_current/middle_bar_processing_20261121`.

`Scripts/analyze_tau_middle.py` reuses all 270 seeds per date in the current
RGB baseline (July 50% panicle probability, September 100%). It reads 540 days
and 4,212,000 saved probe rows, averages the 50 scalar probes on each bar, then
computes middle/top. Its 28,080 seed/date/genotype/time records reproduce the
archived bottom/top ratios to 1e-12. Existing raw probes and frozen projects
are untouched. All six M conditions from the fixed-canopy direction-count
ablation are also reprocessed (2,400 genotype/time/M/ray-seed records).
Both middle/top and its reciprocal are exported, with middle/top as the main
figure. Extrema and medians are computed on each ratio directly, not by
inverting quantiles. The 270-seed stopping decision originally used bottom/top;
no claim of middle/top convergence follows from reusing those seeds.

Real data are re-read from all four calibrated CSVs in `D:/SorghumFieldsData`:
13,540,750 one-second rows become 225,718 station-minute records using the
median of each channel independently. Top=AboveCanopy, middle=AtCanopy,
bottom=BelowCanopy. The collaborator synthesis report, lines 489-491, says
the delivered B columns already reflect the documented B2/B3 transposition
(Above carries b2 calibration and At carries b3). No extra swap is applied.
This remains the supplied calibration, not a new independent recalibration.

The old 7,791-minute screening table (including its August entries) reproduces
numerically, including the validity mask. Main plots keep the existing valid
minutes and the real/simulation valid-window intersection, with no smoothing
or rescaling: July has 361 minutes/genotype and 25 simulation times;
September has 391 minutes/genotype and 27 simulation times. Additional checks
require finite positive middle values. No upper cutoff is imposed on middle/top,
so middle>top is retained for diagnosis rather than silently removed. Existing
bottom/top quality limits remain unchanged for this controlled comparison.

At the exact native simulation times:

| Date / genotype | Field middle/top min-max over valid minutes | Simulation range covers field | Median-curve MAE at native times |
| --- | ---: | ---: | ---: |
| July BTx623 | 0.3052-0.6430 | 25/25 | 0.1474 |
| July Pawaga | 0.2392-0.4244 | 0/25 | 0.4440 |
| September BTx623 | 0.4288-0.9286 | 27/27 | 0.1386 |
| September Pawaga | 0.4628-0.8717 | 25/27 | 0.1128 |

These are min-max ranges across plant configurations, not confidence intervals.
Counts above apply only to the exact 25/27 coincident times, not to interpolated
simulation values or all field minutes. In July, Pawaga's real middle/top is
below the simulated range at every sampled time. The collaborator explicitly
excluded the middle channel from calibration because device A read low across
the season. Real middle-bar mounting heights were not recorded numerically in
the supplied protocol; the model's fixed 0.8 m is therefore not independently
validated against those heights. Neither a generator error nor a hardware
cause is established by this comparison.

Middle>top audit (positive finite middle): among 117,063 daylight station-minutes
(elevation>0 and top>50), 8,549 have middle>top. After the original full validity
screen, 346 of 41,944 station-minutes still have middle>top: 326 BTx623 and 20
Pawaga. Examples retained by that screen include BTx623/Y on June 30,
13:14-13:50 (peak 2.873 at 13:50; top 756.804, middle 2174.331), and July 9,
08:41-09:14 (peak 1.853 at 09:09; top 485.322, middle 899.107). Values are
PPFD in micromol m^-2 s^-1; times are Arizona MST. The dates under current
comparison (July 26 and September 21, position Y) have zero inverted minutes;
the original one-second readings also have zero inversions when top>50.
`field_inversion_minutes.csv`, `field_inversion_episodes.csv`, and
`field_inversion_daily.csv` retain exact records and separate daylight,
quality-only, and legacy-valid screens. `target_dates_second_level_check.csv`
records the independent second-level check.

Geometry was read directly by `Scripts/audit_tau_parbar_geometry.py` from the
frozen supported scene and referenced mesh vertex/triangle data, with parent
transforms applied. Current resource scene/meshes and both frozen date scenes
match. Coordinate convention: +X north, +Z east, +Y up. These are model values,
not measured hardware dimensions. Heights below are world Y relative to Y=0;
physical mesh spans and bases are separately exported in `pole_dimensions.csv`.

| Rig | Low pole top | Middle pole top | Top pole top | Low bar sampling height | Middle bar | Top bar |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| BTx623 | 0.2944 m | 0.9726 m | 2.4486 m | 0.1476 m | 0.8000 m | 2.3000 m |
| Pawaga | 0.2878 m | 0.9664 m | 2.5022 m | 0.1103 m | 0.8000 m | 2.3000 m |

Both solar-panel meshes have dimensions 0.43281 x 0.21506 m along their long
and short in-plane axes, with full mesh thickness 0.03301 m (including modeled
structure). Their transforms have zero tilt; the area-weighted upward mesh
face normal differs from vertical by only about 0.0675 degrees from mesh
irregularity. The face points up, rather than having the south-facing tilt
specified by the real protocol. Long-axis azimuths are 6.298 degrees east of
north (BTx623) and 1.298 degrees east of north (Pawaga). Mesh center heights
are 2.4022 m and 2.4588 m. Panel centers are 0.2247 m and 0.2243 m north of
the corresponding top-pole axes. Thus north-side placement matches the
protocol, while the specified slight southward tilt does not. No numerical
panel size or actual pole heights are given in the supplied field documents.
The model was inspected only; these transforms have not been changed.

Run with `C:/Users/sdjkl/miniconda3/envs/demeter/python.exe` for data processing
(pvlib 0.13.0 from the existing `out/tau_fork_repro/plot_dependencies` folder;
this environment supplies its SciPy dependency), and the existing evoengine
Python for the geometry audit and tests:

```powershell
python Scripts/analyze_tau_middle.py --output out/tau_current/middle_bar_processing_20261121
python Scripts/audit_tau_parbar_geometry.py --output out/tau_current/middle_bar_processing_20261121
python -m unittest discover -s Scripts/tests -p 'test_tau*.py'
```

All 23 tau tests pass, including ratio-of-channel-medians, segment boundaries,
retention of ratios above one, and nonpositive denominators. Source hashes,
record counts and old-result reproduction are in `validation.json`; geometry
bounds and hashes are in `geometry.json`. PNGs were visually checked for
clipped data, title/legend placement and matching axes. No executable targets
were changed or launched; no application rebuild/install was needed.

Interpretation audit: 11/11 checked. Results remain separated by date, genotype,
position and screening scope (Simpson); device is confounded with genotype,
so no individual-plant or genotype-causal inference is made (ecological).
Existing seeds/windows were reused and all are retained (Berkson, regression
to the mean, survivorship); inversions are reported before and after screening
rather than conditioned away (collider). No diagnostic base-rate inference,
significance selection or multiple-testing claim is made (base rates and
look-elsewhere). All ratios/conditions are exported, and the processing change
is recorded (forking paths). Differences do not prove a physical cause or
reverse causality; real installation heights and channel calibration remain
unresolved external constraints.

### Paired PARbar pilots (2026-11-21)

The three pilots use July 26 and September 21, field seeds 7101–7130 on each date,
and all 25 July and 27 September valid solar bins. Each comparison uses the same
30 archived stands from the RGB baseline. July retains 50% panicle probability
and September 100%. The illumination runtime is copied from the frozen campaign.
Each probe uses 128 samples, one hemisphere direction and four bounces.

1. Measure each plant from its planting point to the highest culm or leaf
   vertex. For each genotype and seed, set the middle sensing face to the local
   soil elevation plus half the median of these heights. The soil elevation is obtained
   by intersecting the fitted terrain triangles directly below the bar center.
   Only the two middle bar meshes move. A read-only binding exposes vegetative
   bounds. The height worker compares all plant records to the archived stand.
2. Apply the legacy scalar, equal RGB weights, and normalized 650/550/450 nm
   weights to archived probe RGB. The latter approximates relative photon
   counts under the chosen representative wavelengths. Absolute bar readings
   remain in simulated units.
3. Sample the baseline rig at 50 (archived), 100 and 200 probes per bar. Each
   density samples the same physical top face using evenly spaced bin centers.

For every seed, calculate the three bar means before dividing low and middle by
the top reading. Export paired effects and per-time median and min–max by date
and genotype. Field agreement uses the baseline valid-minute data, evaluated
at matched simulation timestamps. Experimental artifacts and the executable
script snapshots are in `out/tau_current/paired_parbar_pilots_20261121`.

The frozen baseline includes leaf vertices below the plant base. For seed 7101,
the half-span of the actual vegetative mesh is 0.6053 m for BTx623 and 0.7057 m
for Pawaga, on both dates. Half the height from the planting point to the
highest vegetative vertex gives 0.5677 and 0.5537 m. The handoff
fork has a ground-plane leaf clamp; the current baseline leaf builder has no
such clamp. The height audit records both definitions for each stand. The
height worker reads CPU geometry with baseline engine and package DLLs; only
the readback binding differs. All illumination uses the frozen binding as well.

The primary height results are under `results/middle_above_ground`. The
earlier full-span run is archived under `results/middle`. The weighting
and density pilots each use the baseline rig with its 0.80 m middle bar.


All three paired pilots passed validation. Each date used the same 30 archived
plant configurations and 204 plants per configuration. The revised height run
produced 468,000 raw probe rows and the density run 2,808,000. The weighting
run reused 468,000 archived rows. Recomputed baseline bar means matched the
archived values to an absolute tolerance of 1e-12. All 180 baseline input and
result hashes passed. Independently checked all 120 genotype/date/seed middle
heights against the plant audit and actual probe coordinates.

The middle face was 0.56251-0.56869 m above local soil for BTx623 and
0.55369-0.56113 m for Pawaga. Matched seeds gave identical above-ground
vegetative heights in July and September. Lowering the middle bars reduced
the mean middle/top ratio by 0.266-0.308 across the four date/genotype groups.
The table gives the mean absolute error of the stand-median middle/top curve
against the field reading at the 25 or 27 shared simulation timestamps.

| Date | Genotype | Baseline (0.80 m) | Half above-ground height |
| --- | --- | ---: | ---: |
| July 26 | BTx623 | 0.2170 | 0.0777 |
| July 26 | Pawaga | 0.4616 | 0.1445 |
| September 21 | BTx623 | 0.1079 | 0.3401 |
| September 21 | Pawaga | 0.1249 | 0.1998 |

Equal RGB and wavelength-proportional weights reduced low/top MAE in all four
groups. Both weights improved middle/top MAE in three groups and increased
it for September BTx623. With 100 or 200 probes/bar, the absolute signed-mean
shift in either ratio stayed below 0.003 for each date/genotype. The largest
individual paired difference was 0.0566. These are comparisons against the
50-probe baseline. The full ranges describe variation among 30 stands.

The twelve plots are indexed in `results/index.html`. Cross-pilot ratio effects
and field errors are in `results/ratio_comparison.csv`. Per-date, per-seed
middle heights and probe elevations are in `results/height_check.csv`. Each
pilot directory in `results` also contains the three raw-scale bar means for
each setting, seed and valid time in `seed_values.csv`.


### PARbar spatial convergence of 2 cm RGB means (2026-11-22)

Compared 50, 100, 200, 400, 800 and 1,600 probes per bar for baseline plant
seeds 7101–7130, at all 25 July 26 and 27 September 21 valid times. Each new
measurement used the frozen baseline runtime, 128 samples per probe, four
bounces and one hemisphere direction. A separate calibration fixed 200 probes,
field seed 7101 and ten times per date, then ran ten ray seeds per time.

For each fixed stand, time and bar, evaluate the change in the mean R, G and B
of each physical 2 cm segment, relative to the finer grid's bar mean in that
channel. A profile passes when all three channels agree in at least 48 of 50
segments within the date/genotype/height repeatability threshold. Each threshold
is the empirical 95th percentile of the tolerance required by the 50 paired
repeat profiles in that calibration group. Require at least 95% of profiles
to pass in each of the 12 groups against all finer grids, with at least two
finer grids tested. This last group-level rule is an exploratory operational
criterion. Within-bin sample SD is recorded as a spatial diagnostic.

The smallest tested density satisfying the rule across all heights was **400
probes per bar**. The minimum group pass rate across the finer grids was
99.6%. The smallest tested counts by height were
200 (top), 400 (middle) and 200 (low).
Fixed-200 repeatability thresholds for the low bar ranged from
36.5% to 41.0% of its same-channel mean.
Absolute 5%, 10% and 20% sensitivity results are reported separately from
repeatability. These thresholds describe one calibration stand and the specified
ray budget. The recommendation concerns 2 cm segment means within that budget.

The run directory is `out/tau_current/spatial_probe_convergence_20261121`.
`count_decision.csv` and `extended_by_group.csv` give comparisons by density
and condition. `example_bin_rgb_mean_sd.csv` and the mean/SD plots show the
paired spatial profiles. The raw RGB, actual coordinates, timestamps and ray
seeds are in the per-day `probes_N.npz`; corresponding `bins_N.npz` store
sample counts, means and within-bin SD. See `input_verification.json` and
`validation.json` for reproduction and completeness checks.
## Paired clear HDR sky samplingThe July 26 and September 21 experiment uses the 30 archived stands per date(seeds 7101–7130), with the archived 50% and 100% panicle settings, respectively.Each stand has 204 plants and six bars with 400 probes each. At every valid timethe uniform and HDR importance samplers share the stand, probes, linear HDR,yaw, gain 1, ray seed and budget of 128 outer samples, one direction and fourbounces. The recorded sun in the HDR supplies direct illumination. Seed 7101also has eight paired ray-seed repeats per time for measuring sampling noise.Raw output includes per-probe RGB and the Python-derived scalar.The frozen table in `out/tau_current/hdr_clear_paired/sky_manifest.csv` usesfour reviewed clear captures for the 52 times. The level horizon establisheselevation and the visible sun sets world azimuth. The 52 OptiX readbacks allplaced the bright center within 0.87° of its predicted direction using thesource elevation. An independent one-metre post test checked the sign andshadow direction. Source elevations span 35.83° to 57.50°. With the preselected2° tolerance, 6 of 25 July and 16 of 27 September times qualify for fieldcomparisons. All 52 times qualify for the paired sampler comparison. The 2025images serve as clear-sky substitutes for 2021, with unknown absoluteradiometric calibration and camera heading.Run `Scripts/run_tau_hdr_pair.py pilot --sky-csv <manifest>`, followed by`run --seeds 7102-7130` and `analyze` using the same output directory.The batch phase is in `controller.json`, finished date/seed pairs have a`complete.json`, and the analyzed experiment has a `results/validation.json`.Field comparisons use middle/top and low/top. All-times and height-matchedsampler statistics are reported separately.On the first July pilot, repeated imports of an unchanged HDR exhausted GPUmemory after 16 time slots. Rebinding the active map now updates its yaw andlighting settings in place while the file, scene and GPU map match. Therepaired July seed 7101 completed all 25 time slots and reproduced every byteof the 76,800 primary and 614,400 diagnostic probe rows saved before theinterruption. The archived data and replay check are under `attempts`.The install command was `cmake --install out/build/vs2026-x64 --config RelWithDebInfo`.GPU tests ran with `D:/Sorghum-Vulkan/out/build/vs2026-x64/EvoEngine_App/RelWithDebInfo/EvoEngine_IlluminationTests.exe`.Field runs use `C:/Users/sdjkl/miniconda3/envs/evoengine/python.exe` and theinstalled module `D:/Sorghum-Vulkan/out/install/vs2026-x64/python/PyDigitalAgriculture.cp312-win_amd64.pyd`.Both dates completed all 30 stands. Validation covered 7,488,000 primary RGBprobe rows and 1,996,800 repeat-measurement rows. The original analysis stoppedon a pandas column-axis name inherited from the bar pivot. The corrected analysiscompared the scheduled and observed sky records and verified the originalanalysis checksum against its archived copy. The field runs did not need a retry.Across all 52 times, the largest absolute group mean difference betweenimportance and uniform sampling was 0.00030 for bottom/top and 0.00121 formiddle/top (four date-by-genotype groups). On stand 7101, eight paired rayseeds gave median timewise reductions in repeat SD of 13–23% for bottom/topand 27–42% for middle/top across the four groups. The matched-field meanabsolute errors of the simulated stand medians were 0.06368 and 0.06369for bottom/top and 0.18182 and 0.18293 for middle/top (uniform and importancerespectively, 44 values per ratio). All six matched July Pawaga middle/topfield values fell below the simulated stand range in both modes.The plots and per-time comparisons are in `out/tau_current/hdr_clear_paired/results`.### Full-catalog clear HDR selection (2026-11-23)For each of the 52 times, the new comparison searches the complete GoPro indexfor a clear source with a visible sun close to the field solar elevation. Of7,759 indexed captures, 1,036 daylight candidates have a RAW file and anestimated cloud fraction at or below 3%. Full-resolution localization and visualchecks retained 342 frames from 19 bursts. The screen records lens contamination,solar obstruction and unstable detections. A robust short-time fit within eachburst reduces drift in the estimated center of the saturated solar image.Selection runs independently for each field time and allows reuse. The schedulecontains 15 photographs from 10 bursts across both dates.The camera-frame contact sheets show the original photographs. The north-upplots apply each scheduled yaw to the measured source and overlay the targetfield position. This rotation matches horizontal direction and preserves sourceelevation. The July schedule reuses G0544409 for 16 slots from 10:30 through14:15 MST. At 12:30 its sun is at 57.58°, while the field target is 76.15°.September's 12:15 source is at 57.49° for a 57.30° target. Field comparisonsretain the 9 July and 22 September slots within 2°. The two samplers sharethe photograph and applied yaw at all 52 times. Source audits, selectiontables and figures are under `out/tau_current/hdr_catalog_paired_20261123`.The old four-image schedule and the new schedule also differ in how theylocate the center of a saturated sun. For example, G0283835's estimatedelevation changed from 35.83° to 38.74°. Five July times and 14 Septembertimes satisfy the 2° tolerance under both schedules. Comparisons of the twoschedules against the same observations can use these 19 common times.Each scheduled frame selects a minimum absolute elevation error across all342 eligible captures. Checks on all 52 HDR lookups and all 52 installed-enginesky readbacks confirmed the scheduled rotation. The JPGs and the converted HDRscontain broad saturated solar regions. `figure_validation.json` retains boththe bright-region centers and the offsets of two slightly brighter nearbyfeatures. The readbacks validate the rendering convention. Absolute radianceand camera heading remain unknown.`Scripts/run_tau_hdr_pair_chunked.py` replays each archived stand in successiveprocesses with at most six distinct skies per process. This limits GPU memoryuse. Each time slot keeps its original ray seed, the two samplers see the sameenvironment, and the saved probes return to time order. Both seed-7101 pilotsmatched the 204 archived plants. They produced 249,600 primary and 1,996,800repeat RGB probe rows across the two dates.The first controller stopped during the September seed 7108 merge after theshared installation changed. The recorded module SHA-256 starts with`5ab9bc135a78`. The replacement starts with `48790a1f1bb7`. Analysis of the37 completed stands is available in `verified_partial`, using all 30 Julystands and the first seven September stands (7101–7107). The partial tablesexclude every chunk of September seed 7108. They validate 4,507,200 primaryprobe rows using the archived sky assignments, plant metadata, paired probegeometry and recorded RGB. These sample sizes apply separately to each date.An isolated copy of the replacement runtime subsequently replayed seed 7101on both dates. Both plant-state hashes, every scheduled HDR hash, and all fourprimary/repeat probe CSV files were identical to the original measurements(2,246,400 rows in total). `runtime_replay_check/comparison.json` recordsthe per-file checksums and checks the private runtime against its snapshot.The replay establishes agreement for that stand on both dates.The November 23 continuation reuses the 37 completed stands and measuresSeptember seeds 7108-7130 with the private runtime. It also repeats Septemberseed 7107 to compare the full probe CSV across the runtime change. Thecombined analysis requires byte-identical overlap, checks stand and skyinputs and records the runtime for each stand in results/source_runs.csv.continuation_status.json tracks the resumed job; the earlier controller.jsonrecords the interrupted run.

The continuation completed at 21:36 EST on November 23, 2026. Both dates
have all 30 stands. Validation passed for 7,488,000 primary probe rows and
1,996,800 repeat rows. Both seed-7101 replay days and the September
seed-7107 boundary check had byte-identical primary readouts. The absolute
difference between the two sampling modes' median transmittance curves,
averaged across times, cultivars and both ratios, was 0.00303 in July and
0.00336 in September. Field comparisons use nine July and 22 September
times within the two-degree solar elevation tolerance. For either sampler,
11 of 36 July and 65 of 88 September field ratios fell inside the
corresponding 30-stand min-max bands. Final figures, tables and the raw
probe file index are in hdr_catalog_paired_20261123/results.
