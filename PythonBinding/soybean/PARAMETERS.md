# Soybean population controls

Each plant has one set of 77 controls. The [generator](README.md) reuses them across ages.
Use `soybean.population` to read the table and factor weights from the compiled module.
Use `soybean.sample_traits(seed, diversity=1.0)` for the actual values. All times refer to model days.

## How the draws work

1. Draw shared standard normal values for stature, spread, habit, foliage, posture, timing, fruit size and fertility. Each control also gets an independent normal value. [Traits.hpp](Traits.hpp) defines the weights.
2. Sum the weighted shared values. Give the independent value a weight of `sqrt(1 - sum(weights**2))` so the sum has unit variance. For example, a plant with a high spread draw tends to have more branches, wider branching angles and longer petioles.
3. Map that draw by percentile to a truncated normal within the listed bounds. The center and standard deviation (SD) are for the underlying normal. Multiply SD by `diversity` before truncation. Round counts afterwards. The observed means and SDs can differ from this table.
4. Replace any explicitly overridden traits. Overrides do not resample the others. They must lie within the bounds and counts must be integral.
5. Apply the growth rules. Organ-level variation uses keyed normal offsets scaled by 0.49 and clipped to ±1, with coefficients specific to each organ. Fruit set is a separate yes/no draw.

These are synthetic variation settings chosen for training coverage. They do not estimate trait frequencies or genetic correlations for a cultivar. Use 1.0 for broad coverage, 0.55 for a tighter population or 0 to study one control at a fixed seed. A fixed seed also preserves the local offsets. Use the same build to reproduce floating-point details.

## What the bounds cover

Bounds apply to the sampled controls. Individual organ measurements also reflect position, age and local variation. For example, pod length has a local multiplier and the blade ratio applies to the trifoliate leaves. The small-angle lean and sweep coefficients act on the direction vector before normalization.

- Lateral shoots use distinct axils from rank 2 up. The main node interval can shorten to leave time for development, and lateral lengths and intervals depend on their attachment rank and available time.
- Low leaves can lift at the hinge to clear the ground. Leaf loss has a minimum age and a last possible date.
- Flowering requires a supporting node. Late sites are skipped to leave time for fruit development. Distal flowers have lower retention and the model reduces set on plants with many potential fruits.
- Plant dimensions also depend on the global scale and lift arguments to `generate`. Higher spread and combinations of extreme overrides can produce rare or implausible forms. The model does not resolve organ collisions.

### Development and branching

| Control | Unit | Center | SD | Low | High | Effect |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `main_nodes` | count | 15 | 2.75 | 10 | 22 | Number of main stem segments including the two basal segments |
| `branches` | count | 3 | 1.82 | 0 | 8 | Number of distinct lateral shoots |
| `branch_nodes` | count | 5 | 1.6 | 2 | 10 | Target segments per lateral before local variation |
| `branch_zone` | fraction | 0.29 | 0.13 | 0.14 | 0.62 | Preferred attachment position as a fraction of the main axis |
| `node_days` | days | 3.85 | 0.69 | 2.35 | 5.65 | Time between successive main stem nodes after establishment |
| `seedling_rate` | ratio | 1 | 0.15 | 0.68 | 1.42 | Multiplier on early node and cotyledon times. Larger is slower |
| `extension_days` | days | 14.5 | 3.1 | 8 | 23 | Time scale for an internode to reach its length |
| `thicken_days` | days | 52 | 11 | 26 | 83 | Time scale for radial growth |
| `branch_start` | days | 27 | 6.5 | 13 | 44 | Nominal release day of a branch at rank 2 |
| `branch_delay` | days | 3.2 | 1.3 | 0.8 | 6.2 | Added release time per rank above rank 2 |
| `branch_rate` | ratio | 1.13 | 0.2 | 0.7 | 1.65 | Multiplier on node interval along laterals. Larger is slower |

### Shoot form

| Control | Unit | Center | SD | Low | High | Effect |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `internode_scale` | ratio | 0.96 | 0.202 | 0.51 | 1.54 | Length multiplier shared by all axes |
| `internode_profile` | ratio | 0.48 | 0.33 | -0.22 | 1.2 | Shifts relative elongation from lower to higher internodes |
| `basal_length` | m | 0.038 | 0.008 | 0.021 | 0.062 | Reference length of the first segment before scaling |
| `stem_radius` | m | 0.004 | 0.00085 | 0.0022 | 0.0075 | Reference main stem radius before taper and swelling |
| `taper` | fraction | 0.51 | 0.12 | 0.22 | 0.78 | Fractional reduction in radius towards the tip |
| `lean` | rad | 0 | 0.125 | -0.33 | 0.33 | Signed stem inclination coefficient in the starting direction |
| `sweep` | rad | 0 | 0.155 | -0.38 | 0.38 | Signed change in transverse slope along the main stem |
| `crook` | ratio | 1 | 0.36 | 0.1 | 2 | Strength of local departures from the main direction |
| `divergence` | rad | 3.34 | 0.247 | 2.67 | 3.94 | Azimuth increment between successive leaf insertions |
| `azimuth_noise` | rad | 0.5 | 0.18 | 0.12 | 0.94 | Amplitude of variation in leaf and axil azimuth |
| `branch_length` | ratio | 0.91 | 0.21 | 0.42 | 1.5 | Multiplier on lateral internode length |
| `branch_angle` | rad | 0.65 | 0.25 | 0.22 | 1.22 | Initial departure of laterals from vertical |
| `branch_turn` | ratio | 0.38 | 0.175 | 0.08 | 0.86 | Rate at which laterals turn upright per rank |
| `branch_girth` | ratio | 0.6 | 0.1 | 0.36 | 0.82 | Branch radius relative to the main stem |

### Leaves and support

| Control | Unit | Center | SD | Low | High | Effect |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `cotyledon_scale` | ratio | 1 | 0.16 | 0.58 | 1.45 | Size of the two cotyledons |
| `cotyledon_drop` | days | 18 | 3.1 | 11 | 26 | End of cotyledon shrinkage |
| `simple_drop` | days | 35 | 6.5 | 20 | 52 | Nominal loss day for the first two simple leaves |
| `petiole_scale` | ratio | 1 | 0.235 | 0.44 | 1.65 | Multiplier on petiole length |
| `petiole_angle` | rad | 0.38 | 0.27 | -0.12 | 0.99 | Elevation of a trifoliate petiole above horizontal |
| `petiole_arch` | ratio | 0.085 | 0.053 | -0.044 | 0.21 | Vertical arch coefficient relative to petiole length |
| `support_scale` | ratio | 1 | 0.17 | 0.58 | 1.55 | Stipule size, stalk thickness and pulvinus size |
| `rachis_length` | m | 0.021 | 0.005 | 0.009 | 0.036 | Reference length of the terminal leaflet support |
| `petiole_days` | days | 11.6 | 2.7 | 6 | 19 | Duration of petiole elongation |
| `leaf_scale` | ratio | 1 | 0.197 | 0.52 | 1.54 | Multiplier on blade length and width |
| `leaf_ratio` | fraction | 0.614 | 0.126 | 0.33 | 0.86 | Width divided by length of a trifoliate blade |
| `leaf_fan` | rad | 1.39 | 0.185 | 0.86 | 1.68 | Angle of each side leaflet away from the terminal leaflet |
| `lateral_ratio` | ratio | 0.835 | 0.081 | 0.62 | 1.04 | Side leaflet length relative to the terminal leaflet |
| `leaf_pitch` | rad | 0.3 | 0.225 | -0.13 | 0.84 | Initial elevation of an open leaflet |
| `leaf_sag` | rad | 0.635 | 0.24 | 0.17 | 1.14 | Downward bend along a leaflet |
| `leaf_roll` | rad | 0 | 0.205 | -0.52 | 0.52 | Rotation about the blade midrib |
| `leaf_twist` | rad | 0 | 0.245 | -0.62 | 0.62 | Change in roll along the length of a blade |
| `leaf_fold` | rad | 0.15 | 0.084 | 0.018 | 0.39 | Transverse fold remaining after opening |
| `leaf_turn` | rad | 0 | 0.16 | -0.42 | 0.42 | Signed sideways bend along a blade |
| `leaf_asym` | ratio | 0 | 0.055 | -0.13 | 0.13 | Signed difference between the two sides of a blade |
| `leaf_ripple` | ratio | 1 | 0.39 | 0.14 | 1.96 | Strength of surface ripples |
| `blade_days` | days | 11 | 2.45 | 6.2 | 18 | Time for the blade to expand |
| `open_days` | days | 8.6 | 2.2 | 4 | 14 | Time until a leaflet unfolds |
| `last_drop` | days | 114 | 8 | 92 | 124.8 | Latest leaf loss day, also anchors pod drying |
| `drop_span` | days | 38 | 11 | 13 | 58 | Spread of loss dates from early to late leaves |
| `senesce_days` | days | 15.5 | 4.2 | 7 | 27 | Period of ageing before leaf loss |
| `fall_days` | days | 4 | 1.4 | 1.4 | 8 | Final downward motion before shedding |

### Flowering

| Control | Unit | Center | SD | Low | High | Effect |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `flower_start` | days | 38 | 6.5 | 26 | 56 | Earliest nominal bloom day |
| `flower_window` | days | 24 | 5.7 | 13 | 40 | Time window for starting new racemes |
| `flower_rank` | count | 5 | 1.3 | 3 | 8 | Main stem rank around which bloom starts |
| `flower_step` | days | 1.52 | 0.62 | 0.36 | 3.4 | Additional days to bloom per rank from the first flowering zone |
| `raceme_length` | m | 0.025 | 0.0075 | 0.011 | 0.046 | Reference length of a flower cluster axis |
| `raceme_angle` | rad | 0.9 | 0.26 | 0.32 | 1.37 | Elevation of the flower cluster axis |
| `pedicels` | count | 5 | 1.05 | 3 | 8 | Target number of flower positions per cluster |
| `pedicel_length` | m | 0.0082 | 0.0019 | 0.004 | 0.0135 | Reference length of an individual flower stalk |
| `floret_gap` | days | 1.34 | 0.375 | 0.58 | 2.4 | Interval between neighbouring blooms within a cluster |
| `bud_days` | days | 4 | 0.87 | 2.3 | 6.3 | Bud development time before bloom |
| `bloom_days` | days | 3.5 | 0.91 | 1.9 | 6 | Time from nominal bloom until petal loss |
| `flower_scale` | ratio | 1 | 0.175 | 0.62 | 1.47 | Multiplier on flower size |
| `retention` | probability | 0.485 | 0.135 | 0.18 | 0.81 | Base fruit set probability before position and load corrections |

### One pod per retained flower

| Control | Unit | Center | SD | Low | High | Effect |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| `pod_start` | days | 2.2 | 0.61 | 1.1 | 3.8 | Delay from bloom to pod emergence |
| `pod_days` | days | 19 | 3.9 | 11 | 30 | Pod elongation time |
| `pod_length` | m | 0.044 | 0.0067 | 0.027 | 0.064 | Reference mature pod chord length |
| `pod_width` | m | 0.0094 | 0.00155 | 0.0058 | 0.014 | Full nominal shell width before drying |
| `pod_thickness` | m | 0.007 | 0.0014 | 0.004 | 0.0102 | Full nominal shell thickness before drying |
| `pod_bow` | ratio | 0.086 | 0.049 | -0.045 | 0.205 | Signed pod bow coefficient relative to current length |
| `pod_angle` | rad | 1.1 | 0.24 | 0.47 | 1.53 | Downward rotation of the developing pod |
| `pod_roll` | rad | 0 | 0.37 | -0.98 | 0.98 | Rotation of the pod cross section |
| `pod_taper` | ratio | 0.365 | 0.1 | 0.18 | 0.64 | Profile taper towards the ends of a pod |
| `pod_relief` | fraction | 0.19 | 0.075 | 0.02 | 0.38 | Strength of the surface undulations as the pod fills |
| `plump_days` | days | 20 | 4.6 | 10 | 30 | Duration of pod thickening |
| `dry_days` | days | 22 | 5 | 11 | 34 | Nominal drying interval leading up to final leaf loss |
