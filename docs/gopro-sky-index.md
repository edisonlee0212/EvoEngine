# Selecting GoPro skies for PARbar illumination

The catalog is `out/gopro-sky/catalog/sky_index.csv`. Each row identifies a camera exposure in the nine `D:/UIUCGoProCamera/*GOPRO.zip` archives. The JPG supplies EXIF and the cloud estimate. Its paired GPR supplies the linear RGB environment. A row includes the archive and both member names even when the files have not been extracted.

The inventory contains 7,759 paired captures across 19 dates from August 14 to September 2, 2025. Every timestamp has the EXIF offset UTC−05:00. Cloud estimates are available for 3,911 captures, of which 3,302 pass the default selection criteria. Burst photos can describe the same sky.

## Look up and prepare a sky

Run from the repository root with the evoengine Python environment. For example, the following command finds up to five distinct captures within 30 minutes of 12:30 camera time and within 10 percentage points of 40% cloud. It ranks by normalized time and cloud differences and spaces results at least ten minutes apart on a given day.

```powershell
python Scripts/gopro_sky_index.py select --time 12:30 --cloud 40
```

Use `--ready-only` to return only linear HDRs already on disk. For any other candidate, run `python Scripts/gopro_sky_index.py prepare CAPTURE_ID`. This reads the selected GPR, including directly from its archive, applies the soybean experiment's linear RAW conversion, and records the resulting HDR path in the index. The output includes a preview, conversion settings and the GPR hash. Use `hdr_file` with the engine's Scene environment-map lighting. The separate `jpg_derived_hdr` column identifies older environment maps made from camera-processed JPGs. Rebuild the catalog with `python Scripts/gopro_sky_index.py build`.

Three checked examples loaded successfully through `PyDigitalAgriculture.ConfigureCurrentSceneCudaEnvironmentMapForCapture` in a PARbar project.

| Capture | Camera time (UTC−05:00) | Estimated cloudy fraction |
| --- | --- | ---: |
| G1706994 | 2025-08-24 08:20 | 0.3% |
| G1276044 | 2025-08-22 12:30 | 53.0% |
| G2659081 | 2025-08-28 08:26 | 93.9% |

## Reading the estimates

- `camera_time` is EXIF DateTimeOriginal with its recorded UTC offset. `utc_time` is the same instant in UTC. Query hours refer to the camera clock.
- `cloud_pct` estimates the fraction of the analyzed sky directions that are cloudy. The mask covers elevations above 15° with the existing uncalibrated 180° equidistant lens model. It omits narrow support regions and clipped white cores when they cover at most 3% of the mask. Each pixel is weighted by its solid angle. `sky_solid_angle_pct` gives the analyzed fraction of the entire upper hemisphere.
- The threshold uses red divided by blue in the **camera JPG**. The central estimate uses 0.86. The strict and loose estimates use 0.90 and 0.82. Their spread measures sensitivity to that choice. The red/blue method, including its difficulties near the sun and with thin clouds, is described by [Long et al. (2006)](https://journals.ametsoc.org/view/journals/atot/23/5/jtech1875_1.xml).
- Every capture keeps its timestamp. The daytime screen accepts 07:00–18:59 camera time and excludes very dark images and exposures longer than 0.02 s after scaling shutter time by ISO/100. The selector skips frames with more than 3% clipped sky or more than 15 percentage points of threshold sensitivity. Known setup and lens-obstructed photos are flagged using `Scripts/gopro_sky_reviews.csv`. A blank `visual_review` means the frame has not been individually inspected. Check the preview for lens droplets, residual horizon obstructions, haze, and whether the sun is visible.
- The captures date from 2025. For a 2021 PARbar simulation, record the chosen sky as a lighting scenario. Match solar elevation and azimuth separately if shadow direction matters. The image rotation and absolute irradiance require independent calibration.

## Applying a sky to the PARbar field

The field uses +X for north, +Z for east and +Y for up. The field sun tables give azimuth clockwise from north. After leveling and establishing the handedness of a panorama, measure the local longitude of the visible sun in that HDR. For a horizontal target azimuth `A`, pass `local_sun_longitude_degrees - A` (modulo 360°) as `rotation_degrees` to `ConfigureCurrentSceneCudaEnvironmentMapForCapture`. The OptiX lookup maps world directions back into the texture. This yaw leaves the solar elevation and the horizon level unchanged.

A two-direction control with a synthetic sky and a one-metre post checked the sign in the installed OptiX pipeline. A disk at local longitude 32° and elevation 43° appeared in the requested world directions after rotations of −73° (azimuth 105°) and −218° (azimuth 250°). On both sides of noon, the post occluded the disk at 94% of the predicted shadow length, and the disk was visible at 106% and on the opposite side. The control and camera readbacks are in `out/tau_current/hdr_clear_paired/geometry_check`. This checks the engine's direction convention; the source camera site, physical heading and lens calibration require separate evidence.
