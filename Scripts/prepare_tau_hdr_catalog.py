"""Scan every clear catalog JPG, select skies by visible-sun elevation, and prepare RAW HDRs."""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack
import csv
from datetime import datetime
import hashlib
from io import BytesIO
import itertools
import json
from pathlib import Path
import sys
from zipfile import ZipFile

import numpy as np
from PIL import Image, ImageDraw

sys.path.insert(0, str(Path(__file__).resolve().parent))
import prepare_tau_hdr_skies as base


OUT = base.ROOT / "out/tau_current/hdr_catalog_paired_20261123"
COARSE_SCAN = base.ROOT / "out/gopro-sky/july-noon-review/daylight_scan.csv"
FULL_RESOLUTION_BURSTS = base.ROOT / "out/gopro-sky/july-noon-review/clear_bursts_full_resolution.csv"
SCAN_FIELDS = (
    "capture_id", "camera_time", "cloud_pct", "archive", "jpg_member", "raw_member", "jpg_sha256",
    "predicted_x_px", "predicted_y_px", "sun_x_px", "sun_y_px", "source_elevation_deg",
    "source_panorama_longitude_deg", "detected_sun_x_px", "detected_sun_y_px", "detection_to_cohort_px",
    "center_sensitivity_px", "prediction_error_px", "sun_core_pixels", "phase", "localized",
    "eligible", "exclusion_reason",
)
MANIFEST_FIELDS = (
    "date", "time_mst", "hdr_file", "rotation_deg", "elevation_error_deg", "sky_id", "match_status",
    "target_elevation_deg", "target_azimuth_deg", "source_camera_time", "source_elevation_deg",
    "source_panorama_longitude_deg", "source_sun_x_px", "source_sun_y_px", "source_detected_sun_x_px",
    "source_detected_sun_y_px", "source_cohort_residual_px", "source_center_sensitivity_px", "source_cloud_pct",
    "jpg_sha256", "hdr_sha256", "raw_sha256", "elevation_tolerance_deg", "elevation_error_definition",
    "rotation_definition", "handedness_correction", "horizon_calibration", "sun_center_method", "source_site",
    "source_camera_cardinal_pose", "lower_hemisphere", "absolute_radiometric_calibration", "limitations",
)

# Burst-level negative decisions are based on the three full-resolution review
# sheets. Lens water is static through a burst; cloud exclusions name only
# cases where the direct disk is not reliably isolated in the reviewed frame.
BURST_EXCLUSIONS = {
    "G318": "distributed round lens-water marks in the solar/usable sky region",
    "G319": "substantial cloud field near the sun plus circular lens marks",
    "G340": "substantial cirrus field crosses the solar neighborhood",
    "G341": "diffuse cloud/cirrus crosses the solar neighborhood",
    "G342": "diffuse cloud/cirrus crosses the solar neighborhood",
    "G338": "cirrus veil and contrail field across the dome",
    "G172": "bright-cloud false localization; direct solar disk not reliably isolated",
    "G218": "thin cloud veil covers most of the dome and solar neighborhood",
    "G009": "diffuse horizon cloud surrounds the low solar disk",
    "G289": "cirrus veil covers most of the dome",
    "G337": "cirrus field crosses the solar neighborhood",
    "G251": "solar disk intersects a substantial horizon cloud field",
    "G227": "solar disk intersects a substantial horizon cloud field",
    "G122": "dense lens-water droplets cover the dome",
    "G169": "dense lens-water droplets cover the central dome",
    "G193": "dense lens-water droplets cover the dome",
    "G217": "dense lens-water droplets cover the dome",
    "G288": "dense lens-water droplets cover the dome",
    "G360": "dense lens-water droplets cover the dome",
    "G361": "dense lens-water droplets cover the dome",
    "G362": "dense lens-water droplets cover the dome",
    "G363": "dense lens-water droplets cover the dome",
    "G364": "dense lens-water droplets cover the dome",
    "G365": "dense lens-water droplets cover the dome",
    "G366": "dense lens-water droplets cover the dome",
    "G367": "dense lens-water droplets cover the dome",
    "G368": "dense lens-water droplets cover the dome",
    "G369": "dense lens-water droplets cover the dome",
    "G370": "no localized direct solar disk in the full-resolution review",
    "G180": "no localized direct solar disk in the full-resolution review",
    "G359": "no localized direct solar disk in the full-resolution review",
    "G275": "no localized direct solar disk in the full-resolution review",
}


def read_coarse(path: Path = COARSE_SCAN) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def read_full_resolution_bursts(path: Path = FULL_RESOLUTION_BURSTS) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def eligible_catalog_rows(rows: list[dict[str, str]]) -> list[dict[str, str]]:
    return [row for row in rows if row["status"] == "candidate" and row["raw_member"] and
            row["cloud_pct"] and float(row["cloud_pct"]) <= 3]


def smooth_burst_predictions(rows: list[dict[str, str]], coarse: list[dict[str, str]]) -> dict[str, tuple[float, float]]:
    ids = {row["capture_id"] for row in rows}
    measured = [row for row in coarse if row["capture_id"] in ids and row["x"] and row["y"]]
    bursts = []
    for (_, date), group in itertools.groupby(sorted(measured, key=lambda row: (row["capture_id"][:4], row["camera_time"])),
                                               key=lambda row: (row["capture_id"][:4], row["camera_time"][:10])):
        group = list(group)
        stamp = datetime.fromisoformat(group[len(group) // 2]["camera_time"])
        bursts.append({"prefix": group[0]["capture_id"][:4], "date": date,
                       "minute": stamp.hour * 60 + stamp.minute + stamp.second / 60,
                       "x": float(np.median([float(row["x"]) for row in group])),
                       "y": float(np.median([float(row["y"]) for row in group]))})
    predictions = {}
    for date, group in itertools.groupby(sorted(bursts, key=lambda row: (row["date"], row["minute"])), key=lambda row: row["date"]):
        day = list(group)
        for index, burst in enumerate(day):
            predicted = np.array([burst["x"], burst["y"]])
            reference = None
            if 0 < index < len(day) - 1:
                left, right = day[index - 1], day[index + 1]
                weight = (burst["minute"] - left["minute"]) / (right["minute"] - left["minute"])
                reference = (1 - weight) * np.array([left["x"], left["y"]]) + weight * np.array([right["x"], right["y"]])
            elif index >= 2:
                left, right = day[index - 2], day[index - 1]
                rate = (np.array([right["x"], right["y"]]) - np.array([left["x"], left["y"]])) / (right["minute"] - left["minute"])
                reference = np.array([right["x"], right["y"]]) + rate * (burst["minute"] - right["minute"])
            elif index + 2 < len(day):
                left, right = day[index + 1], day[index + 2]
                rate = (np.array([right["x"], right["y"]]) - np.array([left["x"], left["y"]])) / (right["minute"] - left["minute"])
                reference = np.array([left["x"], left["y"]]) - rate * (left["minute"] - burst["minute"])
            if reference is not None and np.linalg.norm(predicted - reference) > 250:
                predicted = reference
            predictions[burst["prefix"]] = (float(predicted[0]), float(predicted[1]))
    return predictions


def burst_predictions(rows: list[dict[str, str]]) -> dict[str, tuple[float, float]]:
    predictions = smooth_burst_predictions(rows, read_coarse())
    predictions.update({row["capture_id"][:4]: (float(row["x"]), float(row["y"]))
                        for row in read_full_resolution_bursts() if row["x"] and row["y"]})
    return predictions


def _connected_center(mask: np.ndarray, predicted: tuple[float, float]) -> tuple[float, float, int]:
    ys, xs = np.nonzero(mask)
    if len(xs) < 80:
        raise ValueError("no coherent full-resolution clipped solar core near temporal prediction")
    index = int(np.argmin((xs - predicted[0]) ** 2 + (ys - predicted[1]) ** 2))
    flooded = Image.fromarray(mask.astype(np.uint8)).copy()
    ImageDraw.floodfill(flooded, (int(xs[index]), int(ys[index])), 2, thresh=0)
    component_y, component_x = np.nonzero(np.asarray(flooded) == 2)
    if len(component_x) < 80:
        raise ValueError("full-resolution bright component is too small")
    return float(np.median(component_x)), float(np.median(component_y)), len(component_x)


def localize_full_resolution(rgb: np.ndarray, predicted: tuple[float, float]) -> tuple[float, float, int, float, float]:
    px, py = predicted
    y0, y1 = max(0, min(rgb.shape[0], round(py - 260))), max(0, min(rgb.shape[0], round(py + 261)))
    x0, x1 = max(0, min(rgb.shape[1], round(px - 260))), max(0, min(rgb.shape[1], round(px + 261)))
    if y0 >= y1 or x0 >= x1:
        raise ValueError("temporal sun prediction is outside the image")
    crop = rgb[y0:y1, x0:x1]
    yy, xx = np.ogrid[y0:y1, x0:x1]
    low = crop.min(axis=2)
    neutral = (crop.max(axis=2) - low) <= 28
    search = np.hypot(xx - px, yy - py) <= 250
    centers = {}
    for threshold in (232, 238, 244):
        try:
            cx, cy, count = _connected_center((low >= threshold) & neutral & search, (px - x0, py - y0))
            centers[threshold] = (cx + x0, cy + y0, count)
        except ValueError:
            pass
    if 238 not in centers:
        raise ValueError("no coherent full-resolution clipped solar core near temporal prediction")
    x, y, count = centers[238]
    sensitivity = max((np.hypot(cx - x, cy - y) for cx, cy, _ in centers.values()), default=0)
    return x, y, count, float(np.hypot(x - px, y - py)), float(sensitivity)


def scan_archive(group: list[dict[str, str]], predictions: dict[str, tuple[float, float]]) -> list[dict[str, object]]:
    results = []
    with ExitStack() as stack:
        archives = {}
        for row in group:
            local = Path(row["jpg_file"]) if row["jpg_file"] else None
            if local and local.is_file():
                data = local.read_bytes()
            else:
                if row["archive"] not in archives:
                    archives[row["archive"]] = stack.enter_context(ZipFile(row["archive"]))
                archive = archives[row["archive"]]
                data = archive.read(row["jpg_member"])
            result = {key: row[key] for key in ("capture_id", "camera_time", "cloud_pct", "archive", "jpg_member", "raw_member")}
            result["jpg_sha256"] = hashlib.sha256(data).hexdigest()
            predicted = predictions.get(row["capture_id"][:4])
            if predicted is None:
                result.update(localized=False, eligible=False,
                              exclusion_reason="no localized direct solar disk in the full-resolution review")
                results.append(result)
                continue
            result.update(predicted_x_px=round(predicted[0], 2), predicted_y_px=round(predicted[1], 2))
            try:
                with Image.open(BytesIO(data)) as image:
                    rgb = np.asarray(image.convert("RGB"))
                x, y, core, error, sensitivity = localize_full_resolution(rgb, predicted)
                elevation, longitude = base.sun_angles(x, y)
                exclusion = BURST_EXCLUSIONS.get(row["capture_id"][:4], "")
                result.update(sun_x_px=round(x, 2), sun_y_px=round(y, 2), source_elevation_deg=round(elevation, 4),
                              source_panorama_longitude_deg=round(longitude, 4), prediction_error_px=round(error, 2),
                              center_sensitivity_px=round(sensitivity, 2), sun_core_pixels=core, localized=True,
                              eligible=not exclusion, exclusion_reason=exclusion)
            except ValueError as exception:
                result.update(localized=False, eligible=False, exclusion_reason=str(exception))
            results.append(result)
    return results


def add_phase(rows: list[dict[str, object]]) -> None:
    localized = [row for row in rows if row.get("localized")]
    for _, group in itertools.groupby(sorted(localized, key=lambda row: str(row["camera_time"])),
                                      key=lambda row: str(row["camera_time"])[:10]):
        day = list(group)
        bursts = []
        for prefix, members in itertools.groupby(sorted(day, key=lambda row: str(row["capture_id"])),
                                                  key=lambda row: str(row["capture_id"])[:4]):
            members = list(members)
            bursts.append((prefix, members, datetime.fromisoformat(str(members[len(members) // 2]["camera_time"])),
                           float(members[0]["source_elevation_deg"])))
        peak_elevation = max(burst[3] for burst in bursts)
        peak_time = min((burst[2] for burst in bursts if abs(burst[3] - peak_elevation) < .1))
        for _, members, stamp, elevation in bursts:
            phase = "noon" if abs(elevation - peak_elevation) < .1 else ("morning" if stamp < peak_time else "afternoon")
            for row in members:
                row["phase"] = phase


def stabilize_burst_centers(rows: list[dict[str, object]], maximum_deviation_px: float = 20) -> None:
    localized = [row for row in rows if row.get("localized")]
    for _, group in itertools.groupby(sorted(localized, key=lambda row: str(row["capture_id"])),
                                      key=lambda row: str(row["capture_id"])[:4]):
        burst = list(group)
        raw = np.array([[float(row["sun_x_px"]), float(row["sun_y_px"])] for row in burst])
        stamps = [datetime.fromisoformat(str(row["camera_time"])) for row in burst]
        times = np.array([(stamp - stamps[0]).total_seconds() for stamp in stamps])
        pair_x, pair_y = [], []
        for left in range(len(burst)):
            for right in range(left + 1, len(burst)):
                delta = times[right] - times[left]
                if delta:
                    pair_x.append((raw[right, 0] - raw[left, 0]) / delta)
                    pair_y.append((raw[right, 1] - raw[left, 1]) / delta)
        slopes = np.array([np.median(pair_x), np.median(pair_y)]) if pair_x else np.zeros(2)
        intercepts = np.median(raw - times[:, None] * slopes, axis=0)
        track = intercepts + times[:, None] * slopes
        inliers = np.linalg.norm(raw - track, axis=1) <= maximum_deviation_px
        if inliers.sum() >= 3:
            track = np.column_stack([np.polyval(np.polyfit(times[inliers], raw[inliers, axis], 1), times)
                                     for axis in range(2)])
        for row, point, center in zip(burst, raw, track):
            elevation, longitude = base.sun_angles(float(center[0]), float(center[1]))
            deviation = float(np.linalg.norm(point - center))
            row.update(detected_sun_x_px=row["sun_x_px"], detected_sun_y_px=row["sun_y_px"],
                       detection_to_cohort_px=round(deviation, 2), sun_x_px=round(float(center[0]), 2),
                       sun_y_px=round(float(center[1]), 2), source_elevation_deg=round(elevation, 4),
                       source_panorama_longitude_deg=round(longitude, 4))
            if deviation > maximum_deviation_px and row.get("eligible"):
                row.update(eligible=False, exclusion_reason=(
                    f"per-frame solar-core center is {deviation:.1f}px from robust burst cohort "
                    f"(>{maximum_deviation_px:g}px)"))


def scan(output: Path = OUT) -> list[dict[str, object]]:
    output.mkdir(parents=True, exist_ok=True)
    rows = eligible_catalog_rows(base.read_rows())
    predictions = burst_predictions(rows)
    groups = [list(group) for _, group in itertools.groupby(rows, key=lambda row: row["archive"])]
    with ThreadPoolExecutor(max_workers=6) as pool:
        measured = [row for batch in pool.map(lambda group: scan_archive(group, predictions), groups) for row in batch]
    stabilize_burst_centers(measured)
    add_phase(measured)
    with (output / "full_resolution_candidates.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=SCAN_FIELDS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(measured)
    write_burst_quality(output)
    return measured


def write_burst_quality(output: Path) -> None:
    fields = ("burst_prefix", "representative_id", "representative_camera_time", "cloud_pct", "decision", "reason", "evidence")
    records = []
    for row in read_full_resolution_bursts():
        prefix = row["capture_id"][:4]
        reason = BURST_EXCLUSIONS.get(prefix, "")
        records.append({"burst_prefix": prefix, "representative_id": row["capture_id"],
                        "representative_camera_time": row["camera_time"], "cloud_pct": row["cloud_pct"],
                        "decision": "excluded" if reason else "eligible", "reason": reason or "visible direct sun; no significant obstruction in representative",
                        "evidence": f"clear_sun_height_review_{(len(records) // 18) * 18:02d}.jpg"})
    with (output / "burst_quality.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(records)


def read_scan(output: Path = OUT) -> list[dict[str, object]]:
    with (output / "full_resolution_candidates.csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        row["localized"] = row["localized"].lower() == "true"
        row["eligible"] = row["eligible"].lower() == "true"
    return rows


def choose(target: dict[str, str], candidates: list[dict[str, object]]) -> dict[str, object]:
    phase = "morning" if float(target["azimuth_deg"]) < 180 else "afternoon"
    return min((row for row in candidates if row["eligible"]), key=lambda row: (
        abs(float(row["source_elevation_deg"]) - float(target["elevation_deg"])),
        row.get("phase") not in (phase, "noon"), float(row["center_sensitivity_px"]),
        float(row["detection_to_cohort_px"]),
        float(row["cloud_pct"]), str(row["capture_id"])))


def preliminary_selection(candidates: list[dict[str, object]], output: Path = OUT) -> list[dict[str, object]]:
    selected = []
    for date, path in base.TARGET_FILES.items():
        with path.open(encoding="utf-8", newline="") as stream:
            targets = [row for row in csv.DictReader(stream) if row["valid"].lower() == "true"]
        for target in targets:
            source = choose(target, candidates)
            error = float(source["source_elevation_deg"]) - float(target["elevation_deg"])
            selected.append({"date": date, "time_mst": target["time_mst"], "sky_id": source["capture_id"],
                             "target_elevation_deg": target["elevation_deg"], "target_azimuth_deg": target["azimuth_deg"],
                             "source_camera_time": source["camera_time"], "source_elevation_deg": source["source_elevation_deg"],
                             "source_panorama_longitude_deg": source["source_panorama_longitude_deg"],
                             "elevation_error_deg": round(error, 4),
                             "rotation_deg": round(base.rotation_for(float(source["source_panorama_longitude_deg"]),
                                                                      float(target["azimuth_deg"])), 4),
                             "match_status": "matched" if abs(error) <= base.ELEVATION_TOLERANCE else "closest_available",
                             "cloud_pct": source["cloud_pct"], "prediction_error_px": source["prediction_error_px"],
                             "detection_to_cohort_px": source["detection_to_cohort_px"],
                             "center_sensitivity_px": source["center_sensitivity_px"],
                             "sun_core_pixels": source["sun_core_pixels"], "jpg_sha256": source["jpg_sha256"]})
    fields = list(selected[0])
    with (output / "preliminary_selection.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(selected)
    return selected


def jpg_image(row: dict[str, str]) -> Image.Image:
    local = Path(row["jpg_file"]) if row["jpg_file"] else None
    if local and local.is_file():
        return Image.open(local).convert("RGB")
    with ZipFile(row["archive"]) as archive:
        return Image.open(BytesIO(archive.read(row["jpg_member"]))).convert("RGB")


def winner_gallery(selection: list[dict[str, object]], candidates: list[dict[str, object]], output: Path = OUT) -> None:
    catalog = {row["capture_id"]: row for row in base.read_rows()}
    measured = {str(row["capture_id"]): row for row in candidates}
    winners = sorted({str(row["sky_id"]) for row in selection}, key=lambda sky_id: float(measured[sky_id]["source_elevation_deg"]), reverse=True)
    tile_w, tile_h, columns = 310, 310, 4
    canvas = Image.new("RGB", (tile_w * columns, tile_h * ((len(winners) + columns - 1) // columns)), "white")
    draw = ImageDraw.Draw(canvas)
    for index, sky_id in enumerate(winners):
        source = measured[sky_id]
        image = jpg_image(catalog[sky_id])
        scale = min(tile_w / image.width, (tile_h - 58) / image.height)
        image = image.resize((round(image.width * scale), round(image.height * scale)), Image.Resampling.LANCZOS)
        x0, y0 = index % columns * tile_w, index // columns * tile_h
        canvas.paste(image, (x0, y0 + 58))
        sx, sy = float(source["sun_x_px"]) * scale + x0, float(source["sun_y_px"]) * scale + y0 + 58
        draw.ellipse((sx - 7, sy - 7, sx + 7, sy + 7), outline=(230, 30, 30), width=2)
        draw.text((x0 + 3, y0 + 3), f'{sky_id} {str(source["camera_time"])[5:16]}  {source["phase"]}', fill="black")
        draw.text((x0 + 3, y0 + 21), f'elev {float(source["source_elevation_deg"]):.2f}  cloud {source["cloud_pct"]}%  '
                  f'cohort delta {source["detection_to_cohort_px"]}px', fill="black")
        uses = [row for row in selection if row["sky_id"] == sky_id]
        draw.text((x0 + 3, y0 + 39), f'{len(uses)} slots; max |resid| {max(abs(float(row["elevation_error_deg"])) for row in uses):.2f}', fill="black")
    canvas.save(output / "ranked_winners_gallery.jpg", quality=92)


def winner_sun_closeups(selection: list[dict[str, object]], candidates: list[dict[str, object]], output: Path = OUT) -> None:
    catalog = {row["capture_id"]: row for row in base.read_rows()}
    measured = {str(row["capture_id"]): row for row in candidates}
    winners = sorted({str(row["sky_id"]) for row in selection}, key=lambda sky_id: float(measured[sky_id]["source_elevation_deg"]), reverse=True)
    tile, label, columns = 300, 42, 5
    canvas = Image.new("RGB", (tile * columns, (tile + label) * ((len(winners) + columns - 1) // columns)), "white")
    draw = ImageDraw.Draw(canvas)
    for index, sky_id in enumerate(winners):
        source = measured[sky_id]
        image = jpg_image(catalog[sky_id])
        sx, sy = float(source["sun_x_px"]), float(source["sun_y_px"])
        crop = image.crop((round(sx - 300), round(sy - 300), round(sx + 300), round(sy + 300))).resize((tile, tile), Image.Resampling.LANCZOS)
        x0, y0 = index % columns * tile, index // columns * (tile + label)
        canvas.paste(crop, (x0, y0 + label))
        draw.line((x0 + 130, y0 + label + 150, x0 + 170, y0 + label + 150), fill=(230, 30, 30), width=2)
        draw.line((x0 + 150, y0 + label + 130, x0 + 150, y0 + label + 170), fill=(230, 30, 30), width=2)
        draw.text((x0 + 3, y0 + 3), f'{sky_id} elev {float(source["source_elevation_deg"]):.2f}', fill="black")
        draw.text((x0 + 3, y0 + 21), f'cohort {source["detection_to_cohort_px"]}px; thresholds {source["center_sensitivity_px"]}px', fill="black")
    canvas.save(output / "ranked_winner_sun_closeups.jpg", quality=95)


def read_preliminary(output: Path = OUT) -> list[dict[str, str]]:
    with (output / "preliminary_selection.csv").open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def prepare(selection: list[dict[str, str]], candidates: list[dict[str, object]], output: Path = OUT) -> None:
    catalog = {row["capture_id"]: row for row in base.read_rows()}
    measured = {str(row["capture_id"]): row for row in candidates}
    prepared = {}
    for sky_id in sorted({row["sky_id"] for row in selection}):
        row = measured[sky_id]
        source = {
            "sky_id": sky_id, "source_camera_time": row["camera_time"],
            "source_cloud_pct": float(row["cloud_pct"]), "elevation_deg": float(row["source_elevation_deg"]),
            "panorama_longitude_deg": float(row["source_panorama_longitude_deg"]),
            "sun_x_px": float(row["sun_x_px"]), "sun_y_px": float(row["sun_y_px"]),
            "sun_core_pixels_full_resolution": int(row["sun_core_pixels"]), "phase": row["phase"],
        }
        prepared[sky_id] = base.prepare_hdr(catalog[sky_id], source, output)
    limitations = ("source site and cardinal camera pose unknown; camera-frame longitude only; equidistant horizon model "
                   "is approximate; source center is a robust short-burst fit to connected saturated components; "
                   "single-exposure linear RAW is not absolute-radiometric; lower hemisphere is synthetic; no sun warping")
    manifest = []
    for selected in selection:
        sky_id = selected["sky_id"]
        source = measured[sky_id]
        hdr = prepared[sky_id]
        manifest.append({
            "date": selected["date"], "time_mst": selected["time_mst"], "hdr_file": hdr["hdr_file"],
            "rotation_deg": selected["rotation_deg"], "elevation_error_deg": selected["elevation_error_deg"],
            "sky_id": sky_id, "match_status": selected["match_status"],
            "target_elevation_deg": selected["target_elevation_deg"], "target_azimuth_deg": selected["target_azimuth_deg"],
            "source_camera_time": source["camera_time"], "source_elevation_deg": source["source_elevation_deg"],
            "source_panorama_longitude_deg": source["source_panorama_longitude_deg"],
            "source_sun_x_px": source["sun_x_px"], "source_sun_y_px": source["sun_y_px"],
            "source_detected_sun_x_px": source["detected_sun_x_px"],
            "source_detected_sun_y_px": source["detected_sun_y_px"],
            "source_cohort_residual_px": source["detection_to_cohort_px"],
            "source_center_sensitivity_px": source["center_sensitivity_px"], "source_cloud_pct": source["cloud_pct"],
            "jpg_sha256": source["jpg_sha256"], "hdr_sha256": hdr["hdr_sha256"], "raw_sha256": hdr["raw_sha256"],
            "elevation_tolerance_deg": base.ELEVATION_TOLERANCE,
            "elevation_error_definition": "source_visible_sun_elevation_minus_target_elevation",
            "rotation_definition": "source_panorama_longitude_minus_target_field_azimuth; verified shader/GPU sign",
            "handedness_correction": "none; converter longitude increases over observed morning-to-evening track",
            "horizon_calibration": "center=(2787.1,2429.5)px radius=2350px; 146 visible-horizon samples; MAD=8px",
            "sun_center_method": "connected neutral-saturated component at 238/255; 232/244 sensitivity; robust linear burst track",
            "source_site": "unknown", "source_camera_cardinal_pose": "unknown",
            "lower_hemisphere": "synthetic", "absolute_radiometric_calibration": "false", "limitations": limitations,
        })
    manifest_path = output / "sky_manifest.csv"
    with manifest_path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=MANIFEST_FIELDS)
        writer.writeheader()
        writer.writerows(manifest)
    base.write_chart(manifest, output / "sky_selection_chart.png")
    inputs = [base.INDEX, COARSE_SCAN, FULL_RESOLUTION_BURSTS, Path(__file__), output / "full_resolution_candidates.csv",
              output / "preliminary_selection.csv", output / "burst_quality.csv", *base.TARGET_FILES.values()]
    counts = {date: sum(row["date"] == date for row in manifest) for date in base.TARGET_FILES}
    if len(manifest) != 52 or counts != {"2021-07-26": 25, "2021-09-21": 27}:
        raise ValueError(f"unexpected manifest coverage: {counts}")
    audit = {
        "frozen_manifest_sha256": base.digest(manifest_path), "rows": len(manifest), "date_counts": counts,
        "unique_hdr_sources": len(prepared), "matched": sum(row["match_status"] == "matched" for row in manifest),
        "closest_available": sum(row["match_status"] == "closest_available" for row in manifest),
        "input_sha256": {str(path.resolve()): base.digest(path) for path in inputs},
        "selection_rule": "minimum absolute signed elevation residual; source phase, threshold sensitivity, burst-fit residual, cloud estimate, ID are tie-breakers",
        "quality_rule": "catalog candidate with RAW, cloud<=3%; visible connected solar core; reviewed burst has no significant water, cloud, or disk obstruction",
        "review_evidence": ["clear_sun_height_review_00.jpg", "clear_sun_height_review_18.jpg", "clear_sun_height_review_36.jpg",
                            "ranked_winners_gallery.jpg", "ranked_winner_sun_closeups.jpg", "burst_quality.csv"],
        "source_access": "local JPG/GPR files when present, otherwise members read directly from the indexed local camera ZIP archive",
        "no_warping": True, "source_site": "unknown", "source_camera_cardinal_pose": "unknown",
    }
    (output / "preparation_audit.json").write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("scan", "select", "scan-select", "prepare"))
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args()
    output = args.output.resolve()
    candidates = scan(output) if args.action in ("scan", "scan-select") else read_scan(output)
    if args.action in ("select", "scan-select"):
        selection = preliminary_selection(candidates, output)
        winner_gallery(selection, candidates, output)
        winner_sun_closeups(selection, candidates, output)
        summary = {"catalog_candidates": len(candidates), "localized": sum(bool(row["localized"]) for row in candidates),
                   "quality_eligible": sum(bool(row["eligible"]) for row in candidates),
                   "selected_unique": len({row["sky_id"] for row in selection}),
                   "matched": sum(row["match_status"] == "matched" for row in selection),
                   "closest_available": sum(row["match_status"] == "closest_available" for row in selection)}
        (output / "preliminary_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    elif args.action == "prepare":
        prepare(read_preliminary(output), candidates, output)


if __name__ == "__main__":
    main()
