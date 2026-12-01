"""Render chronological north-up HDR sky montages and daily sun-path summaries."""
from __future__ import annotations

import argparse
import csv
import hashlib
from io import BytesIO
import json
import math
from pathlib import Path
import re
import shutil
from zipfile import ZipFile

import numpy as np
from PIL import Image, ImageDraw, ImageFont


ROOT = Path(__file__).resolve().parents[1]
DEFAULT_MANIFEST = ROOT / "out/tau_current/hdr_catalog_paired_20261123/sky_manifest.csv"
DEFAULT_OUTPUT = DEFAULT_MANIFEST.parent
SKY_INDEX = ROOT / "out/gopro-sky/catalog/sky_index.csv"
SOURCE_COLOR = (220, 35, 105)
TARGET_COLOR = (255, 186, 35)


def local_longitude(world_azimuth_deg: np.ndarray | float, rotation_deg: float):
    return (np.asarray(world_azimuth_deg) + rotation_deg) % 360.0


def world_azimuth(local_longitude_deg: float, rotation_deg: float) -> float:
    return (local_longitude_deg - rotation_deg) % 360.0


def disk_xy(azimuth_deg: np.ndarray | float, elevation_deg: np.ndarray | float, radius: float,
            center: tuple[float, float]):
    azimuth = np.radians(azimuth_deg)
    distance = radius * (90.0 - np.asarray(elevation_deg)) / 90.0
    return center[0] + distance * np.sin(azimuth), center[1] - distance * np.cos(azimuth)


def angular_distance(az1: float, el1: float, az2: float, el2: float) -> float:
    a1, e1, a2, e2 = map(math.radians, (az1, el1, az2, el2))
    cosine = math.sin(e1) * math.sin(e2) + math.cos(e1) * math.cos(e2) * math.cos(a1 - a2)
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def read_rgbe(path: Path) -> np.ndarray:
    with path.open("rb") as stream:
        if stream.readline().strip() != b"#?RADIANCE":
            raise ValueError(f"Not a Radiance HDR: {path}")
        while stream.readline().strip():
            pass
        resolution = stream.readline().decode("ascii").strip()
        match = re.fullmatch(r"-Y (\d+) \+X (\d+)", resolution)
        if not match:
            raise ValueError(f"Unsupported HDR orientation {resolution!r}: {path}")
        height, width = map(int, match.groups())
        payload = np.frombuffer(stream.read(), dtype=np.uint8)
    if payload.size != height * width * 4:
        raise ValueError(f"Only the prepared flat RGBE payload is supported: {path}")
    rgbe = payload.reshape(height, width, 4)
    exponent = rgbe[..., 3].astype(np.int16)
    scale = np.where(exponent > 0, np.ldexp(1.0, exponent - (128 + 8)), 0.0).astype(np.float32)
    return rgbe[..., :3].astype(np.float32) * scale[..., None]


def bilinear_latlong(hdr: np.ndarray, longitude_deg: np.ndarray, elevation_deg: np.ndarray) -> np.ndarray:
    height, width = hdr.shape[:2]
    x = ((longitude_deg + 180.0) % 360.0) / 360.0 * width - 0.5
    y = (90.0 - elevation_deg) / 180.0 * height - 0.5
    x0 = np.floor(x).astype(np.int32) % width
    y0 = np.clip(np.floor(y).astype(np.int32), 0, height - 1)
    x1 = (x0 + 1) % width
    y1 = np.clip(y0 + 1, 0, height - 1)
    wx = (x - np.floor(x))[..., None]
    wy = (y - np.floor(y))[..., None]
    top = hdr[y0, x0] * (1.0 - wx) + hdr[y0, x1] * wx
    bottom = hdr[y1, x0] * (1.0 - wx) + hdr[y1, x1] * wx
    return top * (1.0 - wy) + bottom * wy


def render_disk(hdr: np.ndarray, rotation_deg: float, size: int = 260) -> Image.Image:
    y, x = np.mgrid[:size, :size].astype(np.float32)
    center = (size - 1) * 0.5
    dx, dy = x - center, y - center
    radius = size * 0.455
    normalized = np.hypot(dx, dy) / radius
    inside = normalized <= 1.0
    elevation = 90.0 * (1.0 - normalized)
    world_azimuth_deg = np.degrees(np.arctan2(dx, -dy)) % 360.0
    rgb = bilinear_latlong(hdr, local_longitude(world_azimuth_deg, rotation_deg), elevation)
    luminance = rgb[..., 0] * 0.2126 + rgb[..., 1] * 0.7152 + rgb[..., 2] * 0.0722
    exposure = max(float(np.percentile(luminance[inside], 78)), 1e-5)
    display = np.power(np.maximum(rgb, 0.0) / (np.maximum(rgb, 0.0) + exposure), 1.0 / 2.2)
    display[~inside] = (0.96, 0.97, 0.98)
    return Image.fromarray(np.clip(display * 255.0, 0, 255).astype(np.uint8), "RGB")


def peak_check(hdr: np.ndarray, expected_longitude: float, expected_elevation: float) -> tuple[float, float, float]:
    height, width = hdr.shape[:2]
    luminance = hdr[..., 0] * 0.2126 + hdr[..., 1] * 0.7152 + hdr[..., 2] * 0.0722
    expected_x = ((expected_longitude + 180.0) % 360.0) / 360.0 * width - 0.5
    expected_y = (90.0 - expected_elevation) / 180.0 * height - 0.5
    radius = max(16, round(width * 8.0 / 360.0))
    ys = np.arange(max(0, round(expected_y) - radius), min(height, round(expected_y) + radius + 1))
    offsets = np.arange(-radius, radius + 1)
    xs = (round(expected_x) + offsets) % width
    patch = luminance[np.ix_(ys, xs)]
    threshold = np.percentile(patch, 99.5)
    weights = np.maximum(patch - threshold, 0.0)
    if not np.any(weights):
        iy, ix = np.unravel_index(int(np.argmax(patch)), patch.shape)
        centroid_y, centroid_offset = float(ys[iy]), float(offsets[ix])
    else:
        total = float(weights.sum())
        centroid_y = float((weights * ys[:, None]).sum() / total)
        centroid_offset = float((weights * offsets[None, :]).sum() / total)
    centroid_x = (expected_x + centroid_offset) % width
    longitude = (centroid_x + 0.5) / width * 360.0 - 180.0
    elevation = 90.0 - (centroid_y + 0.5) / height * 180.0
    return longitude % 360.0, elevation, angular_distance(expected_longitude, expected_elevation,
                                                           longitude % 360.0, elevation)


def solar_component_check(hdr: np.ndarray, expected_longitude: float, expected_elevation: float):
    height, width = hdr.shape[:2]
    luminance = hdr[..., 0] * 0.2126 + hdr[..., 1] * 0.7152 + hdr[..., 2] * 0.0722
    expected_x = ((expected_longitude + 180.0) % 360.0) / 360.0 * width - 0.5
    expected_y = (90.0 - expected_elevation) / 180.0 * height - 0.5
    search_radius = max(8, round(width * 2.0 / 360.0))
    component_radius = max(16, round(width * 4.0 / 360.0))
    offsets = np.arange(-component_radius, component_radius + 1)
    ys = np.arange(max(0, round(expected_y) - component_radius),
                   min(height, round(expected_y) + component_radius + 1))
    xs = (round(expected_x) + offsets) % width
    patch = luminance[np.ix_(ys, xs)]
    cy = int(np.clip(round(expected_y) - ys[0], 0, len(ys) - 1))
    cx = component_radius
    local = patch[max(0, cy - search_radius):cy + search_radius + 1,
                  max(0, cx - search_radius):cx + search_radius + 1]
    local_y, local_x = np.unravel_index(int(np.argmax(local)), local.shape)
    seed = (max(0, cy - search_radius) + local_y, max(0, cx - search_radius) + local_x)
    solar_peak = float(patch[seed])
    threshold = solar_peak * 0.7
    component = np.zeros(patch.shape, dtype=bool)
    stack = [seed]
    while stack:
        py, px = stack.pop()
        if py < 0 or py >= patch.shape[0] or px < 0 or px >= patch.shape[1] or component[py, px] or patch[py, px] < threshold:
            continue
        component[py, px] = True
        stack.extend(((py - 1, px - 1), (py - 1, px), (py - 1, px + 1), (py, px - 1),
                      (py, px + 1), (py + 1, px - 1), (py + 1, px), (py + 1, px + 1)))
    component_y, component_x = np.nonzero(component)
    centroid_y = float(ys[0] + component_y.mean())
    centroid_offset = float(offsets[0] + component_x.mean())
    centroid_x = (expected_x + centroid_offset) % width
    longitude = ((centroid_x + 0.5) / width * 360.0 - 180.0) % 360.0
    elevation = 90.0 - (centroid_y + 0.5) / height * 180.0
    return (longitude, elevation, angular_distance(expected_longitude, expected_elevation, longitude, elevation),
            solar_peak, float(patch.max()) / max(solar_peak, 1e-20), int(component.sum()))


def read_manifest(path: Path, require_hdr: bool = True) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    required = {"date", "time_mst", "rotation_deg", "sky_id", "target_elevation_deg",
                "target_azimuth_deg", "source_elevation_deg", "source_panorama_longitude_deg"}
    if require_hdr:
        required.add("hdr_file")
    missing = required - set(rows[0] if rows else ())
    if missing:
        raise ValueError(f"Missing manifest columns: {sorted(missing)}")
    return sorted(rows, key=lambda row: (row["date"], row["time_mst"]))


def read_catalog_jpg(row: dict[str, str]) -> Image.Image:
    if row.get("jpg_file") and Path(row["jpg_file"]).is_file():
        return Image.open(row["jpg_file"]).convert("RGB")
    with ZipFile(row["archive"]) as archive:
        return Image.open(BytesIO(archive.read(row["jpg_member"]))).convert("RGB")


def raw_jpg_montages(preliminary: Path, output: Path) -> None:
    rows = read_manifest(preliminary, False)
    with SKY_INDEX.open(encoding="utf-8", newline="") as stream:
        catalog = {row["capture_id"]: row for row in csv.DictReader(stream)}
    output.mkdir(parents=True, exist_ok=True)
    shutil.copy2(preliminary, output / "source_preliminary_selection.csv")
    images = {sky_id: read_catalog_jpg(catalog[sky_id]) for sky_id in {row["sky_id"] for row in rows}}
    for date in sorted({row["date"] for row in rows}):
        dated = [row for row in rows if row["date"] == date]
        columns, tile_w, tile_h, image_h = 5, 300, 330, 244
        canvas = Image.new("RGB", (columns * tile_w, math.ceil(len(dated) / columns) * tile_h + 54), "white")
        draw = ImageDraw.Draw(canvas)
        draw.text((18, 10), f"{date} — selected original JPGs, camera frame (no north reference)",
                  fill=(20, 33, 47), font=font(24, True))
        for index, row in enumerate(dated):
            x0, y0 = index % columns * tile_w + 10, index // columns * tile_h + 54
            source = images[row["sky_id"]]
            scale = min(280 / source.width, image_h / source.height)
            preview = source.resize((round(source.width * scale), round(source.height * scale)), Image.Resampling.LANCZOS)
            px, py = x0 + (280 - preview.width) // 2, y0
            canvas.paste(preview, (px, py))
            distance = 2350.0 * (90.0 - float(row["source_elevation_deg"])) / 90.0
            longitude = math.radians(float(row["source_panorama_longitude_deg"]))
            sx = px + (2787.1 + distance * math.sin(longitude)) * scale
            sy = py + (2429.5 + distance * math.cos(longitude)) * scale
            draw.line((sx - 7, sy, sx + 7, sy), fill="white", width=5)
            draw.line((sx, sy - 7, sx, sy + 7), fill="white", width=5)
            draw.line((sx - 7, sy, sx + 7, sy), fill=SOURCE_COLOR, width=3)
            draw.line((sx, sy - 7, sx, sy + 7), fill=SOURCE_COLOR, width=3)
            draw.text((x0, y0 + image_h + 7), f'{row["time_mst"]}  {row["sky_id"]}', fill=(15, 25, 35),
                      font=font(18, True))
            camera_time = row.get("source_camera_time", "")[5:16].replace("T", " ")
            draw.text((x0, y0 + image_h + 31), f'{camera_time}  elev {float(row["source_elevation_deg"]):.1f}°',
                      fill=(80, 80, 80), font=font(14))
        canvas.save(output / f"raw_jpg_montage_{date}_camera_frame.jpg", quality=93, subsampling=0)


def font(size: int, bold: bool = False):
    name = "arialbd.ttf" if bold else "arial.ttf"
    try:
        return ImageFont.truetype(name, size)
    except OSError:
        return ImageFont.load_default()


def draw_marker(draw: ImageDraw.ImageDraw, xy: tuple[float, float], source: bool) -> None:
    x, y = xy
    if source:
        draw.line((x - 7, y, x + 7, y), fill="white", width=5)
        draw.line((x, y - 7, x, y + 7), fill="white", width=5)
        draw.line((x - 7, y, x + 7, y), fill=SOURCE_COLOR, width=3)
        draw.line((x, y - 7, x, y + 7), fill=SOURCE_COLOR, width=3)
    else:
        draw.ellipse((x - 8, y - 8, x + 8, y + 8), outline="white", width=5)
        draw.ellipse((x - 8, y - 8, x + 8, y + 8), outline=TARGET_COLOR, width=3)


def montage(rows: list[dict[str, str]], output: Path, hdrs: dict[Path, np.ndarray], mapping: list[dict[str, object]],
            applied_rotation: bool = True) -> None:
    columns, tile_w, tile_h, disk_size = 5, 300, 342, 260
    line_count = math.ceil(len(rows) / columns)
    canvas = Image.new("RGB", (columns * tile_w, line_count * tile_h + 54), "white")
    draw = ImageDraw.Draw(canvas)
    frame = "applied field frame — north up, east right" if applied_rotation else "original camera frame — no north reference"
    draw.text((18, 10), f'{rows[0]["date"]} — {frame}', fill=(20, 33, 47), font=font(25, True))
    if applied_rotation:
        draw.text((canvas.width - 410, 18), "photo sun  +    target sun  ○", fill=(50, 50, 50), font=font(15))
    for index, row in enumerate(rows):
        x0 = index % columns * tile_w + 20
        y0 = index // columns * tile_h + 54
        hdr_path = Path(row["hdr_file"])
        rotation = float(row["rotation_deg"]) if applied_rotation else 0.0
        disk = render_disk(hdrs[hdr_path], rotation, disk_size)
        canvas.paste(disk, (x0, y0))
        center = (x0 + (disk_size - 1) / 2, y0 + (disk_size - 1) / 2)
        radius = disk_size * 0.455
        source_az = world_azimuth(float(row["source_panorama_longitude_deg"]), rotation)
        source_xy = disk_xy(source_az, float(row["source_elevation_deg"]), radius, center)
        if applied_rotation:
            target_xy = disk_xy(float(row["target_azimuth_deg"]), float(row["target_elevation_deg"]), radius, center)
            draw_marker(draw, target_xy, False)
        draw_marker(draw, source_xy, True)
        if applied_rotation:
            draw.text((x0 + disk_size // 2 - 6, y0 + 3), "N", fill="white", stroke_width=2,
                      stroke_fill=(20, 20, 20), font=font(15, True))
            draw.text((x0 + disk_size - 17, y0 + disk_size // 2 - 8), "E", fill="white", stroke_width=2,
                      stroke_fill=(20, 20, 20), font=font(15, True))
        else:
            draw.text((x0 + 5, y0 + 4), "camera-frame top", fill="white", stroke_width=2,
                      stroke_fill=(20, 20, 20), font=font(13, True))
        error = float(row.get("elevation_error_deg", float(row["source_elevation_deg"]) -
                                                       float(row["target_elevation_deg"])))
        draw.text((x0, y0 + disk_size + 5), f'{row["time_mst"]}  {row["sky_id"]}', fill=(15, 25, 35),
                  font=font(18, True))
        detail = (f'height Δ {error:+.1f}°  rot {float(row["rotation_deg"]):+.1f}°' if applied_rotation
                  else f'photo lon {float(row["source_panorama_longitude_deg"]):.1f}°  elev {float(row["source_elevation_deg"]):.1f}°')
        draw.text((x0, y0 + disk_size + 28), detail, fill=(80, 80, 80), font=font(14))
        if applied_rotation:
            mapping.append({"date": row["date"], "time_mst": row["time_mst"], "sky_id": row["sky_id"],
                            "hdr_file": str(hdr_path.resolve()), "rotation_deg": row["rotation_deg"],
                            "photo_world_azimuth_deg": round(source_az, 4),
                            "photo_elevation_deg": row["source_elevation_deg"],
                            "target_azimuth_deg": row["target_azimuth_deg"],
                            "target_elevation_deg": row["target_elevation_deg"],
                            "montage_file": str(output.resolve()),
                            "camera_frame_montage_file": str(output.with_name(output.stem + "_camera_frame.png").resolve())})
    canvas.save(output)


def track_overview(rows: list[dict[str, str]], output: Path) -> None:
    size, margin = 760, 62
    canvas = Image.new("RGB", (size, size + 60), (248, 249, 250))
    draw = ImageDraw.Draw(canvas)
    center = (size / 2, size / 2 + 28)
    radius = size / 2 - margin
    draw.ellipse((center[0] - radius, center[1] - radius, center[0] + radius, center[1] + radius),
                 fill=(225, 238, 246), outline=(75, 95, 110), width=2)
    for elevation in (30, 60):
        r = radius * (90 - elevation) / 90
        draw.ellipse((center[0] - r, center[1] - r, center[0] + r, center[1] + r), outline=(175, 190, 200), width=1)
    for label, azimuth in (("N", 0), ("E", 90), ("S", 180), ("W", 270)):
        x, y = disk_xy(azimuth, 0, radius + 22, center)
        draw.text((x - 7, y - 10), label, fill=(20, 35, 45), font=font(18, True))
    targets, sources = [], []
    for row in rows:
        targets.append(disk_xy(float(row["target_azimuth_deg"]), float(row["target_elevation_deg"]), radius, center))
        source_az = world_azimuth(float(row["source_panorama_longitude_deg"]), float(row["rotation_deg"]))
        sources.append(disk_xy(source_az, float(row["source_elevation_deg"]), radius, center))
    draw.line(targets, fill=TARGET_COLOR, width=5, joint="curve")
    draw.line(sources, fill=SOURCE_COLOR, width=3, joint="curve")
    for points, color in ((targets, TARGET_COLOR), (sources, SOURCE_COLOR)):
        dx, dy = points[-1][0] - points[-2][0], points[-1][1] - points[-2][1]
        length = max(math.hypot(dx, dy), 1.0)
        ux, uy = dx / length, dy / length
        tip = points[-1]
        draw.polygon((tip, (tip[0] - 12 * ux + 6 * uy, tip[1] - 12 * uy - 6 * ux),
                      (tip[0] - 12 * ux - 6 * uy, tip[1] - 12 * uy + 6 * ux)), fill=color)
    for index, (row, target, source) in enumerate(zip(rows, targets, sources)):
        draw.line((*target, *source), fill=(120, 125, 130), width=1)
        draw.ellipse((target[0] - 4, target[1] - 4, target[0] + 4, target[1] + 4),
                     outline=TARGET_COLOR, width=2)
        draw.line((source[0] - 4, source[1], source[0] + 4, source[1]), fill=SOURCE_COLOR, width=2)
        draw.line((source[0], source[1] - 4, source[0], source[1] + 4), fill=SOURCE_COLOR, width=2)
        if index % 6 == 0 or index == len(rows) - 1:
            draw.text((target[0] + 8, target[1] - 9), row["time_mst"], fill=(30, 40, 50), font=font(13))
    draw.text((18, 12), f'{rows[0]["date"]} daily sun paths', fill=(20, 33, 47), font=font(25, True))
    draw.text((size - 325, 20), "photo +    ephemeris ○    connector = mismatch", fill=(55, 55, 55), font=font(14))
    canvas.save(output)


def combined_tracks(paths: list[Path], output: Path) -> None:
    panels = [Image.open(path).convert("RGB").resize((520, 560), Image.Resampling.LANCZOS) for path in paths]
    canvas = Image.new("RGB", (1080, 610), "white")
    draw = ImageDraw.Draw(canvas)
    draw.text((20, 10), "Applied photo sun vs ephemeris target", fill=(20, 33, 47), font=font(25, True))
    for index, panel in enumerate(panels):
        canvas.paste(panel, (20 + index * 530, 48))
    canvas.save(output)


def generate(manifest: Path, output: Path) -> None:
    rows = read_manifest(manifest)
    output.mkdir(parents=True, exist_ok=True)
    copied_manifest = output / "source_sky_manifest.csv"
    if manifest.resolve() != copied_manifest.resolve():
        shutil.copy2(manifest, copied_manifest)
    hdrs = {path: read_rgbe(path) for path in sorted({Path(row["hdr_file"]) for row in rows})}
    checks: dict[tuple[Path, float, float], tuple[float, float, float]] = {}
    solar_checks = {}
    for row in rows:
        key = (Path(row["hdr_file"]), float(row["source_panorama_longitude_deg"]),
               float(row["source_elevation_deg"]))
        checks.setdefault(key, peak_check(hdrs[key[0]], key[1], key[2]))
        solar_checks.setdefault(key, solar_component_check(hdrs[key[0]], key[1], key[2]))
    mapping: list[dict[str, object]] = []
    track_paths = []
    for date in sorted({row["date"] for row in rows}):
        dated = [row for row in rows if row["date"] == date]
        applied = output / f"sky_montage_{date}.png"
        montage(dated, applied, hdrs, mapping)
        montage(dated, output / f"sky_montage_{date}_camera_frame.png", hdrs, [], False)
        track_path = output / f"sun_paths_{date}.png"
        track_overview(dated, track_path)
        track_paths.append(track_path)
    combined_tracks(track_paths, output / "sun_paths_both_dates.png")
    for row in mapping:
        key = (Path(str(row["hdr_file"])), float(next(r["source_panorama_longitude_deg"] for r in rows
                    if r["date"] == row["date"] and r["time_mst"] == row["time_mst"])), float(row["photo_elevation_deg"]))
        peak_lon, peak_el, peak_error = checks[key]
        solar_lon, solar_el, solar_error, solar_peak, peak_ratio, component_pixels = solar_checks[key]
        row.update({"hdr_peak_longitude_deg": round(peak_lon, 4), "hdr_peak_elevation_deg": round(peak_el, 4),
                    "hdr_peak_angular_error_deg": round(peak_error, 4),
                    "hdr_solar_component_longitude_deg": round(solar_lon, 4),
                    "hdr_solar_component_elevation_deg": round(solar_el, 4),
                    "hdr_solar_component_angular_error_deg": round(solar_error, 4),
                    "nearby_peak_to_solar_peak_ratio": round(peak_ratio, 4),
                    "solar_component_pixels": component_pixels,
                    "lookup_sign_check": "pass" if solar_error <= 5 else "fail"})
    with (output / "figure_source_mapping.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(mapping[0]))
        writer.writeheader()
        writer.writerows(mapping)
    failures = [row for row in mapping if row["lookup_sign_check"] != "pass"]
    nearby_outliers = [{key: row[key] for key in ("sky_id", "hdr_peak_angular_error_deg",
                                                   "hdr_solar_component_angular_error_deg",
                                                   "nearby_peak_to_solar_peak_ratio", "solar_component_pixels")}
                       for row in {item["sky_id"]: item for item in mapping}.values()
                       if float(row["hdr_peak_angular_error_deg"]) > 5]
    validation = {
        "source_manifest_sha256": hashlib.sha256(manifest.read_bytes()).hexdigest(),
        "rows": len(mapping),
        "lookup_sign": "local_longitude_deg = world_azimuth_deg + rotation_deg; no reflection",
        "lookup_sign_checks_passed": len(mapping) - len(failures),
        "maximum_solar_component_to_manifest_angle_deg": max(float(row["hdr_solar_component_angular_error_deg"])
                                                               for row in mapping),
        "nearby_bright_outliers": nearby_outliers,
        "interpretation": ("Solar-component values measure internal lookup/centroid consistency in the prepared HDR, "
                           "not absolute sun-direction calibration accuracy. Nearby-peak values deliberately preserve "
                           "brighter cloud/flare pixels and are not substituted for the reviewed connected solar core."),
    }
    (output / "figure_validation.json").write_text(json.dumps(validation, indent=2) + "\n", encoding="utf-8")
    if failures:
        raise RuntimeError(f"HDR peak lookup check failed for {len(failures)} manifest rows")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path, default=DEFAULT_MANIFEST)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    parser.add_argument("--preliminary-jpg", action="store_true",
                        help="Render unrotated original-JPG sheets from a preliminary selection CSV.")
    args = parser.parse_args()
    if args.preliminary_jpg:
        raw_jpg_montages(args.manifest.resolve(), args.output.resolve())
    else:
        generate(args.manifest.resolve(), args.output.resolve())


if __name__ == "__main__":
    main()
