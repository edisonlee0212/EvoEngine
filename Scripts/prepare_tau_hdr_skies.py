"""Select clear measured skies by visible-sun elevation and prepare paired HDRs."""
from __future__ import annotations

import argparse
import csv
from datetime import datetime
import hashlib
import importlib.util
from io import BytesIO
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from zipfile import ZipFile

import numpy as np
from PIL import Image, ImageDraw


ROOT = Path(__file__).resolve().parents[1]
INDEX = ROOT / "out/gopro-sky/catalog/sky_index.csv"
OUT = ROOT / "out/tau_current/hdr_clear_paired"
CAMERA = Path("D:/UIUCGoProCamera")
DECODER = ROOT / "out/gopro-sky/tools/bin/GprToDng.exe"
CONVERTER = CAMERA / "convert_fisheye_sky_to_latlong.py"

# A robust circle fit to 146 unobstructed visible-horizon samples from reviewed
# selected JPGs. Median absolute radial deviation was 8 px; the fitted center
# is only 7 px (0.27 degree) from the nominal optical center.
ZENITH = (2787.1, 2429.5)
HORIZON_RADIUS = 2350.0
ELEVATION_TOLERANCE = 2.0

# Individually reviewed: direct sun retained; no rain-covered lens, people, or
# equipment across the sun; cloud estimate <= 1.6%. Other otherwise close
# frames were rejected for lens water, obstruction, cloud over the sun, or a
# missing direct solar core.
SELECTED_IDS = (
    "G0283835",  # clear/dry morning, low measured elevation
    "G0524349",  # clear/dry morning
    "G0033762",  # clear/dry late morning
    "G0544408",  # clear/dry near daily maximum
)
TARGET_FILES = {
    "2021-07-26": ROOT / "Scripts/tau_diurnal/sun_positions_20210726.csv",
    "2021-09-21": ROOT / "Scripts/tau_diurnal/sun_positions_20210921.csv",
}
MANIFEST_FIELDS = (
    "date", "time_mst", "hdr_file", "rotation_deg", "elevation_error_deg", "sky_id", "match_status",
    "target_elevation_deg", "target_azimuth_deg", "source_camera_time", "source_elevation_deg",
    "source_panorama_longitude_deg", "source_sun_x_px", "source_sun_y_px", "source_cloud_pct", "hdr_sha256",
    "raw_sha256", "elevation_tolerance_deg", "elevation_error_definition", "rotation_definition",
    "handedness_correction", "horizon_calibration", "source_site", "source_camera_cardinal_pose", "limitations",
)


def digest(path: Path) -> str:
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def read_rows(path: Path = INDEX) -> list[dict[str, str]]:
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def read_jpg(row: dict[str, str]) -> Image.Image:
    local = Path(row["jpg_file"]) if row["jpg_file"] else None
    if local and local.is_file():
        return Image.open(local).convert("RGB")
    with ZipFile(row["archive"]) as archive:
        return Image.open(BytesIO(archive.read(row["jpg_member"]))).convert("RGB")


def sun_centroid(rgb: np.ndarray) -> tuple[float, float, int]:
    """Locate the clipped solar core by a robust cluster median."""
    height, width = rgb.shape[:2]
    scale = min(1.0, 900 / width)
    small = (np.asarray(Image.fromarray(rgb).resize(
        (round(width * scale), round(height * scale)), Image.Resampling.BOX)) if scale < 1 else rgb)
    cx, cy = ZENITH[0] * scale, ZENITH[1] * scale
    yy, xx = np.ogrid[:small.shape[0], :small.shape[1]]
    interior = np.hypot(xx - cx, yy - cy) < HORIZON_RADIUS * scale * .82
    low = small.min(axis=2)
    spread = small.max(axis=2) - low
    ys, xs = np.nonzero(interior & (low >= 238) & (spread <= 28))
    if len(xs) < 8:
        raise ValueError("no compact clipped sun core")
    cell = max(4, round(36 * scale))
    bins_x = (small.shape[1] + cell - 1) // cell
    keys = (ys // cell) * bins_x + xs // cell
    unique, counts = np.unique(keys, return_counts=True)
    key = unique[np.argmax(counts)]
    seed_x, seed_y = (key % bins_x + .5) * cell, (key // bins_x + .5) * cell
    close = np.hypot(xs - seed_x, ys - seed_y) <= max(10, 90 * scale)
    if close.sum() < 8:
        raise ValueError("sun core is not spatially coherent")
    return float(np.median(xs[close]) / scale), float(np.median(ys[close]) / scale), int(close.sum())


def sun_angles(x: float, y: float) -> tuple[float, float]:
    dx, dy = x - ZENITH[0], y - ZENITH[1]
    elevation = 90 * (1 - np.hypot(dx, dy) / HORIZON_RADIUS)
    # This is exactly the source longitude used by the existing converter:
    # sx=cx+r*sin(lon), sy=cy+r*cos(lon). It increases over the observed
    # morning-to-evening track, so no reflection is needed.
    longitude = np.degrees(np.arctan2(dx, dy)) % 360
    return float(elevation), float(longitude)


def rotation_for(source_azimuth: float, target_azimuth: float) -> float:
    # Shader world direction = RotateY(local direction, +rotation), which maps
    # clockwise field azimuth A to A - rotation.
    return (source_azimuth - target_azimuth + 180) % 360 - 180


def choose_source(target: dict[str, str], sources: list[dict[str, object]]) -> dict[str, object]:
    target_elevation = float(target["elevation_deg"])
    target_morning = float(target["azimuth_deg"]) < 180
    return min(sources, key=lambda source: (
        abs(float(source["elevation_deg"]) - target_elevation),
        bool(source["morning"]) != target_morning,
        str(source["sky_id"]),
    ))


def extract_raw(row: dict[str, str], destination: Path) -> Path:
    local = Path(row["raw_file"]) if row["raw_file"] else None
    if local and local.is_file():
        shutil.copyfile(local, destination)
    else:
        with ZipFile(row["archive"]) as archive, archive.open(row["raw_member"]) as source, destination.open("wb") as out:
            shutil.copyfileobj(source, out)
    return destination


def load_converter():
    spec = importlib.util.spec_from_file_location("tau_sky_converter", CONVERTER)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader
    spec.loader.exec_module(module)
    return module


def prepare_hdr(row: dict[str, str], source: dict[str, object], output: Path) -> dict[str, object]:
    stem = row["capture_id"]
    hdr = output / f"{stem}_horizon_calibrated.hdr"
    metadata_path = output / f"{stem}_horizon_calibrated.json"
    if hdr.is_file() and metadata_path.is_file():
        metadata = json.loads(metadata_path.read_text(encoding="utf-8"))
        if metadata.get("hdr_sha256") == digest(hdr):
            return metadata
    sys.path.insert(0, str(ROOT / "out/gopro-sky/dependencies"))
    import rawpy
    converter = load_converter()
    with tempfile.TemporaryDirectory(dir=output) as temporary:
        raw = extract_raw(row, Path(temporary) / f"{stem}.GPR")
        raw_sha256 = digest(raw)
        dng = Path(temporary) / f"{stem}.DNG"
        subprocess.run([str(DECODER), str(raw), str(dng)], check=True)
        with rawpy.imread(str(dng)) as image:
            rgb = image.postprocess(output_bps=16, no_auto_bright=True, use_camera_wb=True, gamma=(1, 1))
            raw_settings = {"white_level": image.white_level, "black_levels": image.black_level_per_channel,
                            "camera_white_balance": image.camera_whitebalance}
        rgb = rgb.astype(np.float32) / 65535
        latlong, valid = converter.convert(rgb, 4096, 2048, ZENITH[0], ZENITH[1], HORIZON_RADIUS,
                                           0, 0, 180, "equidistant", (.02, .025, .02))
        converter.save_radiance_hdr(hdr, latlong)
        converter.save_preview(output / f"{stem}_horizon_calibrated_preview.jpg", latlong)
    metadata = {
        **source, "hdr_file": str(hdr.resolve()), "hdr_sha256": digest(hdr), "raw_sha256": raw_sha256,
        "raw": raw_settings, "dimensions": [4096, 2048], "projection": "equidistant",
        "zenith_px": ZENITH, "horizon_radius_px": HORIZON_RADIUS, "horizontal_flip": False,
        "lower_hemisphere_measured": False,
        "absolute_radiometric_calibration": False,
    }
    metadata_path.write_text(json.dumps(metadata, indent=2) + "\n", encoding="utf-8")
    return metadata


def source_records(rows: list[dict[str, str]]) -> list[dict[str, object]]:
    indexed = {row["capture_id"]: row for row in rows}
    records = []
    for sky_id in SELECTED_IDS:
        row = indexed[sky_id]
        x, y, core = sun_centroid(np.asarray(read_jpg(row)))
        elevation, azimuth = sun_angles(x, y)
        records.append({
            "sky_id": sky_id, "source_camera_time": row["camera_time"], "source_cloud_pct": float(row["cloud_pct"]),
            "elevation_deg": elevation, "panorama_longitude_deg": azimuth, "sun_x_px": x, "sun_y_px": y,
            "sun_core_pixels_downsampled": core, "morning": datetime.fromisoformat(row["camera_time"]).hour < 13,
        })
    return records


def write_strip(rows: list[dict[str, str]], sources: list[dict[str, object]], output: Path) -> None:
    indexed = {row["capture_id"]: row for row in rows}
    tile_w, tile_h = 360, 350
    canvas = Image.new("RGB", (tile_w * 3, tile_h * 2), "white")
    draw = ImageDraw.Draw(canvas)
    for index, source in enumerate(sources):
        image = read_jpg(indexed[str(source["sky_id"])])
        scale = min(tile_w / image.width, (tile_h - 66) / image.height)
        image = image.resize((round(image.width * scale), round(image.height * scale)), Image.Resampling.LANCZOS)
        x0, y0 = index % 3 * tile_w, index // 3 * tile_h
        canvas.paste(image, (x0, y0 + 62))
        sx, sy = float(source["sun_x_px"]) * scale + x0, float(source["sun_y_px"]) * scale + y0 + 62
        draw.ellipse((sx - 8, sy - 8, sx + 8, sy + 8), outline=(220, 30, 30), width=2)
        draw.text((x0 + 4, y0 + 4), f'{source["sky_id"]}  {str(source["source_camera_time"])[5:16]}', fill="black")
        draw.text((x0 + 4, y0 + 26), f'elev {float(source["elevation_deg"]):.2f}  '
                  f'longitude {float(source["panorama_longitude_deg"]):.1f}  cloud {source["source_cloud_pct"]}%', fill="black")
    canvas.save(output, quality=92)


def write_chart(manifest: list[dict[str, object]], output: Path) -> None:
    import matplotlib.pyplot as plt
    from matplotlib.ticker import FuncFormatter, MultipleLocator

    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharex=True, sharey=True, layout="constrained")
    for ax, date in zip(axes, TARGET_FILES):
        rows = [row for row in manifest if row["date"] == date]
        clocks = [datetime.strptime(str(r["time_mst"]), "%H:%M") for r in rows]
        hours = np.array([t.hour + t.minute / 60 for t in clocks])
        field = np.array([float(r["target_elevation_deg"]) for r in rows])
        photo = np.array([float(r["source_elevation_deg"]) for r in rows])
        matched = np.array([r["match_status"] == "matched" for r in rows])
        ax.vlines(hours, field, photo, color="#c6c9cc", linewidth=0.9)
        ax.plot(hours, field, lw=1.6, color="#253f65", label="Field sun position")
        ax.scatter(hours[matched], photo[matched], s=23, color="#187859", label="HDR within 2°", zorder=3)
        ax.scatter(hours[~matched], photo[~matched], marker="x", s=28, color="#b46324", label="HDR outside 2°", zorder=3)
        ax.set(title=datetime.fromisoformat(date).strftime("%d %B %Y"), xlabel="Local time (MST)", ylim=(26,80))
        ax.xaxis.set_major_locator(MultipleLocator(2))
        ax.xaxis.set_major_formatter(FuncFormatter(lambda hour, _: f"{hour:.0f}:00"))
        ax.grid(axis="y", alpha=.2)
    axes[0].set_ylabel("Solar elevation (°)")
    fig.legend(*axes[0].get_legend_handles_labels(), loc="outside lower center", ncol=3, frameon=False)
    fig.savefig(output, dpi=160)
    plt.close(fig)


def write_orientation_audit(rows: list[dict[str, str]], output: Path) -> None:
    indexed = {row["capture_id"]: row for row in rows}
    audit = []
    for sky_id in ("G3611169", "G3641236", "G3671301"):
        row = indexed[sky_id]
        x, y, _ = sun_centroid(np.asarray(read_jpg(row)))
        dx, dy = x - ZENITH[0], y - ZENITH[1]
        audit.append({"sky_id": sky_id, "source_camera_time": row["camera_time"],
                      "converter_panorama_longitude_deg": np.degrees(np.arctan2(dx, dy)) % 360})
    with output.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=audit[0])
        writer.writeheader()
        writer.writerows(audit)


def prepare(output: Path = OUT) -> None:
    output.mkdir(parents=True, exist_ok=True)
    rows = read_rows()
    indexed = {row["capture_id"]: row for row in rows}
    sources = source_records(rows)
    prepared = {str(source["sky_id"]): prepare_hdr(indexed[str(source["sky_id"])], source, output)
                for source in sources}
    manifest = []
    limitation = ("source site and cardinal camera pose unknown; source azimuth is camera-frame; local horizon/equidistant "
                  "projection approximate; single-exposure linear RAW is not absolute-radiometric; lower hemisphere synthetic")
    for date, path in TARGET_FILES.items():
        with path.open(encoding="utf-8", newline="") as stream:
            targets = [row for row in csv.DictReader(stream) if row["valid"].lower() == "true"]
        for target in targets:
            source = choose_source(target, sources)
            prepared_source = prepared[str(source["sky_id"])]
            error = float(source["elevation_deg"]) - float(target["elevation_deg"])
            manifest.append({
                "date": date, "time_mst": target["time_mst"], "hdr_file": prepared_source["hdr_file"],
                "rotation_deg": round(rotation_for(float(source["panorama_longitude_deg"]), float(target["azimuth_deg"])), 3),
                "elevation_error_deg": round(error, 3), "sky_id": source["sky_id"],
                "match_status": "matched" if abs(error) <= ELEVATION_TOLERANCE else "closest_available",
                "target_elevation_deg": target["elevation_deg"], "target_azimuth_deg": target["azimuth_deg"],
                "source_camera_time": source["source_camera_time"],
                "source_elevation_deg": round(float(source["elevation_deg"]), 3),
                "source_panorama_longitude_deg": round(float(source["panorama_longitude_deg"]), 3),
                "source_sun_x_px": round(float(source["sun_x_px"]), 2), "source_sun_y_px": round(float(source["sun_y_px"]), 2),
                "source_cloud_pct": source["source_cloud_pct"], "hdr_sha256": prepared_source["hdr_sha256"],
                "raw_sha256": prepared_source["raw_sha256"], "elevation_tolerance_deg": ELEVATION_TOLERANCE,
                "elevation_error_definition": "source_visible_sun_elevation_minus_target_elevation",
                "rotation_definition": "source_panorama_longitude_minus_target_field_azimuth; verified shader/GPU sign",
                "handedness_correction": "none; converter longitude increases over observed morning-to-evening track",
                "horizon_calibration": "center=(2787.1,2429.5)px radius=2350px; 146 visible-horizon samples; MAD=8px",
                "source_site": "unknown", "source_camera_cardinal_pose": "unknown", "limitations": limitation,
            })
    with (output / "sky_manifest.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=MANIFEST_FIELDS)
        writer.writeheader()
        writer.writerows(manifest)
    write_strip(rows, sources, output / "selected_sky_strip.jpg")
    write_chart(manifest, output / "sky_selection_chart.png")
    write_orientation_audit(rows, output / "orientation_audit.csv")
    clear = [row for row in rows if row["status"] == "candidate" and float(row["cloud_pct"]) <= 3]
    bursts = []
    for row in clear:
        stamp = datetime.fromisoformat(row["camera_time"])
        if not bursts or (stamp - datetime.fromisoformat(bursts[-1][-1]["camera_time"])).total_seconds() > 300:
            bursts.append([row])
        else:
            bursts[-1].append(row)
    screening = {
        "catalog_candidates_at_or_below_3pct_cloud": len(clear),
        "distinct_burst_opportunities_reviewed": len(bursts),
        "selected_ids": list(SELECTED_IDS),
        "near_gap_rejections": {
            "G3180243": "distributed round lens-water marks in full selected strip",
            "G3190245": "distributed round lens-water marks in full selected strip",
            "G1015483/G1025509": "person/equipment at horizon and lens artifacts",
            "G2198065": "overcast/thin-cloud field; 6.9% catalog cloud estimate",
            "G3621191": "lens covered by round water marks",
        },
        "selection_rule": "minimum absolute visible-sun elevation error first; morning/afternoon preference only as a tie-breaker",
        "sun_detection": "median of coherent clipped-neutral solar-core cluster; never a single brightest pixel",
    }
    (output / "source_screening.json").write_text(json.dumps(screening, indent=2) + "\n", encoding="utf-8")
    summary = {
        "manifest_rows": len(manifest), "valid_target_rows": {date: sum(r["date"] == date for r in manifest) for date in TARGET_FILES},
        "unique_hdrs": len(prepared), "matched": sum(r["match_status"] == "matched" for r in manifest),
        "closest_available": sum(r["match_status"] == "closest_available" for r in manifest),
        "maximum_selected_source_elevation_deg": max(float(s["elevation_deg"]) for s in sources),
        "notes": [
            "Selection minimizes absolute visible-sun elevation error across all individually eligible source captures; morning/afternoon is secondary.",
            "High-elevation July targets above the measured source maximum remain explicitly closest_available.",
            "The same frozen manifest/HDR table is intended for both comparison modes.",
            limitation,
        ],
    }
    (output / "manifest_summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["prepare"])
    parser.add_argument("--output", type=Path, default=OUT)
    args = parser.parse_args()
    if args.action == "prepare":
        prepare(args.output.resolve())


if __name__ == "__main__":
    main()
