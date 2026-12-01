"""Index the UIUC daytime sky photos and prepare selected GoPro RAWs as engine environment maps."""
import argparse
import csv
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, time, timezone
from functools import lru_cache
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace
from zipfile import ZipFile

import numpy as np
from PIL import Image


ROOT = Path(__file__).resolve().parents[1]
SKY = ROOT / "out/gopro-sky"
CAMERA = Path("D:/UIUCGoProCamera")
INDEX = SKY / "catalog/sky_index.csv"
MEASURE = ("cloud_pct", "cloud_pct_strict", "cloud_pct_loose", "sky_solid_angle_pct")


@lru_cache(maxsize=8)
def geometry(width, height):
    # Equidistant lens and inscribed circle as in capture_gopro_soybean.py.
    y, x = np.ogrid[:height, :width]
    radius = (height - 1) / 2
    u, v = (x - (width - 1) / 2) / radius, (y - radius) / radius
    theta = np.hypot(u, v) * np.pi / 2
    mask = theta <= np.deg2rad(75)
    mask &= ~((u > .70) & (np.abs(v - .065) < .06))
    mask &= ~((v > .60) & (u < -.31) & (np.abs(u + .68 * v) < .05))
    solid_angle = np.sinc(theta / np.pi) * (np.pi / (2 * radius)) ** 2
    return mask, solid_angle


def cloud_cover(rgb):
    """Threshold sensitivity is a diagnostic, not a confidence interval."""
    h, w = rgb.shape[:2]
    mask, weight = geometry(w, h)
    rgb = rgb.astype(np.float32)
    red, green, blue = rgb.transpose(2, 0, 1)
    # Mask clipped white cores. Broad saturated regions could be overcast and need review.
    clipped = np.minimum(np.minimum(red, green), blue) >= 248
    clipped_pct = 100 * weight[clipped & mask].sum() / weight[mask].sum()
    if clipped_pct <= 3:
        mask = mask & ~clipped
    if np.median(green[mask]) < 30:
        return {}, "too_dark"
    ratio = red[mask] / np.maximum(blue[mask], 1)
    weights = weight[mask]
    area = weights.sum()
    main, strict, loose = (100 * weights[ratio >= threshold].sum() / area for threshold in (.86, .90, .82))
    quality = "saturation_review" if clipped_pct > 3 else "threshold_sensitive" if loose - strict > 15 else "candidate"
    return dict(zip(MEASURE, (round(main, 1), round(strict, 1), round(loose, 1),
                              round(100 * area / (2 * np.pi), 1)))), quality


def capture_row(archive, jpg, raw, local_jpg, local_raw, stream):
    row = dict(capture_id=Path(jpg).stem, camera_time="", utc_time="", status="", **dict.fromkeys(MEASURE, ""),
               archive=str(archive), jpg_member=jpg, raw_member=raw, jpg_file=str(local_jpg or ""),
               raw_file=str(local_raw or ""), hdr_file="", jpg_derived_hdr="")
    with Image.open(stream) as image:
        exif = image.getexif().get_ifd(0x8769)
        stamp, offset = exif.get(36867), exif.get(36881)
        if not stamp:
            row["status"] = "missing_time"
            return row
        dt = datetime.strptime(stamp, "%Y:%m:%d %H:%M:%S")
        row["camera_time"] = dt.isoformat()
        if offset:
            dt = datetime.fromisoformat(dt.isoformat() + offset)
            row.update(camera_time=dt.isoformat(), utc_time=dt.astimezone(timezone.utc).isoformat())
        if not time(7) <= dt.time() < time(19):
            row["status"] = "outside_daytime_window"
            return row
        if exif.get(33434) and exif.get(34855) and float(exif[33434]) * exif[34855] / 100 > .02:
            row["status"] = "low_light_or_setup"
            return row
        if image.size != (5568, 4872) or image.getexif().get(274, 1) != 1:
            row["status"] = "geometry_review"
            return row
        image.draft("RGB", (256, 224))
        thumb = image.convert("RGB").resize((256, 224), Image.Resampling.BOX)
        metrics, row["status"] = cloud_cover(np.asarray(thumb))
        row.update(metrics)
        return row


def index_archive(archive):
    folder = archive.parent / archive.stem
    loose = {p.name.upper(): p for p in folder.rglob("*") if p.suffix.lower() in (".jpg", ".gpr")}
    rows = []
    with ZipFile(archive) as z:
        files = {name.upper(): name for name in z.namelist() if "__MACOSX" not in name and not Path(name).name.startswith("._")}
        for key, jpg in sorted(files.items()):
            if not key.endswith(".JPG"):
                continue
            raw = files.get(key[:-4] + ".GPR", "")
            local_jpg, local_raw = loose.get(Path(jpg).name.upper()), loose.get(Path(raw).name.upper())
            with (local_jpg.open("rb") if local_jpg else z.open(jpg)) as stream:
                rows.append(capture_row(archive, jpg, raw, local_jpg, local_raw, stream))
    print(f"{archive.name}: {len(rows)} captures", flush=True)
    return rows


def known_hdrs(camera, index):
    linear, jpeg = {}, {}
    for meta in sorted(SKY.glob("*/settings.json")) + sorted((index.parent / "hdr").glob("*/settings.json")):
        settings = json.loads(meta.read_text())
        if settings.get("gamma") != [1, 1] or "input" not in settings:
            continue
        stem = Path(settings["input"]).stem
        hdr = meta.parent / (stem + "_latlong.hdr")
        if hdr.is_file():
            linear[stem] = str(hdr)
    for meta in (camera / "latlong_output").glob("*_latlong.json"):
        settings = json.loads(meta.read_text())
        if Path(settings["input"]).suffix.lower() in (".jpg", ".jpeg") and settings.get("hdr"):
            hdr = Path(settings["hdr"])
            if hdr.is_file():
                jpeg[Path(settings["input"]).stem] = str(hdr)
    return linear, jpeg


def write_index(rows, camera, index):
    if not rows:
        raise ValueError("No GoPro captures found")
    linear, jpeg = known_hdrs(camera, index)
    with Path(__file__).with_name("gopro_sky_reviews.csv").open(encoding="utf-8", newline="") as f:
        reviews = {r["capture_id"]: r["review"] for r in csv.DictReader(f)}
    index.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile("w", encoding="utf-8", newline="", delete=False, dir=index.parent) as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys([*rows[0], "visual_review"])))
        writer.writeheader()
        for r in rows:
            review = reviews.get(r["capture_id"], "")
            r["visual_review"] = review
            if review == "setup":
                r.update(status="setup", **dict.fromkeys(MEASURE, ""))
            elif review == "lens_artifact" and r["cloud_pct"] != "":
                r["status"] = review
            r.update(hdr_file=linear.get(r["capture_id"], ""), jpg_derived_hdr=jpeg.get(r["capture_id"], ""))
            writer.writerow(r)
    os.replace(f.name, index)


def read_index(index):
    with index.open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))


def select(rows, clock, cloud, minutes, points, limit, ready_only=False):
    target_min = clock.hour * 60 + clock.minute
    matches = []
    for row in rows:
        if row["status"] != "candidate" or not row["raw_member"] or (ready_only and not row["hdr_file"]):
            continue
        dt = datetime.fromisoformat(row["camera_time"])
        delta = abs(dt.hour * 60 + dt.minute + dt.second / 60 - target_min)
        difference = abs(float(row["cloud_pct"]) - cloud)
        if delta <= minutes and difference <= points:
            score = delta / minutes + difference / points
            matches.append((score, row["capture_id"], dt, row))
    chosen = []
    times = []
    for _, _, dt, row in sorted(matches):
        # Adjacent burst images often have the same clouds.
        local_time = dt.replace(tzinfo=None)
        if all(abs((local_time - other).total_seconds()) >= 600 for other in times):
            chosen.append(row)
            times.append(local_time)
            if len(chosen) == limit:
                break
    return chosen


def prepare(row, index, camera):
    folder = index.parent / "hdr"
    folder.mkdir(parents=True, exist_ok=True)
    stem = row["capture_id"]
    existing = known_hdrs(camera, index)[0].get(stem)
    if existing:
        return existing
    if not row["raw_member"]:
        raise ValueError(f"No paired GPR for {stem}")
    sys.path.append(str(SKY / "dependencies"))
    from capture_gopro_soybean import prepare_sky
    with tempfile.TemporaryDirectory(dir=folder) as temp:
        scratch = Path(temp)
        raw = Path(row["raw_file"]) if row["raw_file"] else scratch / (stem + ".GPR")
        if not raw.is_file():
            raw = scratch / (stem + ".GPR")
            with ZipFile(row["archive"]) as z, z.open(row["raw_member"]) as src, raw.open("wb") as dst:
                shutil.copyfileobj(src, dst)
        out = scratch / "output"
        out.mkdir()
        hdr, settings = prepare_sky(SimpleNamespace(input=raw, output=out, converter=camera / "convert_fisheye_sky_to_latlong.py",
            decoder=SKY / "tools/bin/GprToDng.exe", circle=[2783.5, 2435.5, 2435.5], ground_color=[.02, .025, .02]))
        settings.update(input=row["raw_file"] or row["raw_member"], archive=row["archive"], raw_member=row["raw_member"])
        (out / "settings.json").write_text(json.dumps(settings, indent=2))
        (out / (stem + ".DNG")).unlink()
        out.rename(folder / stem)
    return str(folder / stem / hdr.name)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--camera", type=Path, default=CAMERA)
    parser.add_argument("--index", type=Path, default=INDEX)
    sub = parser.add_subparsers(dest="action", required=True)
    sub.add_parser("build")
    find = sub.add_parser("select")
    find.add_argument("--time", required=True, type=time.fromisoformat, help="camera local time, HH:MM")
    find.add_argument("--cloud", required=True, type=float, help="estimated cloud percent")
    find.add_argument("--minutes", type=float, default=30)
    find.add_argument("--points", type=float, default=10)
    find.add_argument("--limit", type=int, default=5)
    find.add_argument("--ready-only", action="store_true")
    sub.add_parser("prepare").add_argument("capture_id")
    args = parser.parse_args()
    index, camera = args.index.resolve(), args.camera.resolve()
    if args.action == "build":
        archives = sorted(camera.glob("[0-9][0-9][0-9]GOPRO.zip"))
        with ThreadPoolExecutor(max_workers=4) as pool:
            rows = [row for batch in pool.map(index_archive, archives) for row in batch]
        if len({r["capture_id"] for r in rows}) != len(rows):
            raise ValueError("Duplicate capture IDs")
        write_index(sorted(rows, key=lambda r: (r["camera_time"], r["capture_id"])), camera, index)
    elif args.action == "select":
        if not 0 <= args.cloud <= 100 or min(args.minutes, args.points, args.limit) <= 0:
            parser.error("Cloud percent must be 0 to 100 and search tolerances and limit must be positive")
        results = select(read_index(index), args.time, args.cloud, args.minutes, args.points, args.limit, args.ready_only)
        for r in results:
            print(r["capture_id"], r["camera_time"], r["cloud_pct"] + "%", r["hdr_file"] or "prepare from GPR")
        if not results:
            print("No capture within the requested time and cloud tolerances.")
    else:
        rows = read_index(index)
        row = next((r for r in rows if r["capture_id"] == args.capture_id), None)
        if row is None:
            parser.error("Unknown capture ID")
        print(prepare(row, index, camera))
        write_index(read_index(index), camera, index)


if __name__ == "__main__":
    main()
