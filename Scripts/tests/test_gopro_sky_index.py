import sys
import tempfile
import unittest
from datetime import time
from io import BytesIO
from pathlib import Path
from zipfile import ZipFile

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from gopro_sky_index import cloud_cover, geometry, index_archive, select


class GoProSkyIndexTest(unittest.TestCase):
    def test_archived_capture_uses_exif_offset_and_paired_raw(self):
        image = BytesIO()
        exif = Image.Exif()
        exif[0x8769] = {36867: "2025:08:14 23:30:00", 36881: "-05:00"}
        Image.new("RGB", (8, 8)).save(image, "JPEG", exif=exif)
        with tempfile.TemporaryDirectory() as temp:
            archive = Path(temp) / "100GOPRO.zip"
            with ZipFile(archive, "w") as z:
                z.writestr("100GOPRO/TEST.JPG", image.getvalue())
                z.writestr("100GOPRO/TEST.GPR", b"")
            row, = index_archive(archive)
        self.assertEqual(row["utc_time"], "2025-08-15T04:30:00+00:00")
        self.assertEqual(row["raw_member"], "100GOPRO/TEST.GPR")
        self.assertEqual((row["status"], row["cloud_pct"]), ("outside_daytime_window", ""))

    def test_clear_cloudy_dark_and_horizon(self):
        rgb = np.full((224, 256, 3), [70, 115, 185], dtype=np.uint8)
        valid, _ = geometry(256, 224)
        rgb[~valid] = [180, 180, 180]
        clear, status = cloud_cover(rgb)
        self.assertEqual((clear["cloud_pct"], status), (0, "candidate"))
        self.assertTrue(70 < clear["sky_solid_angle_pct"] < 75)
        rgb[valid] = [160, 160, 160]
        self.assertEqual(cloud_cover(rgb)[0]["cloud_pct"], 100)
        self.assertEqual(cloud_cover(rgb * 0), ({}, "too_dark"))

    def test_quality_time_cloud_bounds_and_bursts(self):
        def row(name, when, pct=40, status="candidate", ready=False):
            return dict(capture_id=name, camera_time=f"2025-08-20T{when}-05:00", cloud_pct=pct,
                        status=status, raw_member="photo.GPR", hdr_file="linear.hdr" if ready else "")
        rows = [row("a", "12:30"), row("b", "12:31"), row("c", "12:41", ready=True),
                row("d", "15:00"), row("e", "12:32", 85), row("f", "12:31", status="low_light_or_setup")]
        args = (rows, time(12, 30), 40, 30, 10, 5)
        self.assertEqual([r["capture_id"] for r in select(*args)], ["a", "c"])
        self.assertEqual([r["capture_id"] for r in select(*args, ready_only=True)], ["c"])


if __name__ == "__main__":
    unittest.main()
