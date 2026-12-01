import csv
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from run_tau_hdr_pair_chunked import HEADER, append_csv, canonical_hash, make_chunks, ordered_slot_parts


class TauHdrPairChunkedTest(unittest.TestCase):
    def test_chunk_plan_preserves_global_slots_and_bounds_distinct_hdrs(self):
        paths = ["a.hdr", "b.hdr", "c.hdr", "a.hdr", "d.hdr", "b.hdr", "e.hdr"]
        skies = [{"hdr_file": path, "hdr_sha256": path[0] * 64, "time_mst": f"09:{index:02}"}
                 for index, path in enumerate(paths)]
        chunks = make_chunks(skies, 2)
        slots = [slot for chunk in chunks for slot in chunk["global_slots"]]
        self.assertEqual(sorted(slots), list(range(1, 8)))
        self.assertEqual(len(slots), len(set(slots)))
        self.assertTrue(all(len(chunk["unique_hdr_files"]) <= 2 for chunk in chunks))
        self.assertEqual([chunk["global_slots"] for chunk in chunks], [[1, 2, 4, 6], [3, 5], [7]])
        memberships = {}
        for chunk in chunks:
            for path in chunk["unique_hdr_files"]:
                self.assertNotIn(path, memberships)
                memberships[path] = chunk["chunk"]

    def test_streaming_merge_keeps_one_header_and_part_order(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            parts = []
            for index in range(2):
                part = root / f"part{index}.csv"
                with part.open("w", newline="") as stream:
                    writer = csv.writer(stream)
                    writer.writerow(HEADER)
                    writer.writerow([f"value{index}"] + [""] * (len(HEADER) - 1))
                parts.append(part)
            destination = root / "merged.csv"
            append_csv(destination, parts)
            with destination.open(newline="") as stream:
                rows = list(csv.reader(stream))
            self.assertEqual(rows[0], HEADER)
            self.assertEqual([row[0] for row in rows[1:]], ["value0", "value1"])

    def test_slot_parts_restore_archive_order_across_path_grouped_chunks(self):
        folders = [Path("chunk0"), Path("chunk1")]
        manifests = [{"global_slots": [1, 4]}, {"global_slots": [2, 3]}]
        parts = ordered_slot_parts(folders, manifests, [1, 2, 3, 4], "probes.csv")
        self.assertEqual(parts, [Path("chunk0/slots/001/probes.csv"), Path("chunk1/slots/002/probes.csv"),
                                 Path("chunk1/slots/003/probes.csv"), Path("chunk0/slots/004/probes.csv")])

    def test_canonical_stand_hash_ignores_dict_key_order_only(self):
        self.assertEqual(canonical_hash({"b": 2, "a": 1}), canonical_hash({"a": 1, "b": 2}))
        self.assertNotEqual(canonical_hash([1, 2]), canonical_hash([2, 1]))


if __name__ == "__main__":
    unittest.main()
