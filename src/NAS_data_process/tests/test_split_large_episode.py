import tempfile
import unittest
from pathlib import Path
from unittest import mock

from data_tool_app.core import episode_paths, read_json_frames, scan_root, split_large_episode


class SplitLargeEpisodeTests(unittest.TestCase):
    def _write_dataset(self, root: Path, episode_id: str, frame_count: int) -> None:
        paths = episode_paths(root, episode_id)
        paths.json_path.parent.mkdir(parents=True, exist_ok=True)
        with paths.json_path.open("w", encoding="utf-8") as fh:
            for index in range(frame_count):
                timestamp_ms = (index + 1) * 1000
                key = "state,%.3f" % (timestamp_ms / 1000.0)
                fh.write('{"%s":{"fault_code":""}}\n' % key)

        for folder in [paths.camera0_dir, paths.camera1_dir, paths.gray_dir, paths.range_dir]:
            folder.mkdir(parents=True, exist_ok=True)

        camera_timestamps = sorted(set([900, 5100] + [value * 1000 for value in range(1, frame_count + 1)]))
        png_timestamps = sorted(set([500, 5500] + [value * 1000 for value in range(1, frame_count + 1)]))
        for timestamp_ms in camera_timestamps:
            (paths.camera0_dir / ("%d.jpg" % timestamp_ms)).write_bytes(b"camera0")
            (paths.camera1_dir / ("%d.jpg" % timestamp_ms)).write_bytes(b"camera1")
        for timestamp_ms in png_timestamps:
            (paths.gray_dir / ("%d.png" % timestamp_ms)).write_bytes(b"gray")
            (paths.range_dir / ("%d.png" % timestamp_ms)).write_bytes(b"range")

    def test_split_large_episode_creates_timestamp_chunks_and_copies_edges(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            self._write_dataset(root, "ep", 12)
            events = []

            chunks = split_large_episode(
                root,
                "ep",
                max_frames=5,
                progress_callback=lambda done, total, message: events.append((done, total, message)),
            )

            self.assertEqual([chunk.frame_count for chunk in chunks], [5, 5, 2])
            self.assertEqual(chunks[0].root_dir.name, "1000_5000")
            self.assertEqual(chunks[0].episode_id, "ep_1000_5000")
            self.assertTrue(any("正在复制 camera0 第" in message for _, _, message in events))
            self.assertEqual(events[-1][0], events[-1][1])

            first_paths = episode_paths(chunks[0].root_dir, chunks[0].episode_id)
            self.assertEqual(len(read_json_frames(first_paths.json_path)), 5)

            camera_names = {path.name for path in first_paths.camera0_dir.iterdir()}
            self.assertIn("900.jpg", camera_names)
            self.assertIn("5100.jpg", camera_names)
            self.assertNotIn("6000.jpg", camera_names)

            gray_names = {path.name for path in first_paths.gray_dir.iterdir()}
            self.assertIn("500.png", gray_names)
            self.assertIn("5500.png", gray_names)
            self.assertNotIn("6000.png", gray_names)

    def test_scan_root_replaces_large_episode_with_split_chunks(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            self._write_dataset(root, "ep", 12)

            scans = scan_root(root, max_frames_per_chunk=5)

            self.assertEqual(len(scans), 3)
            self.assertEqual([scan.streams["json"].count for scan in scans], [5, 5, 2])
            self.assertTrue(all(scan.is_split_chunk for scan in scans))
            self.assertTrue(all(scan.source_episode_id == "ep" for scan in scans))

    def test_episode_at_threshold_is_not_split(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            self._write_dataset(root, "ep", 5)

            self.assertEqual(split_large_episode(root, "ep", max_frames=5), [])
            scans = scan_root(root, max_frames_per_chunk=5)

            self.assertEqual(len(scans), 1)
            self.assertFalse(scans[0].is_split_chunk)
            self.assertEqual(scans[0].episode_id, "ep")

    def test_complete_chunks_are_reused_when_manifest_is_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            self._write_dataset(root, "ep", 12)
            chunks = split_large_episode(root, "ep", max_frames=5)
            split_root = chunks[0].root_dir.parent
            manifest = split_root / "split_manifest.json"
            manifest.unlink()

            with mock.patch("data_tool_app.core.shutil.copy2", side_effect=AssertionError("should not copy")):
                reused = split_large_episode(root, "ep", max_frames=5)

            self.assertEqual([chunk.root_dir for chunk in reused], [chunk.root_dir for chunk in chunks])
            self.assertTrue(manifest.exists())

    def test_incomplete_chunk_rebuild_does_not_delete_split_root(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            self._write_dataset(root, "ep", 12)
            chunks = split_large_episode(root, "ep", max_frames=5)
            split_root = chunks[0].root_dir.parent
            sentinel = split_root / "keep.txt"
            sentinel.write_text("keep", encoding="utf-8")
            partial_dir = split_root / ("%s.partial" % chunks[1].root_dir.name)
            partial_dir.mkdir(parents=True)
            partial_note = partial_dir / "old.txt"
            partial_note.write_text("old", encoding="utf-8")

            second_paths = episode_paths(chunks[1].root_dir, chunks[1].episode_id)
            removed = next(second_paths.range_dir.iterdir())
            removed_name = removed.name
            removed.unlink()

            rebuilt = split_large_episode(root, "ep", max_frames=5)
            rebuilt_paths = episode_paths(rebuilt[1].root_dir, rebuilt[1].episode_id)

            self.assertTrue(sentinel.exists())
            self.assertFalse(partial_dir.exists())
            self.assertTrue((rebuilt_paths.range_dir / removed_name).exists())
            self.assertTrue((split_root / "split_manifest.json").exists())


if __name__ == "__main__":
    unittest.main()
