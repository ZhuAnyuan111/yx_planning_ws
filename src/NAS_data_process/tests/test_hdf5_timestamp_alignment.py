import tempfile
import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from data_tool_app.core import episode_paths, read_json_frames, slice_synced_episode
from data_tool_app.hdf5_export import export_synced_episode_to_hdf5


def _state(marker: str, timestamp_ms: int) -> dict:
    return {
        "fault_code": "",
        "swivel_angle": {"data": 0},
        "joints_angles": {"boom": 1, "arm": 2, "bucket": 3},
        "bucket_terrain_delta_position": {"x": timestamp_ms, "y": timestamp_ms + 1, "z": timestamp_ms + 2},
        "marker": marker,
    }


def _write_json_line(fh, timestamp_ms: int, marker: str) -> None:
    key = "state,%.3f" % (timestamp_ms / 1000.0)
    fh.write('{"%s":%s}\n' % (key, _json_dict(_state(marker, timestamp_ms))))


def _json_dict(value: dict) -> str:
    import json

    return json.dumps(value, ensure_ascii=False, separators=(",", ":"))


def _write_episode(root: Path, episode_id: str, timestamps, duplicate_timestamps=()) -> None:
    paths = episode_paths(root, episode_id)
    for folder in [paths.json_path.parent, paths.camera0_dir, paths.camera1_dir, paths.gray_dir, paths.range_dir]:
        folder.mkdir(parents=True, exist_ok=True)

    with paths.json_path.open("w", encoding="utf-8") as fh:
        for timestamp_ms in timestamps:
            _write_json_line(fh, timestamp_ms, "first-%d" % timestamp_ms)
            if timestamp_ms in duplicate_timestamps:
                _write_json_line(fh, timestamp_ms, "last-%d" % timestamp_ms)

    for timestamp_ms in timestamps:
        (paths.camera0_dir / ("%d.jpg" % timestamp_ms)).write_bytes(b"camera0")
        (paths.camera1_dir / ("%d.jpg" % timestamp_ms)).write_bytes(b"camera1")
        (paths.gray_dir / ("%d.png" % timestamp_ms)).write_bytes(b"gray")
        (paths.range_dir / ("%d.png" % timestamp_ms)).write_bytes(b"range")


def _fake_read_images(file_list, **kwargs):
    del kwargs
    return np.zeros((len(file_list), 1, 1, 1), dtype=np.uint8)


class Hdf5TimestampAlignmentTests(unittest.TestCase):
    def test_slice_deduplicates_json_timestamps_keep_last_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "processed"
            _write_episode(root, "ep", [1000, 2000, 3000, 4000, 5000, 6000], {2000, 4000, 6000})

            out = slice_synced_episode(root, "ep", 1000, 6000, Path(tmp) / "slices")
            frames = read_json_frames(episode_paths(out, "ep").json_path)

            self.assertEqual(len(frames), 6)
            values = {frame.timestamp_ms: frame.value["marker"] for frame in frames}
            self.assertEqual(values[2000], "last-2000")
            self.assertEqual(values[4000], "last-4000")
            self.assertEqual(values[6000], "last-6000")

    def test_hdf5_export_deduplicates_existing_bad_slice(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "slice"
            _write_episode(root, "ep", [1000, 2000, 3000, 4000, 5000, 6000], {2000, 4000, 6000})
            captured = {}

            def fake_create(output_path, qpos, timestamps, images):
                captured["qpos_len"] = qpos.shape[0]
                captured["timestamp_len"] = timestamps.shape[0]
                captured["image_lens"] = {name: value.shape[0] for name, value in images.items()}
                Path(output_path).parent.mkdir(parents=True, exist_ok=True)
                Path(output_path).write_bytes(b"hdf5")

            with mock.patch("data_tool_app.hdf5_export.read_images", side_effect=_fake_read_images) as read_images_mock:
                with mock.patch("data_tool_app.hdf5_export.create_hdf5_from_arrays", side_effect=fake_create):
                    _, warnings = export_synced_episode_to_hdf5(root, "ep", Path(tmp) / "out.hdf5")

            self.assertIn("deduplicated 3 JSON frame(s)", warnings)
            self.assertEqual(captured["qpos_len"], 6)
            self.assertEqual(captured["timestamp_len"], 6)
            self.assertEqual(set(captured["image_lens"].values()), {6})
            self.assertNotIn("max_content_hw", read_images_mock.call_args_list[0][1])
            self.assertNotIn("max_content_hw", read_images_mock.call_args_list[1][1])
            self.assertEqual(read_images_mock.call_args_list[2][1]["max_content_hw"], (360, 360))
            self.assertNotIn("max_content_hw", read_images_mock.call_args_list[3][1])

    def test_hdf5_export_reports_clear_mismatch_for_missing_image_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "slice"
            _write_episode(root, "ep", [1000, 2000, 3000], ())
            missing = episode_paths(root, "ep").range_dir / "2000.png"
            missing.unlink()

            with self.assertRaisesRegex(
                ValueError,
                r"frame count mismatch: main=3, second=3, elevation=3, range=2, json=3",
            ):
                export_synced_episode_to_hdf5(root, "ep", Path(tmp) / "out.hdf5")


if __name__ == "__main__":
    unittest.main()
