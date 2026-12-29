import json
import tempfile
import unittest
from pathlib import Path

from data_tool_app.core import (
    downsample_json_frames_to_10hz,
    episode_paths,
    read_json_frames,
    sync_episode,
)


def _frame(timestamp_ms: int) -> str:
    key = "state,%.3f" % (timestamp_ms / 1000.0)
    value = {
        "fault_code": "",
        "swivel_angle": {"data": 0},
        "joints_angles": {"boom": 1, "arm": 2, "bucket": 3},
        "bucket_terrain_delta_position": {"x": timestamp_ms, "y": timestamp_ms + 1, "z": timestamp_ms + 2},
    }
    return json.dumps({key: value}, ensure_ascii=False, separators=(",", ":"))


def _write_dataset(root: Path, episode_id: str, json_timestamps, image_timestamps) -> None:
    paths = episode_paths(root, episode_id)
    for folder in [paths.json_path.parent, paths.camera0_dir, paths.camera1_dir, paths.gray_dir, paths.range_dir]:
        folder.mkdir(parents=True, exist_ok=True)
    with paths.json_path.open("w", encoding="utf-8") as fh:
        for timestamp_ms in json_timestamps:
            fh.write(_frame(timestamp_ms))
            fh.write("\n")
    for timestamp_ms in image_timestamps:
        (paths.camera0_dir / ("%d.jpg" % timestamp_ms)).write_bytes(b"camera0")
        (paths.camera1_dir / ("%d.jpg" % timestamp_ms)).write_bytes(b"camera1")
        (paths.gray_dir / ("%d.png" % timestamp_ms)).write_bytes(b"gray")
        (paths.range_dir / ("%d.png" % timestamp_ms)).write_bytes(b"range")


class JsonDownsampleTests(unittest.TestCase):
    def test_50hz_json_downsamples_to_10hz_from_first_frame(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            timestamps = [1000 + index * 20 for index in range(51)]
            _write_dataset(root, "ep", timestamps, timestamps)

            result = downsample_json_frames_to_10hz(read_json_frames(episode_paths(root, "ep").json_path))

            self.assertTrue(result.downsampled)
            self.assertEqual(result.median_interval_ms, 20.0)
            self.assertEqual([frame.timestamp_ms for frame in result.frames], list(range(1000, 2001, 100)))

    def test_10hz_json_is_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            timestamps = [1000 + index * 100 for index in range(10)]
            _write_dataset(root, "ep", timestamps, timestamps)

            result = downsample_json_frames_to_10hz(read_json_frames(episode_paths(root, "ep").json_path))

            self.assertFalse(result.downsampled)
            self.assertEqual([frame.timestamp_ms for frame in result.frames], timestamps)

    def test_jitter_near_10hz_is_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            timestamps = [1000, 1097, 1202, 1299, 1404, 1501]
            _write_dataset(root, "ep", timestamps, timestamps)

            result = downsample_json_frames_to_10hz(read_json_frames(episode_paths(root, "ep").json_path))

            self.assertFalse(result.downsampled)
            self.assertGreaterEqual(result.median_interval_ms, 95)

    def test_sync_episode_uses_downsampled_json_frames_and_reports_sampling(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "dataset"
            json_timestamps = [1000 + index * 20 for index in range(51)]
            image_timestamps = list(range(1000, 2001, 100))
            _write_dataset(root, "ep", json_timestamps, image_timestamps)

            result = sync_episode(root, "ep")
            out_paths = episode_paths(result.output_dir, "ep")
            out_frames = read_json_frames(out_paths.json_path)
            report = json.loads((result.output_dir / "sync_report.json").read_text(encoding="utf-8"))

            self.assertEqual(result.frame_count, 11)
            self.assertEqual([frame.timestamp_ms for frame in out_frames], image_timestamps)
            self.assertTrue(report["json_sampling"]["downsampled"])
            self.assertEqual(report["json_sampling"]["raw_frame_count"], 51)
            self.assertEqual(report["json_sampling"]["output_frame_count"], 11)


if __name__ == "__main__":
    unittest.main()
