import json
import os
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import h5py
import numpy as np

from .core import collect_image_frames, dedupe_json_frames_by_timestamp, episode_paths, read_json_frames


def as_float_or_nan(value):
    if value is None:
        return np.nan
    if isinstance(value, str):
        text = value.strip().lower()
        if text in ("", "nan", "null", "none"):
            return np.nan
    try:
        return float(value)
    except Exception:
        return np.nan


def impute_invalid_nearest_1d(arr: np.ndarray, treat_zero_as_invalid: bool = True) -> np.ndarray:
    invalid = ~np.isfinite(arr)
    if treat_zero_as_invalid:
        invalid = invalid | (arr == 0)
    if not invalid.any():
        return arr
    if invalid.all():
        return np.zeros_like(arr)
    n = arr.shape[0]
    idx = np.arange(n)
    prev = np.where(~invalid, idx, -1)
    prev = np.maximum.accumulate(prev)
    nxt = np.where(~invalid, idx, n)
    nxt = np.minimum.accumulate(nxt[::-1])[::-1]
    out = arr.copy()
    for i in np.where(invalid)[0]:
        p = prev[i]
        nn = nxt[i]
        if p == -1:
            out[i] = arr[nn]
        elif nn == n:
            out[i] = arr[p]
        elif (i - p) <= (nn - i):
            out[i] = arr[p]
        else:
            out[i] = arr[nn]
    return out


def impute_invalid_nearest_2d(arr: np.ndarray, treat_zero_as_invalid: bool = True) -> np.ndarray:
    out = arr.copy()
    for col in range(out.shape[1]):
        out[:, col] = impute_invalid_nearest_1d(out[:, col], treat_zero_as_invalid=treat_zero_as_invalid)
    return out


def _parse_qpos_with_ms(json_path: Path) -> Tuple[np.ndarray, np.ndarray, np.ndarray, List[str]]:
    raw_frames = read_json_frames(json_path)
    frames = dedupe_json_frames_by_timestamp(raw_frames)
    qpos = []
    timestamps = []
    timestamps_ms = []
    warnings = []
    if len(frames) != len(raw_frames):
        warnings.append("deduplicated %d JSON frame(s)" % (len(raw_frames) - len(frames)))
    for frame in frames:
        state = frame.value
        try:
            swing_degrees = as_float_or_nan(state.get("swivel_angle", {}).get("data"))
            swing = np.deg2rad(swing_degrees)
            joints = state.get("joints_angles", {})
            boom = as_float_or_nan(joints.get("boom"))
            arm = as_float_or_nan(joints.get("arm"))
            bucket = as_float_or_nan(joints.get("bucket"))
            delta = state.get("bucket_terrain_delta_position", {})
            delta_x = as_float_or_nan(delta.get("x"))
            delta_y = as_float_or_nan(delta.get("y"))
            delta_z = as_float_or_nan(delta.get("z"))
            qpos.append([boom, arm, bucket, swing, delta_x, delta_y, delta_z])
            timestamps.append(frame.timestamp_sec)
            timestamps_ms.append(frame.timestamp_ms)
        except Exception as exc:
            warnings.append("skip malformed JSON frame %s: %s" % (frame.key, exc))
    return (
        np.array(qpos, dtype=np.float32),
        np.array(timestamps, dtype=np.float64),
        np.array(timestamps_ms, dtype=np.int64),
        warnings,
    )


def parse_qpos(json_path: Path) -> Tuple[np.ndarray, np.ndarray, List[str]]:
    qpos, timestamps, _, warnings = _parse_qpos_with_ms(json_path)
    return qpos, timestamps, warnings


def filter_initial_frames(qpos: np.ndarray, timestamps: np.ndarray, images: Dict[str, np.ndarray], max_check_frames: int = 3):
    if qpos.shape[0] == 0 or qpos.shape[1] < 7:
        return qpos, timestamps, images, 0
    dropped = 0
    i = 0
    while i < min(max_check_frames, qpos.shape[0] - 1):
        delta = qpos[i, 4:7]
        next_delta = qpos[i + 1, 4:7]
        if np.all(delta == 0) or np.all(delta == next_delta):
            qpos = np.delete(qpos, i, axis=0)
            timestamps = np.delete(timestamps, i, axis=0)
            for key in list(images.keys()):
                images[key] = np.delete(images[key], i, axis=0)
            dropped += 1
            continue
        i += 1
    return qpos, timestamps, images, dropped


def _require_cv2():
    try:
        import cv2
    except Exception as exc:
        raise RuntimeError("OpenCV(cv2) is required for image validation and HDF5 export.") from exc
    return cv2


def _read_image_path(path: Path, flag: int):
    cv2 = _require_cv2()
    try:
        data = np.fromfile(str(path), dtype=np.uint8)
    except Exception:
        data = np.zeros((0,), dtype=np.uint8)
    if data.size:
        image = cv2.imdecode(data, flag)
        if image is not None:
            return image
    return cv2.imread(str(path), flag)


def _pad_image_to_size(image: np.ndarray, target_hw: Tuple[int, int]) -> np.ndarray:
    target_h, target_w = target_hw
    height, width = image.shape[:2]
    if height > target_h or width > target_w:
        raise ValueError("image exceeds target size: %sx%s > %sx%s" % (height, width, target_h, target_w))
    if height == target_h and width == target_w:
        return image

    if image.ndim == 2:
        canvas = np.zeros((target_h, target_w), dtype=image.dtype)
    else:
        canvas = np.zeros((target_h, target_w, image.shape[2]), dtype=image.dtype)

    top = (target_h - height) // 2
    left = (target_w - width) // 2
    canvas[top: top + height, left: left + width, ...] = image
    return canvas


def _resize_image_to_fit(image: np.ndarray, max_content_hw: Tuple[int, int]) -> np.ndarray:
    max_height, max_width = max_content_hw
    if max_height <= 0 or max_width <= 0:
        raise ValueError("max content size must be positive: %sx%s" % (max_height, max_width))

    height, width = image.shape[:2]
    if height <= max_height and width <= max_width:
        return image

    scale = min(float(max_height) / float(height), float(max_width) / float(width))
    resized_height = max(1, min(max_height, int(round(height * scale))))
    resized_width = max(1, min(max_width, int(round(width * scale))))
    cv2 = _require_cv2()
    resized = cv2.resize(
        image,
        (resized_width, resized_height),
        interpolation=cv2.INTER_NEAREST,
    )

    # OpenCV may collapse an HxWx1 image to HxW while resizing.
    if image.ndim == 3 and image.shape[2] == 1 and resized.ndim == 2:
        resized = np.expand_dims(resized, axis=-1)
    return resized


def read_images(
    file_list: Sequence[Path],
    is_png: bool,
    preserve_dtype: bool,
    bgr_to_rgb: bool,
    target_hw: Optional[Tuple[int, int]] = None,
    max_content_hw: Optional[Tuple[int, int]] = None,
) -> np.ndarray:
    cv2 = _require_cv2()
    images = []
    expected_shape = None
    expected_dtype = None
    for path in file_list:
        flag = cv2.IMREAD_UNCHANGED if is_png else cv2.IMREAD_COLOR
        image = _read_image_path(path, flag)
        if image is None:
            raise IOError("image read failed: %s" % path)
        if not np.any(image):
            raise ValueError("image is all zero/black: %s" % path)
        if image.ndim == 2:
            image = np.expand_dims(image, axis=-1)
        elif image.shape[2] == 4 and is_png:
            image = cv2.cvtColor(image, cv2.COLOR_BGRA2BGR)
        if image.ndim == 3 and image.shape[2] == 3 and bgr_to_rgb:
            image = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
        if max_content_hw is not None:
            image = _resize_image_to_fit(image, max_content_hw)
        if target_hw is not None:
            image = _pad_image_to_size(image, target_hw)
        if not preserve_dtype:
            image = image.astype(np.uint8, copy=False)
        if expected_shape is None:
            expected_shape = image.shape
            expected_dtype = image.dtype
        elif image.shape != expected_shape or image.dtype != expected_dtype:
            raise ValueError("image shape/dtype mismatch: %s" % path)
        images.append(image)
    if not images:
        return np.zeros((0,), dtype=np.uint8)
    return np.stack(images, axis=0)


def create_hdf5_from_arrays(output_path: Path, qpos: np.ndarray, timestamps: np.ndarray, images: Dict[str, np.ndarray]) -> None:
    action = np.zeros_like(qpos)
    if qpos.shape[0] > 1:
        action[:-1] = qpos[1:]
        action[-1] = qpos[-1]
    elif qpos.shape[0] == 1:
        action[0] = qpos[0]

    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with h5py.File(str(output_path), "w") as root:
        obs = root.create_group("observations")
        img_group = obs.create_group("images")
        root.create_dataset("action", data=action)
        obs.create_dataset("qpos", data=qpos)
        obs.create_dataset("timestamps", data=timestamps)
        img_group.create_dataset("main", data=images["main"])
        img_group.create_dataset("second", data=images["second"])
        img_group.create_dataset("elevation", data=images["elevation"])
        img_group.create_dataset("range", data=images["range"])
        root.attrs["sim"] = True


def _image_frame_map(frames):
    result = {}
    for frame in frames:
        result[frame.timestamp_ms] = frame
    return result


def _format_count_mismatch(counts: Dict[str, int]) -> str:
    return (
        "frame count mismatch: main=%d, second=%d, elevation=%d, range=%d, json=%d"
        % (counts["main"], counts["second"], counts["elevation"], counts["range"], counts["json"])
    )


def _require_aligned_timestamps(files: Dict[str, List], json_timestamps_ms: np.ndarray) -> List[int]:
    image_maps = {name: _image_frame_map(frames) for name, frames in files.items()}
    image_sets = {name: set(frame_map) for name, frame_map in image_maps.items()}
    counts = {name: len(files[name]) for name in ["main", "second", "elevation", "range"]}
    counts["json"] = int(json_timestamps_ms.shape[0])

    main_set = image_sets["main"]
    for name in ["second", "elevation", "range"]:
        if image_sets[name] != main_set:
            raise ValueError(_format_count_mismatch(counts))

    json_set = {int(value) for value in json_timestamps_ms.tolist()}
    if json_set != main_set:
        raise ValueError(_format_count_mismatch(counts))
    return sorted(main_set)


def export_synced_episode_to_hdf5(synced_episode_dir: Path, episode_id: str, output_path: Path) -> Tuple[Path, List[str]]:
    paths = episode_paths(synced_episode_dir, episode_id)
    qpos, timestamps, timestamps_ms, warnings = _parse_qpos_with_ms(paths.json_path)
    files = {
        "main": collect_image_frames(paths.camera1_dir, {".jpg", ".jpeg"}),
        "second": collect_image_frames(paths.camera0_dir, {".jpg", ".jpeg"}),
        "elevation": collect_image_frames(paths.gray_dir, {".png"}),
        "range": collect_image_frames(paths.range_dir, {".png"}),
    }
    aligned_timestamps_ms = _require_aligned_timestamps(files, timestamps_ms)
    if len(aligned_timestamps_ms) != qpos.shape[0] or any(len(v) != qpos.shape[0] for v in files.values()):
        warnings.append("aligned to %d common timestamp(s)" % len(aligned_timestamps_ms))

    qpos_by_timestamp = {int(timestamps_ms[index]): index for index in range(timestamps_ms.shape[0])}
    image_maps = {name: _image_frame_map(frames) for name, frames in files.items()}
    qpos_indexes = [qpos_by_timestamp[timestamp_ms] for timestamp_ms in aligned_timestamps_ms]
    qpos = qpos[qpos_indexes]
    timestamps = timestamps[qpos_indexes]
    aligned_files = {
        name: [image_maps[name][timestamp_ms] for timestamp_ms in aligned_timestamps_ms]
        for name in files
    }

    images = {
        "main": read_images([f.path for f in aligned_files["main"]], is_png=False, preserve_dtype=False, bgr_to_rgb=True),
        "second": read_images([f.path for f in aligned_files["second"]], is_png=False, preserve_dtype=False, bgr_to_rgb=True),
        "elevation": read_images(
            [f.path for f in aligned_files["elevation"]],
            is_png=True,
            preserve_dtype=False,
            bgr_to_rgb=True,
            target_hw=(360, 640),
            max_content_hw=(360, 360),
        ),
        "range": read_images([f.path for f in aligned_files["range"]], is_png=True, preserve_dtype=True, bgr_to_rgb=False),
    }
    qpos, timestamps, images, dropped = filter_initial_frames(qpos, timestamps, images)
    if dropped:
        warnings.append("dropped %d invalid leading frame(s)" % dropped)
    invalid_count = int(((~np.isfinite(qpos)) | (qpos == 0)).sum()) if qpos.size else 0
    if invalid_count:
        warnings.append("imputed %d invalid qpos value(s)" % invalid_count)
        qpos = impute_invalid_nearest_2d(qpos, treat_zero_as_invalid=True).astype(np.float32, copy=False)
    create_hdf5_from_arrays(output_path, qpos, timestamps, images)
    return Path(output_path), warnings
