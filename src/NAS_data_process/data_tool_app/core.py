import bisect
import json
import re
import shutil
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, Iterable, List, Optional, Sequence, Tuple


CAMERA_THRESHOLD_MS = 100
MAX_JSON_FRAMES_PER_CHUNK = 5000
JSON_TARGET_INTERVAL_MS = 100
JSON_DOWNSAMPLE_THRESHOLD_MS = 95
IMAGE_EXTS = {".jpg", ".jpeg", ".png"}
ProgressCallback = Callable[[int, int, str], None]
NON_SLICE_FAULT_CODES = frozenset(
    [
        "Y2301",
        "Y2302",
        "Y2303",
        "Y3301",
        "Y3302",
        "Y3303",
        "Y3304",
        # "Y2201",
        # "Y2202",
        "Y2006",
        "Y2007",
    ]
)
TRAILING_DIGITS_RE = re.compile(r"(\d{10,})$")
STREAM_NAMES = ("json", "camera0", "camera1", "gray", "range")
DISCOVERY_RULES = [
    ("camera0", "camera_data", "_camera_0"),
    ("camera1", "camera_data", "_camera_1"),
    ("gray", "grayPicture", "_graypic"),
    ("gray", "grayPicture", "_png"),
    ("range", "rangePicture", "_rangepic"),
    ("range", "rangePicture", "_range_images"),
]


@dataclass
class JsonFrame:
    key: str
    timestamp_sec: float
    timestamp_ms: int
    value: dict


@dataclass(order=True)
class ImageFrame:
    timestamp_ms: int
    path: Path = field(compare=False)


@dataclass
class FaultFrameMark:
    index: int
    timestamp_ms: int
    fault_code: str


@dataclass
class JsonSamplingResult:
    frames: List[JsonFrame]
    raw_frame_count: int
    deduped_frame_count: int
    output_frame_count: int
    median_interval_ms: Optional[float]
    downsampled: bool
    target_interval_ms: int
    threshold_interval_ms: int


@dataclass
class EpisodePaths:
    episode_id: str
    json_path: Optional[Path]
    camera0_dir: Optional[Path]
    camera1_dir: Optional[Path]
    gray_dir: Optional[Path]
    range_dir: Optional[Path]
    canonical_id: Optional[str] = None
    aliases: List[str] = field(default_factory=list)
    ambiguous: List[str] = field(default_factory=list)


@dataclass
class StreamSummary:
    name: str
    count: int = 0
    first_ms: Optional[int] = None
    last_ms: Optional[int] = None


@dataclass
class EpisodeScan:
    episode_id: str
    complete: bool
    syncable: bool
    missing: List[str]
    overlap_start_ms: Optional[int]
    overlap_end_ms: Optional[int]
    json_frames_in_overlap: int
    streams: Dict[str, StreamSummary]
    reason: str = ""
    root_dir: Optional[Path] = None
    source_episode_id: Optional[str] = None
    is_split_chunk: bool = False


@dataclass
class SyncResult:
    episode_id: str
    output_dir: Path
    frame_count: int
    start_ms: int
    end_ms: int
    warnings: List[str]
    non_slice_fault_frames: List[FaultFrameMark] = field(default_factory=list)


@dataclass
class SplitChunk:
    source_episode_id: str
    episode_id: str
    root_dir: Path
    start_ms: int
    end_ms: int
    frame_count: int


@dataclass
class _SplitChunkPlan:
    chunk: SplitChunk
    frames: Sequence[JsonFrame]
    image_frames: Dict[str, List[ImageFrame]]


def normalize_fault_code(value: object) -> str:
    if value is None:
        return ""
    return str(value).strip().upper()


def _normalize_fault_codes(codes: Iterable[str]) -> set:
    return {normalize_fault_code(code) for code in codes if normalize_fault_code(code)}


def collect_non_slice_fault_frame_marks(
    frames: Sequence[JsonFrame],
    non_slice_fault_codes: Iterable[str] = NON_SLICE_FAULT_CODES,
) -> List[FaultFrameMark]:
    blocked_codes = _normalize_fault_codes(non_slice_fault_codes)
    if not blocked_codes:
        return []
    marks = []
    for index, frame in enumerate(frames):
        fault_code = normalize_fault_code(frame.value.get("fault_code") if isinstance(frame.value, dict) else None)
        if fault_code in blocked_codes:
            marks.append(FaultFrameMark(index, frame.timestamp_ms, fault_code))
    return marks


def _fault_marks_to_dicts(marks: Sequence[FaultFrameMark]) -> List[dict]:
    return [
        {
            "index": mark.index,
            "timestamp_ms": mark.timestamp_ms,
            "fault_code": mark.fault_code,
        }
        for mark in marks
    ]


def _format_fault_slice_error(marks: Sequence[FaultFrameMark]) -> str:
    samples = ", ".join("%s(%s)" % (mark.timestamp_ms, mark.fault_code) for mark in marks[:5])
    if len(marks) > 5:
        samples = "%s, ..." % samples
    return "selected slice contains %d non-slice fault frame(s): %s" % (len(marks), samples)


def _canonical_episode_id(raw_id: str) -> str:
    value = str(raw_id).strip()
    match = re.fullmatch(r"(\d{8})(\d{6})", value)
    if match:
        return "".join(match.groups())
    match = re.fullmatch(r"(\d{8})-(\d{6})", value)
    if match:
        return "".join(match.groups())
    match = re.fullmatch(r"(\d{4})-(\d{2})-(\d{2})_(\d{2})-(\d{2})-(\d{2})", value)
    if match:
        return "".join(match.groups())
    return value


def _episode_sort_key(value: str) -> Tuple[int, object, str]:
    canonical = _canonical_episode_id(value)
    if canonical.isdigit():
        return 0, int(canonical), value
    return 1, canonical, value


def episode_paths(root_dir: Path, episode_id: str) -> EpisodePaths:
    root_dir = Path(root_dir)
    return EpisodePaths(
        episode_id=episode_id,
        json_path=root_dir / "bag" / ("%s.json" % episode_id),
        camera0_dir=root_dir / "camera_data" / ("%s_camera_0" % episode_id),
        camera1_dir=root_dir / "camera_data" / ("%s_camera_1" % episode_id),
        gray_dir=root_dir / "grayPicture" / ("%s_graypic" % episode_id),
        range_dir=root_dir / "rangePicture" / ("%s_rangepic" % episode_id),
        canonical_id=_canonical_episode_id(episode_id),
        aliases=[episode_id],
    )


def output_base_dir(root_dir: Path) -> Path:
    """Return the sibling output folder for a dataset root.

    For a dataset root like ``D:/data/20260518_sy200data`` outputs are written to
    ``D:/data/20260518_sy200data_outputs`` so processed artifacts never mix with
    the original bag/camera/gray/range folders.
    """
    root_dir = Path(root_dir)
    return root_dir.parent / ("%s_outputs" % root_dir.name)


def _timestamp_from_name(path: Path) -> Optional[int]:
    stem = path.stem
    if stem.isdigit():
        return int(stem)
    match = TRAILING_DIGITS_RE.search(stem)
    if match:
        return int(match.group(1))
    return None


def collect_image_frames(folder: Optional[Path], exts: Iterable[str] = IMAGE_EXTS) -> List[ImageFrame]:
    if folder is None:
        return []
    folder = Path(folder)
    wanted = {e.lower() for e in exts}
    frames = []
    if not folder.is_dir():
        return frames
    for path in folder.iterdir():
        if not path.is_file() or path.suffix.lower() not in wanted:
            continue
        ts = _timestamp_from_name(path)
        if ts is not None:
            frames.append(ImageFrame(ts, path))
    frames.sort()
    return frames


def _parse_json_object(obj: dict) -> List[JsonFrame]:
    frames = []
    for key, value in obj.items():
        if "," not in key:
            continue
        try:
            ts = float(key.split(",", 1)[1].strip())
        except Exception:
            continue
        frames.append(JsonFrame(key=key, timestamp_sec=ts, timestamp_ms=int(ts * 1000), value=value))
    return frames


def read_json_frames(json_path: Path) -> List[JsonFrame]:
    """Read one-object-per-line JSON, with a fallback for a whole-file object."""
    json_path = Path(json_path)
    frames = []
    parse_errors = 0
    with json_path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                obj = json.loads(line)
            except Exception:
                parse_errors += 1
                continue
            if isinstance(obj, dict):
                frames.extend(_parse_json_object(obj))

    if not frames and parse_errors:
        try:
            obj = json.loads(json_path.read_text(encoding="utf-8"))
            if isinstance(obj, dict):
                frames = _parse_json_object(obj)
        except Exception:
            pass

    frames.sort(key=lambda f: f.timestamp_ms)
    return frames


def dedupe_json_frames_by_timestamp(frames: Sequence[JsonFrame]) -> List[JsonFrame]:
    by_timestamp = {}
    for frame in frames:
        by_timestamp[frame.timestamp_ms] = frame
    return [by_timestamp[timestamp_ms] for timestamp_ms in sorted(by_timestamp)]


def _median_interval_ms(frames: Sequence[JsonFrame]) -> Optional[float]:
    if len(frames) < 2:
        return None
    intervals = [
        frames[index].timestamp_ms - frames[index - 1].timestamp_ms
        for index in range(1, len(frames))
        if frames[index].timestamp_ms > frames[index - 1].timestamp_ms
    ]
    if not intervals:
        return None
    intervals.sort()
    middle = len(intervals) // 2
    if len(intervals) % 2:
        return float(intervals[middle])
    return float(intervals[middle - 1] + intervals[middle]) / 2.0


def _nearest_json_frame_index(frames: Sequence[JsonFrame], target_ms: int) -> int:
    stamps = [frame.timestamp_ms for frame in frames]
    pos = bisect.bisect_left(stamps, target_ms)
    candidates = []
    if pos < len(frames):
        candidates.append(pos)
    if pos > 0:
        candidates.append(pos - 1)
    return min(candidates, key=lambda index: (abs(frames[index].timestamp_ms - target_ms), frames[index].timestamp_ms > target_ms))


def downsample_json_frames_to_10hz(
    frames: Sequence[JsonFrame],
    target_interval_ms: int = JSON_TARGET_INTERVAL_MS,
    threshold_interval_ms: int = JSON_DOWNSAMPLE_THRESHOLD_MS,
) -> JsonSamplingResult:
    deduped = dedupe_json_frames_by_timestamp(frames)
    median_interval = _median_interval_ms(deduped)
    should_downsample = (
        len(deduped) > 1
        and median_interval is not None
        and median_interval < threshold_interval_ms
    )
    if not should_downsample:
        return JsonSamplingResult(
            frames=list(deduped),
            raw_frame_count=len(frames),
            deduped_frame_count=len(deduped),
            output_frame_count=len(deduped),
            median_interval_ms=median_interval,
            downsampled=False,
            target_interval_ms=target_interval_ms,
            threshold_interval_ms=threshold_interval_ms,
        )

    selected = []
    selected_indexes = set()
    target_ms = deduped[0].timestamp_ms
    last_ms = deduped[-1].timestamp_ms
    while target_ms <= last_ms:
        index = _nearest_json_frame_index(deduped, target_ms)
        if index not in selected_indexes:
            selected.append(deduped[index])
            selected_indexes.add(index)
        target_ms += target_interval_ms

    return JsonSamplingResult(
        frames=selected,
        raw_frame_count=len(frames),
        deduped_frame_count=len(deduped),
        output_frame_count=len(selected),
        median_interval_ms=median_interval,
        downsampled=True,
        target_interval_ms=target_interval_ms,
        threshold_interval_ms=threshold_interval_ms,
    )


def write_json_frames(frames: Sequence[JsonFrame], output_path: Path) -> None:
    output_path = Path(output_path)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with output_path.open("w", encoding="utf-8") as fh:
        for frame in frames:
            fh.write(json.dumps({frame.key: frame.value}, ensure_ascii=False, separators=(",", ":")))
            fh.write("\n")


def _file_signature(path: Optional[Path]) -> dict:
    if path is None:
        return {"exists": False}
    path = Path(path)
    if not path.exists():
        return {"path": str(path), "exists": False}
    stat = path.stat()
    return {
        "path": str(path),
        "exists": True,
        "size": stat.st_size,
        "mtime_ns": stat.st_mtime_ns,
    }


def _image_folder_signature(folder: Optional[Path], exts: Iterable[str]) -> dict:
    if folder is None:
        return {"exists": False}
    folder = Path(folder)
    if not folder.is_dir():
        return {"path": str(folder), "exists": False}

    wanted = {e.lower() for e in exts}
    count = 0
    total_size = 0
    max_mtime_ns = 0
    first_ms = None
    last_ms = None
    for path in folder.iterdir():
        if not path.is_file() or path.suffix.lower() not in wanted:
            continue
        timestamp_ms = _timestamp_from_name(path)
        if timestamp_ms is None:
            continue
        stat = path.stat()
        count += 1
        total_size += stat.st_size
        max_mtime_ns = max(max_mtime_ns, stat.st_mtime_ns)
        first_ms = timestamp_ms if first_ms is None else min(first_ms, timestamp_ms)
        last_ms = timestamp_ms if last_ms is None else max(last_ms, timestamp_ms)

    dir_stat = folder.stat()
    return {
        "path": str(folder),
        "exists": True,
        "count": count,
        "total_size": total_size,
        "dir_mtime_ns": dir_stat.st_mtime_ns,
        "max_file_mtime_ns": max_mtime_ns,
        "first_ms": first_ms,
        "last_ms": last_ms,
    }


def _image_frames_signature(folder: Optional[Path], frames: Sequence[ImageFrame]) -> dict:
    if folder is None:
        return {"exists": False}
    folder = Path(folder)
    if not folder.is_dir():
        return {"path": str(folder), "exists": False}

    dir_stat = folder.stat()
    return {
        "path": str(folder),
        "exists": True,
        "count": len(frames),
        "dir_mtime_ns": dir_stat.st_mtime_ns,
        "first_ms": frames[0].timestamp_ms if frames else None,
        "last_ms": frames[-1].timestamp_ms if frames else None,
    }


def _split_source_signature(paths: EpisodePaths, json_frame_count: int) -> dict:
    return {
        "json": _file_signature(paths.json_path),
        "json_frame_count": json_frame_count,
        "camera0": _image_folder_signature(paths.camera0_dir, {".jpg", ".jpeg"}),
        "camera1": _image_folder_signature(paths.camera1_dir, {".jpg", ".jpeg"}),
        "gray": _image_folder_signature(paths.gray_dir, {".png"}),
        "range": _image_folder_signature(paths.range_dir, {".png"}),
    }


def _split_source_signature_from_frames(
    paths: EpisodePaths,
    json_frame_count: int,
    camera0: Sequence[ImageFrame],
    camera1: Sequence[ImageFrame],
    gray: Sequence[ImageFrame],
    range_frames: Sequence[ImageFrame],
) -> dict:
    return {
        "json": _file_signature(paths.json_path),
        "json_frame_count": json_frame_count,
        "camera0": _image_frames_signature(paths.camera0_dir, camera0),
        "camera1": _image_frames_signature(paths.camera1_dir, camera1),
        "gray": _image_frames_signature(paths.gray_dir, gray),
        "range": _image_frames_signature(paths.range_dir, range_frames),
    }


def _chunk_episode_id(source_episode_id: str, start_ms: int, end_ms: int) -> str:
    return "%s_%d_%d" % (source_episode_id, start_ms, end_ms)


def _chunk_folder_name(start_ms: int, end_ms: int) -> str:
    return "%d_%d" % (start_ms, end_ms)


def _split_output_root(root_dir: Path, source_episode_id: str, output_root: Optional[Path]) -> Path:
    base = Path(output_root) if output_root is not None else output_base_dir(root_dir) / "split"
    return base / source_episode_id


def _manifest_path(split_root: Path) -> Path:
    return split_root / "split_manifest.json"


def _load_split_manifest(split_root: Path) -> Optional[dict]:
    path = _manifest_path(split_root)
    if not path.exists():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except Exception:
        return None
    return data if isinstance(data, dict) else None


def _chunks_from_manifest(split_root: Path, manifest: dict) -> List[SplitChunk]:
    chunks = []
    for raw in manifest.get("chunks", []):
        if not isinstance(raw, dict):
            return []
        try:
            source_episode_id = str(manifest["source_episode_id"])
            episode_id = str(raw["episode_id"])
            folder = str(raw["folder"])
            start_ms = int(raw["start_ms"])
            end_ms = int(raw["end_ms"])
            frame_count = int(raw["frame_count"])
        except Exception:
            return []

        root_dir = split_root / folder
        paths = episode_paths(root_dir, episode_id)
        required_paths = [
            paths.json_path,
            paths.camera0_dir,
            paths.camera1_dir,
            paths.gray_dir,
            paths.range_dir,
        ]
        if any(path is None or not path.exists() for path in required_paths):
            return []
        chunks.append(SplitChunk(source_episode_id, episode_id, root_dir, start_ms, end_ms, frame_count))
    return chunks


def _write_split_manifest(
    split_root: Path,
    source_episode_id: str,
    max_frames: int,
    source_signature: dict,
    chunks: Sequence[SplitChunk],
) -> None:
    payload = {
        "version": 1,
        "source_episode_id": source_episode_id,
        "max_frames": max_frames,
        "source_signature": source_signature,
        "chunks": [
            {
                "folder": chunk.root_dir.name,
                "episode_id": chunk.episode_id,
                "start_ms": chunk.start_ms,
                "end_ms": chunk.end_ms,
                "frame_count": chunk.frame_count,
            }
            for chunk in chunks
        ],
    }
    split_root.mkdir(parents=True, exist_ok=True)
    final_path = _manifest_path(split_root)
    tmp_path = split_root / ("%s.tmp" % final_path.name)
    tmp_path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
    tmp_path.replace(final_path)


def _select_frames_with_padding(
    frames: Sequence[ImageFrame],
    start_ms: int,
    end_ms: int,
    padding_ms: int,
) -> List[ImageFrame]:
    stamps = [frame.timestamp_ms for frame in frames]
    left = bisect.bisect_left(stamps, start_ms - padding_ms)
    right = bisect.bisect_right(stamps, end_ms + padding_ms)
    return list(frames[left:right])


def _select_frames_with_interpolation_edges(
    frames: Sequence[ImageFrame],
    start_ms: int,
    end_ms: int,
) -> List[ImageFrame]:
    if not frames:
        return []
    stamps = [frame.timestamp_ms for frame in frames]
    left = bisect.bisect_left(stamps, start_ms)
    right = bisect.bisect_right(stamps, end_ms)
    indexes = set(range(left, right))
    if left > 0:
        indexes.add(left - 1)
    if right < len(frames):
        indexes.add(right)
    return [frames[index] for index in sorted(indexes)]


def _same_file_size(src: Path, dst: Path) -> bool:
    try:
        return dst.is_file() and src.stat().st_size == dst.stat().st_size
    except OSError:
        return False


def _copy_image_if_needed(src: Path, dst: Path) -> None:
    if _same_file_size(src, dst):
        return
    _copy_image(src, dst)


def _copy_image_frame_list(
    frames: Sequence[ImageFrame],
    dst_dir: Path,
    stream_name: str,
    progress_callback: Optional[ProgressCallback] = None,
) -> None:
    total = len(frames)
    dst_dir.mkdir(parents=True, exist_ok=True)
    for index, frame in enumerate(frames, 1):
        _copy_image_if_needed(frame.path, dst_dir / frame.path.name)
        if progress_callback:
            progress_callback(index, total, "正在复制 %s 第 %d/%d 张" % (stream_name, index, total))


def _image_frame_list_complete(frames: Sequence[ImageFrame], dst_dir: Optional[Path]) -> bool:
    if dst_dir is None or not Path(dst_dir).is_dir():
        return False
    dst_dir = Path(dst_dir)
    expected_names = {frame.path.name for frame in frames}
    found = 0
    for path in dst_dir.iterdir():
        if path.is_file() and path.name in expected_names:
            found += 1
    if found != len(expected_names):
        return False

    if not frames:
        return True
    sample_indexes = sorted({0, len(frames) // 2, len(frames) - 1})
    for index in sample_indexes:
        frame = frames[index]
        if not _same_file_size(frame.path, dst_dir / frame.path.name):
            return False
    return True


def _chunk_json_complete(json_path: Optional[Path], expected_frames: Sequence[JsonFrame]) -> bool:
    if json_path is None or not Path(json_path).is_file():
        return False
    try:
        frames = read_json_frames(json_path)
    except Exception:
        return False
    if len(frames) != len(expected_frames):
        return False
    if not frames:
        return not expected_frames
    return (
        frames[0].timestamp_ms == expected_frames[0].timestamp_ms
        and frames[-1].timestamp_ms == expected_frames[-1].timestamp_ms
    )


def _chunk_output_complete(plan: _SplitChunkPlan, chunk_dir: Optional[Path] = None) -> bool:
    root_dir = Path(chunk_dir) if chunk_dir is not None else plan.chunk.root_dir
    paths = episode_paths(root_dir, plan.chunk.episode_id)
    if not _chunk_json_complete(paths.json_path, plan.frames):
        return False
    return (
        _image_frame_list_complete(plan.image_frames["camera0"], paths.camera0_dir)
        and _image_frame_list_complete(plan.image_frames["camera1"], paths.camera1_dir)
        and _image_frame_list_complete(plan.image_frames["gray"], paths.gray_dir)
        and _image_frame_list_complete(plan.image_frames["range"], paths.range_dir)
    )


def _build_split_chunk_plans(
    split_root: Path,
    source_episode_id: str,
    frames: Sequence[JsonFrame],
    max_frames: int,
    camera0: Sequence[ImageFrame],
    camera1: Sequence[ImageFrame],
    gray: Sequence[ImageFrame],
    range_frames: Sequence[ImageFrame],
) -> List[_SplitChunkPlan]:
    plans = []
    for index in range(0, len(frames), max_frames):
        frames_part = frames[index: index + max_frames]
        start_ms = frames_part[0].timestamp_ms
        end_ms = frames_part[-1].timestamp_ms
        chunk_id = _chunk_episode_id(source_episode_id, start_ms, end_ms)
        chunk_dir = split_root / _chunk_folder_name(start_ms, end_ms)
        chunk = SplitChunk(source_episode_id, chunk_id, chunk_dir, start_ms, end_ms, len(frames_part))
        plans.append(
            _SplitChunkPlan(
                chunk=chunk,
                frames=frames_part,
                image_frames={
                    "camera0": _select_frames_with_padding(camera0, start_ms, end_ms, CAMERA_THRESHOLD_MS),
                    "camera1": _select_frames_with_padding(camera1, start_ms, end_ms, CAMERA_THRESHOLD_MS),
                    "gray": _select_frames_with_interpolation_edges(gray, start_ms, end_ms),
                    "range": _select_frames_with_interpolation_edges(range_frames, start_ms, end_ms),
                },
            )
        )
    return plans


def _replace_chunk_dir(partial_dir: Path, final_dir: Path) -> None:
    if final_dir.exists():
        shutil.rmtree(str(final_dir))
    partial_dir.replace(final_dir)


def split_large_episode(
    root_dir: Path,
    episode_id: str,
    max_frames: int = MAX_JSON_FRAMES_PER_CHUNK,
    output_root: Optional[Path] = None,
    progress_callback: Optional[ProgressCallback] = None,
) -> List[SplitChunk]:
    if max_frames <= 0:
        raise ValueError("max_frames must be positive")

    root_dir = Path(root_dir)
    paths = resolve_episode_paths(root_dir, episode_id)
    source_episode_id = paths.episode_id
    required = [
        ("json", paths.json_path),
        ("camera0", paths.camera0_dir),
        ("camera1", paths.camera1_dir),
        ("gray", paths.gray_dir),
        ("range", paths.range_dir),
    ]
    missing = [name for name, path in required if path is None or not path.exists()]
    if missing:
        raise ValueError("Episode %s cannot be split, missing: %s" % (source_episode_id, ", ".join(missing)))

    if progress_callback:
        progress_callback(0, 1, "读取JSON %s" % source_episode_id)
    frames = read_json_frames(paths.json_path)
    if len(frames) <= max_frames:
        return []

    split_root = _split_output_root(root_dir, source_episode_id, output_root)
    split_root.mkdir(parents=True, exist_ok=True)

    if progress_callback:
        progress_callback(0, 1, "正在扫描 camera0 图片")
    camera0 = collect_image_frames(paths.camera0_dir, {".jpg", ".jpeg"})
    if progress_callback:
        progress_callback(0, 1, "正在扫描 camera1 图片")
    camera1 = collect_image_frames(paths.camera1_dir, {".jpg", ".jpeg"})
    if progress_callback:
        progress_callback(0, 1, "正在扫描 gray 图片")
    gray = collect_image_frames(paths.gray_dir, {".png"})
    if progress_callback:
        progress_callback(0, 1, "正在扫描 range 图片")
    range_frames = collect_image_frames(paths.range_dir, {".png"})
    if progress_callback:
        progress_callback(0, 1, "正在检查拆分缓存 %s" % source_episode_id)
    source_signature = _split_source_signature_from_frames(paths, len(frames), camera0, camera1, gray, range_frames)
    plans = _build_split_chunk_plans(
        split_root,
        source_episode_id,
        frames,
        max_frames,
        camera0,
        camera1,
        gray,
        range_frames,
    )

    manifest = _load_split_manifest(split_root)
    if (
        manifest
        and manifest.get("version") == 1
        and manifest.get("source_episode_id") == source_episode_id
        and manifest.get("max_frames") == max_frames
        and manifest.get("source_signature") == source_signature
    ):
        chunks = _chunks_from_manifest(split_root, manifest)
        if progress_callback:
            progress_callback(0, 1, "正在校验已拆分片段 %s" % source_episode_id)
        if chunks and len(chunks) == len(plans) and all(_chunk_output_complete(plan) for plan in plans):
            if progress_callback:
                progress_callback(len(chunks), len(chunks), "复用已拆分片段 %s" % source_episode_id)
            return chunks

    chunks = []
    incomplete_plans = []
    for index, plan in enumerate(plans, 1):
        if progress_callback:
            progress_callback(0, 1, "正在检查已有拆分片段 %d/%d" % (index, len(plans)))
        if not _chunk_output_complete(plan):
            incomplete_plans.append(plan)
    total_copy_files = sum(
        len(frames_for_stream)
        for plan in incomplete_plans
        for frames_for_stream in plan.image_frames.values()
    )
    progress_total = max(1, total_copy_files)
    progress_done = 0

    if progress_callback:
        if incomplete_plans:
            progress_callback(0, progress_total, "准备复制拆分图片 %s" % source_episode_id)
        else:
            progress_callback(0, 1, "补写拆分缓存 %s" % source_episode_id)

    def copy_progress(done: int, total: int, message: str) -> None:
        nonlocal progress_done
        del done, total
        progress_done += 1
        if progress_callback:
            progress_callback(progress_done, progress_total, message)

    for index, plan in enumerate(plans, 1):
        chunk = plan.chunk
        if _chunk_output_complete(plan):
            chunks.append(chunk)
            if progress_callback and not incomplete_plans:
                progress_callback(1, 1, "复用已完成片段 %s：%d/%d" % (source_episode_id, index, len(plans)))
            continue

        partial_dir = split_root / ("%s.partial" % chunk.root_dir.name)
        if partial_dir.exists():
            shutil.rmtree(str(partial_dir))
        dirs = _prepare_output_dirs(partial_dir, chunk.episode_id)
        if progress_callback:
            progress_callback(progress_done, progress_total, "重建拆分片段 %s：%d/%d" % (source_episode_id, index, len(plans)))

        write_json_frames(plan.frames, dirs["json"] / ("%s.json" % chunk.episode_id))
        _copy_image_frame_list(plan.image_frames["camera0"], dirs["camera0"], "camera0", copy_progress)
        _copy_image_frame_list(plan.image_frames["camera1"], dirs["camera1"], "camera1", copy_progress)
        _copy_image_frame_list(plan.image_frames["gray"], dirs["gray"], "gray", copy_progress)
        _copy_image_frame_list(plan.image_frames["range"], dirs["range"], "range", copy_progress)

        if not _chunk_output_complete(plan, partial_dir):
            raise IOError("failed to build split chunk: %s" % partial_dir)
        _replace_chunk_dir(partial_dir, chunk.root_dir)
        chunks.append(chunk)

    _write_split_manifest(split_root, source_episode_id, max_frames, source_signature, chunks)
    if progress_callback:
        progress_callback(progress_total, progress_total, "拆分完成 %s：%d 个片段" % (source_episode_id, len(chunks)))
    return chunks


def _summary_from_json(json_path: Optional[Path]) -> Tuple[StreamSummary, List[JsonFrame]]:
    frames = read_json_frames(json_path) if json_path and json_path.exists() else []
    if not frames:
        return StreamSummary("json"), frames
    return StreamSummary("json", len(frames), frames[0].timestamp_ms, frames[-1].timestamp_ms), frames


def _summary_from_images(name: str, folder: Optional[Path], exts: Iterable[str]) -> Tuple[StreamSummary, List[ImageFrame]]:
    frames = collect_image_frames(folder, exts)
    if not frames:
        return StreamSummary(name), frames
    return StreamSummary(name, len(frames), frames[0].timestamp_ms, frames[-1].timestamp_ms), frames


def _record_episode_candidate(
    groups: Dict[str, Dict[str, object]],
    stream_name: str,
    raw_id: str,
    path: Path,
) -> None:
    canonical_id = _canonical_episode_id(raw_id)
    group = groups.setdefault(
        canonical_id,
        {
            "aliases": set(),
            "streams": {name: [] for name in STREAM_NAMES},
        },
    )
    group["aliases"].add(raw_id)
    group["streams"][stream_name].append((raw_id, path))


def _choose_display_episode_id(
    canonical_id: str,
    aliases: Sequence[str],
    stream_candidates: Dict[str, List[Tuple[str, Path]]],
) -> str:
    json_ids = sorted({raw_id for raw_id, _ in stream_candidates["json"]}, key=_episode_sort_key)
    if json_ids:
        return json_ids[0]
    if aliases:
        return sorted(set(aliases), key=_episode_sort_key)[0]
    return canonical_id


def _single_candidate_path(candidates: Sequence[Tuple[str, Path]]) -> Optional[Path]:
    if len(candidates) == 1:
        return candidates[0][1]
    return None


def _discovered_episodes(root_dir: Path) -> List[EpisodePaths]:
    root_dir = Path(root_dir)
    groups: Dict[str, Dict[str, object]] = {}

    bag_dir = root_dir / "bag"
    if bag_dir.is_dir():
        for path in bag_dir.iterdir():
            if path.is_file() and path.suffix.lower() == ".json":
                _record_episode_candidate(groups, "json", path.stem, path)

    for stream_name, folder_name, suffix in DISCOVERY_RULES:
        folder = root_dir / folder_name
        if not folder.is_dir():
            continue
        for path in folder.iterdir():
            if path.is_dir() and path.name.endswith(suffix):
                _record_episode_candidate(groups, stream_name, path.name[: -len(suffix)], path)

    episodes = []
    for canonical_id, group in groups.items():
        aliases = sorted(group["aliases"], key=_episode_sort_key)
        stream_candidates = group["streams"]
        ambiguous = sorted(name for name in STREAM_NAMES if len(stream_candidates[name]) > 1)
        episode_id = _choose_display_episode_id(canonical_id, aliases, stream_candidates)
        episodes.append(
            EpisodePaths(
                episode_id=episode_id,
                json_path=_single_candidate_path(stream_candidates["json"]),
                camera0_dir=_single_candidate_path(stream_candidates["camera0"]),
                camera1_dir=_single_candidate_path(stream_candidates["camera1"]),
                gray_dir=_single_candidate_path(stream_candidates["gray"]),
                range_dir=_single_candidate_path(stream_candidates["range"]),
                canonical_id=canonical_id,
                aliases=aliases,
                ambiguous=ambiguous,
            )
        )
    episodes.sort(key=lambda paths: _episode_sort_key(paths.episode_id))
    return episodes


def discover_episode_ids(root_dir: Path) -> List[str]:
    return [paths.episode_id for paths in _discovered_episodes(root_dir)]


def resolve_episode_paths(root_dir: Path, episode_id: str) -> EpisodePaths:
    root_dir = Path(root_dir)
    target = str(episode_id)
    canonical_target = _canonical_episode_id(target)
    for paths in _discovered_episodes(root_dir):
        if target == paths.episode_id or target == paths.canonical_id or target in paths.aliases:
            return paths
        if canonical_target == paths.canonical_id:
            return paths
    return episode_paths(root_dir, target)


def _scan_episode_paths(paths: EpisodePaths) -> EpisodeScan:
    required = {
        "json": paths.json_path,
        "camera0": paths.camera0_dir,
        "camera1": paths.camera1_dir,
        "gray": paths.gray_dir,
        "range": paths.range_dir,
    }
    missing = [name for name, path in required.items() if path is None or not path.exists()]

    streams = {}
    json_summary, json_frames = _summary_from_json(paths.json_path)
    streams["json"] = json_summary
    for name, folder, exts in [
        ("camera0", paths.camera0_dir, {".jpg", ".jpeg"}),
        ("camera1", paths.camera1_dir, {".jpg", ".jpeg"}),
        ("gray", paths.gray_dir, {".png"}),
        ("range", paths.range_dir, {".png"}),
    ]:
        streams[name] = _summary_from_images(name, folder, exts)[0]

    if paths.ambiguous:
        return EpisodeScan(
            episode_id=paths.episode_id,
            complete=False,
            syncable=False,
            missing=missing,
            overlap_start_ms=None,
            overlap_end_ms=None,
            json_frames_in_overlap=0,
            streams=streams,
            reason="ambiguous: %s" % ", ".join(paths.ambiguous),
        )

    complete = not missing and all(s.count > 0 for s in streams.values())
    if not complete:
        empty = [name for name, summary in streams.items() if summary.count == 0 and name not in missing]
        reason = "missing: %s" % ", ".join(missing or empty)
        return EpisodeScan(paths.episode_id, False, False, missing + empty, None, None, 0, streams, reason)

    first_values = [s.first_ms for s in streams.values() if s.first_ms is not None]
    last_values = [s.last_ms for s in streams.values() if s.last_ms is not None]
    overlap_start_ms = max(first_values)
    overlap_end_ms = min(last_values)
    frames_in_overlap = [
        frame for frame in json_frames if overlap_start_ms <= frame.timestamp_ms <= overlap_end_ms
    ]
    syncable = overlap_start_ms <= overlap_end_ms and bool(frames_in_overlap)
    reason = "" if syncable else "five streams have no JSON frame in the shared time range"
    return EpisodeScan(
        episode_id=paths.episode_id,
        complete=True,
        syncable=syncable,
        missing=[],
        overlap_start_ms=overlap_start_ms,
        overlap_end_ms=overlap_end_ms,
        json_frames_in_overlap=len(frames_in_overlap),
        streams=streams,
        reason=reason,
    )


def _with_scan_source(
    scan: EpisodeScan,
    root_dir: Path,
    source_episode_id: Optional[str] = None,
    is_split_chunk: bool = False,
) -> EpisodeScan:
    scan.root_dir = Path(root_dir)
    scan.source_episode_id = source_episode_id
    scan.is_split_chunk = is_split_chunk
    return scan


def scan_episode(root_dir: Path, episode_id: str) -> EpisodeScan:
    return _with_scan_source(_scan_episode_paths(resolve_episode_paths(root_dir, episode_id)), root_dir)


def scan_root(
    root_dir: Path,
    split_large_json: bool = True,
    max_frames_per_chunk: int = MAX_JSON_FRAMES_PER_CHUNK,
    progress_callback: Optional[ProgressCallback] = None,
) -> List[EpisodeScan]:
    root_dir = Path(root_dir)
    episode_paths_list = _discovered_episodes(root_dir)
    if not episode_paths_list:
        if progress_callback:
            progress_callback(1, 1, "未发现片段")
        return []

    scans = []
    total_units = max(1, len(episode_paths_list)) * 1000
    for episode_index, paths in enumerate(episode_paths_list):
        unit_start = episode_index * 1000
        if progress_callback:
            progress_callback(unit_start, total_units, "扫描片段 %s" % paths.episode_id)

        scan = _with_scan_source(_scan_episode_paths(paths), root_dir)
        json_count = scan.streams.get("json", StreamSummary("json")).count
        should_split = (
            split_large_json
            and scan.complete
            and not paths.ambiguous
            and json_count > max_frames_per_chunk
        )
        if should_split:
            if progress_callback:
                progress_callback(unit_start, total_units, "检测到大JSON，准备拆分 %s" % paths.episode_id)

            def split_progress(done: int, total: int, message: str) -> None:
                if not progress_callback:
                    return
                total = max(1, total)
                mapped = unit_start + min(999, int(done * 999 / total))
                progress_callback(mapped, total_units, message)

            chunks = split_large_episode(
                root_dir,
                paths.episode_id,
                max_frames=max_frames_per_chunk,
                progress_callback=split_progress,
            )
            for chunk in chunks:
                chunk_scan = _scan_episode_paths(resolve_episode_paths(chunk.root_dir, chunk.episode_id))
                scans.append(
                    _with_scan_source(
                        chunk_scan,
                        chunk.root_dir,
                        source_episode_id=chunk.source_episode_id,
                        is_split_chunk=True,
                    )
                )
            if not chunks:
                scans.append(scan)
        else:
            scans.append(scan)

        if progress_callback:
            progress_callback((episode_index + 1) * 1000, total_units, "扫描完成 %s" % paths.episode_id)
    return scans


def nearest_frame(frames: Sequence[ImageFrame], target_ms: int, threshold_ms: Optional[int] = None) -> Optional[ImageFrame]:
    if not frames:
        return None
    stamps = [frame.timestamp_ms for frame in frames]
    pos = bisect.bisect_left(stamps, target_ms)
    candidates = []
    if pos < len(frames):
        candidates.append(frames[pos])
    if pos > 0:
        candidates.append(frames[pos - 1])
    if not candidates:
        return None
    best = min(candidates, key=lambda frame: (abs(frame.timestamp_ms - target_ms), frame.timestamp_ms > target_ms))
    if threshold_ms is not None and abs(best.timestamp_ms - target_ms) > threshold_ms:
        return None
    return best


def bracket_frames(frames: Sequence[ImageFrame], target_ms: int) -> Optional[Tuple[ImageFrame, Optional[ImageFrame]]]:
    """Return exact/boundary single frame as (frame, None), or interpolation pair."""
    if not frames:
        return None
    stamps = [frame.timestamp_ms for frame in frames]
    pos = bisect.bisect_left(stamps, target_ms)
    if pos < len(frames) and frames[pos].timestamp_ms == target_ms:
        return frames[pos], None
    if pos == 0:
        return frames[0], None
    if pos == len(frames):
        return frames[-1], None
    return frames[pos - 1], frames[pos]


def _require_cv2():
    try:
        import cv2
    except Exception as exc:
        raise RuntimeError("OpenCV(cv2) is required for image sync/export. Install opencv-python.") from exc
    return cv2


def _copy_image(src: Path, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(str(src), str(dst))


def _write_interpolated_image(before: ImageFrame, after: Optional[ImageFrame], target_ms: int, dst: Path) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if after is None or before.timestamp_ms == after.timestamp_ms:
        _copy_image(before.path, dst)
        return
    cv2 = _require_cv2()
    img_before = cv2.imread(str(before.path), cv2.IMREAD_UNCHANGED)
    img_after = cv2.imread(str(after.path), cv2.IMREAD_UNCHANGED)
    if img_before is None or img_after is None:
        raise IOError("failed to read interpolation images: %s, %s" % (before.path, after.path))
    if img_before.shape != img_after.shape:
        img_after = cv2.resize(img_after, (img_before.shape[1], img_before.shape[0]))
    weight_after = float(target_ms - before.timestamp_ms) / float(after.timestamp_ms - before.timestamp_ms)
    weight_before = 1.0 - weight_after
    out = cv2.addWeighted(img_before, weight_before, img_after, weight_after, 0.0)
    if not cv2.imwrite(str(dst), out):
        raise IOError("failed to write interpolated image: %s" % dst)


def _prepare_output_dirs(output_dir: Path, episode_id: str) -> Dict[str, Path]:
    dirs = {
        "json": output_dir / "bag",
        "camera0": output_dir / "camera_data" / ("%s_camera_0" % episode_id),
        "camera1": output_dir / "camera_data" / ("%s_camera_1" % episode_id),
        "gray": output_dir / "grayPicture" / ("%s_graypic" % episode_id),
        "range": output_dir / "rangePicture" / ("%s_rangepic" % episode_id),
    }
    for folder in dirs.values():
        folder.mkdir(parents=True, exist_ok=True)
    return dirs


def sync_episode(
    root_dir: Path,
    episode_id: str,
    output_root: Optional[Path] = None,
    progress_callback: Optional[ProgressCallback] = None,
) -> SyncResult:
    paths = resolve_episode_paths(root_dir, episode_id)
    actual_episode_id = paths.episode_id
    scan = _scan_episode_paths(paths)
    if not scan.syncable or scan.overlap_start_ms is None or scan.overlap_end_ms is None:
        raise ValueError("Episode %s is not syncable: %s" % (actual_episode_id, scan.reason))

    output_dir = Path(output_root or output_base_dir(root_dir) / "processed") / actual_episode_id
    if output_dir.exists():
        shutil.rmtree(str(output_dir))
    dirs = _prepare_output_dirs(output_dir, actual_episode_id)

    json_frames = [
        frame
        for frame in read_json_frames(paths.json_path)
        if scan.overlap_start_ms <= frame.timestamp_ms <= scan.overlap_end_ms
    ]
    sampling = downsample_json_frames_to_10hz(json_frames)
    json_frames = sampling.frames
    camera0 = collect_image_frames(paths.camera0_dir, {".jpg", ".jpeg"})
    camera1 = collect_image_frames(paths.camera1_dir, {".jpg", ".jpeg"})
    gray = collect_image_frames(paths.gray_dir, {".png"})
    range_frames = collect_image_frames(paths.range_dir, {".png"})

    kept = []
    warnings = []
    total = len(json_frames)
    if progress_callback:
        progress_callback(0, total, "准备同步 %s" % actual_episode_id)
    for index, frame in enumerate(json_frames, 1):
        target = frame.timestamp_ms
        c0 = nearest_frame(camera0, target, CAMERA_THRESHOLD_MS)
        c1 = nearest_frame(camera1, target, CAMERA_THRESHOLD_MS)
        gray_pair = bracket_frames(gray, target)
        range_pair = bracket_frames(range_frames, target)
        if c0 is None or c1 is None or gray_pair is None or range_pair is None:
            warnings.append("drop frame %s: missing stream match" % target)
            if progress_callback:
                progress_callback(index, total, "跳过帧 %s：缺少匹配数据" % target)
            continue

        camera_ext0 = c0.path.suffix.lower() or ".jpg"
        camera_ext1 = c1.path.suffix.lower() or ".jpg"
        _copy_image(c0.path, dirs["camera0"] / ("%d%s" % (target, camera_ext0)))
        _copy_image(c1.path, dirs["camera1"] / ("%d%s" % (target, camera_ext1)))
        _write_interpolated_image(gray_pair[0], gray_pair[1], target, dirs["gray"] / ("%d.png" % target))
        _write_interpolated_image(range_pair[0], range_pair[1], target, dirs["range"] / ("%d.png" % target))
        kept.append(frame)
        if progress_callback:
            progress_callback(index, total, "同步帧 %d/%d" % (index, total))

    if not kept:
        raise ValueError("Episode %s produced zero synchronized frames" % actual_episode_id)
    write_json_frames(kept, dirs["json"] / ("%s.json" % actual_episode_id))
    non_slice_fault_frames = collect_non_slice_fault_frame_marks(kept)
    report = {
        "episode_id": actual_episode_id,
        "frame_count": len(kept),
        "start_ms": kept[0].timestamp_ms,
        "end_ms": kept[-1].timestamp_ms,
        "json_sampling": {
            "raw_frame_count": sampling.raw_frame_count,
            "deduped_frame_count": sampling.deduped_frame_count,
            "output_frame_count": sampling.output_frame_count,
            "median_interval_ms": sampling.median_interval_ms,
            "downsampled": sampling.downsampled,
            "target_interval_ms": sampling.target_interval_ms,
            "threshold_interval_ms": sampling.threshold_interval_ms,
            "dropped_before_sync": sampling.raw_frame_count - sampling.output_frame_count,
        },
        "non_slice_fault_codes": sorted(NON_SLICE_FAULT_CODES),
        "non_slice_fault_frames": _fault_marks_to_dicts(non_slice_fault_frames),
        "warnings": warnings,
    }
    (output_dir / "sync_report.json").write_text(
        json.dumps(report, ensure_ascii=False, indent=2),
        encoding="utf-8",
    )
    if progress_callback:
        progress_callback(total, total, "同步完成：保留 %d 帧" % len(kept))
    return SyncResult(
        actual_episode_id,
        output_dir,
        len(kept),
        kept[0].timestamp_ms,
        kept[-1].timestamp_ms,
        warnings,
        non_slice_fault_frames,
    )


def slice_synced_episode(
    processed_episode_dir: Path,
    episode_id: str,
    start_ms: int,
    end_ms: int,
    output_root: Path,
    name_prefix: str = "",
    non_slice_fault_codes: Optional[Iterable[str]] = NON_SLICE_FAULT_CODES,
) -> Path:
    if start_ms > end_ms:
        raise ValueError("slice start_ms must be <= end_ms")
    processed_episode_dir = Path(processed_episode_dir)
    src_paths = episode_paths(processed_episode_dir, episode_id)
    frames = [
        frame
        for frame in read_json_frames(src_paths.json_path)
        if start_ms <= frame.timestamp_ms <= end_ms
    ]
    frames = dedupe_json_frames_by_timestamp(frames)
    if not frames:
        raise ValueError("selected slice contains no JSON frames")
    if non_slice_fault_codes is not None:
        fault_marks = collect_non_slice_fault_frame_marks(frames, non_slice_fault_codes)
        if fault_marks:
            raise ValueError(_format_fault_slice_error(fault_marks))

    folder_name = "%s_%d_%d" % (episode_id, start_ms, end_ms)
    if name_prefix:
        folder_name = "%s_%s" % (name_prefix, folder_name)
    out_dir = Path(output_root) / folder_name
    if out_dir.exists():
        shutil.rmtree(str(out_dir))
    dst_dirs = _prepare_output_dirs(out_dir, episode_id)
    allowed = {frame.timestamp_ms for frame in frames}
    write_json_frames(frames, dst_dirs["json"] / ("%s.json" % episode_id))

    for stream_name, src_dir, extset in [
        ("camera0", src_paths.camera0_dir, {".jpg", ".jpeg"}),
        ("camera1", src_paths.camera1_dir, {".jpg", ".jpeg"}),
        ("gray", src_paths.gray_dir, {".png"}),
        ("range", src_paths.range_dir, {".png"}),
    ]:
        for image in collect_image_frames(src_dir, extset):
            if image.timestamp_ms in allowed:
                _copy_image(image.path, dst_dirs[stream_name] / image.path.name)
    return out_dir


def validate_required_root(root_dir: Path) -> Tuple[bool, List[str]]:
    root_dir = Path(root_dir)
    missing = []
    for name in ["bag", "camera_data", "grayPicture", "rangePicture"]:
        if not (root_dir / name).is_dir():
            missing.append(name)
    return not missing, missing
