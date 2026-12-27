"""Short-lived input sharing for one closed SITL recording.

Only the combined offline review opts in. Live readers, fault investigations and
independent acceptance runs never inherit a persistent cache or a saved verdict.
"""

import hashlib
import json
import os
from contextlib import contextmanager
from contextvars import ContextVar
from pathlib import Path

_CURRENT = ContextVar("inspection_inputs", default=None)
# Raw file order matters. Recording.streams may sort delayed messages by timestamp.
STREAMS = {
    "capture",
    "truth",
    "drive",
    "rig",
    "events",
    "status",
    "control",
    "reference",
    "line_image",
    "line",
    "precheck",
}
LEGACY_FRAME_FIELDS = ("t", "path", "frame", "arrival_ns", "queued", "sha256", "latency_s")
_PROJECTION = {
    "truth": ("stream", "t", "seq", "source_s", "stamp_ns", "arrival_ns", "pose"),
    "reference": ("stream", "t", "seq"),
    "control": ("stream", "t", "dt_s"),
    "frames": ("stream", *LEGACY_FRAME_FIELDS),
    "drops": ("stream", "t", "frame", "reason"),
}


def file_identity(info):
    return info.st_dev, info.st_ino, info.st_size, info.st_mtime_ns, info.st_ctime_ns


def _stamp(path):
    info = path.stat()
    if not info.st_ino or path.resolve() != path or not path.is_file():
        raise ValueError(f"共享核验只读本地普通文件 {path}")
    return file_identity(info)


def record_path(path):
    """Allow relative CLI paths without accepting a parent traversal through an alias."""
    path = Path(path).expanduser()
    if ".." in path.parts:
        normalized = Path(os.path.abspath(path))
        if normalized != path.resolve():
            raise ValueError(f"记录路径不能穿过链接 {path}")
        return normalized
    return path


def current(root):
    """Keep unrelated recordings and concurrent calls independent."""
    data = _CURRENT.get()
    if data is not None and Path(root).absolute() == data.root:
        data.guard(data.root / "manifest.json")
        return data
    return None


def review_streams(path, names):
    """Read offline projections in raw file order. General replay retains its full rows."""
    from .recording import iter_streams

    path = Path(path).expanduser()
    if path.is_dir():
        path /= "timeline.jsonl"
    selected = {names} if isinstance(names, str) else set(names)
    data = current(path.parent)
    if data and path.name == "timeline.jsonl" and selected <= data.streams:
        data.timeline()
        for row in data.ordered:
            if row["stream"] in selected:
                yield row
    else:
        yield from iter_streams(path, selected)


def shared_input(path):
    """Find the owner of one immutable file, including media in nested subdirectories."""
    data = _CURRENT.get()
    if data is not None and Path(path).absolute().is_relative_to(data.root):
        return data
    return None


def shared_digest(path, stream=None):
    """Reuse a checked digest only for the exact file opened by this reader."""
    if data := shared_input(path):
        return data.checked(Path(path).absolute(), stream)
    return None


def shared_video(path):
    """Return successful media verification only for this batch's recording."""
    data = _CURRENT.get()
    if data is None or data.videos is None or path is None:
        return None
    path = Path(path).absolute()
    if path.is_relative_to(data.root / "media"):
        data.guard(path)
        return data.videos.confirmed(path)
    return None


class _Inputs:
    def __init__(self, root, metrics):
        self.root = root
        self.include_metrics = metrics
        self.streams = STREAMS
        self.files = {}
        self.indexes = {}
        self.digests = {}
        self.jpeg_shapes = {}
        self.ordered = []
        self.metrics = None
        self.catalog = None
        self.videos = None

    def guard(self, path):
        stamp = _stamp(path)
        if self.files.setdefault(path, stamp) != stamp:
            raise ValueError(f"核验期间文件已改变 {path.name}")

    def validate(self):
        """Recheck all inputs at the publication boundary."""
        for path in self.files:
            self.guard(path)

    def checked(self, path, stream=None):
        self.guard(path)
        if stream is not None and file_identity(os.fstat(stream.fileno())) != self.files[path]:
            raise ValueError(f"核验期间打开的文件身份不符 {path.name}")
        if path == self.root / "timeline.jsonl":
            self.timeline()
        # Windows st_ctime is the creation time. Rehash originals on that platform.
        photo = path.suffix.lower() in (".jpeg", ".jpg")
        if path in self.digests and not (photo and os.name == "nt"):
            return self.digests[path]
        if stream is not None:
            digest = hashlib.file_digest(stream, "sha256").hexdigest()
        else:
            with path.open("rb") as source:
                digest = hashlib.file_digest(source, "sha256").hexdigest()
        self.guard(path)
        self.digests[path] = digest
        return digest

    def remember_jpeg(self, path, proof):
        """Import a full, successful local decode from volume reconciliation."""
        self.guard(path)
        stamp, _, digest, dimensions = proof
        if self.files[path] != stamp:
            raise ValueError(f"核验期间原片已改变 {path.name}")
        self.digests[path] = digest
        self.jpeg_shapes[digest] = dimensions

    def collect(self, row):
        """Retain the clock and pose fields used in the four offline joins."""
        name = row["stream"]
        if name not in self.streams:
            return
        fields = _PROJECTION.get(name)
        row = {k: row[k] for k in fields if k in row} if fields else row.copy()
        self.ordered.append(row)

    def timeline(self):
        from .recording import Recording

        path = self.root / "timeline.jsonl"
        self.guard(path)
        if self.metrics is None:
            self.ordered.clear()
            self.metrics = Recording(self.root, metrics_only=True, _review=self)
            self.guard(path)

    def recording(self):
        """Only a batch with flight metrics may supply the audit reader."""
        if not self.include_metrics:
            raise ValueError("当前联合核验未请求飞行指标")
        self.timeline()
        return self.metrics

    def rows(self, path):
        """Cache the sensor, video and photo ledgers without their image payloads."""
        self.guard(path)
        if path not in self.indexes:
            entries, digest = _read_index(path)
            self.guard(path)
            self.indexes[path] = entries
            self.digests[path] = digest
        return self.indexes[path]


def _read_index(path):
    """Use the receiver's strict parser for events even when another reader goes first."""
    events = path.name == "events.jsonl"
    if events:
        from .inspection_media.originals import _json, _read

        source, decode = _read(path), _json
    else:
        source, decode = path.open("rb"), json.loads
    entries = []
    digest = hashlib.sha256()
    offset = 0
    with source:
        for line in source:
            if not events and not line.endswith(b"\n"):
                raise ValueError(f"记录尾行不完整 {path.name}")
            digest.update(line)
            entries.append((offset, decode(line)))
            offset += len(line)
    return entries, digest.hexdigest()


def indexed(path):
    """Return (offset, row) pairs only inside the source recording's review."""
    data = _CURRENT.get()
    if data is None:
        return None
    path = Path(path).absolute()
    if path == data.root / "exposures.jsonl" or (
        path.name in ("frames.jsonl", "events.jsonl") and path.is_relative_to(data.root / "media")
    ):
        return data.rows(path)
    return None


def event_index(path):
    """Return event offsets and a digest over the same bytes for archive reconciliation."""
    if (entries := indexed(path)) is not None:
        return entries, shared_digest(path)
    return _read_index(path)


def rows(path):
    """Read an immutable frame index, retaining the old streaming path for single operations."""
    if (entries := indexed(path)) is not None:
        for _, row in entries:
            yield row
    else:
        with path.open("rb") as stream:
            for line in stream:
                yield json.loads(line)


@contextmanager
def shared_record(record, *, metrics=True):
    """Share exact inputs for a batch and reject changes before releasing its results."""
    root = record_path(record).absolute()
    data = _Inputs(root, metrics)
    marker = root / "manifest.json"
    data.guard(marker)
    raw = marker.read_bytes()
    m = json.loads(raw)
    data.digests[marker] = hashlib.sha256(raw).hexdigest()
    if m["mode"] != "sitl" or not m.get("finished_ns") or m["status"] == "running":
        raise ValueError("共享核验需要已结束的隔离 SITL 航次")
    # Multi-camera runs use exposure ledgers. Older runs use these timeline streams.
    if not m.get("experiment", {}).get("camera_rig") and not (root / "camera_rig.json").is_file():
        data.streams = STREAMS | {"frames", "drops"}
    token = _CURRENT.set(data)
    try:
        yield data
        data.validate()
    finally:
        _CURRENT.reset(token)
