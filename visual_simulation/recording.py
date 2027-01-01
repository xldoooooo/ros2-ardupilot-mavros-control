"""Versioned, append-only experiment streams and a ROS-free incremental reader.

One writer per run, including live events. Source clocks, capture time on the
shared axis and wall-clock arrival stay separate. A partial last line is retried.
"""

from __future__ import annotations

import hashlib
import json
import os
import shlex
import struct
import subprocess
import threading
import time
from bisect import bisect_right, insort_right
from collections import defaultdict
from operator import itemgetter
from pathlib import Path
from uuid import uuid4

import yaml

from . import review_inputs

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = 1  # Breaking changes require a new version.
TIME = itemgetter("t")
# Include the line in the write syscall, even when a filesystem journal stalls.
LINE_CAPACITY = 8 * 1024 * 1024
# New L1 volumes carry the flight, frozen plan and physical binding in every observer state.
FLIGHT_FIELDS = ("run_id", "plan_hash", "binding_hash", "mesh_version", "hall_hash")


def sha256(path):
    return review_inputs.shared_digest(path) or file_digest(path)


def file_digest(path):
    """Hash newly generated files without registering them as immutable source inputs."""
    with open(path, "rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def capture_identity(manifest, pipeline):
    """Bind the flight and its independent acquisition clock once, before the first FDM tick."""
    scene = manifest["scene"]
    world = scene.get("world", {})
    identity = {"run_id": manifest["run_id"], "session_id": pipeline["session_id"],
                "rig_hash": manifest["rig_hash"], "backend": manifest["experiment"]["video"]["backend"]}
    if "layout" in world:
        from .ue.bridge import world_geometry

        identity.update(world_geometry(world), layout_hash=scene["layout_hash"],
                        binding_hash=world["crop"]["binding_hash"], plan_hash=scene["inspection_plan"]["plan_hash"],
                        hall_sha256=manifest["assets"][world["asset"]])
    if "native_sha256" in pipeline:
        identity["native_sha256"] = pipeline["native_sha256"]
    return identity


def write_json(path, data):
    """Replace only complete JSON documents, even when being viewed live."""
    path = Path(path)
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(data, allow_nan=False, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)


def _decoder(names):
    """Skip unselected high-rate payloads before JSON decoding."""
    selected = {names} if isinstance(names, str) else frozenset(names)
    # Recorder writes the stream first. Allow other formatting in older records.
    prefix = b'{"stream":"'
    wanted = tuple(prefix + name.encode() + b'"' for name in selected)

    def decode(line):
        if line.startswith(prefix) and not line.startswith(wanted):
            return None
        row = json.loads(line)
        return row if row["stream"] in selected else None

    return decode


class TimelineTail:
    """Read newly completed lines only. Never consume an unfinished final row."""

    def __init__(self, path, names):
        self.path = Path(path) / "timeline.jsonl"
        self.decode = _decoder(names)
        self.offset = 0

    def read(self):
        with self.path.open("rb") as stream:
            stream.seek(self.offset)
            for line in stream:
                if not line.endswith(b"\n"):
                    break
                self.offset += len(line)
                if (row := self.decode(line)) is not None:
                    yield row


def iter_streams(path, names):
    """Yield complete timeline rows in file order, including their stream name."""
    path = Path(path).expanduser()
    if path.is_dir():
        path /= "timeline.jsonl"
    decode = _decoder(names)
    with path.open("rb") as f:
        for line in f:
            if not line.endswith(b"\n"):
                break
            if (row := decode(line)) is not None:
                yield row


def batch_records(root):
    """Follow the batch's selected attempt while retaining each logical case name."""
    rows = json.loads((root / "batch.json").read_text())
    if not rows:
        raise ValueError("批次尚无结果")
    for row in rows:
        name = row.get("record", row["name"])
        if not isinstance(name, str) or not name or name.startswith(".") or Path(name).name != name:
            raise ValueError(f"记录目录无效 {name}")
        yield row, root / name


def revision():
    """Record the commit and a content fingerprint of this checkout during development."""
    try:
        commit = subprocess.check_output(
            ["git", "rev-parse", "HEAD"], cwd=ROOT, stderr=subprocess.DEVNULL, text=True
        ).strip()
    except (FileNotFoundError, subprocess.CalledProcessError):
        commit = None
    source = ROOT / "visual_simulation"
    digest = hashlib.sha256()
    for path in sorted([*source.glob("*.py"), *source.glob("*/*.py")]):
        relative = path.relative_to(source)
        if relative.parts[0] != "local":
            digest.update(str(relative).encode())
            digest.update(path.read_bytes())
    graphics = hashlib.sha256()
    for path in sorted(source.glob("*/*")):
        if path.parent.name in ("workbench", "factory", "egl") and path.suffix in (
                ".qml", ".vert", ".frag", ".h", ".cpp"):
            graphics.update(str(path.relative_to(source)).encode())
            graphics.update(path.read_bytes())
    return {"git": commit, "python_sha256": digest.hexdigest(), "graphics_sha256": graphics.hexdigest()}


class AsyncFile:
    """One byte-bounded output lane. The producer owns all seeks, including MP4 trailer fixes."""

    def __init__(self, path, *, capacity=LINE_CAPACITY):
        self.path = Path(path)
        self.name = str(self.path)
        self.capacity = capacity
        self._queue = []
        self._changed = threading.Condition()
        self._closing = self._done = False
        self._accepted = self._written = self._rejected = 0
        self._writes = 0
        self._pending_bytes = self._peak_bytes = self._peak_rows = self._written_bytes = 0
        self._max_write_ns = 0
        self.error = None
        # Raw writes expose each completed line immediately to the live reader.
        self._file = self.path.open("xb", buffering=0)
        self._worker = threading.Thread(target=self._run, name=self.path.stem + "-writer", daemon=True)
        self._worker.start()

    def write(self, data):
        """Backpressure the muxer only after its compressed byte budget is exhausted."""
        self._submit(bytes(data), wait=True)
        return len(data)

    def seek(self, offset, whence=os.SEEK_SET):
        self.flush()
        return self._file.seek(offset, whence)

    def tell(self):
        return self.seek(0, os.SEEK_CUR)

    def _submit(self, data, *, wait):
        with self._changed:
            if wait and len(data) <= self.capacity:
                self._changed.wait_for(lambda: self._closing or self._pending_bytes + len(data) <= self.capacity)
            if not self._closing and self._pending_bytes + len(data) > self.capacity:
                self.error = f"{self.path.name} 待写入量超过 {self.capacity} 字节"
                self._closing = True
                self._changed.notify_all()
            if self._closing:
                self._rejected += 1
                if self.error:
                    raise RuntimeError(self.error)
                raise ValueError(f"{self.path.name} 已关闭")
            self._queue.append(data)
            self._accepted += 1
            self._pending_bytes += len(data)
            self._peak_bytes = max(self._peak_bytes, self._pending_bytes)
            self._peak_rows = max(self._peak_rows, self._accepted - self._written)
            if len(self._queue) == 1:
                self._changed.notify_all()

    def _run(self):
        try:
            with self._file as stream:
                while True:
                    with self._changed:
                        self._changed.wait_for(lambda: self._queue or self._closing)
                        if not self._queue:
                            return
                        # Do not wait to fill a batch. After a disk stall, avoid one
                        # syscall and thread handoff per queued high-rate sample.
                        batch, self._queue = self._queue, []
                    count = len(batch)
                    data = b"".join(batch)
                    del batch
                    start = time.perf_counter_ns()
                    if stream.write(data) != len(data):
                        raise OSError("记录写入不完整")
                    elapsed = time.perf_counter_ns() - start
                    with self._changed:
                        self._pending_bytes -= len(data)
                        self._written_bytes += len(data)
                        self._written += count
                        self._writes += 1
                        self._max_write_ns = max(self._max_write_ns, elapsed)
                        self._changed.notify_all()
        except Exception as exc:  # noqa: BLE001 - surface background failures to producers and settlement.
            with self._changed:
                self.error = f"{self.path.name} 写入失败 {exc}"
                self._closing = True
        finally:
            with self._changed:
                self._done = True
                self._changed.notify_all()

    def flush(self):
        """Wait for the admitted prefix only, even if other producers are still appending."""
        with self._changed:
            target = self._accepted
            self._changed.wait_for(lambda: self._written >= target or self._done)
            if self.error:
                raise RuntimeError(self.error)

    def close(self):
        with self._changed:
            self._closing = True
            self._changed.notify_all()
        self._worker.join()
        self.flush()

    def stats(self):
        with self._changed:
            return {
                "capacity_bytes": self.capacity, "pending_bytes": self._pending_bytes,
                "peak_bytes": self._peak_bytes, "peak_rows": self._peak_rows,
                "accepted": self._accepted, "written": self._written, "rejected": self._rejected,
                "writes": self._writes, "written_bytes": self._written_bytes, "max_write_ms": self._max_write_ns / 1e6,
                "error": self.error,
            }


class AsyncLines(AsyncFile):
    """Write complete UTF-8 lines in admission order without blocking producers on disk."""

    def write(self, line, *, wait=False):
        if not line.endswith("\n"):
            raise ValueError("记录行缺少换行符")
        self._submit(line.encode("utf-8"), wait=wait)


def _archive_roots(folder):
    """Accept empty, distinct camera archive directories on separate storage."""
    device = folder.stat().st_dev
    names = set()
    identities = set()
    for item in folder.iterdir():
        if (item.name not in ("rig_frames", "frames") or item.is_symlink() or not item.is_dir()
                or not os.path.ismount(item) or any(item.iterdir())):
            return set()
        entry = item.stat()
        key = entry.st_dev, entry.st_ino
        if entry.st_dev == device or key in identities:
            return set()
        names.add(item.name)
        identities.add(key)
    return names


def output_directory(path, mode, experiment, *, create=False):
    """Validate before launch and recheck in the writer before creating any files."""
    requested = Path(path).expanduser()
    folder = requested.resolve()
    if create:
        folder.mkdir(parents=True, exist_ok=True)
    if not folder.exists():
        return folder
    # An existing frames/ is allowed only as the second, independently validated mount.
    mounts = set()
    if any(folder.iterdir()):
        if mode == "sitl" and experiment.get("camera_rig") and requested.absolute() == folder:
            mounts = _archive_roots(folder)
        if "rig_frames" not in mounts:
            kind = "记录" if create else "实验"
            raise FileExistsError(f"{kind}目录非空，拒绝覆盖 {folder}")
    if create and "frames" not in mounts and experiment.get("video", {}).get("backend") != "none":
        (folder / "frames").mkdir()
    return folder


class Recorder:
    """Save effective inputs and output rows in a new experiment directory."""

    def __init__(self, path, scene, camera, calibration, experiment, seed, mode, flight=None, batch_jobs=None):
        from .scene import save_scene

        imaging = experiment["video"].get("backend") != "none"
        rig = experiment.get("camera_rig")
        if not imaging and (camera is not None or calibration is not None or rig):
            raise ValueError("无图记录不能包含相机或标定")
        if rig:
            from .experiment import navigation_lenses

            # ground_station and batch runs freeze the same independent pair before writing ROS files.
            camera, calibration = navigation_lenses(experiment)
        world = scene.get("world", {})
        layout = world.get("layout")
        if layout:
            from .factory import checked_asset

            checked_asset(world, "hall")
        view = None
        snapshots = {"experiment": dict(experiment, calibration=None)}
        if imaging:
            from .camera import image_camera

            view = image_camera(camera, experiment["video"])
            # Keep the residual a property of the generated image, invisible to the estimator.
            original = calibration
            if view["rectified"] and not rig:
                calibration = dict(calibration, D=[0.] * len(calibration["D"]))
            snapshots.update(camera=camera, calibration=calibration)
            if original != calibration:
                snapshots["sensor_calibration"] = original
            if not rig:
                source = "sensor_calibration.yaml" if original != calibration else "calibration.yaml"
                snapshots["experiment"]["calibration"] = source
        self.path = output_directory(path, mode, experiment, create=True)
        self._lock = threading.Lock()
        self.stages = set()
        timeline = self.path / "timeline.jsonl"
        self._async = mode == "sitl" and (bool(rig) or not imaging)
        self._offline = False
        if not self._async:
            self._stream = timeline.open("x", encoding="utf-8", buffering=1)
        sources = {
            obj[key]
            for obj in [scene["background"], *scene["tags"]]
            for key in ("texture", "editable_texture")
            if imaging and obj.get(key)
        }
        model = world.get("asset")
        if model and Path(model).is_file():
            sources.add(model)
            aircraft = Path(model).with_name("aircraft.glb")
            if world.get("model") == "factory" and aircraft.is_file():
                sources.add(str(aircraft))
        versions = {str(p): sha256(p) for p in sorted(sources)}
        if layout:
            from .layout import save_layout

            # The checked layout is already frozen. Do not plan it again with a default rig.
            save_layout(layout, self.path / "scene.yaml")
        else:
            save_scene(scene, self.path / "scene.yaml")
        # Snapshot file paths are portable. Input textures are referenced by hash.
        if rig:
            write_json(self.path / "camera_rig.json", rig)
            snapshots["experiment"]["camera_rig"] = "camera_rig.json"
        for name, values in snapshots.items():
            (self.path / f"{name}.yaml").write_text(
                yaml.safe_dump(values, sort_keys=False, allow_unicode=True), encoding="utf-8"
            )
        command = [".venv/bin/python", "-m", "visual_simulation"]
        if flight:
            if "segment" in flight:
                command.extend(["from-log", flight["file"], "--segment", str(flight["segment"])])
            else:
                command.extend(["from-log", flight["file"], "--flight", str(flight["number"])])
        else:
            command.extend(["run", "--mode", mode])
        command.extend(["--seed", str(seed)])
        for name in ("scene", "camera", "experiment") if imaging else ("scene", "experiment"):
            command.extend(["--" + name, str(self.path / f"{name}.yaml")])
        self.manifest = {
            "schema": SCHEMA,
            "mode": mode,
            "seed": seed,
            "scene": scene,
            "camera": camera,
            "image_camera": view,
            "calibration": calibration,
            "experiment": experiment,
            "assets": versions,
            "code": revision(),
            "time_unit": "s",
            "coordinates": "ENU-FLU m rad",
            "status": "running",
            "reproduce": shlex.join(command),
        }
        self.started_ns = time.time_ns()
        self.manifest["started_ns"] = self.started_ns
        if batch_jobs is not None:
            self.manifest["batch_jobs"] = batch_jobs
        if rig:
            self.manifest.update(rig_hash=rig["rig_hash"], camera_rig="camera_rig.json")
            if mode == "sitl":
                self.manifest["run_id"] = str(uuid4())
        if flight:
            self.manifest["flight"] = flight
        self.update()
        if self._async:
            self._stream = AsyncLines(timeline)

    def update(self, **fields):
        """Publish manifest status independent of the timeline."""
        self.manifest.update(fields)
        write_json(self.path / "manifest.json", self.manifest)

    def seconds(self, timestamp_ns=None):
        return ((time.time_ns() if timestamp_ns is None else timestamp_ns) - self.started_ns) * 1e-9

    def append(self, stream, t, **fields):
        """Append a complete observed sample, not a resampled display point."""
        line = json.dumps(
            dict(stream=stream, t=t, **fields), allow_nan=False, ensure_ascii=False, separators=(",", ":")
        )
        if self._async:
            try:
                self._stream.write(line + "\n", wait=self._offline)
            except RuntimeError:
                # A failed audit must not interrupt odometry or recursive cleanup events.
                # Mission supervision, flush and close all observe the latched error.
                if not self.timeline_error:
                    raise
        else:
            with self._lock:
                self._stream.write(line + "\n")

    @property
    def timeline_error(self):
        return self._stream.error if self._async else None

    def timeline_status(self, previous=None):
        """Sample the existing queue, including any batch still inside write()."""
        if not self._async:
            return {}
        stats = self._stream.stats()
        sample = {key: stats[key] for key in ("pending_bytes", "capacity_bytes", "written")}
        if previous and previous["pending_bytes"] and previous["written"] == sample["written"]:
            sample["stalled"] = True
        return sample

    def end_live(self):
        """After all real-time producers stop, allow bulk log imports to wait for space."""
        if self._async and not self._offline:
            self._live_peak_bytes = self._stream.stats()["peak_bytes"]
        self._offline = True

    def _timeline_stats(self):
        """Separate live pressure from the fast, blocking line import after shutdown."""
        stats = self._stream.stats()
        stats["live_peak_bytes"] = self._live_peak_bytes if self._offline else stats["peak_bytes"]
        return stats

    def flush(self):
        """Make all observations through this call visible before a synchronous read."""
        with self._lock:
            self._stream.flush()

    def event(self, stage, detail, **fields):
        self.append("events", fields.pop("t", self.seconds()), stage=stage, detail=detail, **fields)
        self.stages.add(stage)

    def close(self, status, **fields):
        """Publish the final archive state only after the timeline has closed."""
        try:
            self._stream.close()
        except (OSError, RuntimeError) as exc:
            # The final batch can fail after the flight and log archive have settled.
            if "archive_status" in fields:
                fields["archive_status"] = "failed"
            if self._async:
                fields["timeline_writer"] = self._timeline_stats()
            fields["error"] = fields.get("error") or self.timeline_error or f"时间线关闭失败 · {exc}"
            self.update(status="failed", finished_ns=time.time_ns(), **fields)
            raise
        if self._async:
            fields["timeline_writer"] = self._timeline_stats()
        self.update(status=status, finished_ns=time.time_ns(), **fields)


class _NumericRow:
    """Read-only metric inputs. Keep nanosecond stamps integral and poses binary64."""

    __slots__ = ("data", "fields")

    def __init__(self, data, fields):
        self.data, self.fields = data, fields

    def __getitem__(self, key):
        unpack, offset = self.fields[key]
        values = unpack(self.data, offset)
        return values[0] if len(values) == 1 else list(values)

    def __contains__(self, key):
        return key in self.fields

    def get(self, key, default=None):
        if key not in self.fields:
            return default
        return self[key]


def _metric_pack(scalars, vectors):
    """Pack regular high-rate rows only. Preserve sparse, invalid and legacy rows as-is."""
    names = ("t", "stamp_ns", "arrival_ns", *scalars)
    formats = dict.fromkeys(names, "d")
    for name in names:
        if name.endswith("_ns") or name in ("seq", "waypoint"):
            formats[name] = "q"
        elif name in ("calibration", "valid"):
            formats[name] = "?"
    sizes = {name: 6 if name == "pose" else 3 for name in vectors}
    formats.update({name: f"{count}d" for name, count in sizes.items()})
    fields, offset = {}, 0
    for key, fmt in formats.items():
        column = struct.Struct("=" + fmt)
        fields[key] = column.unpack_from, offset
        offset += column.size
    pack = struct.Struct("=" + "".join(formats.values())).pack
    scalar_values = itemgetter(*names)

    def compact(row):
        try:
            values = list(scalar_values(row))
            for key, count in sizes.items():
                vector = row[key]
                if len(vector) != count:
                    return row
                values.extend(vector)
            return _NumericRow(pack(*values), fields)
        except (KeyError, TypeError, struct.error):
            return row

    return compact


# Only the offline metrics reader uses these projections. The timeline and
# general-purpose Recording keep all streams and all fields for replay.
_METRIC_PACK = {
    "truth": _metric_pack(("source_s", "monotonic_ns"), ("pose", "velocity", "gyro")),
    "raw": _metric_pack(("published_ns", "valid"), ("pose", "velocity", "gyro", "bias")),
    "corrected": _metric_pack((), ("pose", "velocity", "gyro")),
    "extnav": _metric_pack((), ("pose",)),
    "ekf": _metric_pack((), ("pose",)),
    "reference": _metric_pack(("seq", "waypoint", "calibration"), ("pose",)),
    "control": _metric_pack(("monotonic_s", "dt_s", "pose_age_s", "thrust", "roll", "pitch", "yaw"),
                            ("position", "attitude", "velocity", "dob")),
}
_METRIC_STREAMS = {*_METRIC_PACK, "raw_held", "events", "results", "matches", "service",
                   "status", "correction", "frames", "drops", "scans", "plans"}


class Recording:
    """Read and tail a recording. metrics_only retains the full-rate subset used by
    evaluate() and export() for long SITL runs. Replay uses the complete default view.
    """

    def __init__(self, path, *, metrics_only=False, _review=None):
        self.path = Path(path).expanduser().resolve()
        if self.path.name == "manifest.json" and self.path.is_file():
            self.path = self.path.parent
        self.streams = defaultdict(list)
        self._offset = 0
        self._journals = {}
        self._manifest_mtime = None
        self._metrics_only = metrics_only
        if _review is None:
            self.refresh()
        else:
            self.refresh(_review=_review)

    @property
    def pose_stream(self):
        """DataFlash replays have estimated poses only, never a truth stream."""
        return "ekf" if self.manifest["mode"] == "flight" else "truth"

    def refresh(self, *, _review=None):
        """Load new complete rows; preserve original timestamps and file ordering for ties."""
        path = self.path / "manifest.json"
        mtime = path.stat().st_mtime_ns
        if mtime != self._manifest_mtime:
            self.manifest = json.loads(path.read_text(encoding="utf-8"))
            if self.manifest.get("schema") != SCHEMA:
                raise ValueError(f"不支持的记录版本 {self.manifest.get('schema')}")
            self._manifest_mtime = mtime
        compact = self._metrics_only and self.manifest["mode"] == "sitl"
        collect_metrics = _review is None or _review.include_metrics
        streams = _METRIC_STREAMS if collect_metrics else set()
        if _review is not None:
            streams = streams | _review.streams
        decode = _decoder(streams) if compact else json.loads
        timeline = self.path / "timeline.jsonl"
        digest = hashlib.sha256() if _review is not None else None
        with timeline.open("rb") as f:
            f.seek(self._offset)
            for line in f:
                if digest is not None:
                    digest.update(line)
                if not line.endswith(b"\n"):
                    if digest is not None:
                        raise ValueError("已结束的航次时间线尾行不完整")
                    break
                row = decode(line)
                self._offset += len(line)
                if row is None:
                    continue
                if _review is not None:
                    _review.collect(row)
                    if not collect_metrics or row["stream"] not in _METRIC_STREAMS:
                        continue
                name = row.pop("stream")
                stream = self.streams[name]
                if compact and name in _METRIC_PACK and row.get("valid", True):
                    row = _METRIC_PACK[name](row)
                if stream and row["t"] < stream[-1]["t"]:
                    insort_right(stream, row, key=TIME)
                else:
                    stream.append(row)
        if _review is not None:
            _review.digests[timeline] = digest.hexdigest()
        if collect_metrics and self.manifest["mode"] == "sitl":
            from .journal import read_fusion, read_journals

            for event in read_journals(self.path / "service", self.manifest["started_ns"], self._journals):
                name = "matches" if event["stage"] == "sample" else "events"
                insort_right(self.streams[name], event, key=TIME)
            for event in read_fusion(self.path / "logs", self.manifest["started_ns"], self._journals):
                insort_right(self.streams["events"], event, key=TIME)
        return self

    def at(self, stream, t, max_age=0.25):
        """Causal lookup for display. Invalid rows break continuity."""
        rows = self.streams.get(stream, ())
        index = bisect_right(rows, t, key=TIME) - 1
        if index < 0:
            return None
        row = rows[index]
        if (max_age is not None and t - row["t"] > max_age) or not row.get("valid", True):
            return None
        return row

    def changed_assets(self):
        """Paths that cannot reproduce this texture version. Encoded frames remain valid."""
        return [
            name
            for name, digest in self.manifest.get("assets", {}).items()
            if not Path(name).is_file() or sha256(name) != digest
        ]
