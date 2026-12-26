"""Versioned, append-only experiment streams and a ROS-free incremental reader.

One writer per run, including live events. Source clocks, capture time on the
shared axis and wall-clock arrival stay separate. A partial last line is retried.
"""

from __future__ import annotations

import hashlib
import json
import shlex
import struct
import subprocess
import threading
import time
from bisect import bisect_right, insort_right
from collections import defaultdict
from operator import itemgetter
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
SCHEMA = 1  # Breaking changes require a new version.
TIME = itemgetter("t")


def sha256(path):
    with open(path, "rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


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


class Recorder:
    """Save effective inputs and output rows in an initially empty experiment directory."""

    def __init__(self, path, scene, camera, calibration, experiment, seed, mode, flight=None):
        from .camera import image_camera
        from .scene import save_scene

        rig = experiment.get("camera_rig")
        if rig:
            from .experiment import navigation_lenses

            # V5 and batch runs freeze the same independent pair before writing ROS files.
            camera, calibration = navigation_lenses(experiment)
        if scene.get("world", {}).get("layout"):
            from .factory import checked_asset

            checked_asset(scene["world"], "hall")
        view = image_camera(camera, experiment["video"])
        # Keep the residual a property of the generated image, invisible to the estimator.
        original = calibration
        if view["rectified"] and not rig:
            calibration = dict(calibration, D=[0.] * len(calibration["D"]))
        self.path = Path(path).expanduser().resolve()
        self.path.mkdir(parents=True, exist_ok=True)
        if any(self.path.iterdir()):
            raise FileExistsError(f"记录目录非空，拒绝覆盖 {self.path}")
        (self.path / "frames").mkdir()
        self._lock = threading.Lock()
        self.stages = set()
        self._stream = (self.path / "timeline.jsonl").open("x", encoding="utf-8", buffering=1)
        sources = {
            obj[key]
            for obj in [scene["background"], *scene["tags"]]
            for key in ("texture", "editable_texture")
            if obj.get(key)
        }
        model = scene.get("world", {}).get("asset")
        if model and Path(model).is_file():
            sources.add(model)
            aircraft = Path(model).with_name("aircraft.glb")
            if scene["world"].get("model") == "factory" and aircraft.is_file():
                sources.add(str(aircraft))
        versions = {str(p): sha256(p) for p in sorted(sources)}
        save_scene(scene, self.path / "scene.yaml")
        # Snapshot file paths are portable. Input textures are referenced by hash.
        snapshots = {"camera": camera, "calibration": calibration}
        if original != calibration:
            snapshots["sensor_calibration"] = original
        source = "sensor_calibration.yaml" if original != calibration else "calibration.yaml"
        snapshots["experiment"] = dict(experiment, calibration=source)
        if rig:
            write_json(self.path / "camera_rig.json", rig)
            snapshots["experiment"].update(camera_rig="camera_rig.json", calibration=None)
        for name, values in snapshots.items():
            (self.path / f"{name}.yaml").write_text(
                yaml.safe_dump(values, sort_keys=False, allow_unicode=True), encoding="utf-8"
            )
        command = [".venv/bin/python", "-m", "visual_simulation"]
        if flight:
            command.extend(["from-log", flight["file"], "--flight", str(flight["number"])])
        else:
            command.extend(["run", "--mode", mode])
        command.extend(["--seed", str(seed)])
        for name in ("scene", "camera", "experiment"):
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
        if rig:
            self.manifest.update(rig_hash=rig["rig_hash"], camera_rig="camera_rig.json")
        if flight:
            self.manifest["flight"] = flight
        self.update()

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
        with self._lock:
            self._stream.write(line + "\n")

    def event(self, stage, detail, **fields):
        self.append("events", fields.pop("t", self.seconds()), stage=stage, detail=detail, **fields)
        self.stages.add(stage)

    def close(self, status, **fields):
        self._stream.close()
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

    def __init__(self, path, *, metrics_only=False):
        self.path = Path(path).expanduser().resolve()
        if self.path.name == "manifest.json" and self.path.is_file():
            self.path = self.path.parent
        self.streams = defaultdict(list)
        self._offset = 0
        self._journals = {}
        self._manifest_mtime = None
        self._metrics_only = metrics_only
        self.refresh()

    @property
    def pose_stream(self):
        """DataFlash replays have estimated poses only, never a truth stream."""
        return "ekf" if self.manifest["mode"] == "flight" else "truth"

    def refresh(self):
        """Load new complete rows; preserve original timestamps and file ordering for ties."""
        path = self.path / "manifest.json"
        mtime = path.stat().st_mtime_ns
        if mtime != self._manifest_mtime:
            self.manifest = json.loads(path.read_text(encoding="utf-8"))
            if self.manifest.get("schema") != SCHEMA:
                raise ValueError(f"不支持的记录版本 {self.manifest.get('schema')}")
            self._manifest_mtime = mtime
        compact = self._metrics_only and self.manifest["mode"] == "sitl"
        decode = _decoder(_METRIC_STREAMS) if compact else json.loads
        with (self.path / "timeline.jsonl").open("rb") as f:
            f.seek(self._offset)
            for line in f:
                if not line.endswith(b"\n"):
                    break
                row = decode(line)
                self._offset += len(line)
                if row is None:
                    continue
                name = row.pop("stream")
                stream = self.streams[name]
                if compact and name in _METRIC_PACK and row.get("valid", True):
                    row = _METRIC_PACK[name](row)
                if stream and row["t"] < stream[-1]["t"]:
                    insort_right(stream, row, key=TIME)
                else:
                    stream.append(row)
        if self.manifest["mode"] == "sitl":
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
