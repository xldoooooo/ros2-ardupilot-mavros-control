"""Versioned, append-only experiment streams and a ROS-free incremental reader.

One writer per run, including live events. Source clocks, capture time on the
shared axis and wall-clock arrival stay separate. A partial last line is retried.
"""

from __future__ import annotations

import hashlib
import json
import shlex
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

        view = image_camera(camera, experiment["video"])
        # Keep the residual a property of the generated image, invisible to the estimator.
        original = calibration
        if view["rectified"]:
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


class Recording:
    """Read and tail an experiment without starting any external processes."""

    def __init__(self, path):
        self.path = Path(path).expanduser().resolve()
        if self.path.name == "manifest.json" and self.path.is_file():
            self.path = self.path.parent
        self.streams = defaultdict(list)
        self._offset = 0
        self._journals = {}
        self._manifest_mtime = None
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
        with (self.path / "timeline.jsonl").open("rb") as f:
            f.seek(self._offset)
            for line in f:
                if not line.endswith(b"\n"):
                    break
                row = json.loads(line)
                stream = self.streams[row.pop("stream")]
                if stream and row["t"] < stream[-1]["t"]:
                    insort_right(stream, row, key=TIME)
                else:
                    stream.append(row)
                self._offset += len(line)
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
