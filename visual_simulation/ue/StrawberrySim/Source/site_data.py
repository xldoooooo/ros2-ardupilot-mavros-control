"""Stage the allowlisted, portable exhibition data on the build machine."""

import argparse
import hashlib
import json
import os
import re
import shutil
import sys
from pathlib import Path
from uuid import uuid4

if __name__ == "__main__" and not __package__:
    # run.ps1 invokes this script by absolute path from a build directory.
    sys.path.insert(0, str(Path(__file__).resolve().parents[4]))

from visual_simulation import layout as l1
from visual_simulation.camera import CAMERAS
from visual_simulation.camera_rig import load_rig
from visual_simulation.cameras.schema import RIG_PRESETS as RIGS
from visual_simulation.factory.multihall import world_from_layout
from visual_simulation.recording import FLIGHT_FIELDS
from visual_simulation.ue.bridge import (
    advance_replay_clock,
    bind_geometry,
    valid_replay_source,
    world_geometry,
)

MAX_INT = (1 << 31) - 1  # UE's TArray and binary offsets are signed 32-bit.
RECORD_BYTES = 20  # One organ index and one four-component displacement.
IDENTITY = ("scene", "session_id", "rig_hash", "source", "camera_ids")  # Also in legacy replays.


def _object(items):
    obj = dict(items)
    if len(obj) != len(items):
        raise ValueError("Duplicate JSON keys")
    return obj


def _document(path):
    doc = json.loads(path.read_text(encoding="utf-8-sig"), object_pairs_hook=_object)
    if not isinstance(doc, dict):
        raise ValueError(f"Expected a JSON object in {path.name}")
    return doc


def _integer(value):
    return type(value) is int and 0 <= value <= MAX_INT


def _time(value):
    return type(value) in (int, float) and abs(value) <= sys.float_info.max


def _matches(row, scene):
    """Compare the declared binding on both the summary and each replay row."""
    # Legacy streams omitted the default scene. Revision and digest are always mandatory.
    if (not isinstance(row, dict) or not valid_replay_source(row) or row.get("scene", "fuyang") != scene["farm"]
            or row.get("layout_id") != scene["layout_id"] or row.get("layout_hash") != scene["layout_hash"]
            or not _integer(row.get("layout_revision")) or row["layout_revision"] != scene["revision"]
            or not all(isinstance(row.get(k), str) and row[k] for k in ("session_id", "rig_hash"))):
        return False
    if "run_id" in row and ("scene" not in row or not all(row.get(k) for k in FLIGHT_FIELDS)
                            or not isinstance(row["run_id"], str) or not isinstance(row["plan_hash"], str)):
        return False
    if "mesh_version" in row and (not _integer(row["mesh_version"])
                                  or row["mesh_version"] != scene.get("mesh_version", 1)):
        return False
    return all(k not in row or (isinstance(row[k], str) and row[k] == scene.get(k))
               for k in ("hall_hash", "binding_hash", "organ_hash"))


def _stem(number):
    # Generate the exporter's names locally. Never join a path supplied by JSON.
    return "replay" if number == 1 else f"replay-{number:03d}"


def _check_summary(report, scene, key):
    volumes = report.get("volumes")
    if (not _integer(report.get("schema_version")) or report["schema_version"] != 1
            or not _integer(report.get("state_count")) or not report["state_count"]
            or not isinstance(volumes, list) or not volumes or not _matches(report, scene)
            or (("run_id" in report or "origin_source_ns" in report)
                and type(report.get("origin_source_ns")) is not int)
            or report.get("scene") != scene["farm"]
            or report.get("generator_version", scene["generator_version"]) != scene["generator_version"]):
        raise ValueError(f"{key} incompatible replay summary")
    digests = report.get("layout_digests", {})
    if not isinstance(digests, dict) or any(k not in scene or scene[k] != v for k, v in digests.items()):
        raise ValueError(f"{key} mismatched layout digests")

    expected = set()
    total = 0
    for i, volume in enumerate(volumes, 1):
        stem = _stem(i)
        if (not isinstance(volume, dict) or volume.get("stem") != stem
                or not all(_integer(volume.get(k)) for k in ("global_start", "frames", "bin_bytes"))
                or volume["global_start"] != total or not volume["frames"]
                or not _time(volume.get("start_t")) or not _time(volume.get("end_t"))):
            raise ValueError(f"{key} invalid metadata for {stem}")
        total += volume["frames"]
        expected.update((stem + ".jsonl", stem + ".bin"))
    if total != report["state_count"]:
        raise ValueError(f"{key} wrong total state count")
    hashes = report.get("sha256")
    # frames.jsonl is an exposure index. Its digest may be present in the
    # original summary, but neither the index nor any images are site data.
    if (not isinstance(hashes, dict) or set(hashes) - {"frames.jsonl"} != expected
            or any(not isinstance(v, str) or not re.fullmatch("[0-9a-f]{64}", v) for v in hashes.values())):
        raise ValueError(f"{key} invalid replay digest table")
    return expected


def _volume(header, size, scene, binding, total, clock):
    """Check a complete local index, retaining the session and time across volumes."""
    first = None
    spans = {}
    used = frames = 0
    with header.open(encoding="utf-8-sig") as lines:
        for local, line in enumerate(lines):
            row = json.loads(line, object_pairs_hook=_object)
            if (not _matches(row, scene) or not _integer(row.get("frame")) or row["frame"] != local
                    or ("run_id" in row and (not binding or "global_frame" not in row))
                    or ("global_frame" in row and (not _integer(row["global_frame"])
                                                   or row["global_frame"] != total + local))
                    or not advance_replay_clock(row, clock, legacy="run_id" not in row)
                    or not _integer(row.get("count")) or row["count"] > min(scene["organ_count"], 1_000_000)
                    or not _integer(row.get("offset_bytes")) or row["offset_bytes"] % RECORD_BYTES
                    or "captures" in row or "protocol_version" in row):
                raise ValueError(f"Incompatible replay at {header.name} frame {local}")
            identity = IDENTITY + FLIGHT_FIELDS if "run_id" in row else IDENTITY
            if binding and (row.get("run_id") != binding.get("run_id")
                            or any(row.get(k) != binding[k] for k in identity if k in binding)):
                raise ValueError(f"Wrong recording at {header.name} frame {local}")
            if not total and not local:
                # Legacy rows may omit optional metadata. Bind all later rows to
                # the first one, even when the summary omits the camera list.
                binding = {k: row.get(k) for k in identity}
            offset, count = row["offset_bytes"], row["count"]
            # A new drive appends a contiguous span. Later exposures may refer
            # to the exact same span without consuming any additional bytes.
            if offset > used or offset + RECORD_BYTES * count > size:
                raise ValueError(f"Out-of-range sparse span at {header.name} frame {local}")
            if count:
                if offset == used:
                    spans[offset] = count
                    used += RECORD_BYTES * count
                elif spans.get(offset) != count:
                    raise ValueError(f"Overlapping sparse spans at {header.name} frame {local}")
            if first is None:
                first = row["t"]
            frames += 1
    if not frames or used != size:
        raise ValueError(f"Empty replay or unexpected payload length for {header.name}")
    return {
        "stem": header.stem, "frames": frames, "global_start": total,
        "start_t": first, "end_t": clock["t"], "bin_bytes": size,
    }, binding


def _replay(folder, scene, include):
    key = folder.name
    prefix = f"fields/{key}/"
    report = None
    expected = {"replay.jsonl", "replay.bin"}
    if os.path.lexists(folder / "summary.json"):
        report = _document(include(prefix + "summary.json"))
        expected = _check_summary(report, scene, key)
    # A stray later volume must not turn a missing summary into a successful,
    # silently truncated legacy replay. Only inspect filenames in this field.
    pairs = {p.name for p in folder.iterdir()
             if re.fullmatch(r"replay(?:-[0-9]+)?\.(?:bin|jsonl)", p.name, re.IGNORECASE)}
    if not pairs and report is None and key in ("fuyang", "jiande"):
        return dict(states=0, volumes=[])
    if pairs != expected:
        raise ValueError(f"{key} missing or undeclared replay volume")
    count = len(report["volumes"]) if report else 1
    hashes = report["sha256"] if report else {}
    binding = report
    volumes = []
    clock = {}
    if report and "origin_source_ns" in report:
        clock["origin_source_ns"] = report["origin_source_ns"]
    total = 0
    for number in range(1, count + 1):
        stem = _stem(number)
        header = include(prefix + stem + ".jsonl", hashes.get(stem + ".jsonl"))
        payload = include(prefix + stem + ".bin", hashes.get(stem + ".bin"))
        volume, binding = _volume(header, payload.stat().st_size, scene, binding, total, clock)
        if report and any(report["volumes"][number - 1][k] != v for k, v in volume.items()):
            raise ValueError(f"{key} frame count, time range or byte count differs for {stem}")
        volumes.append(volume)
        total += volume["frames"]
    if "run_id" not in binding:
        print(f"{key}: legacy replay without run_id, verify the original recording separately", file=sys.stderr)
    return dict(states=total, start=volumes[0]["start_t"], end=clock["t"], session=binding["session_id"],
                rig_hash=binding["rig_hash"], volumes=volumes,
                **{k: binding[k] for k in ("run_id", "plan_hash") if binding.get(k)})


def _templates(source, include):
    """Accept only listed files. A Windows presentation may differ from its L1 source."""
    fields, seen = {}, set()
    for entry in l1.layout_catalog():
        if entry.publish is None:
            continue
        name = f"layouts/{entry.publish}.json"
        # A checked-in template need not be copied into the Windows build inputs.
        # If a local copy is supplied, do not silently replace a stale revision.
        template = None if os.path.lexists(source / name) else entry.path
        layout = l1.load_layout(_document(include(name, template=template)))
        identity = layout["layout_id"], layout["revision"]
        hashes = l1.layout_digests(layout)
        if identity in seen:
            raise ValueError(f"{name} duplicate layout revision {identity}")
        if entry.path and not template and hashes["layout_hash"] != l1.layout_hash(l1.load_layout(entry.path)):
            raise ValueError(f"{name} does not match the project template {entry.path.name}: {identity}")
        seen.add(identity)
        layout.pop("presentation", None)
        for key in entry.fields:
            fields[key] = layout, hashes
    return fields


def _collect(source, output):
    files = {}
    fields = {}

    def include(relative, digest=None, *, template=None):
        src = template if template else source / relative
        root = l1.LAYOUTS if template else source
        if not src.is_relative_to(root) or src.resolve(strict=True) != src or not src.is_file():
            raise ValueError(f"Not a regular project data file: {relative}")
        if src.name.startswith("replay") and src.stat().st_size > MAX_INT:
            raise ValueError(f"File too large for a UE replay volume: {relative}")
        target = output / relative
        target.parent.mkdir(exist_ok=True, parents=True)
        with src.open("rb") as inp, target.open("xb") as out:
            shutil.copyfileobj(inp, out, length=2**20)
        with target.open("rb") as inp:
            files[relative] = dict(bytes=target.stat().st_size, sha256=hashlib.file_digest(inp, "sha256").hexdigest())
        if digest is not None and files[relative]["sha256"] != digest:
            raise ValueError(f"SHA-256 mismatch for {relative}")
        return target

    if _document(include("site/scene.json")).get("library") != "site-art-v1":
        raise ValueError("Rebuild the site-art-v1 library")
    for name in ("geometry.bin", "marks.bin", "slab-fine.png", "slab-relief.png"):
        include(f"site/{name}")
    rigs = {}
    for key in RIGS:
        name = f"rigs/{key}/camera_rig.json"
        rig = _document(include(name))
        rigs[key] = load_rig(CAMERAS / key / "camera_rig.json")["rig_hash"]
        if not {"profiles", "mounts", "instances"} <= rig.keys() or load_rig(rig)["rig_hash"] != rigs[key]:
            raise ValueError(f"Incompatible assembly {key}, regenerate with camera_rig --save")
    for key, (layout, hashes) in _templates(source, include).items():
        prefix = f"fields/{key}/"
        # The original set shipped the clean three-aisle layout as three-04
        # only. When both recordings are available, preserve both identities.
        if key == "three-clean" and not os.path.lexists(source / prefix):
            continue
        expected = l1.load_layout(_document(include(prefix + "layout.json")))
        expected.pop("presentation", None)
        scene = _document(include(prefix + "scene.json"))
        if (layout != expected or not _integer(scene.get("revision")) or not _integer(scene.get("organ_count"))
                or scene.get("layout_hash") != hashes["layout_hash"]
                or any(scene[k] != v for k, v in hashes.items() if k in scene)
                or any(scene.get(k) != layout[k] for k in ("farm", "layout_id", "revision", "generator_version"))):
            raise ValueError(f"{key} layout does not match its field")
        if "mesh_version" in scene or "hall_hash" in scene:
            world = world_from_layout(layout, mesh_version=scene.get("mesh_version", 1))
            bind_geometry(world_geometry(world), scene)
        missing = sorted({"binding_hash", "hall_hash", "organ_hash"} - scene.keys())
        if missing:
            print(f"{key}: legacy field, cannot verify {', '.join(missing)}", file=sys.stderr)
        organs = include(prefix + "organs.bin", scene.get("organ_hash"))
        if scene.get("organ_stride", 44) != 44 or organs.stat().st_size != scene["organ_count"] * 44:
            raise ValueError(f"{key} missing or incomplete organs")
        summary = fields[key] = {k: scene[k] for k in ("layout_id", "revision", "layout_hash", "organ_count")}
        summary.update({k: scene[k] for k in ("mesh_version", "hall_hash", "binding_hash", "organ_hash") if k in scene})
        summary.update(_replay(source / prefix, scene, include))
    with (output / "site-manifest.json").open("x", encoding="utf-8") as out:
        json.dump({"schema_version": 1, "fields": fields, "rigs": rigs, "files": files}, out, indent=2)
        out.write("\n")
    return len(files), sum(f["states"] for f in fields.values())


def stage(data: Path, root: Path) -> None:
    """Publish only validated site files alongside the launcher's existing sample."""
    source = data.resolve(strict=True)
    output = root.resolve() / "data"
    publish = ("site", "rigs", "layouts", "fields", "site-manifest.json")
    if output.resolve() != output or any(os.path.lexists(output / name) for name in publish):
        raise FileExistsError("Site archive must be a fresh staging directory")
    output.mkdir(parents=True, exist_ok=True)
    # TemporaryDirectory can restrict its descendants to the elevated builder on Windows.
    # A regular directory inherits the destination ACL, which survives the final rename.
    staging = output / f".site-{uuid4().hex}"
    staging.mkdir()
    try:
        files, states = _collect(source, staging)
        if not all((staging / name).exists() for name in publish):
            raise ValueError("Incomplete site archive, check the layout catalog")
        for name in publish:
            (staging / name).rename(output / name)
    finally:
        shutil.rmtree(staging)
    print(f"Archived {files} site files including {states} recorded states")


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("data", type=Path)
    args.add_argument("root", type=Path)
    stage(**vars(args.parse_args()))
