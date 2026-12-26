"""Stage the allowlisted, portable exhibition data on the build machine."""

import argparse
import hashlib
import json
import os
import re
import shutil
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

LAYOUTS = ("fuyang", "jiande", "two", "three-clean", "three-occluded", "lettuce", "tomato")
FIELDS = ("fuyang", "jiande", "two", "three-04", "three-clean", "three-occluded")
RIGS = ("01", "03", "04", "04-fixed")
MAX_INT = (1 << 31) - 1  # UE's TArray and binary offsets are signed 32-bit.
RECORD_BYTES = 20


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
    return (isinstance(row, dict) and row.get("scene", "fuyang") == scene["farm"]
            and row.get("layout_id") == scene["layout_id"] and row.get("layout_hash") == scene["layout_hash"]
            and _integer(row.get("layout_revision")) and row["layout_revision"] == scene["revision"]
            and all(isinstance(row.get(k), str) and row[k] for k in ("session_id", "rig_hash")))


def _stem(number):
    # Generate the exporter's names locally. Never join a path supplied by JSON.
    return "replay" if number == 1 else f"replay-{number:03d}"


def _check_summary(report, scene, key):
    volumes = report.get("volumes")
    if (not _integer(report.get("schema_version")) or report["schema_version"] != 1
            or not _integer(report.get("state_count")) or not report["state_count"]
            or not isinstance(volumes, list) or not volumes or not _matches(report, scene)
            or report.get("scene") != scene["farm"]
            or report.get("generator_version", scene["generator_version"]) != scene["generator_version"]):
        raise ValueError(f"{key} incompatible replay summary")
    # Unchanged planting layouts can be exported against different hall geometry.
    mesh = scene.get("mesh_version", 1)
    if "mesh_version" in report and (
            not _integer(mesh) or not mesh or not _integer(report["mesh_version"]) or report["mesh_version"] != mesh):
        raise ValueError(f"{key} incompatible mesh version")
    if "hall_hash" in report and (
            not isinstance(report["hall_hash"], str) or not re.fullmatch("[0-9a-f]{64}", report["hall_hash"])
            or report["hall_hash"] != scene.get("hall_hash")):
        raise ValueError(f"{key} incompatible hall hash")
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


def _volume(header, size, scene, binding, total, previous):
    """Check a complete local index, retaining the session and time across volumes."""
    first = None
    spans = {}
    used = frames = 0
    with header.open(encoding="utf-8-sig") as lines:
        for local, line in enumerate(lines):
            row = json.loads(line, object_pairs_hook=_object)
            if (not _matches(row, scene) or not _integer(row.get("frame")) or row["frame"] != local
                    or ("global_frame" in row and (not _integer(row["global_frame"])
                                                   or row["global_frame"] != total + local))
                    or not _time(row.get("t")) or row["t"] < previous
                    or not _integer(row.get("count")) or row["count"] > min(scene["organ_count"], 1_000_000)
                    or not _integer(row.get("offset_bytes")) or row["offset_bytes"] % RECORD_BYTES
                    or "captures" in row or "protocol_version" in row):
                raise ValueError(f"Incompatible replay at {header.name} frame {local}")
            identity = ("scene", "session_id", "rig_hash", "source", "camera_ids")
            if binding and any(row.get(k) != binding[k] for k in identity if k in binding):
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
            previous = row["t"]
            frames += 1
    if not frames or used != size:
        raise ValueError(f"Empty replay or unexpected payload length for {header.name}")
    return dict(stem=header.stem, frames=frames, global_start=total, start_t=first, end_t=previous,
                bin_bytes=size), binding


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
    previous = -float("inf")
    total = 0
    for number in range(1, count + 1):
        stem = _stem(number)
        header = include(prefix + stem + ".jsonl", hashes.get(stem + ".jsonl"))
        payload = include(prefix + stem + ".bin", hashes.get(stem + ".bin"))
        volume, binding = _volume(header, payload.stat().st_size, scene, binding, total, previous)
        if report and any(report["volumes"][number - 1][k] != v for k, v in volume.items()):
            raise ValueError(f"{key} frame count, time range or byte count differs for {stem}")
        volumes.append(volume)
        total += volume["frames"]
        previous = volume["end_t"]
    return dict(states=total, start=volumes[0]["start_t"], end=previous, session=binding["session_id"],
                rig_hash=binding["rig_hash"], volumes=volumes)


def _collect(source, output):
    files = {}
    fields = {}

    def include(relative, digest=None):
        src = source / relative
        if not src.is_relative_to(source) or src.resolve(strict=True) != src or not src.is_file():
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
    for key in RIGS:
        name = f"rigs/{key}/camera_rig.json"
        if _document(include(name)).get("aircraft_id") != key[:2]:
            raise ValueError(f"Wrong aircraft for {key}")
    for key in LAYOUTS:
        include(f"layouts/{key}.json")
    for key in FIELDS:
        prefix = f"fields/{key}/"
        # The original set shipped the clean three-aisle layout as three-04
        # only. When both recordings are available, preserve both identities.
        if key == "three-clean" and not os.path.lexists(source / prefix):
            continue
        template = "three-clean" if key == "three-04" else key
        layout = _document(output / f"layouts/{template}.json")
        expected = _document(include(prefix + "layout.json"))
        for doc in (layout, expected):
            doc.pop("presentation", None)
        scene = _document(include(prefix + "scene.json"))
        if (layout != expected or not _integer(scene.get("revision")) or not _integer(layout.get("revision"))
                or not _integer(expected.get("revision")) or not _integer(scene.get("organ_count"))
                or not isinstance(scene.get("layout_hash"), str) or len(scene["layout_hash"]) != 64
                or scene.get("farm") not in ("fuyang", "jiande")
                or (key in ("fuyang", "jiande") and scene["farm"] != key)
                or any(k not in layout or scene.get(k) != layout[k]
                       for k in ("farm", "layout_id", "revision", "generator_version"))):
            raise ValueError(f"{key} layout does not match its field")
        organs = include(prefix + "organs.bin", scene.get("organ_hash"))
        if scene.get("organ_stride", 44) != 44 or organs.stat().st_size != scene["organ_count"] * 44:
            raise ValueError(f"{key} missing or incomplete organs")
        summary = fields[key] = {k: scene[k] for k in ("layout_id", "revision", "layout_hash", "organ_count")}
        summary.update({k: scene[k] for k in ("mesh_version", "hall_hash") if k in scene})
        summary.update(_replay(source / prefix, scene, include))
    with (output / "site-manifest.json").open("x", encoding="utf-8") as out:
        json.dump(dict(schema_version=1, fields=fields, files=files), out, indent=2)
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
    with TemporaryDirectory(dir=output, prefix=".site-") as tmp:
        staging = Path(tmp)
        files, states = _collect(source, staging)
        for name in publish:
            (staging / name).rename(output / name)
    print(f"Archived {files} site files including {states} recorded states")


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("data", type=Path)
    args.add_argument("root", type=Path)
    stage(**vars(args.parse_args()))
