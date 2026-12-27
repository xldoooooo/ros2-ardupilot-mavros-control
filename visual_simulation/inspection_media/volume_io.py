"""Read a single recorded frame without extracting or scanning a whole USTAR volume."""

import hashlib
import os
import tarfile
from pathlib import Path

from .originals import _BLOCK, _CHUNK, _DIGEST, _NAME, _path, _read, _require


def volume_location(row):
    """A partial volume reference must never fall back to a loose copy."""
    if "volume" not in row and "jpeg_offset" not in row:
        return None
    volume, offset, size = row.get("volume"), row.get("jpeg_offset"), row.get("jpeg_bytes")
    name, camera, digest = row.get("path"), row.get("camera_id"), row.get("sha256")
    _require(isinstance(volume, str) and _NAME.fullmatch(volume)
             and type(offset) is int and offset >= _BLOCK and offset % _BLOCK == 0
             and type(size) is int and 0 < size <= 64 * _CHUNK
             and row.get("retention", "full") == "full", f"原片分卷定位无效 {name}")
    # The navigation camera can have a custom ID. Other cameras have their own directory.
    _require(isinstance(name, str) and isinstance(digest, str) and _DIGEST.fullmatch(digest)
             and name == _path(camera, row.get("seq"), camera if name.startswith("frames/") else None),
             f"分卷原片路径或摘要无效 {name}")
    return volume, offset, size


def check_volume_frame(record, row, *, read=False):
    """Check the indexed USTAR header. Only a full read can verify the JPEG digest."""
    volume, offset, size = volume_location(row)
    name = row["path"]
    with _read(Path(record) / volume) as stream:
        info = os.fstat(stream.fileno())
        _require(info.st_nlink == 1 and offset + size <= info.st_size, f"分卷链接或原片越界 {name}")
        stream.seek(offset - _BLOCK)
        header = stream.read(_BLOCK)
        _require(header[257:265] == tarfile.POSIX_MAGIC, f"分卷 USTAR 文件头无效 {name}")
        try:
            member = tarfile.TarInfo.frombuf(header, "utf-8", "strict")
        except tarfile.HeaderError as exc:
            raise ValueError(f"分卷 USTAR 文件头无效 {name}") from exc
        _require(member.type in (tarfile.REGTYPE, tarfile.AREGTYPE) and not member.linkname
                 and member.name == name and member.size == size, f"分卷原片成员不符 {name}")
        if not read:
            return
        data = stream.read(size)
    _require(len(data) == size and data.startswith(b"\xff\xd8") and data.endswith(b"\xff\xd9")
             and hashlib.sha256(data).hexdigest() == row["sha256"], f"分卷原片摘要不符 {name}")
    return data


def read_jpeg(record, row):
    """Read the recorded source, including legacy loose images and single captures."""
    if "volume" in row or "jpeg_offset" in row:
        return check_volume_frame(record, row, read=True)
    name = row["path"]
    path = Path(name)
    _require(not path.anchor and ".." not in path.parts and path.as_posix() == name
             and ":" not in name and "\\" not in name, f"原片路径异常 {name}")
    with _read(Path(record) / path) as stream:
        return stream.read()


def local_proof(record, manifest, originals=None):
    """Verify inline volumes once for all offline consumers, including indexed pixel offsets."""
    if originals is not None or manifest["experiment"].get("rig_archive") != "tar":
        return originals

    from concurrent.futures import ThreadPoolExecutor

    from ..review_inputs import current, file_identity
    from . import originals as raw
    from .volume_report import _Inspection

    root = Path(record).absolute()
    shared = current(root)
    cfg = manifest["experiment"]
    _require(cfg.get("rig_retention", "full") == "full" and manifest.get("status") != "running"
             and manifest.get("finished_ns") and root.resolve() == root, "本地验卷需要已结束的全量原片航次")
    cameras = cfg["camera_rig"]["resolved"]
    (nav,) = (c["camera_id"] for c in cameras if c["role"] == "navigation")
    shapes = {c["camera_id"]: [c["height"], c["width"]] for c in cameras}
    scene = manifest["scene"]
    identity = dict(run_id=manifest["run_id"], session_id=manifest["rig_pipeline"]["session_id"],
                    rig_hash=manifest["rig_hash"], layout_hash=scene.get("layout_hash"),
                    plan_hash=scene.get("inspection_plan", {}).get("plan_hash"))
    positions = {}

    def visit(row, item):
        location = volume_location(row)
        if not item and not location:
            return  # Loose pre-roll, post-roll or a dropped frame.
        _require(item and location and item.archive == location[0]
                 and [row["height"], row["width"]] == shapes[item.camera_id], "分卷与曝光位置或尺寸不符")
        positions.setdefault(item.archive, {})[item.path] = location[1:]

    catalog = raw.load_archive(root, visit=visit)

    def scan(part):
        # Use the receiver's strict member parser and per-image checks. The embedded
        # index is authenticated before pixels, just as it is on a separate archive host.
        path = root / part["name"]
        if shared:
            shared.guard(path)
        local = raw.ArchiveIndex([part], {}, catalog.rig_hash, catalog.exposures_sha256, catalog.layout_hash)
        inspection = _Inspection(dict(identity=identity, navigation=nav, shapes=shapes))
        expected = positions[part["name"]]
        with _read(path) as stream:
            stamp = file_identity(os.fstat(stream.fileno()))
            offsets = raw._scan(stream, part, local, expected, inspection=inspection)
            _require(stamp == file_identity(os.fstat(stream.fileno())) == file_identity(path.stat()),
                     f"核验期间原片分卷变更 {path.name}")
        _require(offsets == expected, f"原片分卷偏移或字节数不符 {path.name}")
        return {name: size for name, (_, size) in offsets.items()}

    sizes = {}
    with ThreadPoolExecutor(max_workers=min(len(catalog.archives), os.cpu_count() or 1)) as pool:
        for checked in pool.map(scan, catalog.archives):
            sizes.update(checked)
    proof = object.__new__(raw.VerifiedOriginals)
    proof._bind(root, catalog, sizes)
    return proof
