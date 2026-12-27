"""Verify and selectively restore synthetic JPEG archives.

Only a recording's own exposure log and digest-checked catalog authorize paths.
No TAR member is passed to an extraction API or used as a filesystem destination.
"""

import argparse
import errno
import hashlib
import json
import os
import re
import stat
import tarfile
from collections.abc import Mapping, Sequence
from contextlib import ExitStack, contextmanager
from dataclasses import dataclass, field, replace
from pathlib import Path
from types import MappingProxyType

_BLOCK = tarfile.BLOCKSIZE
_CHUNK = 1024 * 1024  # Bound streaming reads, including of a malformed TAR body.
_DIGEST = re.compile(r"[a-f0-9]{64}")
_CAMERA = re.compile(r"[A-Za-z0-9_][A-Za-z0-9_-]*")
_NAME = re.compile(r"b-images-[A-Za-z0-9_-]+\.tar")
# Only descriptor-relative operations can safely create missing originals.
_PINNED = (os.open in os.supports_dir_fd and hasattr(os, "O_DIRECTORY")
           and hasattr(os, "O_NOFOLLOW") and hasattr(os, "O_NONBLOCK"))


@dataclass(frozen=True, slots=True)
class Original:
    """Identity of a single JPEG in the original recording's coordinate system."""

    path: str
    sha256: str
    camera_id: str
    seq: int
    archive: str


@dataclass(frozen=True, slots=True)
class ArchiveIndex:
    """Validated local catalog. No archive needs to be mounted to read this."""

    archives: Sequence[Mapping]
    files: Mapping[str, Original]
    rig_hash: str
    exposures_sha256: str
    layout_hash: str | None


def _require(ok, reason):
    if not ok:
        raise ValueError(reason)


@contextmanager
def _directory(path, *, create=False):
    """Pin each directory component without following links, including the record root."""
    path = Path(os.path.abspath(path))
    flags = os.O_DIRECTORY | os.O_RDONLY | os.O_NOFOLLOW
    with ExitStack() as stack:
        fd = None
        for part in path.parts:
            try:
                fd = os.open(part, flags, dir_fd=fd)
            except FileNotFoundError:
                if not create:
                    raise
                os.mkdir(part, mode=0o700, dir_fd=fd)
                fd = os.open(part, flags, dir_fd=fd)
            stack.callback(os.close, fd)
        yield fd


def _local_read(path):
    """Read a trusted local export without dir_fd. Never use this check for writes."""
    _require(".." not in path.parts, f"原片路径异常 {path}")
    path = path.absolute()
    if os.name == "nt":
        reserved = getattr(os.path, "isreserved", lambda name: Path(name).is_reserved())
        _require(re.fullmatch(r"[A-Za-z]:", path.drive) and all(
            ":" not in part and not part.endswith((" ", ".")) and not reserved(part)
            for part in path.parts[1:]), f"仅支持本地普通路径 {path}")

    def identities():
        result = []
        for part in (*reversed(path.parents), path):
            try:
                info = part.lstat()
            except FileNotFoundError:
                result.append(None)
                break
            valid = stat.S_ISREG if part == path else stat.S_ISDIR
            _require(valid(info.st_mode) and info.st_ino
                     and not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT,
                     f"不支持链接、重解析点或特殊文件 {part}")
            result.append((info.st_dev, info.st_ino))
        return result

    # Only a consistently absent entry may fall back to a verified archive.
    before = identities()
    changed = f"打开期间路径发生变化 {path}"
    if before[-1] is None:
        _require(identities() == before, changed)
        raise FileNotFoundError(errno.ENOENT, os.strerror(errno.ENOENT), path)
    try:
        stream = path.open("rb")
    except FileNotFoundError as exc:
        raise ValueError(changed) from exc
    try:
        actual = os.fstat(stream.fileno())
        _require(stat.S_ISREG(actual.st_mode) and (actual.st_dev, actual.st_ino) == before[-1]
                 and identities() == before, changed)
        return stream
    except BaseException:
        stream.close()
        raise


def _read(path):
    if not _PINNED:
        return _local_read(path)
    with _directory(path.parent) as parent:
        fd = os.open(path.name, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK, dir_fd=parent)
    if not stat.S_ISREG(os.fstat(fd).st_mode):
        os.close(fd)
        raise ValueError(f"仅支持普通文件 {path}")
    return os.fdopen(fd, "rb")


def _object(pairs):
    item = dict(pairs)
    _require(len(item) == len(pairs), "JSON 含重复字段")
    return item


def _json(data):
    value = json.loads(data.decode("utf-8"), object_pairs_hook=_object)
    _require(isinstance(value, dict), "需要 JSON 对象")
    return value


def _document(path, digest=None):
    with _read(path) as stream:
        data = stream.read()
    if digest is not None:
        _require(hashlib.sha256(data).hexdigest() == digest, f"索引摘要不符 {path.name}")
    return _json(data)


def _path(camera, seq, navigation):
    _require(isinstance(camera, str) and _CAMERA.fullmatch(camera)
             and type(seq) is int and 0 <= seq < 9_999_999, "相机 ID 或曝光序号无效")
    folder = "frames" if camera == navigation else f"rig_frames/{camera}"
    return f"{folder}/{seq+1:07d}.jpeg"


def _part_name(part, names):
    """Validate the shared delivery descriptor before opening its index or volume."""
    name = part["name"]
    _require(_NAME.fullmatch(name) and name not in names and part["index"] == name[:-4] + ".json",
             f"归档包名、索引名无效或重复 {name}")
    names.add(name)
    _require(all(type(part[k]) is int and part[k] > 0 for k in ("bytes", "count"))
             and all(_DIGEST.fullmatch(part[k]) for k in ("sha256", "index_sha256")), f"归档摘要无效 {name}")


def _add_part(record, part, navigation, files, names):
    """Check one digest-bound sidecar against its declared camera ranges."""
    _part_name(part, names)
    _add_index(_document(record / part["index"], part["index_sha256"]), part, navigation, files)


def _add_index(index, part, navigation, files):
    """One index format for local sidecars and their exact copies inside the USTAR."""
    name = part["name"]
    _require(type(index["version"]) is int and index["version"] == 1 and isinstance(index["files"], list)
             and len(index["files"]) == part["count"], f"索引版本或数量不符 {name}")
    first, last = {}, {}
    for row in index["files"]:
        camera, seq = row["camera_id"], row["seq"]
        path = _path(camera, seq, navigation)
        _require(row["path"] == path and path not in files and _DIGEST.fullmatch(row["sha256"]),
                 f"重复或无效原片路径、摘要 {path}")
        files[path] = Original(path, row["sha256"], camera, seq, name)
        first[camera] = min(first.get(camera, seq), seq)
        last[camera] = max(last.get(camera, seq), seq)
    _require(part["first"] == first and part["last"] == last
             and all(type(seq) is int for key in ("first", "last") for seq in part[key].values()),
             f"归档起止序号不符 {name}")


def _prefix(document):
    """A sealed part may bind a complete log prefix instead of the final exposure log."""
    if "exposures_prefix_bytes" not in document and "exposures_prefix_sha256" not in document:
        return None
    size, digest = document.get("exposures_prefix_bytes"), document.get("exposures_prefix_sha256")
    _require(type(size) is int and size > 0 and isinstance(digest, str) and _DIGEST.fullmatch(digest)
             and "exposures_sha256" not in document, "曝光日志前缀长度、摘要或绑定方式无效")
    return size, digest


def _exposures(record, catalog, files, navigation, session, visit=None, shared=None):
    """Make one streaming pass over the actual session log, including unarchived rows."""
    limits, checkpoints = {}, {}
    for part in catalog["archives"]:
        if prefix := _prefix(part):
            size, expected = prefix
            limits[part["name"]] = size
            _require(checkpoints.setdefault(size, expected) == expected, "相同长度的曝光日志前缀摘要冲突")
    pending = set(files)
    digest = hashlib.sha256()
    offset = 0
    log = record.absolute() / "exposures.jsonl"
    entries = []
    if shared:
        shared.guard(log)
    with _read(log) as stream:
        for line in stream:
            digest.update(line)
            offset += len(line)
            if offset in checkpoints:
                _require(line.endswith(b"\n") and digest.hexdigest() == checkpoints.pop(offset),
                         f"曝光日志前缀未换行或摘要不符 {offset}")
            row = _json(line)
            if shared:
                _require(line.endswith(b"\n"), "曝光日志行不完整")
                entries.append((offset - len(line), row))
            path = _path(row["camera_id"], row["seq"], navigation)
            if visit is not None:
                _require(line.endswith(b"\n"), "曝光日志行不完整")
                visit(row, files.get(path))
            if path not in files and row.get("path") not in files:
                continue
            _require(path in pending and row["status"] == "ok" and row["path"] == path
                     and row["session_id"] == session and row["rig_hash"] == catalog["rig_hash"]
                     and row["sha256"] == files[path].sha256, f"曝光重复或归档身份不符 {path}")
            _require(offset <= limits.get(files[path].archive, offset), f"原片超出所属分卷的曝光日志前缀 {path}")
            pending.remove(path)
    _require(not checkpoints, "曝光日志前缀未落在完整行尾")
    _require(digest.hexdigest() == catalog["exposures_sha256"], "曝光日志摘要不符")
    _require(not pending, f"缺少 {len(pending)} 条归档曝光")
    if shared:
        shared.guard(log)
        shared.indexes[log] = entries
        shared.digests[log] = digest.hexdigest()


def load_archive(record: Path, *, visit=None) -> ArchiveIndex:
    """Verify the entire catalog against a local SITL record without reading any TARs."""
    from ..review_inputs import current

    record = Path(record)
    shared = current(record)
    if shared:
        shared.guard(shared.root / "original-archive.json")
        if visit is None and shared.catalog is not None:
            shared.guard(shared.root / "exposures.jsonl")
            for part in shared.catalog.archives:
                shared.guard(shared.root / part["index"])
            return shared.catalog
    try:
        manifest = _document(record / "manifest.json")
        catalog = _document(record / "original-archive.json")
        rig_hash = catalog["rig_hash"]
        session = manifest["rig_pipeline"]["session_id"]
        _require(type(catalog["version"]) is int and catalog["version"] == 1
                 and catalog["scope"] == "synthetic-jpeg" and manifest["mode"] == "sitl"
                 and _DIGEST.fullmatch(rig_hash) and rig_hash == manifest["rig_hash"]
                 and isinstance(session, str) and session, "仅支持同一装配和会话的 SITL 原片归档")
        rig = manifest.get("experiment", {}).get("camera_rig") or {}
        resolved = rig.get("resolved", []) if isinstance(rig, dict) else []
        navigation = next((c["camera_id"] for c in resolved if c["role"] == "navigation"), "down")
        files, names = {}, set()
        archives = catalog["archives"]
        _require(isinstance(archives, list) and archives, "归档清单为空")
        for part in archives:
            if shared and _NAME.fullmatch(part["name"]):
                shared.guard(shared.root / (part["name"][:-4] + ".json"))
            _add_part(record, part, navigation, files, names)
        _exposures(record, catalog, files, navigation, session, visit, shared)
        index = ArchiveIndex(archives, files, rig_hash, catalog["exposures_sha256"],
                             manifest.get("scene", {}).get("layout_hash"))
        if shared:
            shared.catalog = index
        return index
    except (KeyError, TypeError, AttributeError, RecursionError) as exc:
        raise ValueError(f"归档索引字段无效 {exc}") from exc


def _scan(stream, part, catalog, selected, *, inspection=None):
    """Read plain USTAR blocks only. Reject aliases, extensions and concatenated archives."""
    total = hashlib.sha256()
    expected = {p for p, item in catalog.files.items() if item.archive == part["name"]}
    expected.update(("handoff.json", part["index"]))
    offsets = {}

    def take(size):
        chunk = stream.read(size)
        _require(len(chunk) == size, "TAR 意外截断")
        total.update(chunk)
        return chunk

    length = os.fstat(stream.fileno()).st_size
    _require(length == part["bytes"] and length % _BLOCK == 0, "TAR 长度不符")
    while True:
        header = take(_BLOCK)
        if header == bytes(_BLOCK):
            _require(take(_BLOCK) == bytes(_BLOCK), "TAR 结束块无效")
            while stream.tell() < length:
                _require(not take(min(_CHUNK, length - stream.tell())).strip(b"\0"), "TAR 存在额外内容")
            break
        _require(header[257:265] == tarfile.POSIX_MAGIC, "仅支持未压缩 USTAR")
        member = tarfile.TarInfo.frombuf(header, "utf-8", "strict")
        name, size = member.name, member.size
        _require(member.type in (tarfile.REGTYPE, tarfile.AREGTYPE) and not member.linkname
                 and 0 < size <= length - stream.tell() and name in expected,
                 f"TAR 成员重复、未登记或不是普通文件 {name}")
        expected.remove(name)
        if name == "handoff.json":
            _require(size <= _CHUNK, "归档交接说明超出文本范围")
            note = _json(take(size))
            prefix = _prefix(part)
            _require(note.get("rig_hash") == catalog.rig_hash and note.get("index_sha256") == part["index_sha256"]
                     and _prefix(note) == prefix
                     and (prefix is not None or note.get("exposures_sha256") == catalog.exposures_sha256)
                     and "layout_hash" in note
                     and (catalog.layout_hash is None or note["layout_hash"] == catalog.layout_hash),
                     "归档交接说明与记录不符")
            if inspection is not None:
                inspection.check_note(note)
        elif inspection is not None and name == part["index"]:
            # The receiver has only the small flight descriptor. Trust the embedded
            # index only after matching its exact bytes to the sender's digest.
            _require(size <= 16 * _CHUNK, "远端分卷内索引过大")
            data = take(size)
            _require(hashlib.sha256(data).hexdigest() == part["index_sha256"], "TAR 内索引副本摘要不符")
            _add_index(_json(data), part, inspection.navigation, catalog.files)
            expected.update(catalog.files)
        else:
            if name in selected:
                offsets[name] = (stream.tell(), size)
            digest = hashlib.sha256()
            if inspection is not None:
                _require(size <= 64 * _CHUNK, f"分卷 JPEG 过大 {name}")
                jpeg = bytearray()
            left, start, end = size, b"", b""
            while left:
                chunk = take(min(_CHUNK, left))
                digest.update(chunk)
                if inspection is not None:
                    jpeg.extend(chunk)
                start = start or chunk[:2]
                end = end[-1:] + chunk[-2:]
                left -= len(chunk)
            if name == part["index"]:
                _require(digest.hexdigest() == part["index_sha256"], "TAR 内索引副本摘要不符")
            else:
                _require(start == b"\xff\xd8" and end.endswith(b"\xff\xd9")
                         and digest.hexdigest() == catalog.files[name].sha256, f"TAR 原片摘要不符 {name}")
                if inspection is not None:
                    inspection.image(catalog.files[name], jpeg)
        _require(not take(-size % _BLOCK).strip(b"\0"), "TAR 填充区无效")
    _require(not expected, f"TAR 缺少 {len(expected)} 个成员")
    _require(total.hexdigest() == part["sha256"], "TAR 整包摘要不符")
    return offsets


def _freeze(value):
    """Freeze the small JSON descriptors, including per-camera sequence ranges."""
    if isinstance(value, dict):
        return MappingProxyType({key: _freeze(item) for key, item in value.items()})
    if isinstance(value, list):
        return tuple(map(_freeze, value))
    return value


@dataclass(frozen=True, slots=True, init=False)
class VerifiedOriginals:
    """Evidence from a complete, ordered local pass or its pinned receiver transcript."""

    record: Path
    catalog: ArchiveIndex
    _sizes: Mapping[str, int]
    _local: Mapping = field(compare=False, repr=False)  # Optional per-host decode cache.

    def __init__(self, record, volumes):
        catalog = load_archive(record)
        root = Path(record).resolve()
        sizes = {}
        if isinstance(volumes, (str, Path)):
            folder = Path(volumes)
            volumes = (folder / part["name"] for part in catalog.archives)
        for part, volume in zip(catalog.archives, volumes, strict=True):
            path = Path(volume)
            _require(path.name == part["name"], f"分卷名称或顺序不符，预期 {part['name']}")
            # The caller may unmount this volume as soon as its iterator resumes.
            with _read(path) as stream:
                offsets = _scan(stream, part, catalog, catalog.files)
            sizes.update((name, size) for name, (_, size) in offsets.items())
        self._bind(root, catalog, sizes)

    def _bind(self, root, catalog, sizes, local=None):
        _require(sizes.keys() == catalog.files.keys(), "实测原片与分卷清单不符")
        frozen = replace(catalog, archives=_freeze(catalog.archives), files=MappingProxyType(dict(catalog.files)))
        object.__setattr__(self, "record", root)
        object.__setattr__(self, "catalog", frozen)
        object.__setattr__(self, "_sizes", MappingProxyType(sizes))
        object.__setattr__(self, "_local", MappingProxyType(local or {}))

    def has_local(self, record, row):
        """A prior decode covers only the same bytes, file identity and camera dimensions."""
        if (proof := self._local.get(row["path"])) is None or "width" not in row or "height" not in row:
            return False
        check_record(record, self)
        with _read(Path(record) / row["path"]) as stream:
            _require(_local_id(stream, row) == proof, f"本机原片或曝光已变更 {row['path']}")
            if os.name == "nt":
                _require(hashlib.file_digest(stream, "sha256").hexdigest() == row["sha256"],
                         f"本机原片摘要不符 {row['path']}")
        return True

    def require(self, record, name, camera, seq, sha256, size):
        """Return the verified volume only for an exact exposure in this recording."""
        try:
            root = Path(record).resolve()
        except (TypeError, OSError, RuntimeError) as exc:
            raise ValueError("记录路径无效") from exc
        item = self.catalog.files.get(name) if isinstance(name, str) else None
        _require(root == self.record and item is not None and item.camera_id == camera
                 and type(seq) is int and seq == item.seq and sha256 == item.sha256
                 and type(size) is int and size == self._sizes[name], f"未核实该记录的原片 {name}")
        return item.archive

    def check_catalog(self, current):
        """Bind a newly read local index to the earlier complete volume scan."""
        _require(replace(current, archives=_freeze(current.archives)) == self.catalog,
                 "归档索引、曝光日志或场地与实测分卷不符")


def verify_volumes(record, volumes) -> VerifiedOriginals:
    """Verify a directory or an ordered iterable of volumes without restoring any files."""
    return VerifiedOriginals(record, volumes)


def add_source_options(parser):
    """The same two evidence sources are available to each offline consumer."""
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--original-volumes", type=Path, help="按清单逐字节复核本地原片 TAR 分卷")
    source.add_argument("--original-report", nargs=2, metavar=("FILE", "SHA256"),
                        help="异地验卷报告及验卷端经独立交接通道确认的 SHA-256")


def source_proof(record, args):
    if args.original_report:
        from .volume_report import verify

        return verify(record, *args.original_report)[0]
    return verify_volumes(record, args.original_volumes) if args.original_volumes else None


def check_record(record, originals):
    """Reject a catalog, another session or an alias passed in place of verified bytes."""
    if originals is not None and (type(originals) is not VerifiedOriginals
                                  or Path(record).absolute() != originals.record):
        raise ValueError("需要本航次实测的 VerifiedOriginals 和无别名的记录路径")


def _local_id(stream, row):
    from ..review_inputs import file_identity

    image = row["camera_id"], row["seq"], row["jpeg_bytes"]
    return file_identity(os.fstat(stream.fileno())), image, row["sha256"], (row["width"], row["height"])


def verify_original(record, row, originals=None):
    """Check the local source first. Only a missing entry permits a verified volume lookup."""
    name, size, digest = row["path"], row["jpeg_bytes"], row["sha256"]
    _require(isinstance(name, str), "原片路径须为字符串")
    path = Path(name)
    _require(not path.anchor and ".." not in path.parts and path.as_posix() == name
             and ":" not in name and "\\" not in name,
             f"原片路径异常 {name}")
    if originals is not None:
        check_record(record, originals)
        if originals.has_local(record, row):
            return None
    try:
        stream = _read(record / path)
    except FileNotFoundError:
        if originals is None:
            raise
        check_record(record, originals)
        return originals.require(record, name, row["camera_id"], row["seq"], digest, size)
    with stream:
        from ..review_inputs import shared_digest

        _require(os.fstat(stream.fileno()).st_size == size, f"原片长度或摘要不符 {name}")
        actual = shared_digest(record / path, stream) or hashlib.file_digest(stream, "sha256").hexdigest()
        _require(actual == digest, f"原片长度或摘要不符 {name}")
    return None


def _restore(record, stream, selected, offsets):
    """Check all existing destinations before creating any new JPEG exclusively."""
    missing = []
    for name in offsets:
        try:
            with _read(record / name) as local:
                _require(hashlib.file_digest(local, "sha256").hexdigest() == selected[name].sha256,
                         f"同名文件内容不同，保留原件 {name}")
        except FileNotFoundError:
            missing.append(name)
    for name in missing:
        path = record / name
        offset, size = offsets[name]
        stream.seek(offset)
        digest = hashlib.sha256()
        with _directory(path.parent, create=True) as folder:
            fd = os.open(path.name, os.O_WRONLY | os.O_CREAT | os.O_EXCL | os.O_NOFOLLOW, 0o600, dir_fd=folder)
            with os.fdopen(fd, "wb") as dst:
                while size:
                    chunk = stream.read(min(size, _CHUNK))
                    _require(chunk, f"恢复中归档被截断 {name}")
                    digest.update(chunk)
                    dst.write(chunk)
                    size -= len(chunk)
        _require(digest.hexdigest() == selected[name].sha256, f"恢复中归档已改变 {name}")
    return len(missing)


def process(action, record, archive, *, camera=None, seq=None):
    """Verify every byte of one named archive, even for a single-frame restore."""
    record, archive = Path(record), Path(archive)
    _require(action in ("verify", "restore"), "操作须为 verify 或 restore")
    if action == "restore":
        _require(_PINNED and os.mkdir in os.supports_dir_fd,
                 "当前平台仅支持只读核验，请在 Linux 上恢复原片")
    catalog = load_archive(record)
    part = next((p for p in catalog.archives if p["name"] == archive.name), None)
    _require(part is not None, "该 TAR 不在本次记录清单中")
    selected = {p: item for p, item in catalog.files.items() if item.archive == archive.name
                and (camera is None or camera == item.camera_id) and (seq is None or seq == item.seq)}
    _require(selected, "该包没有匹配的相机或曝光序号")
    restored = skipped = 0
    with _read(archive) as stream:
        offsets = _scan(stream, part, catalog, selected)
        if action == "restore":
            restored = _restore(record, stream, selected, offsets)
            skipped = len(selected) - restored
    return {"action": action, "archive": archive.name, "sha256": part["sha256"], "verified": part["count"],
            "selected": len(selected), "restored": restored, "skipped": skipped}


def main():
    parser = argparse.ArgumentParser(description="核验或恢复本地隔离仿真的原片包")
    parser.add_argument("action", choices=("verify", "restore"))
    parser.add_argument("record", type=Path)
    parser.add_argument("archive", type=Path)
    parser.add_argument("--camera", help="相机 ID")
    parser.add_argument("--seq", type=int, help="相机的 0 基曝光序号")
    try:
        print(json.dumps(process(**vars(parser.parse_args())), ensure_ascii=False))
    except (OSError, ValueError, tarfile.TarError, RecursionError) as exc:
        parser.exit(1, f"原片归档核验或恢复失败 · {exc}\n")


if __name__ == "__main__":
    main()
