"""Verify synthetic camera volumes at their storage host, returning a compact transcript.

The sender pins its request digest. The receiver announces the report digest on
the authenticated handoff channel. A local JSON file alone is never evidence.
"""

import argparse
import hashlib
import json
import os
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
from tempfile import mkdtemp

from . import originals as raw
from .originals import _require


def _encode(value):
    return json.dumps(value, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()


def _digest(value):
    return hashlib.sha256(_encode(value)).hexdigest()


def _verifier():
    """Fingerprint the actual parser and the per-image checks across LF/CRLF checkouts."""
    return _digest([Path(p).read_text(encoding="utf-8") for p in (raw.__file__, __file__)])


def _pinned(path, expected):
    _require(isinstance(expected, str) and raw._DIGEST.fullmatch(expected), "须从独立交接通道提供 SHA-256")
    return raw._document(Path(path), expected)


def _source(path):
    with raw._read(path) as stream:
        content = stream.read()
    return raw._json(content), hashlib.sha256(content).hexdigest()


def _identity(manifest):
    scene = manifest["scene"]
    return {
        "run_id": manifest["run_id"],
        "session_id": manifest["rig_pipeline"]["session_id"],
        "rig_hash": manifest["rig_hash"],
        "layout_hash": scene["layout_hash"],
        "plan_hash": scene["inspection_plan"]["plan_hash"],
    }


def _request(root):
    """Only send identifiers, dimensions and sealed descriptors. Never send a local manifest."""
    m, manifest_digest = _source(root / "manifest.json")
    catalog, catalog_digest = _source(root / "original-archive.json")
    cfg = m["experiment"]
    identity = _identity(m)
    _require(
        m["mode"] == "sitl"
        and m["status"] != "running"
        and m["finished_ns"]
        and all(
            x.get("rig_retention", "full") == "full"
            for x in [cfg, m["inspection"], *m.get("inspections", [])]
        )
        and type(catalog["version"]) is int
        and catalog["version"] == 1
        and catalog["scope"] == "synthetic-jpeg"
        and catalog["rig_hash"] == cfg["camera_rig"]["rig_hash"] == m["rig_hash"],
        "仅支持已结束的全量 SITL 原片记录",
    )
    _require(
        all(catalog.get(k, identity[k]) == identity[k] for k in ("run_id", "session_id")),
        "归档清单与航次或采集会话不符",
    )
    _require(
        all(raw._DIGEST.fullmatch(identity[k]) for k in ("rig_hash", "layout_hash", "plan_hash"))
        and all(isinstance(identity[k], str) and identity[k] for k in ("run_id", "session_id"))
        and raw._DIGEST.fullmatch(catalog["exposures_sha256"]),
        "航次、会话或摘要不完整",
    )
    cameras = cfg["camera_rig"]["resolved"]
    shapes = {c["camera_id"]: [c["height"], c["width"]] for c in cameras}
    (nav,) = (c["camera_id"] for c in cameras if c["role"] == "navigation")
    _require(
        len(shapes) == len(cameras)
        and all(
            raw._CAMERA.fullmatch(k) and all(type(d) is int and d > 0 for d in shape)
            for k, shape in shapes.items()
        ),
        "镜头参数无效",
    )
    parts, names = [], set()
    for entry in catalog["archives"]:
        raw._part_name(entry, names)
        part = {k: entry[k] for k in ("name", "bytes", "sha256", "count", "index", "index_sha256")}
        if prefix := raw._prefix(entry):
            part.update(exposures_prefix_bytes=prefix[0], exposures_prefix_sha256=prefix[1])
        for key in ("first", "last"):
            part[key] = entry[key]
            _require(
                part[key].keys() <= shapes.keys()
                and all(type(n) is int and n >= 0 for n in part[key].values()),
                "分卷镜头范围不符",
            )
        parts.append(part)
    _require(parts, "归档清单为空")
    photos, event_digests = _photos(root, m)
    job = {
        "schema": 1,
        "verifier": _verifier(),
        "identity": identity,
        "navigation": nav,
        "shapes": shapes,
        "manifest_sha256": manifest_digest,
        "catalog_sha256": catalog_digest,
        "events_sha256": event_digests,
        "exposures_sha256": catalog["exposures_sha256"],
        "archives": parts,
    }
    return m, job, photos


def request(record):
    """Build a small job without traversing the exposure log or reading any volumes."""
    return _request(Path(record))[1]


def _decode(jpeg, shape, name):
    import cv2
    import numpy as np

    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
    _require(image is not None and list(image.shape) == shape, f"JPEG 解码或尺寸不符 {name}")


def _result(part, files, shapes):
    """Both hosts independently bind each actual length, image digest, camera and resolution."""
    checks = []
    counts = Counter()
    total = 0
    for item, size in files:
        counts[item.camera_id] += 1
        checks.append((item.path, item.camera_id, item.seq, item.sha256, size, shapes[item.camera_id]))
        total += size
    _require(len(checks) == part["count"], "分卷实测张数不符")
    return {
        "name": part["name"],
        "sha256": part["sha256"],
        "bytes": part["bytes"],
        "index_sha256": part["index_sha256"],
        "count": len(checks),
        "decoded": counts,
        "jpeg_bytes": total,
        "images_sha256": _digest(sorted(checks)),
    }


class _Inspection:
    """Consume each JPEG immediately after the USTAR reader checks its digest."""

    def __init__(self, job):
        self.job = job
        self.navigation = job["navigation"]
        self.images = []

    def check_note(self, note):
        _require(
            all(note[k] == v for k, v in self.job["identity"].items()), "交接单与航次、会话、布局或计划不符"
        )

    def image(self, item, jpeg):
        _decode(jpeg, self.job["shapes"][item.camera_id], item.path)
        self.images.append((item, len(jpeg)))


def _inspect(folder, part, job):
    identity = job["identity"]
    catalog = raw.ArchiveIndex(
        [part], {}, identity["rig_hash"], job["exposures_sha256"], identity["layout_hash"]
    )
    inspection = _Inspection(job)
    with raw._read(folder / part["name"]) as stream:
        raw._scan(stream, part, catalog, (), inspection=inspection)
    return _result(part, inspection.images, job["shapes"])


def inspect(job, folder, *, jobs=1, previous=None, progress=None):
    """One pass per volume. A pinned partial report can resume after a boundary byte check."""
    import cv2

    folder = Path(folder)
    _require(job["schema"] == 1 and job["verifier"] == _verifier(), "请求与核验器版本不符")
    parts, names = job["archives"], set()
    _require(parts and type(jobs) is int and 1 <= jobs <= (os.cpu_count() or 1), "核验并行度无效")
    for part in parts:
        raw._part_name(part, names)
    header = {
        "schema": 1,
        "verifier": job["verifier"],
        "request_sha256": _digest(job),
        "identity": job["identity"],
    }
    checked = {}
    if previous:
        prior = _pinned(*previous)
        _require(all(prior[k] == v for k, v in header.items()), "续验记录不属于本请求")
        for row in prior["archives"]:
            key = row["name"]
            _require(key in names and key not in checked, "续验清单存在额外或重复卷")
            checked[key] = row

    def one(part):
        key = part["name"]
        if key in checked:
            with raw._read(folder / key) as stream:
                _require(
                    hashlib.file_digest(stream, "sha256").hexdigest()
                    == checked[key]["sha256"]
                    == part["sha256"],
                    f"续验原卷发生变化 {key}",
                )
            return checked[key]
        try:
            return _inspect(folder, part, job)
        except (ValueError, KeyError, TypeError, raw.tarfile.TarError) as exc:
            raise ValueError(f"{key} · {exc}") from exc

    start, cpu = time.monotonic(), time.process_time()
    # Retain trusted rows across repeated interruptions. Check new deliveries first.
    results = [checked.get(part["name"]) for part in parts]
    order = sorted(range(len(parts)), key=lambda i: results[i] is not None)
    with ThreadPoolExecutor(max_workers=min(jobs, len(parts))) as pool:
        futures = {pool.submit(one, parts[i]): i for i in order}
        try:
            for done, future in enumerate(as_completed(futures), 1):
                index = futures[future]
                fresh = results[index] is None
                results[index] = future.result()
                # A complete transcript must wait for every reused volume's SHA check.
                if progress and (done == len(parts) or (fresh and None in results)):
                    progress(dict(**header, archives=[item for item in results if item]))
        except BaseException:
            for future in futures:
                future.cancel()
            raise
    return dict(
        **header,
        archives=results,
        measurements={
            "jobs": jobs,
            "reused": len(checked),
            "opencv": cv2.__version__,
            "wall_s": time.monotonic() - start,
            "cpu_s": time.process_time() - cpu,
        },
    )


def _check_photo_counts(summary, points, cameras, number):
    """Keep 09 receipts distinct from complete events and per-camera imports."""
    from .handoff import photo_receipts_match

    totals = summary.get("photos_by_camera", {})
    primary = summary.get("primary_camera")
    failed = summary.get("terminal") == "0D" and primary in totals
    transfer_only = summary.get("rejected_transfer_only")
    abort = failed and not transfer_only
    rejected = failed and transfer_only is True and summary.get("scenario") == "failed_photo"
    mismatch = f"第 {number} 轮抓拍数量不符"
    count = len(points)
    if primary in totals:
        _require(cameras[primary] == totals[primary] == count, mismatch)
    reported = summary.get("photos", count)
    if "point_nos" in summary:
        sent = summary["point_nos"]
        _require(isinstance(sent, list) and len(sent) == reported
                 and photo_receipts_match(points, sent, abort=abort), mismatch)
    else:
        _require(reported == count, mismatch)
    for camera, total in totals.items():
        # RigStorage.photo imports the primary last. Its rejected final photo has no event.
        if rejected and camera != primary and total == count + 1:
            total -= 1
        _require(total == cameras[camera], mismatch)


def _photos(root, m):
    """The local checkpoint copy remains mandatory, even when an archive also contains it."""
    from ..review_inputs import event_index

    photos, digests = {}, []
    for i, summary in enumerate(m.get("inspections") or [m["inspection"]], 1):
        folder = f"media/round-{i:02d}" if m.get("inspections") else "media"
        _require(summary.get("directory", folder) == folder, "媒体目录不符")
        points = []
        cameras = Counter()
        path = root.absolute() / folder / "events.jsonl"
        entries, digest = event_index(path)
        for _, event in entries:
            points.append(str(event["point_no"]) if "point_nos" in summary else None)
            for camera, image in event["images"].items():
                key = camera, image["seq"]
                _require(key not in photos and image["camera_id"] == camera, "重复或错路抓拍")
                photos[key] = image
                cameras[camera] += 1
        _check_photo_counts(summary, points, cameras, i)
        digests.append(digest)
    return photos, digests


def verify(record, report, sha256):
    """Reconcile a trusted report, every local original and every exposure before issuing evidence."""
    from ..review_inputs import current

    root = Path(record).absolute()
    _require(root.resolve() == root, "不允许使用记录别名")
    m, job, photos = _request(root)
    receipt = _pinned(report, sha256)
    identity = job["identity"]
    _require(
        receipt["request_sha256"] == _digest(job)
        and receipt["identity"] == identity
        and receipt["verifier"] == job["verifier"]
        and type(receipt["schema"]) is int
        and receipt["schema"] == job["schema"],
        "分卷证据的版本、来源或请求摘要不符",
    )
    parts = job["archives"]
    _require([r["name"] for r in receipt["archives"]] == [p["name"] for p in parts], "缺卷、额外卷或卷序不符")
    sizes, seen, verified_local = {}, set(), {}
    groups = {p["name"]: [] for p in parts}
    ok, local, archived, both, selected, drops = (Counter() for _ in range(6))

    def visit(row, item):
        camera, seq = row["camera_id"], row["seq"]
        key = camera, seq
        shape = job["shapes"][camera]
        _require(
            key not in seen
            and row["session_id"] == identity["session_id"]
            and row["rig_hash"] == identity["rig_hash"]
            and row.get("retention", "full") == "full"
            and [row["height"], row["width"]] == shape,
            f"曝光重复、身份或尺寸不符 {key}",
        )
        seen.add(key)
        if row["status"] == "drop":
            drops[camera] += 1
            return
        path, size = row["path"], row["jpeg_bytes"]
        _require(
            row["status"] == "ok"
            and path == raw._path(camera, seq, job["navigation"])
            and type(size) is int
            and size > 0
            and raw._DIGEST.fullmatch(row["sha256"]),
            f"曝光状态、路径、字节数或摘要不符 {key}",
        )
        ok[camera] += 1
        if item:
            archived[camera] += 1
            sizes[path] = size
            groups[item.archive].append((item, size))
        try:
            stream = raw._read(root / path)
        except FileNotFoundError:
            if not item or key in photos:
                raise
            return
        with stream:
            _require(os.fstat(stream.fileno()).st_size == size, f"本机原片长度不符 {path}")
            stamp = raw._local_id(stream, row)
            jpeg = stream.read()
            _require(raw._local_id(stream, row) == stamp, f"读取时原片变更 {path}")
        _require(
            jpeg.startswith(b"\xff\xd8")
            and jpeg.endswith(b"\xff\xd9")
            and hashlib.sha256(jpeg).hexdigest() == row["sha256"],
            f"本机原片损坏 {path}",
        )
        _decode(jpeg, shape, path)
        verified_local[path] = stamp
        local[camera] += 1
        if item:
            both[camera] += 1
        if key in photos:
            image = photos.pop(key)
            _require(
                all(image[k] == row[k] for k in ("frame", "path", "sha256", "session_id", "exposure_ns")),
                f"抓拍对应原片不符 {key}",
            )
            selected[camera] += 1

    catalog = raw.load_archive(root, visit=visit)
    _require(
        not photos and ok + both == local + archived and catalog.exposures_sha256 == job["exposures_sha256"],
        "抓拍、曝光与原片数量或摘要不符",
    )
    capture = m["rig_capture"]
    _require(
        capture["session_id"] == identity["session_id"]
        and (ok.keys() | drops.keys()) <= capture["cameras"].keys(),
        "采集会话或镜头不符",
    )
    for camera, stats in capture["cameras"].items():
        _require(
            camera in job["shapes"]
            and stats["expected"] == ok[camera] + drops[camera]
            and stats["missing"] == drops[camera]
            and stats["delivered"] == stats["decoded"] == ok[camera],
            f"采集回执与曝光日志不符 {camera}",
        )
    for part, result in zip(parts, receipt["archives"], strict=True):
        expected = _result(part, groups[part["name"]], job["shapes"])
        _require(_encode(result) == _encode(expected), f"逐图核验结果与本机清单不符 {part['name']}")
    _require(request(root) == job, "核验期间记录或归档清单发生变化")
    evidence = object.__new__(raw.VerifiedOriginals)
    evidence._bind(root, catalog, sizes, verified_local)
    if shared := current(root):
        for name, proof in verified_local.items():
            shared.remember_jpeg(root / name, proof)
    return evidence, {
        "ok": ok,
        "archived": archived,
        "local": local,
        "both": both,
        "local_photos": selected,
        "verified_ok": ok.total(),
        "other_status": {"drop": drops.total()} if drops else {},
        "drops": drops,
    }


def _save(path, data):
    payload = _encode(data) + b"\n"
    with path.open("xb") as stream:
        stream.write(payload)
    print(hashlib.sha256(payload).hexdigest(), path.name, flush=True)


def _inspect_to_file(job, args):
    """Keep the last complete checkpoint if a volume is damaged or the process stops."""
    folder = Path(mkdtemp(dir=args.output.parent, prefix=args.output.stem + "-"))
    slots = (folder / "partial.json", folder / "partial-2.json")
    slot = 0
    print(f"断点目录 {folder}", flush=True)

    def progress(state):
        nonlocal slot
        if len(state["archives"]) < len(job["archives"]):
            # Preserve the last announced file if the next digest cannot be delivered.
            partial = slots[slot]
            payload = _encode(state) + b"\n"
            temp = folder / "pending"
            temp.write_bytes(payload)
            temp.replace(partial)
            print(hashlib.sha256(payload).hexdigest(), partial.name, len(state["archives"]), flush=True)
            slot = 1 - slot

    report = inspect(job, args.folder, jobs=args.jobs, previous=args.resume, progress=progress)
    _save(args.output, report)
    for partial in slots:
        partial.unlink(missing_ok=True)
    folder.rmdir()


def main():
    parser = argparse.ArgumentParser(description="按航次绑定的异地原片分卷核验", allow_abbrev=False)
    commands = parser.add_subparsers(dest="action", required=True)
    make = commands.add_parser("request")
    make.add_argument("record", type=Path)
    make.add_argument("output", type=Path)
    check = commands.add_parser("inspect")
    check.add_argument("request", type=Path)
    check.add_argument("folder", type=Path)
    check.add_argument("output", type=Path)
    check.add_argument("--sha256", required=True, help="发送方通过独立通道给出的请求摘要")
    check.add_argument("--jobs", type=int, default=1)
    check.add_argument("--resume", nargs=2, metavar=("PARTIAL", "SHA256"), help="可信前次进度及其独立摘要")
    finish = commands.add_parser("verify")
    finish.add_argument("record", type=Path)
    finish.add_argument("report", type=Path)
    finish.add_argument("--sha256", required=True, help="验卷方通过独立通道给出的报告摘要")
    args = parser.parse_args()
    try:
        if args.action == "verify":
            _, counts = verify(args.record, args.report, args.sha256)
            print(_encode(counts).decode())
        elif args.action == "request":
            _save(args.output, request(args.record))
        else:
            _require(not os.path.lexists(args.output), "保留已有报告，请另选文件名")
            job = _pinned(args.request, args.sha256)
            _inspect_to_file(job, args)
    except (OSError, ValueError, TypeError, KeyError, AttributeError, raw.tarfile.TarError) as exc:
        parser.exit(1, f"分卷核验失败 · {exc}\n")


if __name__ == "__main__":
    main()
