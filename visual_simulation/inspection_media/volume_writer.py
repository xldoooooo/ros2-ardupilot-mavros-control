"""Stream immutable camera JPEGs into uncompressed, reviewable USTAR volumes.

A single writer interleaves all cameras. The existing per-lane archive reservations
bound the input, including the current batch. Only capture events need loose copies.
"""

import errno
import hashlib
import json
import os
import queue
import tarfile
import threading
import time
from concurrent.futures import Future
from pathlib import Path

from ..recording import write_json

# One part is about three seconds of 04 mixed-rate input. Cap tiny images separately.
PART_BYTES = 256 * 1024 * 1024
PART_FRAMES = 4096
PART_SECONDS = 4  # Smaller JPEGs must not hold up live readers until the part fills.
# The FY03 trace accumulated about 4 GiB (49 seconds) beyond disk service.
# Limit resident compressed bytes across cameras as well as the per-camera counts.
BUFFER_SECONDS = 60
BUFFER_BYTES = 6 * 1024**3
_BLOCK = tarfile.BLOCKSIZE


def _json(data):
    return json.dumps(data, separators=(",", ":"), allow_nan=False).encode()


def _budget(jobs):
    """Don't preallocate memory. Share the staging allowance among active batch slots."""
    try:
        lines = Path("/proc/meminfo").read_text().splitlines()
        available = next(int(line.split()[1]) * 1024 for line in lines if line.startswith("MemAvailable:"))
    except (OSError, ValueError, StopIteration):
        return PART_BYTES // jobs
    return min(BUFFER_BYTES, available // 3) // jobs


def _member(name, data):
    """Use canonical USTAR headers only. Keep the original JPEG object until write."""
    item = tarfile.TarInfo(name)
    item.size = len(data)
    return item.tobuf(tarfile.USTAR_FORMAT), data, bytes(-item.size % _BLOCK)


def _write(stream, total, blocks):
    for block in blocks:
        if stream.write(block) != len(block):
            raise OSError("原片分卷短写")
        total.update(block)


class VolumeWriter:
    """Append only to new recording-owned files. A failure invalidates the whole unsealed part."""

    def __init__(self, record, session):
        self.root = record.path
        m = record.manifest
        scene = m["scene"]
        self.identity = dict(run_id=m["run_id"], session_id=session, rig_hash=m["rig_hash"],
                             layout_hash=scene.get("layout_hash"), plan_hash=scene.get("inspection_plan", {}).get("plan_hash"))
        self.label = hashlib.sha256(m["run_id"].encode()).hexdigest()[:12]
        self.parts, self.pending = [], []
        self.digest, self.length = hashlib.sha256(), 0
        self.limit = _budget(m.get("batch_jobs", 1))
        self.lock = threading.Lock()
        self.used = self.peak = 0
        self.error = None
        self.jobs = queue.SimpleQueue()
        self.thread = threading.Thread(target=self._run, name="original-volumes", daemon=True)
        self.thread.start()

    def reserve(self, size):
        with self.lock:
            if self.used + size > self.limit:
                return False
            self.used += size
            self.peak = max(self.peak, self.used)
            return True

    def release(self, size):
        with self.lock:
            self.used -= size

    def submit(self, row, jpeg):
        """Called only after reserving a lane slot, released after this future settles."""
        receipt = Future()
        item = {k: row[k] for k in ("path", "sha256", "camera_id", "seq")}
        self.jobs.put((item, jpeg, receipt))
        return receipt

    def _run(self):
        while (job := self.jobs.get()) is not None:
            batch = [job]
            size = len(job[1])
            closing = False
            try:
                if self.error:
                    raise RuntimeError(self.error)
                # Don't fill the lane while waiting for a whole part of small JPEGs.
                deadline = time.monotonic() + PART_SECONDS
                while (size < min(PART_BYTES, self.limit // 2) and len(batch) < PART_FRAMES
                       and time.monotonic() < deadline):
                    try:
                        job = self.jobs.get(timeout=.15)  # Flush a stopped or sparse source.
                    except queue.Empty:
                        break
                    if job is None:
                        closing = True
                        break
                    size += len(job[1])
                    batch.append(job)
                self._part(batch)
            except Exception as exc:
                self.error = f"原片分卷写入失败 {exc}" if self.error is None else self.error
                for _, _, receipt in batch:
                    if not receipt.done():
                        receipt.set_exception(RuntimeError(self.error))
            finally:
                del batch, job
                self.release(size)
            if closing:
                break

    def _part(self, batch):
        number = len(self.parts) + len(self.pending) + 1
        base = f"b-images-{self.label}-{number:03d}"
        rows = [job[0] for job in batch]
        first, last = {}, {}
        for row in rows:
            name, seq = row["camera_id"], row["seq"]
            first[name] = min(seq, first.get(name, seq))
            last[name] = max(seq, last.get(name, seq))
        index = _json(dict(version=1, files=rows))
        part = dict(name=base + ".tar", index=base + ".json", index_sha256=hashlib.sha256(index).hexdigest(),
                    count=len(batch), first=first, last=last)
        total = hashlib.sha256()
        receipts = []
        with (self.root / part["index"]).open("xb") as out:
            out.write(index)
        with (self.root / part["name"]).open("xb", buffering=1024 * 1024) as stream:
            if hasattr(os, "posix_fallocate"):
                blocks = sum(1 + (len(jpeg) + _BLOCK - 1) // _BLOCK for _, jpeg, _ in batch)
                blocks += 1 + (len(index) + _BLOCK - 1) // _BLOCK
                try:
                    os.posix_fallocate(stream.fileno(), 0, blocks * _BLOCK)
                except OSError as exc:
                    if exc.errno not in (errno.EOPNOTSUPP, errno.ENOSYS):
                        raise
            _write(stream, total, _member(part["index"], index))
            for row, jpeg, _ in batch:
                start = time.monotonic_ns()
                offset = stream.tell() + _BLOCK
                _write(stream, total, _member(row["path"], jpeg))
                receipts.append(dict(volume=part["name"], jpeg_offset=offset,
                                     write_s=(time.monotonic_ns() - start) * 1e-9))
            length = stream.tell()
            stamp = os.fstat(stream.fileno())
        self.pending.append((part, length, total, (stamp.st_dev, stamp.st_ino)))
        saved = time.time_ns()
        for (_, _, future), receipt in zip(batch, receipts):
            future.set_result(dict(receipt, saved_ns=saved))

    def _prefix(self, limit=None):
        """Hash each admitted log byte once, including loose pre-roll and explicit drops."""
        with (self.root / "exposures.jsonl").open("rb") as log:
            log.seek(self.length)
            limit = os.fstat(log.fileno()).st_size if limit is None else limit
            if limit < self.length:
                raise ValueError("原片归档的曝光日志被截断")
            while self.length < limit:
                data = log.read(min(1024 * 1024, limit - self.length))
                if not data or (self.length + len(data) == limit and not data.endswith(b"\n")):
                    raise ValueError("原片归档的曝光日志末行不完整")
                self.digest.update(data)
                self.length += len(data)
        return self.digest.hexdigest()

    def seal(self, limit=None):
        """After media drain, bind each finished part to a complete exposure prefix before 08."""
        if self.error:
            raise RuntimeError(self.error)
        if not self.pending:
            return
        # A later non-recorded frame can still be logged. Stop at a complete line boundary.
        prefix = self._prefix(limit)
        for part, length, total, identity in self.pending:
            binding = dict(exposures_prefix_bytes=self.length, exposures_prefix_sha256=prefix)
            note = _json(dict(self.identity, index_sha256=part["index_sha256"], **binding))
            path = self.root / part["name"]
            flags = os.O_WRONLY | os.O_APPEND | os.O_NOFOLLOW | os.O_NONBLOCK
            with os.fdopen(os.open(path, flags), "ab") as stream:
                stamp = os.fstat(stream.fileno())
                if (stamp.st_dev, stamp.st_ino) != identity or stamp.st_nlink != 1 or stamp.st_size != length:
                    raise ValueError(f"原片分卷写入后长度变更 {path.name}")
                _write(stream, total, _member("handoff.json", note))
                _write(stream, total, [bytes(2 * _BLOCK)])
                stream.flush()
                os.fsync(stream.fileno())
                part.update(bytes=stream.tell(), sha256=total.hexdigest(), **binding)
            self.parts.append(part)
        self.pending.clear()

    def close(self):
        self.jobs.put(None)
        self.thread.join()
        self.seal()
        if self.parts:
            write_json(self.root / "original-archive.json",
                       dict(version=1, scope="synthetic-jpeg", **self.identity,
                            exposures_sha256=self._prefix(), archives=self.parts))
