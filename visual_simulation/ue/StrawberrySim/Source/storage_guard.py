"""Shared preflight for simulation writers, Windows builds and named transfers.
Standard library only. The Windows runner can also use this file in a standalone
UE checkout. Reservations are local to a user, across processes and worktrees.
"""

import argparse
import math
import os
import shutil
import sqlite3
import stat
import sys
import time
import uuid
from contextlib import closing, contextmanager
from pathlib import Path

GB = 10**9  # Decimal GB throughout the policy, independent of the UI's GiB estimates.
# Minimum free space and aggregate temporary budget in GB.
LIMITS = {"D:": (180, 200), "F:": (300, 400), "Ubuntu": (150, 250)}
LOCAL = Path(__file__).resolve().parents[3] / "local"
DB = Path.home() / ".cache" / "strawberrysim" / "storage.sqlite3"
# A lost SSH reply must not leave an upload reservation indefinitely.
UPLOAD_TTL = 24 * 3600


def _existing(path):
    while not path.exists() and path.parent != path:
        path = path.parent
    return path


def _policy(path, device, total):
    """Use the physical destination, including separately mounted frame directories."""
    drive = path.drive.upper()
    if drive in ("D:", "F:"):
        roots = [Path(path.anchor) / "UE" / name for name in ("Benchmarks", "Exchange")]
        roots.append(Path("F:/UE/Workspace/ros2-ardupilot-sitl-hardware/visual_simulation/local"))
        floor, limit = LIMITS[drive]
    elif os.name == "posix" and device == _existing(LOCAL).stat().st_dev:
        roots = [LOCAL]
        floor, limit = LIMITS["Ubuntu"]
    else:
        # Independent scratch volumes may be smaller than a workstation's reserve.
        return total * 15 // 100, total, []
    return min(floor * GB, total // 4), limit * GB, roots


def _usage(root, device, seen):
    """Count each file once, without traversing another volume, junction or symlink."""
    try:
        info = root.lstat()
    except FileNotFoundError:
        return 0
    if info.st_dev != device or not stat.S_ISDIR(info.st_mode) or _link(info):
        return 0
    size = 0
    stack = [root]
    while stack:
        try:
            with os.scandir(stack.pop()) as entries:
                for entry in entries:
                    try:
                        info = entry.stat(follow_symlinks=False)
                        if _link(info):
                            continue
                        if stat.S_ISDIR(info.st_mode):
                            if os.name == "nt" or info.st_dev == device:
                                stack.append(entry.path)
                        elif stat.S_ISREG(info.st_mode):
                            if os.name == "nt":
                                # Windows DirEntry does not expose meaningful inode/link counts.
                                size += info.st_size
                                continue
                            if info.st_dev != device:
                                continue
                            if info.st_nlink > 1:
                                if info.st_ino in seen:
                                    continue
                                seen.add(info.st_ino)
                            size += info.st_blocks * 512
                    except FileNotFoundError:
                        continue  # An active writer may rename a temporary file.
        except FileNotFoundError:
            continue
    return size


def _link(info):
    return stat.S_ISLNK(info.st_mode) or getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT


def usage(paths, device):
    """Measure a writer's current files and free bytes above policy, never crossing its approved drive."""
    roots = {Path(path).resolve() for path in paths}
    spare = []
    for root in roots:
        path = _existing(root)
        if path.stat().st_dev != device:
            raise ValueError(f"记录目录的存储设备已变化，原预留不可用 · {path}")
        disk = shutil.disk_usage(path)
        floor, _, _ = _policy(path, device, disk.total)
        spare.append(disk.free - floor)
    # A named archive can be a sibling mount, a link or a subdirectory already counted above.
    seen = set()
    size = sum(_usage(root, device, seen) for root in roots if roots.isdisjoint(root.parents))
    return size, min(spare)


def _active(pid, created):
    if not pid:
        return time.time() - created < UPLOAD_TTL
    if os.name == "nt":
        import ctypes
        from ctypes import wintypes

        kernel = ctypes.WinDLL("kernel32", use_last_error=True)
        kernel.OpenProcess.restype = wintypes.HANDLE
        handle = kernel.OpenProcess(0x100000, False, pid)  # SYNCHRONIZE, no process control.
        if not handle:
            return ctypes.get_last_error() != 87
        try:
            return kernel.WaitForSingleObject(wintypes.HANDLE(handle), 0) != 0
        finally:
            kernel.CloseHandle(wintypes.HANDLE(handle))
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        pass
    return True


@contextmanager
def _ledger(*, readonly=False):
    """Serialize admission, including the free-space query, across independent launchers."""
    try:
        if readonly:
            with closing(sqlite3.connect(DB.as_uri() + "?mode=ro", uri=True, timeout=60)) as db:
                yield db
            return
        DB.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(DB, timeout=60)) as db, db:
            # Keep the schema if the first attempted reservation is rejected.
            db.execute("CREATE TABLE IF NOT EXISTS leases "
                       "(token TEXT, device TEXT, bytes INTEGER, pid INTEGER, created REAL, "
                       "PRIMARY KEY (token, device))")
            db.execute("BEGIN IMMEDIATE")
            yield db
    except sqlite3.Error as exc:
        raise RuntimeError(f"容量预留表不可用 {DB} · {exc}") from exc


def _admit(path, device, required, held):
    disk = shutil.disk_usage(_existing(path))
    floor, limit, roots = _policy(path, device, disk.total)
    # Changing the output name or directory cannot reset the shared budget.
    seen = set()
    used = sum(_usage(root, device, seen) for root in roots)
    pending = used + held
    forecast = pending + required
    notes = (f"{path} · 已用 {used/GB:.3f} / {limit/GB:g} GB，其他预留 {held/GB:.3f} GB，"
             f"本次含余量 {required/GB:.3f} GB，盘余 {disk.free/GB:.3f} GB，底线 {floor/GB:g} GB")
    if disk.free - held - required < floor:
        raise ValueError(f"容量预检未通过 · 盘余不足 · {notes}")
    if forecast > limit or (pending * 100 >= limit * 85 and required >= GB):
        raise ValueError(f"容量预检未通过 · 临时数据预算受限 · {notes}。请先核对已结束的实验或缩小本轮输出。")
    if forecast * 100 >= limit * 70:
        print(f"容量预警 · {notes}。请安排清理已结束的实验。", file=sys.stderr, flush=True)
    return notes


def claim(requests, token=None, pid=None):
    """Group all writes on each device, reserve 25% overhead, or only check if token is None."""
    volumes = {}
    for destination, size in requests:
        if size < 0 or not math.isfinite(size):
            raise ValueError("预计写入量无效")
        path = Path(destination).expanduser().resolve()
        device = _existing(path).stat().st_dev
        target, amount = volumes.get(device, (path, 0))
        volumes[device] = target, amount + math.ceil(size)
    if not volumes:
        return []
    held = {}
    if token is None and not DB.exists():
        return [_admit(path, device, (size * 5 + 3) // 4, 0)
                for device, (path, size) in volumes.items()]
    with _ledger(readonly=token is None) as db:
        for key, device, amount, owner, created in db.execute("SELECT * FROM leases").fetchall():
            if not _active(owner, created):
                if token is not None:
                    db.execute("DELETE FROM leases WHERE token=?", (key,))
            else:
                held[device] = held.get(device, 0) + amount
        results = []
        for device, (path, size) in volumes.items():
            amount = (size * 5 + 3) // 4
            results.append(_admit(path, device, amount, held.get(str(device), 0)))
            if token is not None:
                db.execute("INSERT INTO leases VALUES (?, ?, ?, ?, ?)",
                           (token, str(device), amount, os.getpid() if pid is None else pid, time.time()))
        return results


def release(token):
    with _ledger() as db:
        db.execute("DELETE FROM leases WHERE token=?", (token,))


@contextmanager
def reserve(requests):
    if not requests:
        yield
        return
    token = uuid.uuid4().hex
    claim(requests, token)
    try:
        yield
    finally:
        release(token)


def main():
    """PowerShell and agent entry point. Each --write is an unpadded peak in bytes."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", nargs=2, action="append", metavar=("PATH", "BYTES"))
    parser.add_argument("--claim", type=uuid.UUID)
    parser.add_argument("--pid", type=int)
    parser.add_argument("--release", type=uuid.UUID)
    parser.add_argument("--quiet", action="store_true")
    args = parser.parse_args()
    if args.release:
        release(args.release.hex)
        return
    if not args.write or (args.claim and (args.pid is None or args.pid < 0)):
        parser.error("provide --write PATH BYTES and an owner --pid for --claim")
    rows = claim([(p, int(n)) for p, n in args.write], args.claim.hex if args.claim else None, args.pid)
    if not args.quiet:
        for line in rows:
            print("容量预检通过 · " + line)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, RuntimeError) as exc:
        sys.exit(str(exc))
