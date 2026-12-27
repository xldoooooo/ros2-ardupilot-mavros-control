"""Exchange named deliveries over the HZ cable without touching either checkout."""

import argparse
import os
import re
import subprocess
import sys
import tempfile
import threading
import uuid
from contextlib import ExitStack, contextmanager, nullcontext
from pathlib import Path

from . import hz
from .StrawberrySim.Source import storage_guard

# Both endpoints use the producer's name, independent of the direction of SFTP.
LOCAL = Path(__file__).resolve().parents[1] / "local/ue-exchange"
EXCHANGE = "F:/UE/Exchange"
REMOTE = f"{EXCHANGE}/Task9"  # Existing commands and receipts use the original flat local root.
# Ubuntu can recover only named synthetic originals or dual-site replay deliveries.
_ORIGINALS = re.compile(r"b-images-[a-z0-9]+(?:-[a-z0-9]+)*-[0-9]{3}\.tar")
_REPLAY = re.compile(r"b-(?:fuyang|jiande)-(?:record|complete)-[0-9a-f]{7}\.tar")


class Batch:
    """Share a verified cable across concurrent transfers. Join workers before leaving the context."""

    def __init__(self):
        self._lock = threading.Lock()
        self._stack = self._current = None

    def __enter__(self):
        if self._stack is not None:
            raise RuntimeError("交付批次已打开")
        self._stack = ExitStack()
        return self

    def __exit__(self, *exc):
        with self._lock:
            stack, self._stack, self._current = self._stack, None, None
        stack.close()

    @contextmanager
    def _channel(self):
        """Pin all operations on one item to one socket, even if another worker reconnects."""
        with self._lock:
            if self._stack is None:
                raise RuntimeError("请在 with exchange.Batch() 内使用交付批次")
            if self._current is not None:
                control, master = self._current
                if master.poll() is not None or not control.is_socket():
                    print("HZ 专线已断开，本件交付前重新核验", file=sys.stderr, flush=True)
                    self._current = None
            if self._current is None:
                try:
                    self._current = self._stack.enter_context(hz.archive_connection())
                except subprocess.CalledProcessError as exc:
                    raise RuntimeError(f"HZ 专线预检失败（{exc.returncode}），未发起交付") from exc
            channel = self._current
        try:
            yield {"_control": channel[0]}
        except subprocess.CalledProcessError as exc:
            # Do not tear down a sibling's active transfer or replay a possibly completed move.
            with self._lock:
                if self._current is channel:
                    self._current = None
            raise RuntimeError(f"HZ 交付命令失败（{exc.returncode}），未重投。下次交付将重新核验") from exc


def _task_number(value):
    """Accept only canonical decimal task numbers on the command line."""
    if not re.fullmatch(r"[1-9][0-9]*", value):
        raise argparse.ArgumentTypeError("任务号须为无前导零的十进制正整数")
    return int(value)


def _file(name, producer, *, task=None):
    """Keep PowerShell and SFTP operands inside the two flat delivery folders."""
    local, remote = LOCAL, REMOTE
    if task is not None:
        if type(task) is not int or task <= 0:
            raise ValueError("任务号须为正整数")
        local, remote = LOCAL / f"Task{task}", f"{EXCHANGE}/Task{task}"
    if (not re.fullmatch(r"[a-z0-9][a-z0-9_-]{0,119}\.(tar|zip|bundle|json|md)", name)
            or re.fullmatch(r"con|prn|aux|nul|com\d|lpt\d", name.split(".")[0])):
        raise ValueError(f"需要小写批次文件名，例如 fuyang-08-a12bc34.tar，收到 {name!r}")
    path = local / producer / name
    if path.resolve() != path:
        raise ValueError(f"不接受符号链接 {path}")
    return path, f"{remote}/{producer}/{name}"


def _remote_hash(remote, **channel):
    """Validate the HZ delivery folder and read a finished file's digest, if present."""
    task_root = remote.rsplit("/", 2)[0]
    return hz.ps(f"""
$target='{remote}'
$dir=Split-Path $target
foreach ($item in @('{EXCHANGE}','{task_root}',$dir,$target)) {{
    if ((Test-Path -LiteralPath $item) -and
        ((Get-Item -LiteralPath $item).Attributes -band [IO.FileAttributes]::ReparsePoint)) {{
        throw "Unexpected link $item"
    }}
}}
if (Test-Path -LiteralPath $target) {{
    if (!(Test-Path -LiteralPath $target -PathType Leaf)) {{ throw "Not a file $target" }}
    (Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash.ToLower()
    (Get-Item -LiteralPath $target).Length
}}
""", **channel).stdout.strip()


def transfer(action, name, *, task=None, own_archive=None, own_replay=None, batch=None):
    """Publish only verified bytes. A matching repeat is a no-op, a conflict is an error."""
    if action not in ("push", "pull"):
        raise ValueError("仅允许 push 或 pull")
    upload = action == "push"
    if own_archive is not None and own_replay is not None:
        raise ValueError("一次只能取回一种交付")
    expected = own_archive if own_replay is None else own_replay
    restore = expected is not None
    if restore:
        if own_archive is not None and (upload or not _ORIGINALS.fullmatch(name)):
            raise ValueError("--own-archive 仅允许 pull 单个 b-images-批次-序号.tar 原片包，序号须为三位数字")
        if own_replay is not None and (upload or not _REPLAY.fullmatch(name)):
            raise ValueError("--own-replay 仅允许 pull 双厂的 record 或 complete 回放 TAR，提交号须为七位")
        if not isinstance(expected, str) or not re.fullmatch(r"[a-f0-9]{64}", expected):
            raise ValueError("取回交付需要清单中的 64 位小写十六进制 SHA-256")
    local, remote = _file(name, "from-ubuntu" if upload or restore else "from-hz", task=task)
    if local.exists() and not local.is_file():
        raise FileExistsError(f"交付位置已有非普通文件，拒绝覆盖 {local}")
    with batch._channel() if batch is not None else nullcontext({}) as channel:
        if batch is None:
            hz.preflight()
        return _deliver(local, remote, upload, expected, channel)


def _deliver(local, remote, upload, expected, channel):
    """Recheck the named file on every request, including after an ambiguous previous result."""
    name = local.name
    digest, _, length = _remote_hash(remote, **channel).partition("\n")
    there = digest.strip()
    if not upload and not there:
        raise FileNotFoundError(remote)
    if expected is not None and there != expected:
        raise RuntimeError(f"HZ 交付包 SHA-256 与本轮清单不符，未下载 {name}")
    here = hz.digest(local) if local.is_file() else ""
    source, target = (here, there) if upload else (there, here)
    if not source:
        raise FileNotFoundError(local)
    if target:
        if target != source:
            raise FileExistsError(f"同名交付内容不同，保留两端文件，请换批次名 {name}")
        return source
    if upload:
        temp = f"{remote}.{uuid.uuid4().hex}.partial"
        with hz.upload_budget(local.stat().st_size, **channel):
            hz.ps(f"New-Item -ItemType Directory -Path (Split-Path '{remote}') -Force | Out-Null", **channel)
            hz.sftp([f'put "{local}" "/{temp}"'], **channel)
            hz.ps(f"""
if ((Get-FileHash -LiteralPath '{temp}').Hash -ne '{source}') {{ throw 'Upload hash mismatch' }}
[IO.File]::Move('{temp}', '{remote}')
""", **channel)
    else:
        if not length.isdecimal():
            raise ValueError(f"容量预检未通过 · HZ 交付文件大小未知 {name}")
        with storage_guard.reserve([(local, int(length))]):
            local.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.TemporaryDirectory(dir=local.parent) as stage:
                temp = Path(stage) / name
                hz.sftp([f'get "/{remote}" "{temp}"'], **channel)
                if temp.is_symlink() or not temp.is_file() or hz.digest(temp) != source:
                    raise RuntimeError(f"下载校验失败 {name}")
                temp.chmod(0o600)
                os.link(temp, local)  # Atomic and fails if a concurrent receiver already published.
    return source


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("action", choices=("push", "pull"))
    parser.add_argument("names", nargs="+", help="具名交付，多个文件共用本批次专线连接")
    parser.add_argument("--task", type=_task_number, help="使用指定任务的独立交付目录，省略时保留历史路径")
    recovery = parser.add_mutually_exclusive_group()
    recovery.add_argument("--own-archive", metavar="SHA256", action="append",
                          help="按本轮清单的 SHA-256 取回 Ubuntu 已交付的单个合成原片 TAR")
    recovery.add_argument("--own-replay", metavar="SHA256", action="append",
                          help="按交付收据的 SHA-256 取回 Ubuntu 已交付的双厂回放 TAR")
    args = parser.parse_args(argv)
    receipts = args.own_archive or args.own_replay or []
    if receipts and (len(receipts) != 1 or len(args.names) != 1):
        parser.error("取回交付只能指定单个文件和对应摘要")
    try:
        if len(set(args.names)) != len(args.names):
            raise ValueError("同批文件名重复")
        if len(args.names) > 1:
            # Reject a bad operand before publishing any member of the batch.
            for name in args.names:
                _file(name, "from-ubuntu" if args.action == "push" else "from-hz", task=args.task)
        with Batch() if len(args.names) > 1 else nullcontext() as batch:
            for name in args.names:
                digest = transfer(args.action, name, task=args.task, batch=batch,
                                  own_archive=args.own_archive[0] if args.own_archive else None,
                                  own_replay=args.own_replay[0] if args.own_replay else None)
                print(digest, name, flush=True)
    except ValueError as exc:
        parser.error(str(exc))
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f"交付失败 · {exc}\n")


if __name__ == "__main__":
    main()
