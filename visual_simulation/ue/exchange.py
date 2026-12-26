"""Exchange one named delivery over the HZ cable without touching either checkout."""

import argparse
import os
import re
import tempfile
import uuid
from pathlib import Path

from . import hz

# Both endpoints use the producer's name, independent of the direction of SFTP.
LOCAL = Path(__file__).resolve().parents[1] / "local/ue-exchange"
REMOTE = "F:/UE/Exchange/Task9"
# The only delivery Ubuntu may retrieve from its own producer directory.
_ORIGINALS = re.compile(r"b-images-[a-z0-9]+(?:-[a-z0-9]+)*-[0-9]{3}\.tar")


def _file(name, producer):
    """Keep PowerShell and SFTP operands inside the two flat delivery folders."""
    if (not re.fullmatch(r"[a-z0-9][a-z0-9_-]{0,119}\.(tar|zip|bundle|json|md)", name)
            or re.fullmatch(r"con|prn|aux|nul|com\d|lpt\d", name.split(".")[0])):
        raise ValueError(f"需要小写批次文件名，例如 fuyang-08-a12bc34.tar，收到 {name!r}")
    path = LOCAL / producer / name
    if path.resolve() != path:
        raise ValueError(f"不接受符号链接 {path}")
    return path, f"{REMOTE}/{producer}/{name}"


def _remote_hash(remote):
    """Validate the HZ delivery folder and read a finished file's digest, if present."""
    return hz.ps(f"""
$target='{remote}'
$dir=Split-Path $target
foreach ($item in @('F:/UE/Exchange','{REMOTE}',$dir,$target)) {{
    if ((Test-Path -LiteralPath $item) -and
        ((Get-Item -LiteralPath $item).Attributes -band [IO.FileAttributes]::ReparsePoint)) {{
        throw "Unexpected link $item"
    }}
}}
if (Test-Path -LiteralPath $target) {{
    if (!(Test-Path -LiteralPath $target -PathType Leaf)) {{ throw "Not a file $target" }}
    (Get-FileHash -LiteralPath $target -Algorithm SHA256).Hash.ToLower()
}}
""").stdout.strip()


def transfer(action, name, *, own_archive=None):
    """Publish only verified bytes. A matching repeat is a no-op, a conflict is an error."""
    if action not in ("push", "pull"):
        raise ValueError("仅允许 push 或 pull")
    upload = action == "push"
    restore = own_archive is not None
    if restore:
        if upload or not _ORIGINALS.fullmatch(name):
            raise ValueError("--own-archive 仅允许 pull 单个 b-images-批次-序号.tar 原片包，序号须为三位数字")
        if not isinstance(own_archive, str) or not re.fullmatch(r"[a-f0-9]{64}", own_archive):
            raise ValueError("--own-archive 需要本轮原片清单中 64 位小写十六进制的 SHA-256")
    local, remote = _file(name, "from-ubuntu" if upload or restore else "from-hz")
    if local.exists() and not local.is_file():
        raise FileExistsError(f"交付位置已有非普通文件，拒绝覆盖 {local}")
    hz.preflight()
    there = _remote_hash(remote)
    if not upload and not there:
        raise FileNotFoundError(remote)
    if restore and there != own_archive:
        raise RuntimeError(f"HZ 原片包 SHA-256 与本轮清单不符，未下载 {name}")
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
        hz.ps(f"New-Item -ItemType Directory -Path (Split-Path '{remote}') -Force | Out-Null")
        hz.sftp([f'put "{local}" "/{temp}"'])
        hz.ps(f"""
if ((Get-FileHash -LiteralPath '{temp}').Hash -ne '{source}') {{ throw 'Upload hash mismatch' }}
[IO.File]::Move('{temp}', '{remote}')
""")
    else:
        local.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=local.parent) as stage:
            temp = Path(stage) / name
            hz.sftp([f'get "/{remote}" "{temp}"'])
            if temp.is_symlink() or not temp.is_file() or hz.digest(temp) != source:
                raise RuntimeError(f"下载校验失败 {name}")
            temp.chmod(0o600)
            os.link(temp, local)  # Atomic and fails if a concurrent receiver already published.
    return source


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("action", choices=("push", "pull"))
    parser.add_argument("name", help="交付目录中的单个文件名，不含路径")
    parser.add_argument("--own-archive", metavar="SHA256", action="append",
                        help="按本轮清单的 SHA-256 取回 Ubuntu 已交付的单个合成原片 TAR")
    args = parser.parse_args(argv)
    if args.own_archive and len(args.own_archive) != 1:
        parser.error("--own-archive 只能指定一次")
    try:
        digest = transfer(args.action, args.name, own_archive=args.own_archive[0] if args.own_archive else None)
    except ValueError as exc:
        parser.error(str(exc))
    except (OSError, RuntimeError) as exc:
        parser.exit(1, f"交付失败 · {exc}\n")
    print(digest, args.name)


if __name__ == "__main__":
    main()
