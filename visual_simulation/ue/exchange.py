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
New-Item -ItemType Directory -Path $dir -Force | Out-Null
foreach ($item in @('F:/UE/Exchange','{REMOTE}',$dir,$target)) {{
    if ((Test-Path -LiteralPath $item) -and
        ((Get-Item -LiteralPath $item).Attributes -band [IO.FileAttributes]::ReparsePoint)) {{
        throw "Unexpected link $item"
    }}
}}
if (Test-Path -LiteralPath $target) {{ (Get-FileHash -LiteralPath $target).Hash.ToLower() }}
""").stdout.strip()


def transfer(action, name):
    """Publish only verified bytes. A matching repeat is a no-op, a conflict is an error."""
    upload = action == "push"
    local, remote = _file(name, "from-ubuntu" if upload else "from-hz")
    hz.preflight()
    here = hz.digest(local) if local.is_file() else ""
    there = _remote_hash(remote)
    source, target = (here, there) if upload else (there, here)
    if not source:
        raise FileNotFoundError(local if upload else remote)
    if target:
        if target != source:
            raise FileExistsError(f"同名交付内容不同，保留两端文件，请换批次名 {name}")
        return source
    if upload:
        temp = f"{remote}.{uuid.uuid4().hex}.partial"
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
            if hz.digest(temp) != source:
                raise RuntimeError(f"下载校验失败 {name}")
            temp.chmod(0o600)
            os.link(temp, local)  # Atomic and fails if a concurrent receiver already published.
    return source


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("push", "pull"))
    parser.add_argument("name", help="交付目录中的单个文件名，不含路径")
    args = parser.parse_args()
    print(transfer(args.action, args.name), args.name)
