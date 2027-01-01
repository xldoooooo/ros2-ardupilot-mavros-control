"""Synchronize the UE project over the verified cable and collect one HZ run.

Track the last agreed SHA-256 for each path. Neither side deletes files on
the other side, and diverging copies must be reconciled before a write.
"""

import argparse
import base64
import hashlib
import json
import os
import re
import subprocess
import sys
import tarfile
import tempfile
import uuid
from contextlib import contextmanager
from pathlib import Path

from .StrawberrySim.Source import storage_guard

PROJECT = Path(__file__).resolve().parent / "StrawberrySim"
HOST = "desktop-hz"
# Never fall back to a wireless route or learn a new host key here.
_PINNED = [
    "-o", "HostName=10.10.10.2", "-o", "BindAddress=10.10.10.1",
    "-o", "HostKeyAlias=192.168.112.162", "-o", "StrictHostKeyChecking=yes",
    "-o", "UpdateHostKeys=no", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8",
]
LINK = [*_PINNED, "-o", "ControlPath=none"]
BENCH = "F:/UE/Benchmarks/Task8"
REMOTE = "F:/UE/Projects/StrawberrySim"
# The station listens on its host loopback. No SITL namespace is forwarded.
OBSERVER_FORWARD = "127.0.0.1:18785:127.0.0.1:18785"
GUARD = r"""
$ErrorActionPreference='Stop'
$ProgressPreference='SilentlyContinue'
[Console]::OutputEncoding=[Text.UTF8Encoding]::new($false)
if ($env:COMPUTERNAME -ne 'DESKTOP-3J213R3' -or
    $env:SSH_CONNECTION -notmatch '^10\.10\.10\.1 \d+ 10\.10\.10\.2 22$') {throw 'Wrong host or link'}
$p='F:\UE\Projects\StrawberrySim'
$b='F:\UE\Benchmarks\Task8'
$u='F:\Epic Games\UE_5.9\Engine'
"""
# Only source roots and generated farm assets participate. Engine files, saved
# worlds and arbitrary user files never enter the transport.
SOURCES = ("StrawberrySim.uproject", "Config", "Source", "Shaders", "Content/Farm", "Content/Explore",
           "Content/Python/farm_material.py",
           "Plugins/Strawberry/Source",
           "Plugins/Strawberry/Strawberry.uplugin", "Plugins/Strawberry/Shaders")
IGNORED = {"Binaries", "Saved", "Intermediate", "DerivedDataCache", "__pycache__"}
SOURCE_TYPES = {".uproject", ".uplugin", ".cs", ".ini", ".cpp", ".h", ".ush", ".usf", ".ps1", ".py", ".cmd",
                ".uasset", ".umap"}
# Only the generated optical layers and metric meshes produced by export.py and bake.py.
FARM_DATA = re.compile(
    r"fuyang/aircraft/(03|04)/(geometry\.bin|scene\.json)|"
    r"(fuyang|jiande)/(((?:sample|detail)/)?(geometry\.bin|scene\.json|bounce\.json)|static\.bin|organs\.bin|"
    r"(aircraft|hall)\.jpg|(aircraft|hall|berries|slab)-(fine|relief)\.png|slab\.jpg|bracket\.png|(plate|tag|tape)-\d+\.png)"
)


def _powershell(command):
    encoded = base64.b64encode((GUARD + command).encode("utf-16-le")).decode()
    return "powershell.exe -NoProfile -NonInteractive -EncodedCommand " + encoded


def _link(control):
    if control is None:
        return LINK
    # ControlMaster=no still falls back to a new TCP connection if the socket
    # vanishes between checks. Never let that path bypass the batch preflight.
    return [*_PINNED, "-o", f"ControlPath={control}", "-o", "ControlMaster=no",
            "-o", "ProxyCommand=/bin/false", "-o", "ClearAllForwardings=yes",
            "-o", "ForwardAgent=no", "-o", "ForwardX11=no"]


def ps(command, *, check=True, tunnel=None, _control=None):
    args = ["ssh", "-T", *_link(_control)]
    if _control is not None:
        args.append("-n")  # Concurrent commands never consume the caller's stdin.
    if tunnel:
        if _control is not None:
            raise ValueError("交付连接不允许端口转发")
        args.extend(["-o", "ExitOnForwardFailure=yes", "-R", f"127.0.0.1:{tunnel}:127.0.0.1:{tunnel}"])
    return subprocess.run(
        [*args, HOST, _powershell(command)],
        check=check, stdout=subprocess.PIPE, encoding="utf-8", errors="replace",
    )


def sftp(lines, *, _control=None):
    subprocess.run(["sftp", "-q", "-b", "-", *_link(_control), HOST], input="\n".join(lines) + "\n",
                   check=True, text=True, stdout=subprocess.DEVNULL)


@contextmanager
def upload_budget(size, **channel):
    """The receiving F: drive owns the reservation, even when SFTP uses another process."""
    token = uuid.uuid4().hex
    guard = ("& 'F:/UE/Workspace/Env9/Scripts/python.exe' -B -X utf8 "
             "'F:/UE/Workspace/ros2-ardupilot-sitl-hardware/visual_simulation/ue/"
             "StrawberrySim/Source/storage_guard.py'")
    result = ps(f"{guard} --claim {token} --pid 0 --write F:/UE/Exchange {size}\n"
                "if ($LASTEXITCODE) {throw 'HZ storage preflight failed'}", **channel)
    if result.stdout:
        print(result.stdout.strip(), file=sys.stderr)
    try:
        yield
    finally:
        try:
            ps(f"{guard} --release {token}\nif ($LASTEXITCODE) {{throw 'HZ release failed'}}", **channel)
        except (OSError, subprocess.CalledProcessError) as exc:
            print(f"HZ 容量预留 {token} 未确认释放，最长保留 24 小时 · {exc}", file=sys.stderr)


def _verify_route():
    route = subprocess.check_output(
        ["ip", "route", "get", "10.10.10.2", "from", "10.10.10.1"], text=True
    )
    if " dev enp5s0 " not in route:
        raise RuntimeError(route)


def verify_link():
    """Require the direct cable and pinned host, even for a read-only observer."""
    _verify_route()
    print(ps("hostname; $env:SSH_CONNECTION").stdout.strip(), flush=True)


# Both one-shot and batch sessions must verify the same benchmark and SDK files.
_PROBES = ["ls -l /F:/UE/Task8/SHA256SUMS.txt",
           'ls -l "/F:/Epic Games/UE_5.9/Engine/Build/BatchFiles/Build.bat"']


def preflight():
    """Only the development workflows require the SDK and benchmark workspace."""
    verify_link()
    sftp(_PROBES)


@contextmanager
def archive_connection():
    """Keep one guarded SSH session alive on the caller's stdin pipe, without a daemon."""
    _verify_route()
    # A fresh 0700 directory per connection keeps concurrent and retired sockets distinct.
    with tempfile.TemporaryDirectory(prefix="hz-", dir="/tmp") as folder:
        control = Path(folder) / "cable"
        args = ["ssh", "-T", *_PINNED, "-o", "ProxyCommand=none", "-o", "ClearAllForwardings=yes",
                "-o", "ForwardAgent=no", "-o", "ForwardX11=no", "-o", "ControlPersist=no",
                "-o", "ControlMaster=yes", "-o", f"ControlPath={control}", HOST]
        # The marker follows GUARD on this exact connection. EOF also releases it if the caller dies.
        command = _powershell("[Console]::WriteLine('HZ-CABLE-OK'); [Console]::Out.Flush(); $null=[Console]::ReadLine()")
        with subprocess.Popen([*args, command], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                              encoding="utf-8") as master:
            try:
                if master.stdout.readline().strip() != "HZ-CABLE-OK" or not control.is_socket():
                    raise RuntimeError("HZ 专线或控制连接未通过核验")
                sftp(_PROBES, _control=control)
                yield control, master
            finally:
                if master.poll() is None:
                    master.terminate()


def digest(path):
    with path.open("rb") as src:
        return hashlib.file_digest(src, "sha256").hexdigest()


def files_at(root, roots):
    """Skip unrelated media, editor caches and symbolic links before hashing."""
    local = {}
    for item in roots:
        base = root / item
        for file in [base] if base.is_file() else base.rglob("*"):
            relative = file.relative_to(root)
            if not file.is_file() or IGNORED.intersection(relative.parts):
                continue
            if relative.parts[0] in ("fuyang", "jiande"):
                if not FARM_DATA.fullmatch(relative.as_posix()):
                    continue
            elif relative.parts[:2] == ("Content", "Explore"):
                if file.suffix not in {".jpg", ".otf"} and file.name != "OFL.txt":
                    continue
            elif file.suffix not in SOURCE_TYPES:
                continue
            if file.resolve() != root.resolve() / relative:
                raise ValueError(relative)
            local[relative.as_posix()] = digest(file)
    return local


def inventory(remote, roots):
    paths = ",".join(f"'{path}'" for path in roots)
    result = ps(r"""
$root='""" + remote.replace("/", "\\") + r"""'
$hashes=@{}
foreach ($name in @(""" + paths + r""")) {
    $src=Join-Path $root $name
    if (Test-Path -LiteralPath $src) {
        Get-ChildItem -LiteralPath $src -Recurse -File | ForEach-Object {
            $rel=$_.FullName.Substring($root.Length+1).Replace('\','/')
            $hashes[$rel]=@((Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash.ToLower(), $_.Length)
        }
    }
}
ConvertTo-Json -InputObject $hashes -Compress
""")
    rows = json.loads(result.stdout)
    return {n: v[0] for n, v in rows.items()}, {n: v[1] for n, v in rows.items()}


def changed(source, target, base):
    """Send only new paths and changes based on the last shared copy."""
    conflicts = [n for n, h in source.items() if n in target and target[n] not in (h, base.get(n))]
    if conflicts:
        raise RuntimeError(f"保留两端差异，未覆盖 {conflicts}")
    return {name: h for name, h in source.items() if target.get(name) != h}


def safe_name(name):
    if not re.fullmatch(r"[\w./-]+", name) or any(p in ("", ".", "..") for p in name.split("/")):
        raise ValueError(name)
    return name


def fetch(source, dest, items, base, sizes):
    """Fetch verified files through a temporary sibling, leaving local edits intact."""
    current = {}
    for n in items:
        path = dest / safe_name(n)
        if path.resolve() != dest.resolve() / n:
            raise ValueError(n)
        if path.is_file():
            current[n] = digest(path)
    changes = changed(items, current, base)
    if not changes:
        return
    with storage_guard.reserve([(dest, sum(sizes[n] for n in changes))]):
        dest.mkdir(exist_ok=True, parents=True)
        with tempfile.TemporaryDirectory(dir=dest) as temp:
            _fetch_changes(source, dest, changes, temp)


def _fetch_changes(source, dest, changes, temp):
    """Stage and verify all changes inside the reserved destination."""
    lines = []
    for n in changes:
        (Path(temp) / n).parent.mkdir(exist_ok=True, parents=True)
        lines.append(f'get "/{source}/{n}" "{temp}/{n}"')
    sftp(lines)
    for n, h in changes.items():
        file = Path(temp) / n
        if digest(file) != h:
            raise RuntimeError(n)
        (dest / n).parent.mkdir(exist_ok=True, parents=True)
        # Windows SFTP assigns executable bits to binary materials and images.
        file.chmod(0o644)
        file.replace(dest / n)


def sync(local, remote, roots, state, *, pull=False):
    """Compare two manifests, then recheck each changed path on HZ before copying."""
    state.parent.mkdir(parents=True, exist_ok=True)
    base = json.loads(state.read_text()) if state.exists() else {}
    here = files_at(local, roots)
    there, sizes = inventory(remote, roots)
    if pull:
        there = {n: h for n, h in there.items() if n.startswith("Content/Farm/") and
                 n.endswith((".umap", ".uasset"))}
        fetch(remote, local, there, base, sizes)
        base.update(there)
    else:
        changes = changed(here, there, base)
        print(f"{remote}  {len(changes)}/{len(here)} 待同步，保留 {len(there.keys()-here.keys())} 个远端独有文件",
              flush=True)
        if changes:
            # Local TAR and remote TAR plus the expanded transfer tree can coexist.
            size = 10240 + sum((local / n).stat().st_size + 4096 for n in changes)
            with storage_guard.reserve([(tempfile.gettempdir(), size)]), upload_budget(size * 2), \
                    tempfile.TemporaryDirectory() as tmp:
                name = Path(tmp).name
                archive = Path(tmp) / "source.tar"
                manifest = Path(tmp) / "check.json"
                manifest.write_text(json.dumps([{"path": safe_name(n), "sha": h, "old": there.get(n)}
                                                for n, h in changes.items()]))
                with tarfile.open(archive, "w") as out:
                    out.add(manifest, "check.json")
                    for n in changes:
                        out.add(local / n, "src/" + n)
                sha = digest(archive)
                sftp([f'put "{archive}" "/{BENCH}/{name}.tar"'])
                ps(r"""
$root='""" + remote + r"""'
$temp=Join-Path $b '""" + name + r"""'
if ((Get-FileHash "$temp.tar").Hash -ne '""" + sha + r"""') {throw 'Upload hash'}
New-Item -ItemType Directory $temp | Out-Null
tar -xf "$temp.tar" -C $temp
if ($LASTEXITCODE -ne 0) {throw 'tar'}
$files=Get-Content "$temp\check.json" -Raw | ConvertFrom-Json
foreach ($f in $files) {
    $dst=Join-Path $root $f.path
    $old=if (Test-Path -LiteralPath $dst) {(Get-FileHash -LiteralPath $dst).Hash}
    if ($old -ne $f.old) {throw "Concurrent change $dst"}
}
foreach ($f in $files) {
    $dst=Join-Path $root $f.path
    New-Item -ItemType Directory (Split-Path $dst) -Force | Out-Null
    Move-Item -LiteralPath "$temp\src\$($f.path)" -Destination $dst -Force
    if ((Get-FileHash -LiteralPath $dst).Hash -ne $f.sha) {throw "Mismatch $dst"}
}
Remove-Item -LiteralPath "$temp.tar"
Remove-Item -LiteralPath $temp -Recurse
""")
        base.update(here)
    state.write_text(json.dumps(base, sort_keys=True, indent=2) + "\n")


def collect(name, output):
    """Collect just this run, including failed builds and partially completed captures."""
    root = BENCH + "/" + name
    files, sizes = inventory(root, ["."])
    fetch(root, output / name, {n: h for n, h in files.items()
          if n.endswith((".png", ".jpg", ".txt", ".log", ".rc", ".jsonl", ".csv", ".mp4", ".json", ".tar"))}, {}, sizes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--observer-only", action="store_true", help="Forward only the Qt observer on 18785, without syncing files")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--data", type=Path, help="Only the generated farm data, no private media")
    parser.add_argument("--run", help="Unique directory for this run")
    parser.add_argument("--build", action="store_true")
    parser.add_argument("--materials", action="store_true")
    parser.add_argument("--capture", action="store_true")
    parser.add_argument("--measure", action="store_true", help="Collect per-process GPU counters during capture")
    parser.add_argument("--window", action="store_true", help="Render to a real window and record Present events when measuring")
    parser.add_argument("--package", choices=("Linux", "Win64"))
    parser.add_argument("--game", help="Capture a previously packaged Win64 run, without rebuilding the editor")
    parser.add_argument("--tunnel", type=int)
    parser.add_argument("--get", action="store_true", help="Only collect an existing --run")
    parser.add_argument("args", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    if args.observer_only:
        if sys.argv[1:] != ["--observer-only"]:
            parser.error("--observer-only must be used alone")
        verify_link()
        # Replace this process so closing the terminal cannot orphan the forward.
        print("启动 HZ 观察隧道 · 127.0.0.1:18785 · Ctrl+C 关闭", flush=True)
        return os.execvp("ssh", ["ssh", "-T", "-N", *LINK, "-o", "ExitOnForwardFailure=yes",
                                 "-R", OBSERVER_FORWARD, HOST])
    if args.output is None:
        parser.error("provide --output")
    if args.run and not re.fullmatch(r"[A-Za-z0-9_-]+", args.run):
        parser.error("invalid run name")
    if args.game and (not re.fullmatch(r"[A-Za-z0-9_-]+", args.game) or not args.run or
                      args.build or args.materials or args.capture or args.package or args.get):
        parser.error("--game requires --run and is an independent capture")
    if (args.get or args.build or args.materials or args.capture or args.package) and not args.run:
        parser.error("provide --run")
    if (args.measure or args.window) and not (args.capture or args.game):
        parser.error("measurement and window switches require --capture or --game")
    preflight()
    if args.get:
        return collect(args.run, args.output)
    ps("New-Item -ItemType Directory -Force $b,$p | Out-Null")
    state = PROJECT / "Saved" / "hz.json"
    sync(PROJECT, REMOTE, SOURCES, state)
    if args.data:
        sync(args.data, BENCH + "/data", ("fuyang", "jiande"), state.with_name("data.json"))
    if not args.run:
        return
    switches = " ".join("-" + k for k in ("build", "materials", "capture", "measure", "window") if getattr(args, k))
    if args.package:
        switches += f" -Package {args.package}"
    if args.game:
        switches += f" -Game {args.game}"
    flags = [flag for flag in args.args if flag != "--"]
    if any(not re.fullmatch(r"-[a-zA-Z][\w]*(=[\w.,:/+-]+)?", f) for f in flags):
        parser.error("invalid UE option")
    options = ",".join("'" + f + "'" for f in flags)
    result = ps(f"& \"$p\\Source\\run.ps1\" -Name '{args.run}' {switches} -Options @({options})\n"
                "exit $LASTEXITCODE", check=False, tunnel=args.tunnel)
    print(result.stdout[-2200:], flush=True)
    collect(args.run, args.output)
    if result.returncode:
        raise SystemExit(result.returncode)
    if args.materials:
        sync(PROJECT, REMOTE, ("Content/Farm",), state, pull=True)


if __name__ == "__main__":
    main()
