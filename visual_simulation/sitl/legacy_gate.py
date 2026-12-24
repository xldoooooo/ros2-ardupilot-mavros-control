"""Audit the original straight-line regression before its first SITL takeoff.

This file is copied outside the clean checkout. Use only the standard library
so the test still proves independence from the visual simulator.
"""

import json
import os
import re
import runpy
import socket
import subprocess
import sys
from pathlib import Path


def _namespace():
    if (
        os.getuid() != 0
        or [name for _, name in socket.if_nameindex()] != ["lo"]
        or subprocess.check_output(["ip", "route"]).strip()
        or os.getenv("ROS_DOMAIN_ID") != "231"
        or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
    ):
        raise RuntimeError("轻量验证需要仅回环的隔离仿真环境与 ROS 231 / LOCALHOST")


def _owner(pid):
    process = Path("/proc", pid)
    exe = (process / "exe").resolve(strict=True)
    if exe == Path(sys.executable).resolve():
        # MAVProxy is an installed Python script rather than a native executable.
        argv = (process / "cmdline").read_bytes().decode().split("\0")
        if str(Path.cwd() / ".venv/bin/mavproxy.py") in argv:
            return "MAVProxy"
    if exe == Path.home().parent / "ardupilot/build/sitl/bin/arducopter":
        return "SITL"
    if exe == Path("/opt/ros/jazzy/lib/mavros/mavros_node"):
        return "MAVROS"
    raise RuntimeError(f"非本轮仿真进程 {pid} {exe}")


def verify_links(tcp, udp):
    """Require both ends of both loopback links, with one shared simulator PID."""
    for row in (tcp + "\n" + udp).splitlines():
        if any(not s.startswith(("127.", "[::1]:")) for s in row.split()[2:4]):
            raise RuntimeError(f"轻量验证存在非回环连接 {row}")
    rows = [row.split() for row in tcp.splitlines()]
    owners = {}
    for port, client in ((5760, "MAVProxy"), (5762, "MAVROS")):
        peers = set()
        for column, role in ((2, "SITL"), (3, client)):
            matches = [row for row in rows if row[column] == f"127.0.0.1:{port}"]
            pids = re.findall(r"pid=(\d+),", " ".join(matches[0])) if len(matches) == 1 else []
            if len(pids) != 1 or _owner(pids[0]) != role or owners.get(role, pids[0]) != pids[0]:
                raise RuntimeError(f"未确认 {port} 端点归属 {role} {matches}")
            owners[role] = pids[0]
            peers.add(matches[0][3 if column == 2 else 2])
        if len(peers) != 1:
            raise RuntimeError(f"{port} 两端连接不匹配 {peers}")
    return owners


def _preflight(frame, event, arg):
    # Inspect the original entry point without changing archived code or flight parameters.
    if event != "call" or frame.f_code.co_name != "request_takeoff":
        return
    sys.setprofile(None)
    _namespace()
    controller = frame.f_locals["self"]
    if controller.domain_id != 231 or controller.discovery_range != "LOCALHOST":
        raise RuntimeError("轻量验证的地面客户端未使用 ROS 231 / LOCALHOST")
    tcp, udp = (subprocess.check_output(["ss", flag, "state", "established"], text=True)
                for flag in ("-Hntp", "-Hnup"))
    owners = verify_links(tcp, udp)
    snapshot = {"tcp": tcp, "udp": udp, "owners": owners, "domain": 231, "discovery": "LOCALHOST"}
    (Path.home() / "gate.json").write_text(json.dumps(snapshot, indent=2), encoding="utf-8")
    print("已核实轻量仿真链路", owners, flush=True)


if __name__ == "__main__":
    _namespace()
    if subprocess.check_output(["ss", "-Hntl", "sport = :5760 or sport = :5762"]).strip():
        raise RuntimeError("仿真隔离区中已有飞控端口")
    sys.argv = sys.argv[1:]
    sys.setprofile(_preflight)
    runpy.run_path(sys.argv[0], run_name="__main__")
