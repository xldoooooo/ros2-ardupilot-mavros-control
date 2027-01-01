"""数字孪生的本地值通道。界面只发送整份显示快照，不等待观察进程。
工作进程另建进程组，标准输入是单独的消息套接字，未继承任何控制描述符。
"""

import json
import os
import signal
import socket
import subprocess
import sys
import threading
from pathlib import Path

from ..config import PROJECT_ROOT

# Each datagram has one bounded JSON snapshot. Old datagrams can be discarded independently.
MAX_MESSAGE = 192 * 1024


def _reap(process):
    """先让观察进程通过 EOF 退出。只在本轮工作进程仍是组长时清理卡住的子树。"""
    try:
        process.wait(timeout=45)
    except subprocess.TimeoutExpired:
        try:
            if os.getpgid(process.pid) == process.pid:
                os.killpg(process.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        process.wait()


def _environment():
    """白名单保留桌面、图形驱动和专线 SSH 环境，不传 ROS 图、服务地址或业务凭据。"""
    keys = {"HOME", "USER", "LOGNAME", "LANG", "PATH", "DISPLAY", "XAUTHORITY", "WAYLAND_DISPLAY",
            "SSH_AUTH_SOCK", "TZ", "VISUAL_SIM_UE", "VISUAL_SIM_UE_DATA"}
    allowed = ("LC_", "XDG_", "VK_", "__GL_", "__NV_", "NVIDIA_", "VISUAL_SIM_TWIN_")
    return {k: v for k, v in os.environ.items() if k in keys or k.startswith(allowed)}


class TwinLink:
    """只传 JSON 纯值。状态返回值仅供显示，绝不转为地面站操作。"""

    def __init__(self):
        self.peer, child = socket.socketpair(type=socket.SOCK_SEQPACKET)
        try:
            self.peer.setblocking(False)
            executable = PROJECT_ROOT / ".venv/bin/python"
            self.process = subprocess.Popen(
                [str(executable if executable.is_file() else Path(sys.executable)), "-B", "-m", "visual_simulation.twin"],
                cwd=PROJECT_ROOT, stdin=child, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                close_fds=True, start_new_session=True, env=_environment(),
            )
        except OSError:
            self.peer.close()
            raise
        finally:
            child.close()

    def send(self, snapshot):
        data = json.dumps(snapshot, separators=(",", ":"), allow_nan=False, ensure_ascii=False).encode()
        if len(data) > MAX_MESSAGE:
            raise ValueError("显示快照过大，请减少点云或关闭附加图层")
        try:
            self.peer.send(data)
        except (BlockingIOError, BrokenPipeError, ConnectionResetError):
            # Drain the final status before reporting an exit, even if refresh won the race.
            pass

    def receive(self):
        """只保留最新状态，处理退出前最后一条错误提示。"""
        latest = None
        while True:
            try:
                data = self.peer.recv(MAX_MESSAGE)
            except BlockingIOError:
                return latest
            except ConnectionResetError:
                data = b""
            if not data:
                return latest or {"error": "观察工作进程已退出，请核对本机仿真依赖和程序版本"}
            latest = json.loads(data)

    def close(self):
        self.peer.close()
        threading.Thread(target=_reap, args=(self.process,), daemon=True, name="twin-exit").start()
