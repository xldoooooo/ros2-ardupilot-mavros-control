"""独立仿真媒体：循环发布样例 RTSP，并返回现有文件的 FTP 虚拟路径。

默认读取 config/ground/simulation_media.json，example 仅为模板。
不启动媒体服务、不去畸变，也不把样例视频宣称为本轮飞行录像。
"""

from __future__ import annotations

import json
import os
import random
import re
import subprocess
import threading
from collections.abc import Iterable
from contextlib import closing
from dataclasses import dataclass
from http.client import HTTPConnection, HTTPException
from pathlib import Path, PurePosixPath
from tempfile import TemporaryDirectory
from urllib.parse import urlsplit

from ..event_log import EventLog

# 相对配置路径以仓库为基准，不受 GUI 的工作目录影响。
_PROJECT = Path(__file__).resolve().parents[2]
# 只枚举常见视频容器，避免误报临时文件与元数据。
_VIDEO_SUFFIXES = {".mp4", ".mkv", ".mov", ".avi", ".m4v", ".ts"}
# 照片上报允许现有 JPG 与其他常见静态图片格式。
_PICTURE_SUFFIXES = {".jpg", ".jpeg", ".png", ".webp", ".bmp"}
# 发布失败稍后尝试下一片段，取消事件可立即打断等待。
_RETRY_SECONDS = 2.0
# 探测本地媒体允许较宽松超时，真正播放不限制片长。
_PROBE_SECONDS = 15.0


def _path(value: str | Path, base: Path | None = None) -> Path:
    """展开用户目录、环境变量与相对路径。"""
    if not isinstance(value, (Path, str)) or not str(value).strip():
        raise ValueError("目录或配置路径不能为空")
    path = Path(os.path.expandvars(str(value))).expanduser()
    if base is not None:
        # 保留样例子目录本身的名称，避免将越界链接提前解析成另一个任务的正常目录。
        return path if path.is_absolute() else base / path
    return (path if path.is_absolute() else _PROJECT / path).resolve()


@dataclass(frozen=True)
class SampleFiles:
    """冻结本轮样例目录和 FTP 前缀，实际交付时仍检查文件是否存在。"""

    public_root: Path | None
    videos_dir: Path | None
    pictures_dir: Path | None
    ftp_prefix: str | None
    _events: EventLog

    def _files(self, directory: Path | None, suffixes: set[str]) -> list[Path]:
        """只允许指定样例目录内的非空文件，拒绝重定向到其他任务目录。"""
        if directory is None or self.public_root is None:
            return []
        try:
            directory.relative_to(self.public_root)
            if directory.resolve() != directory:
                raise ValueError("样例目录已被重定向")
            files = []
            for candidate in sorted(directory.rglob("*")):
                if candidate.suffix.lower() not in suffixes:
                    continue
                try:
                    path = candidate.resolve(strict=True)
                    path.relative_to(directory)
                    if any(ch in str(path) for ch in "\r\n\\"):
                        continue
                    if path.suffix.lower() in suffixes and path.is_file() and path.stat().st_size:
                        files.append(path)
                except (OSError, ValueError, RuntimeError):
                    continue
            return files
        except (OSError, ValueError, RuntimeError) as exc:
            self._events.warn("simulation-media", f"无法读取公开媒体目录 {directory}，{exc}")
            return []

    def _ftp_path(self, path: Path) -> str:
        """转换已检查的本地文件为 FTP 虚拟根路径，不添加主机或协议。"""
        if self.public_root is None or self.ftp_prefix is None:
            return ""
        return str(PurePosixPath("/") / self.ftp_prefix / path.relative_to(self.public_root))

    def videos(self) -> list[Path]:
        """发布和文件结算使用同一份样例范围。"""
        return self._files(self.videos_dir, _VIDEO_SUFFIXES)

    def photo_path(self) -> str:
        """随机选择一张现有图片，缺图时交给本轮任务结算失败。"""
        pictures = self._files(self.pictures_dir, _PICTURE_SUFFIXES)
        if not pictures:
            self._events.warn("simulation-media", f"没有仿真图片 {self.pictures_dir}")
            return ""
        return self._ftp_path(random.choice(pictures))

    def completion_payload(self, *, required_photos: Iterable[str] = ()) -> dict[str, str]:
        """复核本轮已选照片和实际视频，缺失的交付项返回空路径。"""
        videos = self.videos()
        pictures = self._files(self.pictures_dir, _PICTURE_SUFFIXES)
        folder = self._ftp_path(self.pictures_dir) if pictures and self.pictures_dir else ""
        required = set(required_photos)
        if required and not required.issubset(self._ftp_path(path) for path in pictures):
            folder = ""
        if not videos or not folder:
            self._events.warn("simulation-media", "仿真交付资源不完整，缺失项返回空路径")
        return {
            "videoPath": self._ftp_path(random.choice(videos)) if videos else "",
            "JPGPath": folder.rstrip("/") + "/" if folder else "",
        }


def _query(api: HTTPConnection, name: str) -> dict:
    """直连现有回环 MediaMTX API，不经现场代理或 HTTP 重定向。"""
    api.request("GET", f"/v3/{name}")
    response = api.getresponse()
    if response.status != 200:
        raise ValueError(f"无法核实 RTSP 路径，MediaMTX 返回 HTTP {response.status}")
    result = json.load(response)
    if not isinstance(result, dict):
        raise TypeError("无法核实 RTSP 路径，MediaMTX 响应格式错误")
    return result


def _paths(api: HTTPConnection, name: str) -> list[dict]:
    """列表缺页或不可识别时，不能将目标误判为空闲。"""
    data = _query(api, name)
    items = data.get("items")
    if (not isinstance(items, list) or data.get("itemCount") != len(items)
            or not all(isinstance(item, dict) and isinstance(item.get("name"), str) for item in items)):
        raise ValueError("无法核实 RTSP 路径，MediaMTX 路径列表不完整")
    return items


def _require_idle(rtsp_url: str, api_port: int | None) -> None:
    """核实目标属于本机服务，并由服务端禁止检查与发布间的抢占。"""
    url = urlsplit(rtsp_url)
    path = url.path.removeprefix("/")
    if (url.scheme not in {"rtsp", "rtsps"} or url.hostname not in {"localhost", "127.0.0.1", "::1"}
            or not url.port or not path or path.startswith("/") or PurePosixPath(path).as_posix() != path
            or ".." in PurePosixPath(path).parts
            or type(api_port) is not int or not 0 < api_port <= 65535):
        raise ValueError("无法核实 RTSP 路径，请配置本机 rtsp_url 和 mediamtx_api_port")
    with closing(HTTPConnection("127.0.0.1", api_port, timeout=2)) as api:
        server = _query(api, "config/global/get")
        host, _, port = str(server.get(f"{url.scheme}Address", "")).rpartition(":")
        modes = {"optional", "strict" if url.scheme == "rtsps" else "no"}
        if (server.get("rtsp") is not True or server.get("rtspEncryption") not in modes
                or host.strip("[]") not in {"", "0.0.0.0", "::", "localhost", url.hostname} or port != str(url.port)):
            raise ValueError("RTSP 发布端口与本机 MediaMTX 不匹配")
        rules = []
        for item in _paths(api, "config/paths/list"):
            name = item["name"]
            if name in {path, "all", "all_others"} or name.startswith("~") and re.search(name[1:], path):
                rules.append(item)
        if not rules or any(rule.get("source") != "publisher" or rule.get("overridePublisher") is not False
                            for rule in rules):
            raise ValueError(f"RTSP 路径 /{path} 未确认禁止覆盖发布者")
        for item in _paths(api, "paths/list"):
            if item["name"] == path and (item.get("ready") is not False or item.get("online")
                                         or item.get("source", True) is not None):
                raise ValueError(f"RTSP 路径 /{path} 已占用，保留原发布者")


class SimulationMedia:
    """仅由父任务控制启停，不依赖飞控、ROS 或 GUI。"""

    def __init__(self, event_log: EventLog, config_path: str | Path | None = None) -> None:
        """读取配置；不启动线程、进程或网络连接。"""
        self._events = event_log
        self._condition = threading.Condition()
        self._thread: threading.Thread | None = None
        self._process: subprocess.Popen | None = None
        self._cancel = threading.Event()
        self._running = False
        self._closed = False
        self._samples: SampleFiles | None = None
        # 显式隔离配置自包含。配置缺失或有误也不能借用现场媒体服务。
        selected = config_path if config_path is not None else os.getenv("SIMULATION_MEDIA_CONFIG")
        if selected is None:
            media = self._read_config(os.getenv("GROUND_MEDIA_CONFIG", "config/ground/media.json"))
            config = self._read_config("config/ground/simulation_media.json")
            root = config.get("root", media.get("root", "~/Media/ardupilot"))
            port = config.get("rtsp_port", media.get("rtsp_port", 8554))
            self.rtsp_url = str(config.get("rtsp_url") or f"rtsp://127.0.0.1:{port}/uav002/rectified")
            self._api_port = config.get("mediamtx_api_port", media.get("mediamtx_api_port", 9997))
        else:
            media = {}
            config = self._read_config(selected, required=True)
            root = config.get("root")
            self.rtsp_url = str(config.get("rtsp_url") or "")
            self._api_port = config.get("mediamtx_api_port")
        self._fps = config.get("fps")
        self._bitrate = str(config.get("bitrate", "10M"))
        remote = config.get("remote_ftp", media.get("remote_ftp")) or {}
        self._ftp_prefix = ""
        if isinstance(remote, dict) and remote.get("enabled"):
            self._ftp_prefix = str(remote.get("path_prefix", "")).strip("/")
        if (not isinstance(remote, dict) or ".." in PurePosixPath(self._ftp_prefix).parts
                or any(ch in self._ftp_prefix for ch in "\r\n\x00\\")):
            self._events.warn("simulation-media", "FTP 虚拟路径前缀无效，不能交付仿真样例")
            self._ftp_prefix = None
        self.public_root = self.videos_dir = self.pictures_dir = None
        try:
            if config.get("public_root"):
                self.public_root = _path(config["public_root"])
            elif root:
                self.public_root = _path(Path(root) / "public")
            else:
                raise ValueError("请配置 root 或 public_root")
            self.videos_dir = _path(config.get("videos_dir", "examples/videos"), self.public_root)
            self.pictures_dir = _path(config.get("pictures_dir", "examples/pictures"), self.public_root)
        except (OSError, ValueError, TypeError, RuntimeError) as exc:
            self._events.warn("simulation-media", f"仿真样例目录无效，{exc}")

    def _read_config(self, path: str | Path, *, required: bool = False) -> dict:
        """默认配置缺省可用，显式配置读取失败仅停用相应仿真媒体。"""
        try:
            value = json.loads(_path(path).read_text(encoding="utf-8"))
            if not isinstance(value, dict):
                raise TypeError("配置顶层必须是 JSON 对象")
            return value
        except (OSError, ValueError, RuntimeError, TypeError) as exc:
            if required or not isinstance(exc, FileNotFoundError):
                self._events.warn("simulation-media", f"配置读取失败 {path}，{exc}")
            return {}

    def start(self, files: SampleFiles | None = None) -> None:
        """非阻塞开始循环发布；重复调用不重复创建发布者。"""
        with self._condition:
            if self._closed or self._running:
                return
            self._cancel = threading.Event()
            self._samples = files or self.freeze()
            self._running = True
            if self._thread is None:
                self._thread = threading.Thread(
                    target=self._run, name="simulation-media", daemon=True,
                )
                self._thread.start()
            self._condition.notify_all()

    def stop(self) -> None:
        """立即取消并杀掉自己的探测或发布进程，不在 GUI 线程等待。"""
        with self._condition:
            self._running = False
            self._cancel.set()
            self._kill_process()

    def close(self) -> None:
        """退出时取消并等待工作线程回收；关闭后不能再次启动。"""
        with self._condition:
            self._closed = True
            self._running = False
            self._cancel.set()
            self._kill_process()
            self._condition.notify_all()
            thread = self._thread
        if thread is not None and thread is not threading.current_thread():
            thread.join()

    def _kill_process(self) -> None:
        """在状态锁内只操作已持有的子进程，绝不按名称或端口杀进程。"""
        if self._process is not None:
            try:
                self._process.kill()
            except ProcessLookupError:
                pass

    def freeze(self) -> SampleFiles:
        """在 03 接单时绑定本轮样例来源，不缓存文件存在性。"""
        return SampleFiles(self.public_root, self.videos_dir, self.pictures_dir, self._ftp_prefix, self._events)

    def photo_path(self) -> str:
        return self.freeze().photo_path()

    def completion_payload(self, *, required_photos: Iterable[str] = ()) -> dict[str, str]:
        return self.freeze().completion_payload(required_photos=required_photos)

    def _execute(
        self, args: list[str], cancel: threading.Event, *, probe: bool = False,
    ) -> tuple[int, str, str]:
        """后台执行一个自有进程；覆盖 stop 与 Popen 交错时的取消窗口。"""
        if cancel.is_set():
            return -1, "", ""
        process = subprocess.Popen(
            args, stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE if probe else subprocess.DEVNULL,
            stderr=subprocess.PIPE, text=True, encoding="utf-8", errors="replace",
        )
        with self._condition:
            self._process = process
            # stop 可能发生在进程创建期间，旧轮次不能逃逸或覆盖新轮次。
            if cancel.is_set():
                self._kill_process()
        try:
            try:
                output, error = process.communicate(timeout=_PROBE_SECONDS if probe else None)
            except subprocess.TimeoutExpired:
                process.kill()
                output, error = process.communicate()
                error = f"媒体探测超时；{error}"
            return process.returncode, output or "", error or ""
        finally:
            with self._condition:
                if self._process is process:
                    self._process = None

    def _publish(self, videos: list[Path], cancel: threading.Event) -> bool:
        """同编码及流参数的片段用单进程循环；H.264 复用，其他编码转为 H.264。"""
        video = videos[0]
        code, codec, error = self._execute([
            "ffprobe", "-v", "error", "-select_streams", "v:0",
            "-show_entries", "stream=codec_name", "-of", "csv=p=0", str(video),
        ], cancel, probe=True)
        if cancel.is_set():
            return False
        if code or not codec.strip():
            self._events.warn("simulation-media", f"无法探测视频 {video.name}：{error[-2000:]}")
            return False
        encoding = ["-c:v", "copy"] if codec.strip() == "h264" and not self._fps else [
            "-c:v", "libx264", "-preset", "veryfast", "-tune", "zerolatency",
            "-pix_fmt", "yuv420p", "-threads", "2",
        ]
        if self._fps:
            # 仅统一直播编码，源文件和 FTP 样例保持原样。
            encoding += ["-vf", f"scale=1920:1080,fps={float(self._fps)}",
                         "-b:v", self._bitrate, "-g", str(round(float(self._fps) * 2)), "-bf", "0"]
        target = self.rtsp_url
        _require_idle(target, self._api_port)
        if cancel.is_set():
            return False
        self._events.info(
            "simulation-media",
            f"尝试连续发布 {len(videos)} 个仿真片段，从 {video.name} 开始（{encoding[1]}）",
        )
        # concat 与输入循环保持同一 RTSP 连接，切片和回到首片均不重建发布者。
        with TemporaryDirectory(prefix="simulation-media-") as directory:
            playlist = Path(directory) / "playlist.ffconcat"
            entries = ["file '" + str(path).replace("'", "'\\''") + "'" for path in videos]
            playlist.write_text("ffconcat version 1.0\n" + "\n".join(entries) + "\n", encoding="utf-8")
            code, _, error = self._execute([
                "ffmpeg", "-hide_banner", "-loglevel", "error", "-nostdin",
                "-re", "-stream_loop", "-1", "-f", "concat", "-safe", "0", "-i", str(playlist),
                "-map", "0:v:0", "-an", "-sn", "-dn",
                *encoding, "-f", "rtsp", "-rtsp_transport", "tcp", target,
            ], cancel)
        if code and not cancel.is_set():
            self._events.warn("simulation-media", f"RTSP 发布失败 {video.name}：{error[-2000:]}")
        return code == 0

    def _play(self, cancel: threading.Event, files: SampleFiles | None = None) -> None:
        """单轮只发布冻结目录内的视频，重复推流前再次核实路径占用。"""
        files = files or self.freeze()
        while not cancel.is_set():
            videos = files.videos()
            if not videos:
                self._events.warn("simulation-media", f"没有仿真视频 {files.videos_dir}")
                return
            if not self._publish(videos, cancel) and cancel.wait(_RETRY_SECONDS):
                return

    def _run(self) -> None:
        """每轮只启动一次，冲突后等本轮 stop，避免每次状态刷新都重试。"""
        cancel = None
        while True:
            with self._condition:
                self._condition.wait_for(lambda prev=cancel: self._closed or self._running and self._cancel is not prev)
                if self._closed:
                    return
                cancel, files = self._cancel, self._samples
            try:
                self._play(cancel, files)
            except (OSError, ValueError, TypeError, HTTPException, re.error) as exc:
                if not cancel.is_set():
                    self._events.warn("simulation-media", f"本轮样例推流已停，文件交付独立处理。{exc}")
