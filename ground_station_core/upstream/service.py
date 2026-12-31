"""可独立连接、断开与重启的上位机 WebSocket 通讯服务。"""

from __future__ import annotations

import asyncio
import contextlib
import json
import os
import threading
import time
from collections.abc import Callable, Mapping
from dataclasses import replace
from pathlib import Path
from typing import Any
from urllib.parse import urlparse

from ..waypoint_confirmation import WaypointSession
from ..waypoint_io import WaypointCollection
from ..event_log import EventLog
from ..ground_media_reader import GroundMediaReader
from ..models import (
    CommandResult,
    VideoCaptureEvent,
    VideoServiceSnapshot,
    VehicleSnapshot,
)
from .journal import RawFrameJournal
from .mapping import (
    COMMAND_MAPPINGS,
    InvalidRoute,
    UpstreamProtocolError,
    parse_command,
)
from .models import (
    CommandOrigin,
    RejectedRoute,
    SimulationCapture,
    UpstreamCommand,
    UpstreamConnectionSnapshot,
    UpstreamStandbyPolicy,
)
from .protocol import (
    command_ack,
    command_topic,
    decode_object,
    make_status,
    publish_envelope,
    status_topic,
    subscribe_envelope,
)
from .status_projector import UpstreamStatusProjector
from .simulation_media import SampleFiles, SimulationMedia


class UpstreamCommunicationService:
    """把上位机主题协议隔离在专用 asyncio 线程中的插件式服务。"""

    _RECONNECT_SECONDS = 3.0
    _HANDSHAKE_TIMEOUT_INITIAL_SECONDS = 15.0
    _HANDSHAKE_TIMEOUT_STEP_SECONDS = 5.0
    _HANDSHAKE_TIMEOUT_MAX_SECONDS = 30.0
    _OUTBOUND_LIMIT = 256
    # 降落和媒体结果跨WebSocket重连保留，发送成功后才移除；遥测不重放。
    _RETAINED_STATUSES = frozenset({"07", "08", "09", "0D"})
    # 现场上位机入口；面板保存值及环境变量仍可覆盖。
    _DEFAULT_URL = "ws://192.168.80.84:8501/s12-websocket/ws"
    _DEFAULT_CLIENT_NO = "UAV01001"

    def __init__(
        self,
        *,
        event_log: EventLog,
        on_command: Callable[[UpstreamCommand | RejectedRoute], None],
        url: str | None = None,
        client_no: str | None = None,
        auto_connect: bool | None = None,
        standby_policy: UpstreamStandbyPolicy | None = None,
        config_path: str | Path | None = None,
    ) -> None:
        """读取可覆盖配置；构造本身不创建线程或网络连接。"""
        self._events = event_log
        self._config_path = self._resolve_config_path(config_path)
        self._simulation_config = self._config_path.with_suffix(".simulation.json")
        self._explicit_station = bool(url or client_no or os.getenv("UPSTREAM_WS_URL") or os.getenv("UPSTREAM_CLIENT_NO"))
        self._normal_station: tuple[str, str, bool] | None = None
        self._station_before_temporary: tuple[str, str] | None = None
        saved = self._load_saved_configuration()
        configured_url = (
            url
            if url is not None
            else os.environ.get("UPSTREAM_WS_URL")
            or saved.get("url")
            or self._DEFAULT_URL
        )
        configured_client = (
            client_no
            if client_no is not None
            else os.environ.get("UPSTREAM_CLIENT_NO")
            or saved.get("client_no")
            or self._DEFAULT_CLIENT_NO
        )
        if auto_connect is None:
            auto_connect = os.environ.get(
                "UPSTREAM_WS_AUTO_CONNECT", "1"
            ).strip() not in {
                "0",
                "false",
                "False",
                "no",
                "NO",
            }
        try:
            self._validate_configuration(configured_url, configured_client)
        except (TypeError, ValueError, UpstreamProtocolError) as exc:
            # 配置错误只禁用自动连接，原地面站必须仍可完整启动。
            self._events.warn(
                "upstream",
                f"上位机环境配置无效，已回退为断开状态：{exc}",
            )
            configured_url = self._DEFAULT_URL
            configured_client = self._DEFAULT_CLIENT_NO
            auto_connect = False
        if standby_policy is None:
            try:
                standby_policy = self._standby_policy_from_environment()
            except ValueError as exc:
                self._events.warn(
                    "upstream",
                    f"上位机待机策略配置无效，已使用默认值：{exc}",
                )
                standby_policy = UpstreamStandbyPolicy()
        self._on_command = on_command
        self._journal = RawFrameJournal()
        self._state_lock = threading.RLock()
        self._coordinate_frame = "odom"
        self._connection_mode = ""
        self._flight_session: WaypointSession | None = None
        self._session_mode = "normal"
        self._url = configured_url.strip()
        self._client_no = configured_client.strip()
        self._desired_connected = bool(auto_connect)
        self._connected = False
        self._state = "未启动"
        self._detail = "通讯线程尚未启动"
        self._revision = 0
        self._last_connection_warning = ""
        self._last_connection_warning_at = 0.0
        self._stopping = False
        self._thread: threading.Thread | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._wake_event: asyncio.Event | None = None
        self._outbound: asyncio.Queue[dict[str, Any]] | None = None
        self._terminal_path = self._config_path.with_suffix(".terminals.json")
        self._pending_events = self._load_terminals()
        # 临时站共用同一个 writer，待发事件只在本进程内按原站补发。
        self._temporary_events: list[tuple[str, dict[str, Any]]] = []
        # 去重时同时记下收件是否来自临时站，断开后的迟到结果仍归原站。
        self._seen_commands: dict[tuple[CommandOrigin, str], bool] = {}
        for station_url, envelope in self._pending_events:
            data = envelope["data"]
            if isinstance(data.get("id"), str):
                origin = CommandOrigin(station_url, data["clientNo"], data.get("type", 0))
                self._seen_commands[origin, data["id"].lower()] = False
        self._connection_failures = 0
        self._media_warning: str | None = None
        self._media_failures = 0
        self._media_updated = 0.0
        self._media_reader = GroundMediaReader(self._observe_ground_media)
        self._simulation_media = SimulationMedia(self._events)
        self._projector = UpstreamStatusProjector(
            self._current_client_no,
            self.publish_status,
            self._events,
            standby_policy,
            emit_to=self.publish_status,
            fail_delivery=self._media_reader.fail_delivery,
            simulation_media=self._simulation_media,
        )

    @property
    def journal(self) -> RawFrameJournal:
        """返回只供独立面板读取的原始报文缓冲。"""
        return self._journal

    @property
    def command_mappings(self):
        """返回独立映射文件中的只读命令表。"""
        return COMMAND_MAPPINGS

    @property
    def standby_policy(self) -> UpstreamStandbyPolicy:
        """返回当前机库判定和巡检待机延时策略。"""
        return self._projector.standby_policy

    def set_session_mode(self, mode: str) -> None:
        """选择常规、离线手动、样例巡检或关闭媒体的仿真会话，保留旧轮待交付结果。"""
        if mode not in {"normal", "offline", "sample", "off"}:
            raise ValueError(f"不支持的上位机会话模式：{mode}")
        # 投影器会反向发布状态，不在持通讯锁时等待投影锁。
        self._projector.set_ground_media_enabled(mode == "normal")
        with self._state_lock:
            if self._session_mode == mode:
                return
            disconnect = self._end_temporary() or mode == "offline"
            if mode in ("sample", "off"):
                if self._normal_station is None:
                    self._normal_station = self._url, self._client_no, self._connected
                    # 沿用已连接站点，停止未完成的现场重试。恢复输入框不触发建连。
                    disconnect = not self._connected
                    if disconnect and not self._explicit_station:
                        saved = self._load_saved_configuration(self._simulation_config)
                        if saved:
                            try:
                                self._validate_configuration(saved.get("url", ""), saved.get("client_no", ""))
                                self._url, self._client_no = saved["url"], saved["client_no"]
                            except (ValueError, UpstreamProtocolError) as exc:
                                self._events.warn("upstream", f"仿真上位机偏好不可用 · {exc}")
            elif self._normal_station is not None:
                url, client, was_connected = self._normal_station
                # 回切只沿用仍在线的同一站点，撤销仿真中的重试和未完成的握手。
                disconnect = (disconnect or not was_connected or not self._connected
                              or (url, client) != (self._url, self._client_no))
                self._url, self._client_no = url, client
                self._normal_station = None
            self._session_mode = mode
            # 只有新客户端的权威快照能重新开启收件。切换不调用退出专用的 close。
            self._connection_mode = ""
            self._flight_session = None
            self._simulation_media.stop()
            if mode != "normal":
                self._media_reader.pause()
                self._media_warning = None
                self._media_failures = 0
                self._media_updated = 0.0
            elif self._thread is not None and self._thread.is_alive() and not self._stopping:
                self._media_reader.start()
            if disconnect:
                self._desired_connected = False
                self._connected = False
                self._connection_failures = 0
                self._state = "已断开"
                self._detail = "可手动连接上位机"
                self._revision += 1
        if disconnect:
            self._signal_loop()

    def start(self) -> None:
        """启动专用线程；默认连接失败不会阻塞或关闭地面站。"""
        with self._state_lock:
            if self._thread is not None and self._thread.is_alive():
                return
            self._stopping = False
            self._state = "启动中"
            self._detail = "正在创建上位机通讯线程"
            self._thread = threading.Thread(
                target=self._thread_main,
                name="ground-station-upstream-websocket",
                daemon=True,
            )
            self._thread.start()
            if self._session_mode == "normal":
                self._media_reader.start()
                self._events.info("upstream", "生产环境媒体路径由地面媒体目录独立更新")
            if self._session_mode == "offline":
                self._events.info("upstream", "离线仿真已禁用上位机连接与媒体服务")
                return
        self._events.info("upstream", "上位机通讯模块已随地面站启动")
        policy = self.standby_policy
        self._events.info(
            "upstream",
            "状态 01 已启用：机库阈值 "
            f"X<{policy.x_tolerance_meters:.2f} m, "
            f"Y<{policy.y_tolerance_meters:.2f} m, "
            f"Z<{policy.z_tolerance_meters:.2f} m，"
            f"巡检后延时 {policy.inspection_delay_seconds:.1f} s",
        )

    def station_inputs(self) -> tuple[str, str]:
        """重开仿真面板时，编辑框始终使用临时连接之前的站点。"""
        with self._state_lock:
            return self._station_before_temporary or (self._url, self._client_no)

    def _end_temporary(self) -> bool:
        """在状态锁内恢复原站点，不把临时连接的重试意图带回原站。"""
        if self._station_before_temporary is None:
            return False
        self._url, self._client_no = self._station_before_temporary
        self._station_before_temporary = None
        self._desired_connected = self._connected = False
        self._state, self._detail = "已断开", "临时连接已结束，已恢复原站点"
        self._connection_failures = 0
        return True

    def connect(self, url: str, client_no: str) -> None:
        """应用面板配置并请求连接；可在地面站会话外独立执行。"""
        self._request_connection(url, client_no, temporary=False)

    def connect_temporary(self, url: str, client_no: str) -> None:
        """仅隔离巡检可临时连接本机测试站，断线不重试、不保存。"""
        self._request_connection(url, client_no, temporary=True)

    def _request_connection(self, url: str, client_no: str, *, temporary: bool) -> None:
        with self._state_lock:
            if self._session_mode == "offline":
                raise ValueError("离线仿真期间不能连接上位机")
            if temporary:
                if self._session_mode not in {"sample", "off"}:
                    raise ValueError("仅隔离仿真巡检支持临时连接")
                if self._connected or self._desired_connected or self._stopping:
                    raise ValueError("请先断开当前连接或停止重试")
                self._validate_configuration(url, client_no)
                address = url.strip()
                parsed = urlparse(address)
                port = f":{parsed.port}" if parsed.port is not None else ""
                if (parsed.scheme != "ws" or parsed.netloc not in {"127.0.0.1" + port, "[::1]" + port}
                        or parsed.port == 0 or parsed.fragment or any(c.isspace() for c in address)):
                    raise ValueError("临时连接只支持 ws://127.0.0.1 或 ws://[::1] 本机回环地址")
                self._station_before_temporary = self._url, self._client_no
            else:
                self.save_configuration(url, client_no)
                self._station_before_temporary = None
            self._url = url.strip()
            self._client_no = client_no.strip()
            self._desired_connected = True
            self._connected = False
            self._state = "连接中"
            self._connection_failures = 0
            self._revision += 1
            self._detail = "已请求连接上位机"
            needs_start = self._thread is None or not self._thread.is_alive()
        if needs_start:
            self.start()
        else:
            self._signal_loop()

    def disconnect(self) -> None:
        """只关闭上位机连接，不触碰 ROS、仿真或机载控制租约。"""
        with self._state_lock:
            self._end_temporary()
            self._desired_connected = False
            self._connected = False
            self._revision += 1
            self._detail = "已请求断开上位机"
        self._signal_loop()

    def restart(self, url: str, client_no: str) -> None:
        """应用配置并强制重建一个全新的 WebSocket 会话。"""
        self.connect(url, client_no)
        self._events.info("upstream", "已请求重启上位机通讯连接")

    def save_configuration(self, url: str, client_no: str) -> None:
        """持久化面板最后填入的有效 URL 和无人机编号。"""
        self._validate_configuration(url, client_no)
        target = self._simulation_config if self._normal_station is not None else self._config_path
        try:
            payload = json.loads(target.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            payload = {}
        if not isinstance(payload, dict):
            payload = {}
        # 保留同一文件中的现场旧配置，面板重连不能抹掉恢复入口。
        payload.update({
            "url": url.strip(),
            "client_no": client_no.strip(),
        })
        temporary = target.with_name(
            f".{target.name}.{os.getpid()}.{threading.get_ident()}.tmp"
        )
        try:
            target.parent.mkdir(parents=True, exist_ok=True)
            temporary.write_text(
                json.dumps(payload, ensure_ascii=False, indent=2) + "\n",
                encoding="utf-8",
            )
            temporary.replace(target)
        except OSError as exc:
            with contextlib.suppress(OSError):
                temporary.unlink()
            self._events.warn("upstream", f"保存上位机连接配置失败：{exc}")

    def stop(self, timeout: float = 3.0) -> bool:
        """在地面站退出时限时停止插件；失败也不阻断主体清理。"""
        self._projector.finish_on_shutdown()
        self._simulation_media.close()
        media_stopped = self._media_reader.stop(timeout=min(2.0, max(0.0, timeout)))
        with self._state_lock:
            self._end_temporary()
            thread = self._thread
            if thread is None:
                return media_stopped
            self._stopping = True
            self._desired_connected = False
            self._revision += 1
        self._signal_loop()
        thread.join(timeout=max(0.0, float(timeout)))
        stopped = not thread.is_alive()
        if stopped:
            with self._state_lock:
                self._thread = None
                self._state = "已停止"
                self._detail = "上位机通讯线程已停止"
        else:
            self._events.warn("upstream", "上位机通讯线程未在退出时限内停止")
        return stopped and media_stopped

    def snapshot(self) -> UpstreamConnectionSnapshot:
        """返回面板可无锁使用的连接配置与状态副本。"""
        with self._state_lock:
            # 目录每秒轮询。多轮无新结果时撤销绿色提示，不影响媒体交付。
            stale = self._media_updated and time.monotonic() - self._media_updated > 10
            offline = self._session_mode == "offline"
            return UpstreamConnectionSnapshot(
                url=self._url,
                client_no=self._client_no,
                desired_connected=self._desired_connected,
                connected=self._connected,
                state="离线仿真" if offline else self._state,
                detail="结束离线仿真后可手动连接上位机" if offline else self._detail,
                connection_failures=self._connection_failures,
                media_error="媒体目录状态过期" if stale else self._media_warning,
                media_failures=self._media_failures,
            )

    def _load_terminals(self) -> list[tuple[str, dict[str, Any]]]:
        """只恢复未发出的巡检终态，不能从本地文件重放飞行命令。"""
        try:
            entries = json.loads(self._terminal_path.read_text(encoding="utf-8"))
            restored = []
            for url, payload in entries:
                if (isinstance(url, str) and payload["uavStatus"] in ("08", "0D")
                        and payload.get("type", 0) in (0, 1)):
                    restored.append((url, publish_envelope(payload["clientNo"], payload)))
            return restored
        except FileNotFoundError:
            return []
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self._events.error("upstream", f"巡检待发终态读取失败：{exc}")
            return []

    def _save_terminals(self) -> None:
        """在状态锁内原子替换待发清单，写盘失败仍保留内存补发。"""
        path = self._terminal_path
        tmp = path.with_suffix(f".{os.getpid()}.tmp")
        entries = [(url, msg["data"]) for url, msg in self._pending_events
                   if msg["data"]["uavStatus"] in ("08", "0D")]
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp.write_text(json.dumps(entries, ensure_ascii=False), encoding="utf-8")
            tmp.replace(path)
        except OSError as exc:
            self._events.error("upstream", f"巡检终态仅保留在内存，保存失败：{exc}")

    def publish_status(self, payload: Mapping[str, Any], destination: str = "") -> bool:
        """07/08/09/0D进入独立待发列表，其余状态只在当前连接发送。"""
        with self._state_lock:
            loop = self._loop
            queue = self._outbound
            revision = self._revision
            retained = payload.get("uavStatus") in self._RETAINED_STATUSES
            client_no = str(payload.get("clientNo") or self._client_no)
            if self._stopping:
                return False
            target = destination or self._url
            current = (target, client_no) == (self._url, self._client_no)
            temporary = self._station_before_temporary is not None
            if temporary and payload.get("type") != 1 and (not destination or not retained):
                return False
            envelope = publish_envelope(client_no, payload)
            if retained:
                origin = CommandOrigin(target, client_no, payload.get("type", 0))
                key = origin, str(payload.get("id", "")).lower()
                transient = self._seen_commands.get(key, temporary and current and origin.flight_type == 1)
                events = self._temporary_events if transient else self._pending_events
                events.append((target, envelope))
                if not transient and payload["uavStatus"] in ("08", "0D"):
                    self._save_terminals()
            elif not current or loop is None or queue is None or not self._connected or loop.is_closed():
                return False
        if loop is not None and queue is not None and not loop.is_closed():
            try:
                # 空信封只唤醒writer，业务事件不进入会被丢旧保新的遥测队列。
                loop.call_soon_threadsafe(self._queue_status, revision, {} if retained else envelope)
            except RuntimeError:
                return retained
        return True

    def _queue_status(self, revision: int, envelope: dict[str, Any]) -> None:
        """跨线程排队期间若已切站，丢弃旧遥测，保留独立待发事件。"""
        with self._state_lock:
            if revision == self._revision:
                self._queue_outbound(envelope)

    def _current_origin(self) -> CommandOrigin:
        """不带来源的旧调用者在开始关联时绑定当前站点。"""
        with self._state_lock:
            return CommandOrigin(self._url, self._client_no, int(self._connection_mode == "simulation"))

    def report_inspection_failure(
        self, command: UpstreamCommand, summary: str, *, interrupt: bool
    ) -> bool:
        """仅发送固定短语。独立拒绝的新 02 不清除正在执行的任务。"""
        if interrupt:
            self._projector.cancel_inspection()
        return self.publish_status(make_status(
            command.client_no, "0D", {"reason": summary},
            command_id=command.command_id, flight_type=command.flight_type,
        ), command.station_url)

    def report_waypoints_staged(self, command_id: str = "", *, origin: CommandOrigin | None = None) -> bool:
        """转发 GUI 成功替换航点的 02 事件。"""
        if self._session_mode == "offline":
            return False
        return self._projector.report_waypoints_staged(command_id, origin=origin)

    def freeze_samples(self) -> SampleFiles:
        """仅在本轮巡检明确启用样例时允许绑定，关闭媒体须在起飞前拒绝。"""
        if self._session_mode != "sample":
            raise ValueError("本轮仿真已关闭巡检媒体，请选择样例文件后重新启动仿真")
        return self._simulation_media.freeze()

    def begin_mission(
        self,
        ticket: int,
        kind: str,
        point_indexes: tuple[int, ...],
        *,
        source_id: str = "",
        lease_generation: int = 0,
        aircraft_id: str = "",
        command_id: str = "",
        waypoints: WaypointCollection | None = None,
        origin: CommandOrigin | None = None,
        simulation_session: str = "",
        photo_nos: tuple[str, ...] = (),
        sample_files: SampleFiles | None = None,
    ) -> None:
        """绑定原始航点类型与可靠 ticket，避免普通点被当成巡检点。"""
        if self._session_mode == "offline":
            return
        if self._session_mode == "off" and kind == "inspection":
            raise ValueError("本轮仿真已关闭巡检媒体")
        self._projector.begin_mission(
            ticket, kind, point_indexes, source_id=source_id, lease_generation=lease_generation,
            aircraft_id=aircraft_id,
            command_id=command_id, waypoints=waypoints, origin=origin or self._current_origin(),
            simulation_session=simulation_session, photo_nos=photo_nos, sample_files=sample_files,
        )

    def begin_landing(self, ticket: int, command_id: str = "", *, origin: CommandOrigin | None = None) -> None:
        """绑定由上位机触发的降落与本地可靠命令 ticket。"""
        if self._session_mode == "offline":
            return
        self._projector.begin_landing(ticket, command_id, origin=origin or self._current_origin())

    def observe_vehicle(
        self,
        snapshot: VehicleSnapshot,
        connection_mode: str,
        *,
        can_takeoff: bool = False,
        session: WaypointSession | None = None,
        sample_files: SampleFiles | None = None,
    ) -> bool:
        """投影权威快照；仅在 WebSocket 在线时开放低电量动作触发。"""
        with self._state_lock:
            mode = self._session_mode
            if mode == "offline":
                return False
            if mode != "normal" and connection_mode != "simulation":
                self._connection_mode = ""
                self._flight_session = None
                self._simulation_media.stop()
                return False
            self._coordinate_frame = snapshot.navigation_frame
            self._connection_mode = connection_mode if snapshot.connected and snapshot.onboard_available else ""
            self._flight_session = session if self._connection_mode else None
            if mode != "off" and connection_mode == "simulation" and snapshot.armed and not snapshot.on_ground:
                if mode == "sample" and sample_files is not None:
                    self._simulation_media.start(sample_files)
                else:
                    self._simulation_media.start()
            else:
                self._simulation_media.stop()
        low_power_return_required = self._projector.observe_vehicle(
            snapshot, connection_mode, can_takeoff=can_takeoff
        )
        with self._state_lock:
            connected = self._connected
        return connected and low_power_return_required

    def observe_result(self, result: CommandResult) -> None:
        """由 GUI 消费同一可靠结果，生成无重复的任务状态。"""
        if self._session_mode != "offline":
            self._projector.observe_result(result)

    def observe_video_status(self, snapshot: VideoServiceSnapshot) -> None:
        """提供机载运行状态；机载路径不作为生产环境下载入口。"""
        if self._session_mode != "offline":
            self._projector.observe_video_status(snapshot)

    def observe_video_capture(self, event: VideoCaptureEvent) -> None:
        """切换离线时仍接收现场迟到回执，仅由已暂停的原任务保存。"""
        if isinstance(event, VideoCaptureEvent):
            self._projector.observe_video_capture(event)

    def observe_simulation_capture(self, event: SimulationCapture) -> None:
        """仅接受隔离区机载触发，不把它作为现场视频完成事件。"""
        if self._session_mode == "sample":
            self._projector.observe_simulation_capture(event)

    def _observe_ground_media(
        self, records: tuple[dict[str, Any], ...], error: str
    ) -> None:
        """后台消费地面媒体快照，日志仅记录故障变化及恢复。"""
        with self._state_lock:
            if self._session_mode != "normal":
                return
            previous = self._media_warning
            self._media_warning = error
            self._media_updated = time.monotonic()
            # 成功读取时即使空库也包含 delivery_policy，后台告警与请求失败分开显示。
            self._media_failures = self._media_failures + 1 if error and not records else 0
        if error != previous:
            if error:
                reason = "地面媒体告警" if records else "地面媒体目录不可用"
                self._events.warn("upstream", f"{reason}：{error}")
            elif previous:
                self._events.info("upstream", "地面媒体目录已恢复")
        self._projector.observe_ground_media(records, error)

    def reset_runtime(self) -> None:
        """仿真或实机会话断开后清空任务事件关联。"""
        with self._state_lock:
            self._connection_mode = ""
            self._flight_session = None
        self._simulation_media.stop()
        self._projector.reset_runtime()

    def block_standby(self) -> None:
        """阻止任务组合期间发送 01。"""
        self._projector.block_standby()

    def release_standby(self) -> None:
        """重新允许符合入库条件时发送 01。"""
        self._projector.release_standby()

    def is_in_hangar(self, snapshot: VehicleSnapshot) -> bool:
        """按单一策略判定快照是否在机库阈值内。"""
        return self._projector.is_in_hangar(snapshot)

    def _thread_main(self) -> None:
        """在线程内部拥有并完整销毁 asyncio 事件循环。"""
        try:
            asyncio.run(self._supervise())
        except Exception as exc:  # noqa: BLE001 - 线程边界必须隔离所有插件故障。
            self._set_state("故障", f"通讯线程异常：{exc}", connected=False)
            self._events.error("upstream", f"上位机通讯线程异常：{exc}")
        finally:
            with self._state_lock:
                self._loop = None
                self._wake_event = None
                self._outbound = None
                self._connected = False
                self._end_temporary()

    @classmethod
    def _next_handshake_timeout(cls, current_seconds: float) -> float:
        """握手失败后递增等待时间，并限制在30秒以内。"""
        return min(
            cls._HANDSHAKE_TIMEOUT_MAX_SECONDS,
            current_seconds + cls._HANDSHAKE_TIMEOUT_STEP_SECONDS,
        )

    async def _supervise(self) -> None:
        """按期望状态监督会话，并支持配置变更、断开和限速重连。"""
        loop = asyncio.get_running_loop()
        wake_event = asyncio.Event()
        outbound: asyncio.Queue[dict[str, Any]] = asyncio.Queue(
            maxsize=self._OUTBOUND_LIMIT
        )
        with self._state_lock:
            self._loop = loop
            self._wake_event = wake_event
            self._outbound = outbound
        handshake_timeout_seconds = self._HANDSHAKE_TIMEOUT_INITIAL_SECONDS
        while True:
            with self._state_lock:
                stopping = self._stopping
                desired = self._desired_connected
                url = self._url
                client_no = self._client_no
                revision = self._revision
            if stopping:
                break
            if not desired:
                handshake_timeout_seconds = self._HANDSHAKE_TIMEOUT_INITIAL_SECONDS
                self._set_state("已断开", "未连接上位机", connected=False)
                await wake_event.wait()
                wake_event.clear()
                continue

            self._clear_outbound()
            self._set_state(
                "连接中",
                f"正在连接 {url}（握手超时 {handshake_timeout_seconds:.0f} 秒）",
                connected=False,
            )
            handshake_completed = asyncio.Event()
            session = asyncio.create_task(
                self._run_session(
                    url,
                    client_no,
                    handshake_timeout_seconds,
                    handshake_completed,
                )
            )
            wake = asyncio.create_task(wake_event.wait())
            done, _ = await asyncio.wait(
                (session, wake), return_when=asyncio.FIRST_COMPLETED
            )
            if wake in done:
                wake_event.clear()
                session.cancel()
                with contextlib.suppress(asyncio.CancelledError, Exception):
                    await session
                handshake_timeout_seconds = self._HANDSHAKE_TIMEOUT_INITIAL_SECONDS
            else:
                wake.cancel()
                with contextlib.suppress(asyncio.CancelledError):
                    await wake
                try:
                    await session
                except asyncio.CancelledError:
                    raise
                except ModuleNotFoundError:
                    handshake_timeout_seconds = self._HANDSHAKE_TIMEOUT_INITIAL_SECONDS
                    self._set_state(
                        "依赖缺失",
                        "缺少 websockets，请安装 requirements-gui.txt",
                        connected=False,
                    )
                    self._events.warn(
                        "upstream",
                        "缺少 websockets 依赖；原地面站继续运行，上位机通讯不可用",
                    )
                    with self._state_lock:
                        if self._revision == revision:
                            self._desired_connected = False
                except Exception as exc:  # noqa: BLE001 - 网络库异常需统一重连。
                    if handshake_completed.is_set():
                        handshake_timeout_seconds = (
                            self._HANDSHAKE_TIMEOUT_INITIAL_SECONDS
                        )
                    else:
                        handshake_timeout_seconds = self._next_handshake_timeout(
                            handshake_timeout_seconds
                        )
                    self._set_state("等待重连", str(exc), connected=False)
                    self._log_connection_warning(str(exc))
                else:
                    handshake_timeout_seconds = self._HANDSHAKE_TIMEOUT_INITIAL_SECONDS
            self._clear_outbound()
            with self._state_lock:
                # 迟到的断线不能覆盖后来手动应用的站点。
                if session in done and self._revision == revision and self._end_temporary():
                    self._revision += 1
                still_desired = self._desired_connected
                unchanged = self._revision == revision
            if still_desired and unchanged:
                try:
                    await asyncio.wait_for(
                        wake_event.wait(), timeout=self._RECONNECT_SECONDS
                    )
                    wake_event.clear()
                except TimeoutError:
                    pass

        self._set_state("已停止", "上位机通讯线程已停止", connected=False)

    async def _run_session(
        self,
        url: str,
        client_no: str,
        handshake_timeout_seconds: float,
        handshake_completed: asyncio.Event,
    ) -> None:
        """完成 SYSTEM/SUB_ACK 握手，再运行单读单写任务。"""
        with self._state_lock:
            if not self._desired_connected or (url, client_no) != (self._url, self._client_no):
                return
            revision = self._revision
            temporary = self._station_before_temporary is not None
        # 延迟导入保证依赖缺失时原地面站仍能 100% 启动和退出。
        import websockets

        websocket = await asyncio.wait_for(
            websockets.connect(
                url,
                # 临时模拟站始终直连回环，不读取系统代理。
                proxy=None if temporary else True,
                ping_interval=20,
                ping_timeout=20,
                close_timeout=2,
                max_size=2 * 1024 * 1024,
            ),
            timeout=handshake_timeout_seconds,
        )
        reader: asyncio.Task[None] | None = None
        writer: asyncio.Task[None] | None = None
        try:
            raw = await asyncio.wait_for(
                websocket.recv(), timeout=handshake_timeout_seconds
            )
            self._record_rx(raw)
            system = decode_object(raw)
            if system.get("type") != "SYSTEM":
                raise UpstreamProtocolError("WebSocket 首帧不是 SYSTEM")
            if self._revision != revision:
                return
            await self._send_json(websocket, subscribe_envelope(client_no))
            while True:
                raw = await asyncio.wait_for(
                    websocket.recv(), timeout=handshake_timeout_seconds
                )
                self._record_rx(raw)
                message = decode_object(raw)
                if message.get("type") == "SUB_ACK" and message.get(
                    "topic"
                ) == command_topic(client_no):
                    break
                if message.get("type") == "ERROR":
                    raise UpstreamProtocolError(
                        f"订阅控制主题失败：{message.get('msg', '未知错误')}"
                    )
            # 断开或切换离线模式可能与 SUB_ACK 同时到达，不能恢复旧会话。
            with self._state_lock:
                if self._revision != revision:
                    return
                self._set_state(
                    "已连接",
                    f"已订阅 {command_topic(client_no)}",
                    connected=True,
                )
            self._projector.connection_restored()
            handshake_completed.set()
            self._events.info("upstream", f"已连接上位机并订阅无人机 {client_no}")
            with self._state_lock:
                self._last_connection_warning = ""
            reader = asyncio.create_task(self._reader(websocket, client_no, url, revision))
            writer = asyncio.create_task(self._writer(websocket, url, client_no, revision))
            done, pending = await asyncio.wait(
                (reader, writer), return_when=asyncio.FIRST_COMPLETED
            )
            for task in pending:
                task.cancel()
            for task in pending:
                with contextlib.suppress(asyncio.CancelledError):
                    await task
            for task in done:
                task.result()
        finally:
            # 监督器因断开/重启取消本会话时，也必须回收内部读写任务；
            # 否则旧 writer 会从新会话的共享队列抢走首条确认消息。
            for task in (reader, writer):
                if task is not None and not task.done():
                    task.cancel()
            for task in (reader, writer):
                if task is not None:
                    with contextlib.suppress(asyncio.CancelledError, Exception):
                        await task
            self._set_state("已断开", "WebSocket 会话已关闭", connected=False)
            await websocket.close()

    def _duplicate_command(self, origin: CommandOrigin, data: Mapping, *, temporary: bool) -> bool:
        """起飞和巡检的 UUID 重传仍确认接收。保留独立降落的重发入口。"""
        key = origin, data.get("id", "").lower()
        with self._state_lock:
            if data["commandNo"] in ("01", "02", "03"):
                if key[1] and key in self._seen_commands:
                    return True
                self._seen_commands[key] = temporary
            elif temporary:
                # 单独降落不去重，只保留迟到 07 的去向。
                self._seen_commands.setdefault(key, True)
            return False

    async def _reader(
        self, websocket: Any, client_no: str, url: str | None = None, revision: int | None = None
    ) -> None:
        """作为唯一 recv 消费者解析 BROADCAST 并投递已映射命令。"""
        with self._state_lock:
            station_url = url or self._url
            if revision is None:
                revision = self._revision
        async for raw in websocket:
            self._record_rx(raw)
            try:
                envelope = decode_object(raw)
                message_type = envelope.get("type")
                if message_type == "BROADCAST":
                    if envelope.get("topic") != command_topic(client_no):
                        continue
                    data = envelope.get("data")
                    with self._state_lock:
                        if self._session_mode == "offline" or revision != self._revision:
                            return
                        if (station_url, client_no) != (self._url, self._client_no):
                            continue
                        coordinate_frame = self._coordinate_frame
                        connection_mode = self._connection_mode
                        session = self._flight_session
                        temporary = self._station_before_temporary is not None
                    if connection_mode not in {"simulation", "hardware"}:
                        continue
                    origin = CommandOrigin(station_url, client_no, int(connection_mode == "simulation"))
                    try:
                        command = replace(
                            parse_command(data, client_no, coordinate_frame),
                            station_url=station_url, received_session=session,
                        )
                    except InvalidRoute as exc:
                        if data.get("type", 0) == int(connection_mode == "simulation"):
                            self._events.warn("upstream", f"拒绝 02 航线：{exc}")
                            if not self._duplicate_command(origin, data, temporary=temporary):
                                self.publish_status(make_status(
                                    client_no, "0D", {"reason": "航线数据无效"},
                                    command_id=data.get("id", ""), flight_type=data.get("type", 0),
                                ), station_url)
                                # 与合法命令共用同一 Qt 通道，确保下一条 03 在撤销之后处理。
                                try:
                                    self._on_command(RejectedRoute(origin, str(exc), session))
                                except Exception as error:
                                    self._events.error("upstream", f"无效 02 撤销通知投递失败：{error}")
                        continue
                    if command.flight_type != int(connection_mode == "simulation"):
                        continue
                    self._queue_outbound(
                        publish_envelope(
                            client_no,
                            command_ack(client_no, command.command_no,
                                        command_id=command.command_id, flight_type=command.flight_type),
                        )
                    )
                    if self._duplicate_command(origin, data, temporary=temporary):
                        continue
                    self._events.info(
                        "upstream",
                        f"收到上位机命令 {command.command_no}（{command.label}），已确认接收",
                    )
                    try:
                        self._on_command(command)
                    except Exception as exc:  # noqa: BLE001 - 回调不得终止网络线程。
                        self._events.error(
                            "upstream", f"上位机命令投递到地面站失败：{exc}"
                        )
                        if command.command_no in ("02", "03"):
                            self.report_inspection_failure(command, "命令投递失败", interrupt=False)
                elif message_type == "ERROR":
                    self._events.warn(
                        "upstream",
                        f"上位机主题服务返回错误：{envelope.get('msg', '--')}",
                    )
                elif message_type not in {"HEARTBEAT_ACK"}:
                    self._events.debug(
                        "upstream", f"忽略上位机信封类型 {message_type!r}"
                    )
            except UpstreamProtocolError as exc:
                self._events.warn("upstream", f"拒绝无效上位机报文：{exc}")

    async def _writer(
        self, websocket: Any, url: str | None = None, client_no: str | None = None, revision: int | None = None
    ) -> None:
        """事件发送成功才出列表；失败或取消时留给同地址同编号的新连接。"""
        queue = self._outbound
        if queue is None:
            raise RuntimeError("上位机发送队列未初始化")
        with self._state_lock:
            destination = url or self._url
            topic = status_topic(client_no or self._client_no)
            events = self._temporary_events if self._station_before_temporary is not None else self._pending_events
            if revision is None:
                revision = self._revision
        while True:
            with self._state_lock:
                if self._session_mode == "offline" or revision != self._revision:
                    return
                pending = next((item for item in events
                                if item[0] == destination and item[1]["topic"] == topic), None)
            if pending is not None:
                await self._send_json(websocket, pending[1])
                with self._state_lock:
                    events.remove(pending)
                    if events is self._pending_events and pending[1]["data"]["uavStatus"] in ("08", "0D"):
                        self._save_terminals()
                continue
            envelope = await queue.get()
            if envelope and revision == self._revision:
                await self._send_json(websocket, envelope)

    async def _send_json(self, websocket: Any, payload: Mapping[str, Any]) -> None:
        """发送紧凑 UTF-8 JSON，并把精确文本只写入原始报文日志。"""
        raw = json.dumps(dict(payload), ensure_ascii=False, separators=(",", ":"))
        await websocket.send(raw)
        self._journal.append("TX", raw)

    def _record_rx(self, raw: Any) -> None:
        """保留精确文本；二进制帧使用可识别占位表示。"""
        payload = raw if isinstance(raw, str) else f"<binary {len(raw)} bytes>"
        self._journal.append("RX", payload)

    def _queue_outbound(self, envelope: dict[str, Any]) -> None:
        """在事件循环内以丢旧保新的方式写入有界发送队列。"""
        queue = self._outbound
        if queue is None:
            return
        if queue.full():
            with contextlib.suppress(asyncio.QueueEmpty):
                queue.get_nowait()
        with contextlib.suppress(asyncio.QueueFull):
            queue.put_nowait(envelope)

    def _clear_outbound(self) -> None:
        """会话边界清除过期遥测和确认；07/08/09/0D独立列表不受影响。"""
        queue = self._outbound
        if queue is None:
            return
        while True:
            try:
                queue.get_nowait()
            except asyncio.QueueEmpty:
                return

    def _signal_loop(self) -> None:
        """从 Qt 或退出线程安全唤醒 asyncio 监督器。"""
        with self._state_lock:
            loop = self._loop
            wake_event = self._wake_event
        if loop is not None and wake_event is not None and not loop.is_closed():
            # 退出时事件循环可能恰在检查后关闭，此时已无需唤醒。
            with contextlib.suppress(RuntimeError):
                loop.call_soon_threadsafe(wake_event.set)

    def _set_state(self, state: str, detail: str, *, connected: bool) -> None:
        """原子更新面板状态，不在网络线程触碰任何 Qt 对象。"""
        with self._state_lock:
            self._state = state
            self._detail = detail
            self._connected = connected
            if connected or not self._desired_connected:
                self._connection_failures = 0
            elif state == "等待重连":
                self._connection_failures += 1

    def _current_client_no(self) -> str:
        """为状态投影器读取当前配置的无人机编号。"""
        with self._state_lock:
            return self._client_no

    def _log_connection_warning(self, message: str) -> None:
        """相同断线原因每分钟至多写一次人类日志，面板状态仍实时更新。"""
        now = time.monotonic()
        with self._state_lock:
            should_log = (
                message != self._last_connection_warning
                or now - self._last_connection_warning_at >= 60.0
            )
            if should_log:
                self._last_connection_warning = message
                self._last_connection_warning_at = now
        if should_log:
            self._events.warn("upstream", f"上位机连接中断：{message}")

    @staticmethod
    def _resolve_config_path(config_path: str | Path | None) -> Path:
        """解析可测试覆盖的用户级连接配置路径。"""
        if config_path is not None:
            return Path(config_path).expanduser()
        explicit = os.environ.get("UPSTREAM_CONFIG_PATH", "").strip()
        if explicit:
            return Path(explicit).expanduser()
        xdg_root = os.environ.get("XDG_CONFIG_HOME", "").strip()
        root = Path(xdg_root).expanduser() if xdg_root else Path.home() / ".config"
        return root / "ros2-ardupilot-ground-station" / "upstream.json"

    def _load_saved_configuration(self, path: Path | None = None) -> dict[str, str]:
        """读取上次面板配置；损坏文件只禁用本次恢复。"""
        try:
            raw = json.loads((path or self._config_path).read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {}
        except (OSError, json.JSONDecodeError) as exc:
            self._events.warn("upstream", f"读取上次连接配置失败：{exc}")
            return {}
        if not isinstance(raw, dict):
            self._events.warn("upstream", "上次连接配置不是 JSON 对象，已忽略")
            return {}
        return {
            key: value
            for key in ("url", "client_no")
            if isinstance((value := raw.get(key)), str)
        }

    @staticmethod
    def _standby_policy_from_environment() -> UpstreamStandbyPolicy:
        """从环境变量读取机库阈值和巡检后延时。"""

        def number(name: str, default: float) -> float:
            value = os.environ.get(name)
            if value is None or not value.strip():
                return default
            try:
                return float(value)
            except ValueError as exc:
                raise ValueError(f"{name} 必须是数值") from exc

        return UpstreamStandbyPolicy(
            x_tolerance_meters=number(
                "UPSTREAM_HANGAR_X_TOLERANCE_METERS", 1.0
            ),
            y_tolerance_meters=number(
                "UPSTREAM_HANGAR_Y_TOLERANCE_METERS", 1.0
            ),
            z_tolerance_meters=number(
                "UPSTREAM_HANGAR_Z_TOLERANCE_METERS", 0.5
            ),
            inspection_delay_seconds=number(
                "UPSTREAM_INSPECTION_STANDBY_DELAY_SECONDS", 60.0
            ),
        )

    @staticmethod
    def _validate_configuration(url: str, client_no: str) -> None:
        """在进入网络线程前拒绝不完整 URL 与非法主题编号。"""
        if not isinstance(url, str):
            raise TypeError("WebSocket URL 必须是字符串")
        parsed = urlparse(url.strip())
        if parsed.scheme not in {"ws", "wss"} or not parsed.netloc:
            raise ValueError("WebSocket URL 必须使用 ws:// 或 wss:// 并包含主机")
        command_topic(client_no)
