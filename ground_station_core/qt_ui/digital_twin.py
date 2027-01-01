"""飞行页的数字孪生入口。只读当前预览来源，生命周期与飞控、采集相互独立。
UE、布局、装配和回放依赖全部延迟至观察工作进程。
"""

from __future__ import annotations

import time
from pathlib import Path
from uuid import uuid4

from PySide6.QtCore import QObject, QSignalBlocker, QTimer
from PySide6.QtGui import QActionGroup
from PySide6.QtWidgets import QFileDialog, QInputDialog, QMenu, QToolButton

from ..config import PROJECT_ROOT
from ..event_log import LogLevel
from ..models import FlightMode
from .twin_link import TwinLink
from .twin_telemetry import aircraft_hint, project

_VIEWS = {"follow": "第三人称跟随", "free": "自由漫游", "top": "全局俯视", "nose": "机头",
          "down": "下视相机", "gimbal": "巡检相机", "gimbal_left": "左巡检相机", "gimbal_right": "右巡检相机"}
# 其余镜头仅在当前冻结的相机装配中可用。
_COMMON_VIEWS = ("follow", "free", "top", "nose")
_LAYERS = {"route": "航线与航点", "trace": "已飞轨迹", "reference": "控制参考", "tags": "地面 Tag",
           "targets": "巡检目标", "path": "执行路径", "obstacles": "障碍物", "cloud": "感知点云", "hud": "状态与进度"}


def _choices(menu, choices, selected, callback):
    group = QActionGroup(menu)
    actions = {}
    for value, title in choices.items():
        action = menu.addAction(title)
        action.setCheckable(True)
        group.addAction(action)
        action.setChecked(value == selected)
        action.triggered.connect(lambda checked, key=value: callback(key) if checked else None)
        actions[value] = action
    return actions


class DigitalTwin(QObject):
    """仅在开启时启动进程。停用或换源先断开值通道，绝不在 Qt 刷新内等待 UE 退出。"""

    def __init__(self, window):
        super().__init__(window)
        self.window = window
        self.link = self._retiring = self._binding = self._source = None
        self._session_id = self._hint = self._model = self._scene = self._replay = ""
        self._hint_generation = None
        self._flight = self._rewind = 0
        self.view = "follow"
        self._view_request = 0
        self.viewer_pid = 0
        self.connected = False
        self.status = "未开启"
        self.metrics = {}
        self.registration = {}
        self._registration_dialog = None
        self._last_reply = 0.
        self.button = button = QToolButton()
        button.setObjectName("digitalTwinButton")
        button.setCheckable(True)
        button.setText("数字孪生")
        button.setAccessibleName("数字孪生")
        button.setPopupMode(QToolButton.ToolButtonPopupMode.MenuButtonPopup)
        button.setFixedHeight(window.operations.hardware_slot.height())
        button.setToolTip("预览或观察当前会话。不会连接实机、启动仿真或打开科研相机。")
        button.toggled.connect(self._toggle)
        window.operations.session_row.insertWidget(2, button)
        self.menu = menu = QMenu(button)
        button.setMenu(menu)
        self.detail = menu.addAction(self.status)
        self.detail.setEnabled(False)
        menu.addSeparator()
        self.views = _choices(menu.addMenu("视角"), _VIEWS, self.view, self.select_view)
        layers = menu.addMenu("图层")
        self.layers = {}
        for key, title in _LAYERS.items():
            action = layers.addAction(title)
            action.setCheckable(True)
            action.setChecked(key not in ("cloud", "obstacles"))
            self.layers[key] = action
        self.scenes = menu.addMenu("预览或实机相对场景")
        self.scenes.aboutToShow.connect(self._scene_menu)
        self.models = menu.addMenu("机型与装配")
        _choices(self.models, {"": "自动识别", "01": "01 · 单侧", "02": "02 · 示意机体与下视",
                              "03": "03 · 单侧", "04": "04 · 双侧"}, "", self._select_model)
        self.hz = menu.addAction("杭州 Windows 只读观察")
        self.hz.setCheckable(True)
        self.record = menu.addAction("保存实机只读快照到本机")
        self.record.setCheckable(True)
        self.align = menu.addAction("相对配准…", self._open_registration)
        self.clear_alignment = menu.addAction("撤销配准", lambda: self.register(None))
        menu.addSeparator()
        self.open_file = menu.addAction("打开实飞 BIN 或快照…", self._open_file)
        self.open_record = menu.addAction("打开仿真记录目录…", self._open_record)
        self.pause = menu.addAction("暂停回放")
        self.pause.setCheckable(True)
        self.restart = menu.addAction("从头回放", self._restart)
        self.exit_replay = menu.addAction("返回活动来源", self._clear_replay)
        menu.aboutToShow.connect(self._update_menu)
        self._poll = QTimer(self, interval=100)
        self._poll.timeout.connect(self._receive)

    def _update_menu(self):
        live = self.window._environment_active or self.window._simulation.restricted and self.window._simulation.active
        for action in (self.open_file, self.open_record):
            action.setEnabled(not live and not self.window._simulation.pending)
        for action in (self.pause, self.restart, self.exit_replay):
            action.setEnabled(bool(self._replay))
        self.scenes.setEnabled(not self.window._simulation.active)
        self.models.setEnabled(not self.window._simulation.active)
        context = self.metrics.get("registration", {})
        self.align.setText("相对配准…" if context.get("binding") else "相对配准 · 需有效估计和已知机型")
        self.align.setEnabled(bool(context.get("binding")))
        self.clear_alignment.setEnabled(bool(context.get("active") or context.get("reason")))
        available = self.metrics.get("camera_ids")
        for key, action in self.views.items():
            action.setEnabled(available is None or key in _COMMON_VIEWS or key in available)

    def _scene_menu(self):
        """场地以当前仿真冻结值为准，菜单只决定预览、未配准实机和无场景回放的背景。"""
        if not self.scenes.isEmpty():
            return
        root = PROJECT_ROOT / "visual_simulation/layouts"
        options = {"": "跟随上次仿真设置", "fuyang": "富阳十点 · 简化", "standard": "标准三标记",
                   "tag13": "13 米直线", "factory": "工厂", "aisle": "规划通道", "cylinder": "圆柱演示",
                   "strawberry_fuyang": "富阳草莓 · 单廊", "strawberry_jiande": "建德草莓 · 单廊"}
        try:
            from visual_simulation.layout import layout_choices

            options.update({str(path): title for title, path in layout_choices()})
        except (ImportError, OSError, ValueError):
            options.update({str(root / "fuyang.json"): "富阳 · 五廊", str(root / "jiande-04.json"): "建德 04 · 五廊"})
        if self._scene and self._scene not in options:
            options[self._scene] = f"导入 · {Path(self._scene).name}"
        self._scene_actions = _choices(self.scenes, options, self._scene, self._select_scene)
        self.scenes.addAction("导入自定义布局…", self._open_scene)

    def _open_scene(self):
        path, _ = QFileDialog.getOpenFileName(
            self.window, "场地布局", str(PROJECT_ROOT / "visual_simulation/layouts"), "布局 (*.json *.yaml *.yml)",
        )
        if path:
            self._select_scene(path)
            self.scenes.clear()

    def _select_scene(self, value):
        self._scene = value

    def _select_model(self, value):
        self._model = value

    def _open_registration(self):
        from .twin_registration import RegistrationDialog

        if self._registration_dialog:
            self._registration_dialog.raise_()
            return
        context = self.metrics.get("registration", {})
        if context.get("binding"):
            dialog = self._registration_dialog = RegistrationDialog(self, context)
            dialog.finished.connect(lambda: setattr(self, "_registration_dialog", None))
            dialog.show()

    def register(self, profile, epoch=""):
        """定位段切换后，拒绝旧窗口迟交的结果。"""
        if profile and self.metrics.get("registration", {}).get("epoch") != epoch:
            return False
        self.registration = {"revision": uuid4().hex, "epoch": epoch, "profile": profile}
        return True

    def select_view(self, view):
        """发送热切换偏好，不改变科研相机的选择。"""
        self.view = view
        self._view_request += 1
        self.views[view].setChecked(True)

    def _open_file(self):
        path, _ = QFileDialog.getOpenFileName(self.window, "离线只读回放", "", "飞行记录 (*.BIN *.bin *.jsonl)")
        if not path:
            return
        index = 1
        if Path(path).suffix.lower() == ".bin":
            index, ok = QInputDialog.getInt(self.window, "选择 BIN 航次", "航次序号（从 1 开始）", 1, 1)
            if not ok:
                return
        self.replay(path, index - 1)

    def _open_record(self):
        path = QFileDialog.getExistingDirectory(self.window, "仿真记录", str(self.window._simulation.root))
        if path:
            self.replay(path)

    def replay(self, path, index=0):
        """回放不得覆盖已连接的来源。"""
        if self.window._environment_active or self.window._simulation.active or self.window._simulation.pending:
            return
        self._replay, self._flight = str(Path(path).resolve()), index
        self._restart()
        self.button.setChecked(True)

    def _clear_replay(self):
        self._replay = ""
        self.pause.setChecked(False)

    def _restart(self):
        self._rewind += 1
        self.pause.setChecked(False)

    @property
    def needs_cloud(self):
        return self.button.isChecked() and self.layers["cloud"].isChecked()

    def video_hint(self, video):
        if (self.button.isChecked() and self.window._environment_active
                and self.window._ros is self.window._primary.client):
            self._hint = aircraft_hint(video)
            self._hint_generation = getattr(self.window._ros, "connection_generation", 0)

    def _toggle(self, enabled):
        if enabled:
            self._poll.start()
            self._show("准备中", "正在核验数字孪生资源")
        else:
            self.shutdown()

    def _show(self, label, message):
        self.status = message
        self.detail.setText(message)
        self.button.setToolTip(message)
        self.button.setAccessibleDescription(message)
        self.button.setText("数字孪生" + (f" · {label}" if label else ""))

    def _fail(self, message):
        self.shutdown()
        text = f"数字孪生 · {message}。Qt 预览和飞行页仍可用"
        self._show("异常", text)
        self.window._events.warn("twin", text)
        self.window.activity_banner.set_message(text, LogLevel.WARN)

    def _receive(self):
        if not self.link:
            return
        try:
            status = self.link.receive()
            if status is None:
                if time.monotonic() - self._last_reply > 3:
                    self.connected = False
                    self._show("等待", "观察进程加载中或状态暂未更新")
                return
            if status.get("error"):
                self._fail(status["error"])
                return
            if status.get("closed"):
                self.shutdown()
                return
            self._last_reply = time.monotonic()
            self.metrics = status.get("metrics", {})
            available = self.metrics.get("camera_ids")
            if available is not None and self.view not in _COMMON_VIEWS and self.view not in available:
                self.select_view("follow")
            self.viewer_pid = status.get("pid", 0)
            self.connected = status.get("connected", False)
            self._show(status["label"], status["status"])
        except (OSError, ValueError, KeyError, TypeError) as exc:
            self._fail(str(exc))

    def _close_link(self):
        if self._registration_dialog:
            self._registration_dialog.close()
        self.registration = {}
        if self.link:
            self._retiring = self.link.process
            self.link.close()
            self.link = None
        self._binding = None
        self.metrics = {}
        self.viewer_pid = 0
        self.connected = False

    def shutdown(self):
        """界面先复原，子进程只接收 EOF，不通过飞控清理。"""
        self._close_link()
        self._poll.stop()
        self._source = None
        self._hint = ""
        with QSignalBlocker(self.button):
            self.button.setChecked(False)
        self._show("", "未开启 · 可预览或观察当前会话")

    def refresh(self, snapshot):
        if self._replay and (self.window._environment_active or self.window._simulation.pending
                             or self.window._simulation.active):
            self._clear_replay()
        if not self.button.isChecked():
            return
        try:
            self._refresh(snapshot)
        except Exception as exc:  # noqa: BLE001 - 任何观察故障均不能阻断原窗回执和控制刷新。
            self._fail(str(exc))

    def _refresh(self, snapshot):
        w = self.window
        sim = w._simulation
        preview = w.preview
        now = time.monotonic()
        current = preview._session
        live = current[0] if current and w._environment_active and not sim.pending else "none"
        client = w._ros
        session = sim.session
        mode = "edit"
        if session is not None and client is session and session.path and not session.stopping:
            mode = "sitl"
        elif live == "hardware" and client is w._primary.client and not sim.active:
            mode = "hardware"
        elif self._replay:
            mode = "replay"
        elif w._environment_active or sim.pending or sim.active:
            self._close_link()
            self._source = None
            self._show("等待", "正在切换会话，已撤销旧来源")
            return
        generation = getattr(client, "connection_generation", 0) if mode == "hardware" else 0
        if mode != "hardware" or generation != self._hint_generation:
            self._hint = ""
        # 手选外观不能掩盖同一连接代次中出现的新飞机提示。
        aircraft = (self._model, self._hint) if mode == "hardware" else None
        key = mode, session.id if mode == "sitl" else generation, self._replay, self._flight, aircraft
        if key != self._source:
            self._source = key
            self._session_id = session.id if mode == "sitl" else uuid4().hex
        if mode == "edit" and sim.initial is None:
            sim._load()
        scene = self._scene or sim.options.get("scene", "fuyang")
        model = self._model or self._hint
        if self._model and self._hint and self._model != self._hint:
            model = ""  # 冲突时只给未知机体示意，禁用依赖机型的配准。
        if mode == "edit" and not model:
            model = sim.options.get("camera_rig") or ""
        if mode == "sitl":
            model = scene = ""  # 仅使用本次记录目录中的冻结输入。
        binding = key, scene, model, self.hz.isChecked()
        if binding != self._binding:
            self._close_link()
            if self._retiring and self._retiring.poll() is None:
                self._show("切换", "等待上一观察窗释放图形资源")
                return
            self.link = TwinLink()
            self._last_reply = now
            self._binding = binding
        packet = {"source": mode, "session_id": self._session_id, "now": now, "scene": scene, "model": model,
                  "remote": self.hz.isChecked(), "layers": [key for key, a in self.layers.items() if a.isChecked()],
                  "view": self.view, "view_request": self._view_request, "record": self.record.isChecked(),
                  "registration": self.registration}
        if mode == "replay":
            packet.update(file=self._replay, flight=self._flight, paused=self.pause.isChecked(), rewind=self._rewind)
        elif mode in ("hardware", "sitl"):
            if mode == "sitl":
                packet.update(directory=str(session.path), ready=live == "simulation" and session.ready)
            else:
                packet.update(model_choice=self._model, video_hint=self._hint)
            samples = preview.pose_source(0) if preview.pose_source and live != "none" else ()
            packet["now"] = time.monotonic()
            packet["telemetry"] = project(snapshot, samples, packet["now"])
            latest = samples[-1][2] if samples else snapshot
            points = w.waypoints.waypoints
            # 旁观、接管和 FCU local 返航不能用机载进度高亮本地草稿。
            if ((latest.active_mode is FlightMode.WAYPOINT or latest.waypoint_index)
                    and (not snapshot.control_authority or not w.workspace.matches_route(latest))):
                points = ()
            packet["route"] = [[p.x, p.y, p.z] for p in points]
            if (mode == "hardware" and preview.tags.aligned and latest.navigation_frame == "odom"
                    and not latest.calibration_active and latest.calibration_job_id == snapshot.calibration_job_id):
                # 原表按 Tag 世界坐标保留。三维显示只采用已对齐的 XY。
                packet["tags"] = [[t.x, t.y, t.z, tag_id] for tag_id, t in preview.tags.table.items()][:256]
            if frame := preview.canvas.scene:
                packet["obstacles"] = [[*o.center, o.radius, o.height] for o in frame.obstacles[:128]]
                packet["path"] = frame.path[::max(1, (len(frame.path) + 255) // 256)]
                # 无规划的仿真页用单个真值点标记位置，不能作为感知点云。
                if self.needs_cloud and (mode != "sitl" or session.options.get("native_planner")):
                    packet["cloud"] = frame.cloud[::max(1, (len(frame.cloud) + 511) // 512)]
        self.link.send(packet)
