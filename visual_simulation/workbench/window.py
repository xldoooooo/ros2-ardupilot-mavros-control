"""Desktop editor, experiment launcher and synchronized replay controller."""

from __future__ import annotations

import csv
import json
import time
from bisect import bisect_right
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from copy import copy
from math import hypot, radians
from operator import itemgetter
from pathlib import Path
from tempfile import TemporaryDirectory

import yaml
from PySide6.QtCore import QSignalBlocker, Qt, QTimer, QUrl
from PySide6.QtGui import QDesktopServices, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication,
    QFileDialog,
    QInputDialog,
    QMainWindow,
    QMenu,
    QMessageBox,
    QSizePolicy,
    QSplitter,
    QStackedWidget,
    QVBoxLayout,
    QWidget,
)

from ..camera import Projection, Renderer, image_camera, load_camera, scene_camera
from ..capacity import capture_summary, check_storage
from ..experiment import load_experiment, navigation_lenses
from ..field import FlightReplay
from ..frames import read_results
from ..layout import LAYOUTS, layout_choices
from ..line.overlay import image_result
from ..metrics import aligned_time, export, series
from ..preflight import describe, prepare, resources
from ..recording import Recording, write_json
from ..replay import check_recording, recorded_metrics, recording_inputs
from ..scene import SCENES, load_scene, save_scene
from .editor import ConfigDialog, PosePanel, SceneTable
from .evidence import Evidence
from .gimbal import GimbalPanel
from .image_view import CameraView
from .map_view import MapView, prepare_track
from .processes import Child, explorer, prepare_run, run_name
from .rig_replay import ExposureIndex, RigPanel
from .routes import compare_routes, replay_routes
from .settings import (
    CORRECTION,
    PLATFORM,
    RUNS,
    STRATEGY,
    Settings,
    strategy_key,
)
from .timeline import TraceChart, Transport
from .ui import STREAMS, STYLE, button, combo, decimal, details, label, panel, row
from .world_panel import WorldPanel, preview_pose

FILE_ERRORS = (OSError, ValueError, TypeError, IndexError, KeyError, AttributeError, yaml.YAMLError)
# These are entry points only. The record keeps the original run mode and imaging backend.
QUICK, FIDELITY, EXPLORE, BATCH = ("快速仿真", "高保真仿真", "场景探索", "后台实验")
LOG_INTERVALS = "读取飞控日志区间"  # This child lists boundaries only, without rendering.


def _summary(text):
    widget = label(text)
    widget.setSizePolicy(QSizePolicy.Policy.Ignored, QSizePolicy.Policy.Preferred)
    return widget


def _calibration_name(options):
    if options.get("timed_calibration"):
        return "定时校准 · 5 秒"
    return CORRECTION.get(options.get("correction"), "修正配置未知")


def _mode_name(manifest):
    if manifest["mode"] == "sample":
        return "样例 · 无 EKF 和校准服务"
    if manifest["mode"] == "flight":
        flight = manifest["flight"]
        if "segment" in flight:
            return f"实飞轨迹 · {Path(flight['file']).name} · EV 空中片段 {flight['segment']}"
        return f"实飞轨迹 · {Path(flight['file']).name} · 第 {flight['number']} 航次"
    options = manifest["experiment"]
    strategy = STRATEGY.get(strategy_key(options), "未知策略")
    return f"本地 SITL · {strategy} · {_calibration_name(options)}"


def _split(first, second, ratio, direction=Qt.Orientation.Horizontal):
    area = QSplitter(direction)
    area.setHandleWidth(7)
    area.setChildrenCollapsible(False)
    area.addWidget(first)
    area.addWidget(second)
    area.setSizes(ratio)
    area.setStretchFactor(0, 1)
    area.setStretchFactor(1, 1)
    return area


def _directory(path):
    """Accept either the GUI draft parent or the actual record directory."""
    path = Path(path).expanduser()
    if not (path / "manifest.json").exists() and (path / "record" / "manifest.json").is_file():
        return path / "record"
    return path


def _frame_at(record, t):
    """Resolve a captured image causally, explicitly leaving gaps at failed exposures."""
    if t is None or record is None:
        return None
    frame = record.at("frames", t, max_age=None)
    if not frame:
        return None
    drop = record.at("drops", t, max_age=None)
    if drop and frame["t"] < drop["t"]:
        return None
    if t-frame["t"] > 1.5 / max(.0001, frame.get("fps", 10)):
        return None
    return frame


def _plots(snapshot):
    """Prepare static drawing data from a frozen list of immutable recording rows."""
    tracks = {k: prepare_track(snapshot.streams.get(k, ())) for k in STREAMS}
    return tracks, series(snapshot)


class WorkbenchWindow(QMainWindow):
    """The editor keeps its own unsaved state while a separate recording is viewed."""

    def __init__(self, scene="standard", camera="refresh", record=None):
        super().__init__()
        # A closed window has stopped its workers. Retaining its Quick context
        # can also break shader initialization in the next observer.
        self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        self.setWindowTitle("综合仿真工作台")
        self.setStyleSheet(STYLE)
        self.options = self.defaults = load_experiment()
        self.rig_pinned = False
        self.seed = 42
        self.scene_path = None
        # Defer the editor's lens while opening a recording with its own (or no) imager.
        self._default_camera = None if record else camera
        self.camera = load_camera(self._default_camera) if self._default_camera is not None else None
        self.renderer = None
        self.record = self.other = self.other_index = self.video = None
        self.frame_details = None
        self.result_count = 0
        self.pending = None
        self.job = None
        self.batch_plan = PLATFORM / "experiments/preview-matrix.yaml"
        self.resume = None
        self.last_batch = None
        self.experiment = Child(self)
        self.rviz = Child(self)
        self.refresh = QTimer(self)
        self.refresh.setInterval(100)
        self.refresh.timeout.connect(self._tick)
        self.last_summary = 0.
        self.plot_worker = ThreadPoolExecutor(max_workers=1, thread_name_prefix="visual-curves")
        self.plot_job = None
        self.closing = False
        self.attached = False
        self.temp = TemporaryDirectory(prefix="visual-rviz-")
        self.cursor = Path(self.temp.name) / "cursor.txt"
        self._build()
        self._connect()
        self._shortcuts()
        if not self.load_scene(scene):
            reason = self.message.text()
            self.load_scene("standard")
            self.warn(f"{reason}。已打开标准场景。")
        if record:
            self._default_camera = camera
            if Path(record).suffix.lower() in (".mkv", ".mp4", ".mov"):
                self.open_video(record)
            else:
                self.open_record(record)
            if self.editing:
                self._scene_changed(self.editor.scene)
        # Drop the splitter hint measured while every layer's action was still visible.
        self.editor.layout().activate()
        area = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1580, int(.94*area.width())), min(1000, int(.93*area.height())))

    def _build(self):
        root = QWidget()
        root.setObjectName("workbench")
        self.setCentralWidget(root)
        layout = QVBoxLayout(root)
        layout.setContentsMargins(0, 0, 0, 7)
        layout.setSpacing(5)
        self.badge = label("编辑预览", "badge")
        self.scenes = button("场景")
        scenes = QMenu(self.scenes)
        factories = scenes.addMenu("全场巡检")
        for title, path in layout_choices():
            factories.addAction(title, lambda _=False, p=path: self.load_scene(p))
        factories.addSeparator()
        factories.addAction("打开布局或草稿…", self.pick_layout)
        scenes.addSeparator()
        for path in sorted(SCENES.glob("*.yaml")):
            scenes.addAction(path.stem, lambda _=False, p=path: self.load_scene(p.stem))
        scenes.addSeparator()
        self.tag_plan = {"cases": []}
        try:
            plan = yaml.safe_load((PLATFORM / "experiments/tag13.yaml").read_text(encoding="utf-8"))
            cases = [(case["title"], case) for case in plan["cases"]]
            self.tag_plan = plan
            presets = scenes.addMenu("13.22 米 · 飞到第三个 Tag")
            for title, case in cases:
                presets.addAction(title, lambda _=False, c=case: self.load_tag_example(c))
        except FILE_ERRORS as exc:
            QTimer.singleShot(0, lambda reason=str(exc): self.warn(f"13.22 米示例不可用  {reason}"))
        scenes.addAction("打开场景…    Ctrl+O", self.pick_scene)
        scenes.addAction("保存    Ctrl+S", self.save)
        scenes.addAction("另存副本…", lambda: self.save(as_copy=True))
        self.scenes.setMenu(scenes)
        self.scenes.setProperty("hasMenu", True)
        self.history = button("回放")
        history = QMenu(self.history)
        history.addAction("打开记录目录…    Ctrl+R", self.pick_record)
        history.addAction("查看批次汇总与航次…", self.batch_records)
        self.examples = history.addMenu("本机示例")
        history.aboutToShow.connect(self.refresh_examples)
        self.import_log = history.addAction("从飞控 BIN 生成虚拟回放…", self.pick_log)
        history.addAction("打开实拍录像…", self.pick_video)
        self.overlay_file = history.addAction("载入 A 的离线算法结果…", self.pick_results)
        self.clone = history.addAction("从当前记录复制场景与参数", self.clone_record)
        history.addSeparator()
        self.review = history.addAction("核验原片并打开验收页…", lambda: self.derive("inspection_review"))
        self.volumes = history.addAction("导出 UE 分卷回放…", lambda: self.derive("ue.record"))
        self.combined = history.addAction("同时导出验收页与 UE 回放…",
                                          lambda: self.derive("inspection_review", with_replay=True))
        self.history.setMenu(history)
        self.history.setProperty("hasMenu", True)
        self.back = button("返回编辑", self.edit)
        self.export = button("导出", self.pick_export, tip="保存截图、帧、数据曲线与离线指标")
        self.rviz_button = button("RViz2", self.toggle_rviz)
        self.settings = button("实验设置", self.configure)
        self.platform_mode = combo([QUICK, FIDELITY, EXPLORE, BATCH], tip="切换模式只改变下一次启动的配置。")
        self.plan = button("选择计划…", self.pick_plan, tip="重新选择计划，开始一个新批次")
        self.continue_batch = button("续跑目录…", self.pick_resume, tip="选择保留 plan.json 的批次目录")
        self.preflight = button("预检", self.check, tip="核对生效参数、资源和容量，不启动控制")
        self.mode = combo(["几何样例", "本地 SITL", "定姿样例"],
                          tip="几何样例按航点生成已知轨迹。定姿样例取当前 FCU 位姿。SITL 使用隔离的本机飞控和机载节点。")
        self.mode.setCurrentIndex(1)
        self.start = button("启动实验", self.launch, name="start")
        self.stop = button("停止", self.stop_run, name="stop")
        bar, bar_layout = panel("bar", horizontal=True, padding=10)
        bar_layout.addLayout(row(label("综合仿真", "title"), self.badge, None, self.scenes,
                                 self.history, self.back, self.export, self.rviz_button,
                                 self.platform_mode, self.plan, self.continue_batch,
                                 self.settings, self.mode, self.preflight, self.start, self.stop))
        layout.addWidget(bar)

        frame, body = panel("body", padding=0)
        body.setContentsMargins(10, 0, 10, 0)
        layout.addWidget(frame, 1)
        self.banner, notice = panel("notice", horizontal=True, padding=0)
        self.message = label("", "warning")
        self.message.setWordWrap(True)
        notice.addWidget(self.message, 1)
        notice.addWidget(button("关闭", self.banner.hide))
        self.banner.hide()
        body.addWidget(self.banner)
        self.context = _summary("")
        self.performance = label("")
        self.compare = button("对比记录", self.toggle_compare)
        self.alignment = combo(["同时间", "同航段进度"], tip="同航段要求起终点、顺序和方向匹配")
        self.match = label("")
        self.routes = []
        self.route_mode = combo([], tip="主记录 A · 自动按提交时刻切换航线，或固定一个版本查看")
        self.route_mode.currentIndexChanged.connect(self.redraw)
        self.route_info = button("航点对照", self.inspect_routes)
        self.route_mode.hide()
        self.route_info.hide()
        self.nearest = button("", lambda: self.transport.seek(self.nearest_time))
        self.nearest.hide()
        strip = row(self.context, self.route_mode, self.route_info, self.nearest, self.compare,
                    self.alignment, self.match, self.performance)
        strip.setStretch(0, 1)
        body.addLayout(strip)
        self.live_controls = QWidget()
        self.live_controls.hide()
        self.live_freeze = button("冻结观察", checkable=True, tip="仅暂停显示，后台继续飞行")
        self.live_freeze.toggled.connect(self._session_badge)
        self.offsets = [decimal(0., -180., 180., 1. if k == "Yaw" else .01) for k in ("X", "Y", "Z", "Yaw")]
        self.live_controls.setLayout(row(self.live_freeze, label("选点预览偏差"),
                                         label("X"), self.offsets[0], label("Y"), self.offsets[1],
                                         label("Z"), self.offsets[2], label("Yaw °"), self.offsets[3], None))
        body.addWidget(self.live_controls)

        self.map = MapView()
        self.map_panel, map_box = panel()
        self.world = WorldPanel(self.map)
        self.world.warning.connect(self.warn)
        if self.world.unreal:
            self.world.unreal.stopped.connect(self._finish_close)
            self.world.unreal.clear_warning.connect(self._clear_warning)
        map_box.addWidget(self.world, 1)
        self.transport = Transport()
        if self.world.unreal:
            self.world.unreal.transport = self.transport
            # A seek pauses and changes time together. Publish the final cursor only.
            self.transport.playback.connect(self.world.unreal.present, Qt.ConnectionType.QueuedConnection)
            self.transport.realtime.connect(self.world.unreal.present, Qt.ConnectionType.QueuedConnection)
        self.image = CameraView()
        self.image.setMinimumHeight(90)  # Allow space for both side images on a 720p screen.
        image_panel, image_box = panel()
        image_box.addLayout(self.image.toolbar)
        image_box.addWidget(self.image, 1)
        image_box.addWidget(self.image.caption)
        self.gimbal = GimbalPanel(self.transport)
        self.gimbal.warning.connect(self.warn)
        cameras = _split(image_panel, self.gimbal, [260, 260], Qt.Orientation.Vertical)
        self.gimbal.hide()
        self.rig_panel = RigPanel(self.transport)
        self.rig_panel.warning.connect(self.warn)
        self.rig_panel.source.activated.connect(self.redraw)
        cameras.addWidget(self.rig_panel)
        cameras.setStretchFactor(2, 1)
        upper = _split(self.map_panel, cameras, [910, 590])

        self.pose = PosePanel()
        pose_panel, pose_box = panel()
        pose_box.addWidget(label("FCU 位姿", "section"))
        pose_box.addWidget(self.pose, 1)
        self.editor = SceneTable()
        editor_panel, edit_box = panel()
        edit_box.addWidget(self.editor)
        self.editors = _split(pose_panel, editor_panel, [395, 1105])
        self.trace = TraceChart()
        chart_panel, chart_box = panel()
        chart_box.addLayout(self.trace.toolbar)
        chart_box.addWidget(self.trace, 1)
        self.evidence = Evidence()
        event_panel, event_box = panel()
        event_box.addWidget(self.evidence)
        self.analysis = _split(chart_panel, event_panel, [885, 615])
        self.bottom = QStackedWidget()
        self.bottom.addWidget(self.editors)
        self.bottom.addWidget(self.analysis)
        self.sections = _split(upper, self.bottom, [530, 300], Qt.Orientation.Vertical)
        body.addWidget(self.sections, 1)
        body.addWidget(self.transport)
        self.tip = _summary("")
        self.capture = label("")
        self.capture.setWordWrap(True)
        self.capture.hide()
        footer = row(self.capture, self.tip)
        footer.setStretch(1, 1)
        body.addLayout(footer)

    def _connect(self):
        for component in (self.editor, self.map, self.image, self.evidence):
            component.warning.connect(self.warn)
        self.editor.changed.connect(self._scene_changed)
        self.editor.go_to.connect(self.move_to)
        self.editor.selection.connect(self.map.set_selection)
        self.map.selected.connect(self.editor.select)
        self.map.dragged.connect(self.editor.move_object)
        self.map.centre_changed.connect(lambda xy: setattr(self.editor, "cursor", xy))
        self.map.moved.connect(lambda x, y: self.pose.move([x, y, *self.pose.pose()[2:]]))
        self.pose.home.clicked.connect(self.home)
        self.pose.moved.connect(self.preview)
        self.world.demo_pose.connect(self._demo_preview)
        self.image.preview_ready.connect(self.preview_ready)
        self.image.info.clicked.connect(self.inspect_frame)
        self.image.source.currentIndexChanged.connect(self.redraw)
        menu = QMenu(self.image.lens)
        for name in ("standard", "refresh"):
            menu.addAction(name, lambda _=False, n=name: self.set_camera(n))
        menu.addAction("打开档案…", self.pick_camera)
        menu.addAction("编辑镜头 YAML…", self.edit_camera)
        self.image.lens.setMenu(menu)
        self.image.lens.setProperty("hasMenu", True)
        self.transport.changed.connect(self.display)
        self.transport.realtime.connect(self.controls)
        self.trace.seek.connect(self.transport.seek)
        self.map.seek.connect(self.transport.seek)
        self.evidence.seek.connect(self.transport.seek)
        self.evidence.filtered.connect(self._filter_events)
        self.alignment.currentIndexChanged.connect(self.align)
        self.platform_mode.currentTextChanged.connect(self.choose_mode)
        self.mode.currentIndexChanged.connect(self.choose_mode)
        self.world.mode.currentIndexChanged.connect(self._view_tip)
        self.experiment.message.connect(self.progress)
        self.rviz.message.connect(self.evidence.log.appendPlainText)
        self.experiment.ended.connect(self._done)
        self.rviz.ended.connect(self._rviz_done)

    def _shortcuts(self):
        for sequence, callback in (
            ("Ctrl+S", self.save), ("Ctrl+Shift+S", lambda: self.save(as_copy=True)),
            ("Ctrl+O", self.pick_scene), ("Ctrl+R", self.pick_record),
            ("Ctrl+Z", lambda: self.editor.history(True) if self.editing else None),
            ("Ctrl+Shift+Z", lambda: self.editor.history(False) if self.editing else None),
            ("Space", self.transport.toggle), ("Left", lambda: self.transport.step(-1)),
            ("Right", lambda: self.transport.step(1)),
            ("Shift+Left", lambda: self.transport.step(-1, event=True)),
            ("Shift+Right", lambda: self.transport.step(1, event=True)),
        ):
            shortcut = QShortcut(QKeySequence(sequence), self)
            shortcut.activated.connect(callback)
            if sequence.endswith(("Left", "Right", "Space")):
                shortcut.setParent(self.transport)
                shortcut.setContext(Qt.ShortcutContext.WindowShortcut)

    @property
    def editing(self):
        return not self.attached and self.record is None and self.video is None and self.pending is None

    def attach_session(self, manifest=None):
        """Lock this instance to local observation, with no experiment or control actions."""
        self.attached = True
        self.map.read_only = True
        self.world.demo.setChecked(False)
        self.world.demo.hide()
        if manifest:
            self.options = manifest["experiment"]
            if self.world.unreal:
                identity = manifest.get("rig_pipeline", {})
                self.world.unreal.bind(self.options, identity.get("session_id", manifest["station_id"]),
                                       identity=identity)
        for shortcut in self.findChildren(QShortcut):
            shortcut.setEnabled(False)
        for widget in (self.start, self.stop, self.mode, self.scenes, self.history, self.settings, self.export,
                       self.platform_mode, self.preflight, self.plan, self.continue_batch,
                       self.rviz_button, self.bottom, self.image.lens):
            widget.hide()
        self.live_controls.show()
        self._session_badge()
        if self.camera is not None and not self.map.scene.get("layout_hash"):
            self.world.mode.setCurrentIndex(1)
        self.setWindowTitle("巡检仿真 · 只读工作台")

    def _session_badge(self):
        self.badge.setText("冻结观察 · 后台继续飞行" if self.session_paused() else "会话观察 · 只读")
        if self.world.unreal:
            self.world.unreal.live_pause = self.session_paused()
            self.world.unreal.present()

    def session_paused(self):
        return self.live_freeze.isChecked()

    def update_session(self, scene=None, pose=None, selected=None, status="", t=None):
        """Refresh a complete draft or a telemetry tick without entering the experiment path."""
        if not self.attached or self.session_paused():
            return
        if scene is not None:
            self.map.set_scene(scene)
            camera = self._preview_camera(scene)
            self.world.set_scene(scene, camera, rig=self.options.get("camera_rig"),
                                 sensors=self.options.get("sensors", "all"))
            try:
                # Route drafts do not change a frozen factory's ground, camera or collision boxes.
                if camera is None:
                    self.renderer = None
                elif scene.get("layout_hash") and scene["layout_hash"] == self.editor.scene.get("layout_hash"):
                    if self.renderer is None or self.renderer.camera != camera:
                        self.renderer = Renderer(self.editor.scene, camera)
                else:
                    self.renderer = Renderer(scene, camera)
            except FILE_ERRORS as exc:
                self.renderer = None
                self.warn(f"预览不可用  {exc}")
        self.context.setText(status)
        self.map.set_selection("waypoints", -1 if selected is None else selected)
        preview = preview_pose(self.map.scene, selected, [field.value() for field in self.offsets])
        observe = preview if preview is not None else pose
        rows = {"truth": {"pose": pose}} if pose is not None else {}
        self.map.preview = preview
        self.world.display(pose, rows, preview, t)
        if preview is not None:
            point = self.map.scene["waypoints"][selected]
            flags = "巡检" if point.get("inspection") else "普通"
            if point.get("tag_id") is not None:
                flags += f' · Tag {point["tag_id"]} ' + ("NEXT" if point.get("continue_window") else "FIRST")
            self.tip.setText(f"仅预览第 {selected+1} 点  ·  X {preview[0]:.2f}   Y {preview[1]:.2f}   Z {preview[2]:.2f} m"
                             f"    ·    {flags}    ·    仅几何可见性，不送入检测、校准或抓拍。")
        else:
            self.tip.setText("真值位姿下的几何预览，非传感器原帧。切换视角、冻结或关闭不会停止飞行。")
        footprint = []
        if observe is not None and self.renderer:
            footprint = Projection(observe, self.renderer.camera, self.map.scene["ground_z"]).footprint()[0]
            self.image.playing = True
            self.image.preview(self.renderer, observe, self.options["video"]["effects"], self.seed, t or 0.0)
        else:
            self.image.clear("已关闭虚拟成像" if self.world.camera is None else "缺少位姿或场景资源")
        self.map.display(0. if t is None else t, rows, footprint)

    def _preset(self, scene):
        """Apply defaults only until the operator configures or clones an experiment."""
        high = self.platform_mode.currentText() == FIDELITY
        if not high and self.mode.currentIndex() != 1:
            return load_experiment()
        if scene.get("layout_hash"):
            return load_experiment("inspection04", backend="ue" if high else "egl")
        if high or scene.get("world", {}).get("model") == "factory":
            return load_experiment({"video": {"backend": "ue" if high else "egl", "rectify": True,
                                              "residual_px": 0}})
        return load_experiment()

    def choose_mode(self):
        """Switch the imaging preset without starting services or discarding explicit overrides."""
        selection = self.platform_mode.currentText()
        if selection not in (QUICK, FIDELITY):
            self.controls()
            return
        if selection == FIDELITY:
            with QSignalBlocker(self.mode):
                self.mode.setCurrentIndex(1)
        try:
            if self.options is self.defaults:
                self.options = self.defaults = self._preset(self.editor.scene)
            else:
                current = self.options["video"]["backend"]
                if selection == FIDELITY or current == "ue":
                    options = self.options
                    if not options["camera_rig"]:
                        options = dict(options, video=dict(options["video"], rectify=True, residual_px=0))
                    rig = options["camera_rig"] if self.rig_pinned else None
                    backend = "ue" if selection == FIDELITY else "egl"
                    self.options = load_experiment(options, backend=backend, camera_rig=rig)
        except FILE_ERRORS as exc:
            with QSignalBlocker(self.platform_mode):
                self.platform_mode.setCurrentText(FIDELITY if self.options["video"]["backend"] == "ue" else QUICK)
            self.warn(str(exc))
            self.controls()
            return
        self._scene_changed(self.editor.scene)

    def controls(self):
        """Keep the running, frozen, playback, raw footage and editing modes distinct."""
        running = self.experiment.running or self.pending is not None
        selection = self.platform_mode.currentText()
        replaying = self.record is not None
        video = self.video is not None
        self.bottom.setVisible(not video)
        self.map_panel.setVisible(not video)
        self.bottom.setCurrentWidget(self.editors if self.editing else self.analysis)
        self.scenes.setEnabled(not running and (not self.editing or selection != BATCH))
        self.history.setEnabled(not running)
        self.import_log.setEnabled(self.editing and selection == QUICK)
        self.clone.setEnabled(replaying and not running)
        self.review.setEnabled(replaying and not running and bool(self.record.manifest["experiment"].get("inspection")))
        record = self.record.manifest if replaying else {}
        self.volumes.setEnabled(not running and record.get("mode") == "sitl" and record.get("status") != "running"
                                and bool(record["scene"].get("world", {}).get("layout"))
                                and bool(record["experiment"].get("camera_rig")))
        self.combined.setEnabled(self.review.isEnabled() and self.volumes.isEnabled())
        self.overlay_file.setEnabled(replaying and record.get("camera") is not None and not running)
        self.back.setVisible(not self.editing)
        self.back.setEnabled(not running)
        self.start.setEnabled(self.editing)
        self.start.setText({EXPLORE: "打开探索", BATCH: "续跑" if self.resume else "执行计划"}.get(selection, "启动实验"))
        self.platform_mode.setEnabled(self.editing)
        for widget in (self.start, self.stop, self.preflight, self.platform_mode):
            widget.setVisible(not self.attached and (self.editing or running))
        self.mode.setVisible(self.editing and selection == QUICK)
        self.settings.setVisible(self.editing and selection in (QUICK, FIDELITY))
        self.plan.setVisible(self.editing and selection == BATCH)
        self.continue_batch.setVisible(self.editing and selection == BATCH)
        self.preflight.setEnabled(self.editing)
        self.settings.setEnabled(self.editing)
        self.mode.setEnabled(self.editing)
        self.stop.setEnabled(running and not self.experiment.stopping)
        self.export.setEnabled(not running)
        self.rviz_button.setEnabled(replaying)
        self.compare.setVisible(replaying)
        self.compare.setEnabled(not running)
        self.compare.setText("取消对比" if self.other else "对比记录")
        self.alignment.setVisible(self.other is not None)
        self.match.setVisible(self.other is not None)
        self.transport.setVisible(replaying or video)
        step = "位姿" if replaying and record["camera"] is None else "帧"
        self.transport.prev.setText("上一" + step)
        self.transport.next.setText("下一" + step)
        self.transport.prev.setToolTip("← 上一" + step)
        self.transport.next.setToolTip("→ 下一" + step)
        imaging = self.options["video"]["backend"] != "none" and self.camera is not None
        self.image.lens.setVisible(self.editing and imaging and not self.options.get("camera_rig"))
        self.image.info.setVisible(video or replaying)
        self.image.source.setVisible(self.other is not None)
        self.image.overlay.setVisible(not video)
        capture = capture_summary(self.record) if self.record else ""
        self.capture.setText(capture)
        self.capture.setVisible(bool(capture))
        frozen = running and replaying and not self.transport.freeze.isChecked()
        self.badge.setObjectName("frozen" if frozen else "badge")
        self.badge.style().unpolish(self.badge)
        self.badge.style().polish(self.badge)
        if self.job:
            self.badge.setText(self.job)
            self.context.setText(str(self.pending))
            self.tip.setText("仅管理本次启动的子进程。进度和检查结果见日志。")
        elif self.editing:
            self.badge.setText("编辑预览")
            opts = f"种子 {self.seed}"
            if imaging:
                opts += f"   ·   {self.options['video']['fps']:g} Hz"
            if rig := self.options.get("camera_rig"):
                opts += f"   ·   {rig['aircraft_id']} / {rig['rig_hash'][:8]}"
            action = ("已知轨迹，未运行 EKF 和校准服务", _calibration_name(self.options),
                      "固定当前位姿，未运行 EKF 和校准服务")[self.mode.currentIndex()]
            if self.mode.currentIndex() == 1:
                action = STRATEGY[strategy_key(self.options)] + " · " + action
            name = self.editor.scene["name"] + (" *" if self.editor.dirty else "")
            if layout := self.editor.scene.get("world", {}).get("layout"):
                name += f"   ·   {len(layout['aisles'])} 廊   ·   修订 {layout['revision']}"
            lens = self.camera["name"] if imaging else "无图"
            if rig:
                lens = rig["rig_id"]
            backend = self.options["video"]["backend"].upper() if imaging else "仅飞行数据"
            if selection == BATCH:
                target = f"续跑 {self.resume}" if self.resume else "新批次"
                self.context.setText(f"{self.batch_plan.name} · {target} · 以计划为准，不使用下方编辑值")
            elif selection == EXPLORE:
                site = name if layout else "UE 内选场"
                self.context.setText(f"{site} · UE 独立漫游 · 无 SITL、无科研采集 · Windows 离线使用 Explore.cmd")
            else:
                source = "自动" if self.mode.currentIndex() == 1 else "无飞控"
                scope = "巡检记录" if self.options["inspection"] else "观测记录"
                self.context.setText(f"{name} / {lens} · {backend} · {source} · {scope} · {opts} · {action}")
            self._view_tip()
        elif video:
            self.badge.setText("实拍回放")
            self.context.setText(str(self.video.path))
            self.tip.setText("使用原始时间戳。录像不含同步世界位姿，地图、算法和指标不可用。")
        elif replaying:
            if running:
                self.badge.setText("冻结显示" if frozen else "实验实时")
            else:
                self.badge.setText("记录回放")
            m = self.record.manifest
            backend = m["experiment"].get("video", {}).get("backend", "opencv")
            title = ("无图" if backend == "none" else backend.upper()) + " · " + _mode_name(m)
            status = {"complete": "完成", "running": "运行中", "cancelled": "已停止",
                      "interrupted": "异常中断", "failed": "失败"}
            state = status.get(m["status"], m["status"])
            description = f"{m['scene']['name']} · {state} · {title}"
            if m["camera"] is not None:
                description += f" · {m['camera']['name']}"
            if self.other:
                description = f"A  {description}      B  {_mode_name(self.other.manifest)}"
            self.context.setText(description)
            comparison = "A 实线，B 虚线。 " if self.other else ""
            if any(r and r.manifest["mode"] == "flight" for r in (self.record, self.other)):
                hint = "实飞轨迹采用飞控主 EKF 估计。下视画面和投影标注由场景生成，无实测真值。"
            else:
                hint = "图例为相对真值的 XY 距离，raw 含原点差。点击轨迹、曲线或事件跳转。"
            self.tip.setText(comparison + hint + f" 空格播放或暂停，← → 逐{step}。冻结显示时后台实验继续。")
        else:
            self.badge.setText("准备实验")
            self.context.setText(str(self.pending))
            self.tip.setText("正在等待本次实验的记录清单。启动状态见日志。")
        description = [self.context.text()]
        if replaying:
            description.append(f"A    {self.record.path}")
        if self.other:
            description.append(f"B    {self.other.path}")
        self.context.setToolTip("\n".join(description))

    def _view_tip(self):
        if not self.editing:
            return
        mode = self.world.mode.currentText()
        if mode == "二维":
            self.tip.setText("滚轮缩放  ·  拖动空白处平移  ·  选择表格图层后拖动控制点  ·  双击或 Shift + 拖动设置 FCU 位置")
        elif mode in ("跟随", "下视", "云台"):
            self.tip.setText("编辑 FCU 位姿或在航点表选「移至此点」切换观察位置。三维相机只作几何预览。")
        else:
            self.tip.setText("自由和机体视角左键旋转  ·  自由、侧视、俯视右键平移  ·  滚轮缩放  ·  双击复位")

    def warn(self, message):
        self.message.setText(str(message))
        self.message.setToolTip(str(message))
        self.banner.show()

    def _clear_warning(self, message):
        if self.message.text() == message:
            self.banner.hide()

    def confirm_replace(self):
        if not self.editor.dirty:
            return True
        result = QMessageBox.question(
            self, "保存场景", "当前场景尚未保存。要先保存再继续吗？",
            QMessageBox.StandardButton.Save | QMessageBox.StandardButton.Discard | QMessageBox.StandardButton.Cancel,
            QMessageBox.StandardButton.Save)
        return result == QMessageBox.StandardButton.Discard or (
            result == QMessageBox.StandardButton.Save and self.save(draft=True))

    def pick_scene(self):
        if self.pending is None:
            path, _ = QFileDialog.getOpenFileName(self, "打开场景", str(SCENES), "场景 (*.yaml *.yml *.json)")
            if path:
                self.load_scene(path)

    def pick_layout(self):
        """Open even an invalid draft for repair, without replacing the current scene."""
        if self.pending is not None:
            return
        path, _ = QFileDialog.getOpenFileName(self, "打开巡检布局", str(LAYOUTS), "布局 (*.json *.yaml *.yml)")
        if path:
            from ..layout import load_layout
            from .editor import LayoutDialog

            try:
                layout = load_layout(path, draft=True)
                dialog = LayoutDialog(self, layout)
                if dialog.exec() and self.load_scene(dialog.value):
                    self.editor.saved = None
                    self.controls()
            except FILE_ERRORS as exc:
                self.warn(f"无法读取巡检布局  {exc}")

    def load_tag_example(self, case):
        """Load the same inputs as the batch runner, leaving launch to the operator."""
        try:
            defaults = self.tag_plan["defaults"]
            options = load_experiment(case["experiment"])
            camera = load_camera(defaults["camera"])
            seed = defaults["seed"]
            if not self.load_scene(defaults["scene"]):
                return
            self.seed = self.editor.seed = seed
            # This preset belongs to the example, not to the next scene.
            self.options = self.defaults = options
            self.rig_pinned = False
            self._match_mode()
            self.set_camera(camera)
            self.tip.setText(f"13.22 米 · {case['title']}    选择“启动实验”在本机隔离 SITL 完成起飞、三航点和降落。")
        except FILE_ERRORS as exc:
            self.warn(f"无法载入示例  {exc}")

    def load_scene(self, source):
        if self.pending is not None or self.attached:
            return False
        try:
            scene = load_scene(source)
        except FILE_ERRORS as exc:
            self.warn(str(exc))
            return False
        if not self.confirm_replace():
            return False
        self._leave_replay()
        self.scene_path = None
        if not isinstance(source, dict) and Path(source).is_file():
            path = Path(source).resolve()
            if not (path.parent / "manifest.json").exists() and path.parent not in (SCENES, LAYOUTS):
                self.scene_path = path
        if scene.get("layout_hash"):
            self.world.mode.setCurrentIndex(0)
        if self.options is self.defaults:
            self.options = self.defaults = self._preset(scene)
        self.editor.set_scene(scene)
        self.map.fit()
        self.home()
        if self.world.camera and scene.get("world", {}).get("model") == "factory" and not scene.get("layout_hash"):
            self.world.mode.setCurrentText("自由")
        return True

    def save(self, *, as_copy=False, path=None, draft=False):
        if self.pending is not None and not draft:
            return False
        if self.video and not draft:
            self.warn("实拍录像没有场景配置。请使用导出保存当前帧。")
            return False
        draft = draft or self.editing
        source = self.editor.scene if draft else self.record.manifest["scene"]
        if not path and draft and not as_copy:
            path = self.scene_path
        if not path:
            suffix = "json" if source.get("layout_hash") else "yaml"
            path, _ = QFileDialog.getSaveFileName(self, "保存场景副本", f"{source['name']}.{suffix}",
                                                  "场景 (*.yaml *.yml *.json)")
        if not path:
            return False
        try:
            save_scene(source, path)
        except FILE_ERRORS as exc:
            self.warn(str(exc))
            return False
        if draft:
            self.scene_path = Path(path)
            self.editor.saved = self.editor.scene
        self.controls()
        self.tip.setText(f"场景已保存    {path}")
        return True

    def pick_camera(self):
        path, _ = QFileDialog.getOpenFileName(self, "打开镜头档案", str(PLATFORM / "cameras"),
                                              "镜头档案 (*.yaml *.yml *.json)")
        if path:
            self.set_camera(path)

    def set_camera(self, camera):
        try:
            self.camera = load_camera(camera)
        except FILE_ERRORS as exc:
            self.warn(str(exc))
            return
        self._scene_changed(self.editor.scene)

    def edit_camera(self):
        dialog = ConfigDialog(self, "镜头配置 · YAML", self.camera, load_camera,
                              "修改渲染镜头。可在实验设置中为被测算法指定另一份标定。")
        if dialog.exec():
            self.set_camera(dialog.value)

    def configure(self):
        dialog = Settings(self, self.options, self.seed, rig_pinned=self.rig_pinned)
        if dialog.exec():
            # An explicit snapshot can exactly match today's preset. Keep that choice in this draft only.
            if dialog.options != self.options or dialog.rig_pinned != self.rig_pinned:
                self.options = dialog.options
                self.rig_pinned = dialog.rig_pinned
            needs_sitl = self.options["video"]["backend"] != "opencv" or self.options["inspection"]
            self._match_mode(1 if needs_sitl else self.mode.currentIndex())
            self.seed = self.editor.seed = dialog.seed.value()
            self._scene_changed(self.editor.scene)

    def _match_mode(self, source=1):
        """Reflect a complete experiment without applying a second set of defaults."""
        with QSignalBlocker(self.platform_mode), QSignalBlocker(self.mode):
            self.platform_mode.setCurrentText(FIDELITY if self.options["video"]["backend"] == "ue" else QUICK)
            self.mode.setCurrentIndex(source)

    def _preview_camera(self, scene):
        """Honor a navigation instance's own mount and output grid when one is selected."""
        if self.options["video"]["backend"] == "none" or self.camera is None:
            return None
        lens = navigation_lenses(self.options)[0] if self.options.get("camera_rig") else scene_camera(scene, self.camera)
        return image_camera(lens, self.options["video"])

    def _scene_changed(self, scene):
        self.banner.hide()
        if self.editing and scene.get("layout_hash") and self.options is not self.defaults:
            try:
                scene = self.editor.replan(self.options["camera_rig"] if self.options["inspection"] else None)
            except FILE_ERRORS as exc:
                self.warn(f"当前装配无法生成计划，仍显示原航线 · {exc}")
        self.map.set_scene(scene, reset=False)
        try:
            if self.camera is None and self._default_camera is not None and self.options["video"]["backend"] != "none":
                self.camera = load_camera(self._default_camera)
            camera = self._preview_camera(scene)
            self.renderer = Renderer(scene, camera) if camera is not None else None
            if camera is None:
                self.image.clear("已关闭虚拟成像")
                self.performance.setText("仅飞行数据")
        except FILE_ERRORS as exc:
            camera = self.camera
            self.renderer = None
            self.image.clear(str(exc))
            self.warn(str(exc))
        self.controls()
        self.world.set_scene(scene, camera,
                             fit=not self.editor.dirty, rig=self.options.get("camera_rig"),
                             sensors=self.options.get("sensors", "all"))
        if self.world.unreal:
            self.world.unreal.bind(self.options)
        self.preview(self.pose.pose())

    def home(self):
        points = self.editor.scene["waypoints"]
        self.move_to(points[0] if points else {"x": 0., "y": 0., "z": self.editor.scene["ground_z"] + 1.5})

    def move_to(self, item):
        height = item["z"] if "z" in item and "size" not in item else self.pose.pose()[2]
        self.pose.move([item["x"], item["y"], height, 0, 0, radians(item.get("yaw_deg", 0.))])

    def preview(self, pose):
        if not self.editing:
            return
        self.world.demo.setChecked(False)
        footprint = []
        if self.world.camera:
            footprint, _ = Projection(pose, self.world.camera, self.editor.scene["ground_z"]).footprint()
        self.map.display(0., {"truth": {"pose": pose}}, footprint)
        self.world.display(pose, {})
        if self.renderer:
            self.image.preview(self.renderer, pose, self.options["video"]["effects"], self.seed)

    def _demo_preview(self, pose, t):
        """Display the synthetic sample without mutating the editor pose or its saved route."""
        if not self.editing:
            return
        self.image.playing = self.world.demo.isChecked()
        self.map.display(t, {"truth": {"pose": pose}}, [])
        if self.renderer:
            self.image.preview(self.renderer, pose, self.options["video"]["effects"], self.seed, t)

    def preview_ready(self, annotations, elapsed):
        if not self.editing:
            return
        if self.world.demo.isChecked():
            self.performance.setText(f"演示 · {self.world.clock:.2f} s")
            return
        self.map.display(0., {"truth": {"pose": self.pose.pose()}}, annotations["footprint"])
        self.performance.setText(f"单帧渲染与标注  {elapsed*1000:.1f} ms")

    def edit(self):
        if self.pending is not None:
            return
        self._leave_replay()
        if self.renderer is None:
            self._scene_changed(self.editor.scene)
            return
        self.map.set_scene(self.editor.scene)
        self.world.set_scene(self.editor.scene, self.renderer.camera,
                             rig=self.options.get("camera_rig"), sensors=self.options.get("sensors", "all"))
        if self.world.unreal:
            self.world.unreal.bind(self.options)
        self.controls()
        self.preview(self.pose.pose())

    def clone_record(self):
        if not self.record or not self.confirm_replace():
            return
        manifest = self.record.manifest
        if manifest["camera"] is not None:
            self.camera = load_camera(manifest["camera"])
        self.options = load_experiment(manifest["experiment"])
        self.rig_pinned = self.options["camera_rig"] is not None
        if "image_camera" not in manifest and not self.options.get("camera_rig"):
            self.options["video"]["rectify"] = False
        if self.options["calibration"]:
            sensor = self.record.path / "sensor_calibration.yaml"
            self.options["calibration"] = str(sensor if sensor.is_file() else self.record.path / "calibration.yaml")
        self.seed = self.editor.seed = manifest["seed"]
        self.editor.saved = self.editor.scene
        self._match_mode(1 if manifest["mode"] == "sitl" else 0)
        self.load_scene(manifest["scene"])
        if manifest["mode"] == "sample" and self.options["sample"]["pose"] is not None:
            self.pose.move(self.options["sample"]["pose"])
            self.mode.setCurrentIndex(2)

    def _leave_replay(self):
        self.transport.pause()
        self.rviz.stop()
        self.image.clear()
        self.gimbal.reset()
        self.rig_panel.reset()
        self.transport.set_range([], [], 0.)
        with QSignalBlocker(self.transport):
            self.transport.move(0.)
        self.transport.live(False)
        self.routes = []
        self.route_mode.hide()
        self.route_info.hide()
        self.nearest.hide()
        if self.video:
            self.video.close()
        self.video = self.record = self.other = self.other_index = None
        self.sidecar = []
        self.results = {}
        self.evidence.set_records(None, None)
        self.map.set_records(None)
        self.trace.set_records(None, None)
        self.image.source.setCurrentIndex(0)
        self.banner.hide()

    def pick_record(self):
        if self.pending is None:
            selected = QFileDialog.getExistingDirectory(self, "打开记录目录", str(RUNS))
            if selected:
                self.open_record(selected)

    def refresh_examples(self):
        """List only recordings that are present on this machine."""
        self.examples.clear()
        root = PLATFORM / "local/examples"
        records = [(root / "tag13" / c["name"], "13.22 米 · " + c["title"])
                   for c in self.tag_plan["cases"]]
        for path in sorted(root.glob("*/flight-*/manifest.json")):
            records.append((path.parent, f"实飞轨迹 · {path.parent.parent.name} / {path.parent.name}"))
        for path, title in records:
            if (path / "manifest.json").is_file():
                self.examples.addAction(title, lambda _=False, p=path: self.open_record(p))
        self.examples.setEnabled(not self.examples.isEmpty())

    def pick_log(self):
        """Read the small ARM/EV catalog in a child, keeping the editor responsive."""
        path, _ = QFileDialog.getOpenFileName(self, "选择飞控日志", "", "DataFlash (*.BIN *.bin)")
        if path:
            self.log_intervals = Path(self.temp.name) / f"{run_name()}.json"
            self._start(Path(path), ["from-log", path, "--intervals", "--output", str(self.log_intervals)],
                        job=LOG_INTERVALS)

    def _pick_interval(self, path):
        """Offer recorded identities instead of guessing an ARM number for a missing start."""
        try:
            choices = json.loads(self.log_intervals.read_text(encoding="utf-8"))
            items = {item["label"]: item for item in choices}
            label, ok = QInputDialog.getItem(self, "生成实飞轨迹回放",
                                             "ARM 航次与 EV 空中片段独立编号。沿用当前场景和镜头。",
                                             list(items), 0, False)
            if ok:
                item = items[label]
                self.launch(flight=(path, item["number"], item["kind"]))
        except FILE_ERRORS as exc:
            self.warn(f"无法读取航次目录  {exc}")

    def pick_video(self):
        path, _ = QFileDialog.getOpenFileName(self, "打开实拍录像", "", "录像 (*.mkv *.mp4 *.mov)")
        if path:
            self.open_video(path)

    def pick_results(self):
        """Add a frame-linked estimate without modifying the saved recording or metrics."""
        path, _ = QFileDialog.getOpenFileName(self, "离线算法结果", "", "逐帧结果 (*.jsonl)")
        if path:
            try:
                self.sidecar = read_results(self.record, path)
            except FILE_ERRORS as exc:
                self.warn(f"无法关联结果  {exc}")
                return
            self._update_record(full=True)
            self.image.overlay.setCurrentIndex(3)
            self.redraw()

    def open_video(self, path):
        try:
            source = FlightReplay(path)
        except (ImportError, *FILE_ERRORS) as exc:
            self.warn(f"无法回放实拍录像  {exc}")
            return False
        self._leave_replay()
        if self.world.unreal:
            self.world.unreal.stop()
        self.video = source
        self.controls()
        self.transport.set_range(source.times, [], source.times[-1])
        self.transport.live(False)
        self.transport.move(0.)
        return True

    def _load_products(self, record):
        """Make clearance and media evidence independently seekable after validation."""
        if record.manifest["experiment"].get("camera_rig"):
            self.rig_panel.load(record)
        else:
            self.gimbal.load(record)
        try:
            self.routes = replay_routes(record, self.map.scene)
            if self.routes:
                with QSignalBlocker(self.route_mode):
                    self.route_mode.clear()
                    self.route_mode.addItem("自动")
                    self.route_mode.addItems(["固定 · " + r.title for r in self.routes])
                self.route_mode.show()
                self.route_info.show()
        except FILE_ERRORS as exc:
            self.warn(f"航线对照不可用，仅显示初始场景  {exc}")
        metrics = record.path / "metrics.json"
        if not metrics.is_file():
            return
        try:
            near = recorded_metrics(record.path, record.manifest).get("clearance")
            if near:
                self.nearest_time = float(near["t"])
                self.nearest.setText(f'最小净空 {near["clearance_m"]:.3f} m')
                self.nearest.setToolTip(f'{near["box"]} · {near["part"]} · {near["t"]:.4f} s')
                self.nearest.show()
        except FILE_ERRORS as exc:
            self.warn(f"净空指标不可用  {exc}")

    def open_record(self, path, *, live=False):
        try:
            record = Recording(_directory(path))
            identity, rig = recording_inputs(record.path, record.manifest)
            options = record.manifest["experiment"]
            if rig:
                options["camera_rig"] = rig
            frozen = record.manifest["scene"]
            scene = load_scene(frozen, rig=rig if options.get("inspection") else None)
            if options.get("video", {}).get("backend") != "none":
                load_camera(record.manifest["camera"])
            layout_hash = record.manifest.get("layout_hash", record.manifest["scene"].get("layout_hash"))
            if layout_hash and layout_hash != scene.get("layout_hash"):
                raise ValueError("记录布局摘要与场地快照不匹配")
            if "inspection_plan" in frozen:
                # Check the geometry above, but never replace a recorded route with today's planner.
                scene = frozen
        except FILE_ERRORS as exc:
            self.warn(f"无法载入记录  {exc}")
            return False
        self._leave_replay()
        self.record = record
        self.map.set_scene(scene)
        self.world.set_scene(scene, record.manifest.get("image_camera", record.manifest["camera"]),
                             rig=rig, sensors=options.get("sensors", "all"))
        if self.world.unreal:
            self.world.unreal.bind(options, identity.get("session_id"), identity=identity)
        if live:
            owned = self.pending is not None and self.pending.resolve() == record.path.resolve()
            self.rig_panel.load(record, live=True, owned=owned)
        else:
            self._load_products(record)
        warnings = [] if live else list(identity["warnings"])
        if record.changed_assets():
            warnings.append("纹理缺失或版本有变化，原始图像仍可回放。复现实验前请核对素材哈希。")
        if warnings:
            self.warn(" · ".join(warnings))
        self.evidence.setCurrentIndex(0)
        if record.manifest["mode"] == "flight":
            self.trace.group.setCurrentText("实飞轨迹")
        elif record.streams.get("line"):
            self.image.overlay.setCurrentIndex(3)
            group = "巡线误差" if record.manifest["experiment"]["correction"] == "off" else "巡线与 Tag"
            self.trace.group.setCurrentText(group)
        elif self.trace.group.currentText().startswith(("巡线", "实飞")):
            self.trace.group.setCurrentIndex(0)
        self._update_record(full=True)
        self.transport.live(live)
        # SITL can record several startup events before the first exposure.
        first_frame = self.transport.frames[0] if self.transport.frames else 0.
        self.transport.move(self.transport.duration if live else first_frame)
        return True

    def toggle_compare(self):
        if self.other:
            self.compare_to(None)
        else:
            path = QFileDialog.getExistingDirectory(self, "选择对比记录 B", str(RUNS))
            if path:
                self.compare_to(path)

    def compare_to(self, path):
        try:
            other = Recording(_directory(path)) if path else None
            index = None
            if other:
                identity, rig = recording_inputs(other.path, other.manifest)
                if rig:
                    other.manifest["experiment"]["camera_rig"] = rig
                    index = ExposureIndex(other)
                    if not index.session:
                        index.refresh()  # Only legacy records need the log to identify their session.
                if identity["warnings"]:
                    self.warn("对比记录 · " + " · ".join(identity["warnings"]))
            self.other, self.other_index = other, index
        except FILE_ERRORS as exc:
            self.warn(f"无法读取对比记录  {exc}")
            return
        self.transport.pause()
        self.image.source.setCurrentIndex(0)
        progress = not any(r and r.manifest["mode"] == "flight" for r in (self.record, self.other))
        self.alignment.setEnabled(progress)
        if not progress:
            self.alignment.setCurrentIndex(0)
        self._update_record(full=True)
        self.redraw()

    def align(self):
        self.trace.set_records(self.record, self.other, bool(self.alignment.currentIndex()), recompute=False)
        self.redraw()

    def _filter_events(self, events):
        """Event jumps and plot ticks follow the same search as the table."""
        self.transport.set_range(self.transport.frames, events, self.transport.duration)
        self.trace.events = events
        self.trace.update()

    def _update_record(self, *, full=False):
        """Tail all events, refreshing more expensive static drawings at a lower rate."""
        r = self.record
        # Step through measured FDM poses when there is no exposure clock.
        ticks = r.pose_stream if r.manifest["camera"] is None else "frames"
        frames = [row["t"] for row in r.streams.get(ticks, ())]
        duration = max([0.] + [rows[-1]["t"] for rows in r.streams.values() if rows])
        if full or self.evidence.events.rowCount() != len(r.streams.get("events", ())):
            self.evidence.set_records(r, self.other)
        self.transport.set_range(frames, self.evidence.visible_times, duration)
        if full or (self.plot_job is not None and self.plot_job.done()):
            plots = self.plot_job
            self.plot_job = None
            tracks, curves = (None, None) if full else plots.result()
            self.map.set_records(r, self.other, prepared=tracks)
            self.trace.duration, self.trace.events = duration, self.evidence.visible_times
            self.trace.set_records(r, self.other, bool(self.alignment.currentIndex()), prepared=curves)
            self.controls()
        if not full and self.plot_job is None and time.monotonic()-self.last_summary >= 1.:
            self.last_summary = time.monotonic()
            snapshot = copy(r)
            snapshot.streams = {k: list(v) for k, v in r.streams.items()}
            self.plot_job = self.plot_worker.submit(_plots, snapshot)
        if full or self.result_count != len(r.streams.get("results", ())):
            self.result_count = len(r.streams.get("results", ()))
            self.results = {}
            for source in (r, self.other):
                if source:
                    by_frame = defaultdict(list)
                    for result in source.streams.get("results", ()):
                        by_frame[result["frame"]].append(result)
                    if source is r:
                        for result in self.sidecar:
                            by_frame[result["frame"]].append(result)
                    self.results[source] = by_frame

    def redraw(self):
        self.display(self.transport.t)

    def inspect_routes(self):
        self.transport.detach()
        self.transport.pause()
        compare_routes(self, self.routes)

    def _show_route(self, t):
        """Switch both views only at submission boundaries, also when scrubbing backwards."""
        selected = self.route_mode.currentIndex()
        active = bisect_right(self.routes, t, key=lambda route: route.time) - 1
        self.route_mode.setItemText(0, "自动 · " + self.routes[active].title)
        scene = self.routes[selected - 1 if selected else active].scene
        if self.map.scene is not scene:
            self.map.set_scene(scene, reset=False)
            self.world.set_scene(scene, self.world.camera, fit=False, rig=self.world.camera_rig,
                                 sensors=self.world.sensors)

    def display(self, t):
        """The cursor is always in A seconds. Match B by time or by a directed leg."""
        if self.video:
            i = max(0, bisect_right(self.video.times, t)-1)
            self.image.playing = self.transport.timer.isActive()
            self.image.video(self.video, i)
            meta = self.video.metadata(i)
            self.frame_details = meta
            self.image.info.setEnabled(True)
            self.performance.setText(f"PTS {meta['pts']}   ×   {meta['time_base']}    ·    {i+1} / {len(self.video)}")
            return
        if self.record is None:
            return
        if self.routes:
            self._show_route(t)
        other_t = None
        if self.other:
            other_t = aligned_time(self.record, self.other, t, bool(self.alignment.currentIndex()))
            self.match.setText("B 无匹配" if other_t is None else f"B {other_t:.3f} s")
        self.gimbal.display(t)
        self.rig_panel.display(t)
        self.trace.display(t)
        self.evidence.display(t, other_t)
        rows = {k: self.record.at(k, t) for k in STREAMS}
        other_rows = {k: self.other.at(k, other_t) for k in STREAMS} if other_t is not None else {}
        footprint = []
        if pose := rows[self.record.pose_stream]:
            manifest = self.record.manifest
            camera = manifest.get("image_camera", manifest["camera"])
            if camera is not None:
                footprint = Projection(pose["pose"], camera, manifest["scene"]["ground_z"]).footprint()[0]
        self.map.display(t, rows, footprint, other_rows)
        self.world.display(pose["pose"] if pose else None, rows)
        if self.image.source.currentIndex() == 1:
            source, image_t = self.other, other_t
        else:
            source, image_t = self.record, t
        frame = _frame_at(source, image_t)
        still = None
        index = self.rig_panel.index if source is self.record else self.other_index
        if frame and index is None and source.manifest["experiment"].get("rig_video") == "nvenc":
            frame = None  # A failed rig check must not turn a virtual path into a loose JPEG read.
        if index and frame is not None:
            try:
                name = frame["camera_id"]
                if index.cameras[name]["role"] != "navigation":
                    raise ValueError("下视帧来源不符")
                index.validate(name, frame)
                if source is self.record and self.rig_panel.event:
                    folder, event = self.rig_panel.event
                    expected = event["images"][name]
                    index.validate_photo(expected, frame)
                    if "volume" in frame or index.direct:
                        still = index.path(expected["original_path"], folder)
            except (ImportError, *FILE_ERRORS) as exc:
                frame = None
                self.warn(f"下视原片受限  {exc}")
        self.image.info.setEnabled(frame is not None)
        self.frame_details = None
        if frame and frame.get("path"):
            results = self.results[source].get(frame["frame"], [])
            if line := image_result(source, frame):
                results = [r for r in results if r.get("kind") != "line"] + [line]
            self.frame_details = {"capture": frame, "results": results}
            index = self.rig_panel.index if source is self.record else None
            movie = None
            if index and not self.rig_panel.event and self.rig_panel.source.currentIndex():
                movie = index.movie_at(frame["camera_id"], frame["t"], frame["seq"])
            if frame.get("retention") == "navigation":
                self.image.clear("下视仅保留灰度摘要，本帧无录像或原片")
            elif movie:
                self.image.rig_video(movie, frame, results)
            elif (still is None and frame.get("retention") == "checkpoints"
                  and (frame.get("sha256") is None or not (source.path / frame["path"]).is_file())):
                if index and self.rig_panel.event:
                    self.image.clear("检查点下视原片缺失")
                elif index:
                    self.rig_panel.transient(self.image, frame, results)
                else:
                    self.image.clear("本帧未留原片，请将该航次作为 A 路打开以回放录像")
            else:
                self.image.recorded(source, frame, results, still=still)
            self._performance(source, frame)
        elif source is not None and source.manifest["camera"] is None:
            self.image.clear("已关闭虚拟成像，使用地图、曲线和事件回放")
            self.performance.setText("仅飞行数据")
        else:
            self.image.clear("B 无对应时刻" if image_t is None else "此时刻无有效图像")
            self.performance.setText("图像缺测")
        if self.rviz.running and not self.rviz.stopping:
            self._cursor(t)

    def inspect_frame(self):
        self.transport.detach()
        self.transport.pause()
        if self.frame_details:
            payload = self.frame_details
            if "capture" in payload:
                # Long geometric polylines must not bury timestamps and quality.
                capture = dict(payload["capture"])
                annotations = capture.pop("annotations", None)
                payload = {"capture": capture, "results": payload["results"], "annotations": annotations}
            details(self, "当前采集帧与关联结果", json.dumps(payload, ensure_ascii=False, indent=2))

    def _performance(self, source, frame):
        frames = source.streams["frames"]
        i = bisect_right(frames, frame["t"], key=itemgetter("t"))-1
        j = max(0, i-10)
        span = frame["t"]-frames[j]["t"]
        fps = f"{(i-j)/span:.1f}" if span > 0 else "—"
        if source.manifest["mode"] == "flight":
            pose = source.at("ekf", frame["t"])
            speed = f"{hypot(*pose['velocity'][:2]):.2f}" if pose else "—"
            self.performance.setText(f"飞控 {frame['source_us'] / 1e6:.3f} s    ·    水平 {speed} m/s    ·    {fps} Hz")
            return
        speed = f"{frame['speed']:.2f}×" if frame.get("speed") is not None else "—"
        latency = f"{frame['latency_s']*1000:.1f}" if frame.get("latency_s") is not None else "—"
        render = f"{frame['render_s']*1000:.1f}" if frame.get("render_s") is not None else "—"
        self.performance.setText(f"仿真 {speed}    ·    {fps} Hz    ·    渲染 {render} ms    ·    "
                                 f"延迟 {latency} ms    ·    丢帧 {frame.get('dropped', '—')}")

    def pick_export(self):
        self.transport.pause()
        path = QFileDialog.getExistingDirectory(self, "导出到新建子目录", str(RUNS))
        if path:
            try:
                self.export_to(Path(path)/("visual-"+run_name()))
            except FILE_ERRORS as exc:
                self.warn(f"导出未完成  {exc}")

    def export_to(self, target):
        """Create a new directory and use the CLI exporter for all numeric outputs."""
        target = Path(target)
        if self.image.target and (not self.image.shown or self.image.shown[0] != self.image.target):
            raise ValueError("当前画面仍在读取，请在画面更新后导出")
        target.mkdir(parents=True, exist_ok=False)
        for name, widget in (("workbench", self), ("map", self.map), ("curves", self.trace), ("camera", self.image)):
            if name == "camera" and self.record and self.record.manifest["camera"] is None and not self.image.picture:
                continue
            if widget.isVisible() and not widget.grab().save(str(target/f"{name}.png")):
                raise OSError(f"截图保存失败  {name}")
        if self.image.picture and not self.image.picture.save(str(target/"image.png")):
            raise OSError("原始画面保存失败")
        if self.video:
            index = max(0, bisect_right(self.video.times, self.transport.t)-1)
            write_json(target/"frame.json", self.video.metadata(index))
        elif self.record:
            export(self.record, target/"A" if self.other else target)
            if self.other:
                export(self.other, target/"B")
                progress = bool(self.alignment.currentIndex())
                with (target/"aligned.csv").open("w", encoding="utf-8-sig", newline="") as f:
                    table = csv.writer(f)
                    a_clock = "A_pose_s" if self.record.manifest["camera"] is None else "A_capture_s"
                    table.writerow(["mode", a_clock, "B_aligned_s"])
                    for t in self.transport.frames:
                        table.writerow(["progress" if progress else "time", t,
                                        aligned_time(self.record, self.other, t, progress)])
        else:
            save_scene(self.editor.scene, target/"scene.yaml")
            write_json(target/"preview.json", {"camera": self.camera, "pose": self.pose.pose(),
                                                    "experiment": self.options, "seed": self.seed})
        self.tip.setText(f"导出完成    {target}")

    def pick_plan(self):
        path, _ = QFileDialog.getOpenFileName(self, "选择实验计划", str(self.batch_plan.parent),
                                              "批处理计划 (*.yaml *.yml *.json)")
        if path:
            self.batch_plan = Path(path)
            self.resume = None
            self.controls()

    def pick_resume(self):
        path = QFileDialog.getExistingDirectory(self, "选择该计划上一次的批次目录", str(self.last_batch or RUNS))
        if path:
            if not (Path(path) / "plan.json").is_file():
                self.warn("请选择含 plan.json 的批次目录。")
                return
            self.resume = Path(path)
            self.controls()

    def batch_records(self):
        """Read the batch runner's summary and open one of its existing records."""
        path = QFileDialog.getExistingDirectory(self, "批次目录", str(self.last_batch or RUNS))
        if not path:
            return
        try:
            root = Path(path).resolve()
            report = json.loads((root / "batch.json").read_text())
            summary = json.loads((root / "summary.json").read_text())
            records = {}
            for item in report:
                folder = (root / item.get("record", item["name"])).resolve()
                if folder.parent != root:
                    raise ValueError("批次记录不在当前目录")
                records[f"{item['name']}  ·  {item['outcome']}"] = folder
            name, ok = QInputDialog.getItem(self, "批次汇总 · 打开航次",
                                            "   ".join(f"{k} {v}" for k, v in summary.items()),
                                            list(records), 0, False)
            if ok:
                self.open_record(records[name])
        except FILE_ERRORS as exc:
            self.warn(f"无法打开批次  {exc}")

    def _input(self, flight=None):
        """Use exactly the CLI's physical and algorithm lenses, plan and runtime requirements."""
        mode = "flight" if flight else ("sample", "sitl", "sample")[self.mode.currentIndex()]
        options = load_experiment(self.options)
        if flight:
            options = load_experiment({"video": options["video"], "calibration": options["calibration"]})
        elif mode == "sample":
            options["sample"]["pose"] = self.pose.pose() if self.mode.currentIndex() == 2 else None
        return prepare(mode, self.editor.scene, self.camera, options, self.seed)

    def check(self):
        """Show effective inputs before dispatch, without allocating a recording."""
        if not self.editing:
            return
        try:
            selection = self.platform_mode.currentText()
            if selection == BATCH:
                self._batch(preflight=True)
                return
            if selection == EXPLORE:
                program, args = explorer(self.editor.scene, self.temp.name)
                text = f"{self.context.text()}\n{program}\n{' '.join(args)}"
            else:
                spec = self._input()
                check_storage(spec, RUNS)
                text = describe(spec, output=RUNS)
            details(self, selection + " · 预检", text)
        except (RuntimeError, *FILE_ERRORS) as exc:
            self.warn(f"预检未通过  {exc}")

    def _batch(self, *, preflight=False):
        output = self.resume or (RUNS / f"batch-{run_name()}")
        args = ["batch", str(self.batch_plan), "--output", str(output)]
        if self.resume:
            args.append("--resume")
        if preflight:
            args.append("--preflight")
        self._start(output, args, job="批次预检" if preflight else BATCH)

    def derive(self, module, *, with_replay=False):
        """Export from the current recording, never the mutable editor."""
        if self.pending or not self.record:
            return
        try:
            check_recording(self.record.path, self.record.manifest)
            review = module == "inspection_review"
            name = "review" if review else "replay"
            output = self.record.path.with_name(f"{self.record.path.name}-{name}-{run_name()}")
            args = [str(self.record.path), "--output", str(output)]
            if review:
                args.append("--verify-images")
                if with_replay:
                    args.append("--with-replay")
                    if (self.record.manifest.get("inspection") or {}).get("terminal") == "08":
                        args.extend(["--verify-media", "08"])
            if (self.record.path / "original-archive.json").is_file():
                buttons = QMessageBox.StandardButton
                choice = QMessageBox.question(
                    self, "核对归档原片", "选“是”指定本机 TAR 目录，选“打开”使用异地验卷报告及交接摘要。\n"
                    "选“否”只使用本机记录。原片不全时，验收页保留待核或异常，UE 导出会停止。",
                    buttons.Yes | buttons.Open | buttons.No | buttons.Cancel, buttons.No)
                if choice == buttons.Cancel:
                    return
                if choice == buttons.Yes:
                    folder = QFileDialog.getExistingDirectory(self, "选择原片 TAR 所在目录", str(self.record.path.parent))
                    if not folder:
                        return
                    args.extend(["--original-volumes", folder])
                if choice == buttons.Open:
                    path, _ = QFileDialog.getOpenFileName(self, "打开验卷报告", str(self.record.path.parent),
                                                          "验卷报告 (*.json)")
                    if not path:
                        return
                    digest, ok = QInputDialog.getText(self, "核对独立交接摘要", "输入验卷端通过协作通道给出的报告 SHA-256")
                    if not ok:
                        return
                    args.extend(["--original-report", path, digest.strip()])
            self._start(output, args, job="核验原片" if review else "导出 UE 回放", module="visual_simulation." + module)
        except (RuntimeError, *FILE_ERRORS) as exc:
            self.warn(str(exc))

    def _start(self, output, args, *, job=None, **kwargs):
        self.world.demo.setChecked(False)
        self.banner.hide()
        self.evidence.log.clear()
        self.evidence.setCurrentWidget(self.evidence.log)
        self.experiment.launch(args, **kwargs)
        self.pending, self.job = output, job
        if not job:
            self.refresh.start()
        self.controls()

    def launch(self, *, flight=None):
        """Delegate every run to an existing entry point with a frozen input snapshot."""
        if not self.editing:
            return
        try:
            selection = self.platform_mode.currentText()
            if not flight and selection == EXPLORE:
                folder = Path(self.temp.name)
                program, args = explorer(self.editor.scene, folder, freeze=True)
                self._start(folder, args, job=EXPLORE, executable=program)
                return
            if not flight and selection == BATCH:
                self._batch()
                return
            spec = self._input(flight)
            missing = resources(spec)
            if missing:
                raise ValueError("预检未通过 · " + " · ".join(missing))
            check_storage(spec, RUNS)
            options = spec["experiment"]
            if options["calibration"]:
                options["calibration"] = spec["calibration"]
            output, args = prepare_run(spec["scene"], self.camera, spec["mode"], options, self.seed, flight=flight)
            self._start(output, args)
        except (RuntimeError, *FILE_ERRORS) as exc:
            self.warn(str(exc))

    def progress(self, text):
        self.evidence.log.appendPlainText(text)
        if self.job:
            self.tip.setText(text.splitlines()[-1][:140])
        elif "正在收尾" in text:
            self.badge.setText("采集结算")
        elif "已经就绪" in text:
            self.badge.setText("闭环就绪")
        if self.record and not self.transport.freeze.isChecked():
            for line in text.splitlines():
                if "在途/待写/" in line:
                    self.capture.setText(line.strip())
                    self.capture.show()

    def stop_run(self):
        self.experiment.stop()
        self.stop.setEnabled(False)
        self.badge.setText("正在停止")
        self.tip.setText("已请求实验进程停止并清理，正在等待终态。")

    def _tick(self, *, final=False):
        if self.pending is None:
            return
        if self.record is None:
            if (self.pending / "manifest.json").is_file():
                self.open_record(self.pending, live=not final)
            return
        if not final and not self.transport.freeze.isChecked():
            # Freeze the entire display, including trajectory history. The CLI
            # continues appending and refresh() catches up when following resumes.
            return
        try:
            self.record.refresh()
            self._update_record(full=final)
            if self.transport.freeze.isChecked():
                # BIN telemetry can already span the whole flight while images are still rendering.
                if self.record.manifest["mode"] == "flight" and self.transport.frames:
                    self.transport.move(self.transport.frames[-1])
                else:
                    self.transport.move(self.transport.duration)
        except FILE_ERRORS as exc:
            self.warn(f"读取本次实验进度失败，后台实验继续  {exc}")

    def _done(self, code):
        self.refresh.stop()
        if self.job:
            self._job_done(code)
            return
        # A recording first opened by this final tick already loaded its products.
        was_open = self.record is not None
        self._tick(final=True)
        if was_open and self.record is not None:
            self._load_products(self.record)
        self.pending = None
        self.transport.live(False)
        if self.record is None:
            self.edit()
        elif self.record.manifest["mode"] == "flight" and self.transport.frames:
            self.transport.move(self.transport.frames[0])
        else:
            self.redraw()
        self.controls()
        if code and not self.experiment.stopping:
            error = self.record.manifest.get("error") if self.record else None
            self.warn(error or self.experiment.last_line or f"实验未成功结束，进程退出码为 {code}。")
        elif self.record and self.record.manifest["mode"] != "flight":
            self.tip.setText(f"本次记录    {self.record.path}")
        self._finish_close()

    def _job_done(self, code):
        """Keep CLI reports available after the child exits, including interrupted batches."""
        job, output = self.job, self.pending
        self.pending = self.job = None
        if job == BATCH and (output / "plan.json").is_file():
            self.last_batch = output
            self.resume = output if code else None
        self.controls()
        if self.experiment.stopping:
            self.tip.setText(f"{job} 已停止 · {output}")
        elif job == "批次预检" and not self.closing:
            if code:
                self.warn(self.experiment.last_line or f"{job} 退出码 {code}")
            details(self, job, self.evidence.log.toPlainText())
        elif code:
            self.warn(self.experiment.last_line or f"{job} 退出码 {code}")
        elif job == LOG_INTERVALS:
            if not self.closing:
                self._pick_interval(output)
        elif job == EXPLORE:
            self.tip.setText("场景探索已结束。请通过场景菜单导入 UE 导出的布局。")
        else:
            self.tip.setText(f"{job} 已完成 · {output}")
            if job == "核验原片" and not self.closing:
                page = output / "index.html"
                if not page.is_file() or not QDesktopServices.openUrl(QUrl.fromLocalFile(str(page))):
                    self.warn(f"请手动打开本地验收页  {page}")
        self._finish_close()

    def _cursor(self, t):
        try:
            temp = self.cursor.with_suffix(".tmp")
            temp.write_text(f"{t:.9f}", encoding="utf-8")
            temp.replace(self.cursor)
        except OSError as exc:
            self.warn(f"RViz2 光标同步失败  {exc}")

    def toggle_rviz(self):
        if self.rviz.running:
            self.rviz.stop()
        elif self.record:
            self._cursor(self.transport.t)
            self.rviz.launch(["rviz", "--record", str(self.record.path), "--cursor", str(self.cursor)])
            self.rviz_button.setText("关闭 RViz2")

    def _rviz_done(self, code):
        self.rviz_button.setText("RViz2")
        if code and not self.rviz.stopping:
            self.warn(f"三维视图不可用  {self.rviz.last_line or code}。其他视图可继续使用。")
        self._finish_close()

    def _finish_close(self):
        if self.closing and not self.experiment.running and not self.rviz.running:
            QTimer.singleShot(0, self.close)

    def closeEvent(self, event):
        if not self.closing and not self.confirm_replace():
            event.ignore()
            return
        self.closing = True
        self.transport.pause()
        if self.world.unreal:
            self.world.unreal.stop()
        if self.experiment.running or self.rviz.running:
            event.ignore()
            self.rviz.stop()
            self.stop_run()
            return
        if self.world.unreal and self.world.unreal.running:
            event.ignore()
            return
        self.image.shutdown()
        self.gimbal.capture.shutdown()
        self.gimbal.reset()
        self.rig_panel.reset()
        self.plot_worker.shutdown(wait=True, cancel_futures=True)
        if self.video:
            self.video.close()
        self.temp.cleanup()
        event.accept()
