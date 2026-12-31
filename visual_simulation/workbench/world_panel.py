"""Optional read-only 3D observer and 2D map sharing a single cursor."""

from __future__ import annotations

import time
from math import radians

import numpy as np
from PySide6.QtCore import QSignalBlocker, Qt, QTimer, Signal
from PySide6.QtWidgets import QStackedWidget, QVBoxLayout, QWidget

from .map_view import GAP_S
from .ui import STREAMS, button, combo, label, row


def _track(record):
    """Reduce an observer trajectory to line pairs. Never join missing samples."""
    if not record:
        return None
    rows = record.streams.get(record.pose_stream, [])
    result = []
    last = previous = None
    for sample in rows:
        if not sample.get("valid", True) or sample.get("pose") is None:
            last = previous = None
            continue
        p = sample["pose"][:3]
        if last is None or sample["t"] - previous > GAP_S:
            last = p
        elif sum((a - b)**2 for a, b in zip(last, p)) > .01**2:
            result.extend((last, p))
            last = p
        previous = sample["t"]
    return np.array(result) if result else None


def preview_pose(scene, index, delta=(0, 0, 0, 0)):
    """Resolve an observer-only offset; never mutate a submitted waypoint."""
    if index is None or not 0 <= index < len(scene["waypoints"]):
        return None
    p = scene["waypoints"][index]
    return [p["x"] + delta[0], p["y"] + delta[1], p["z"] + delta[2],
            0., 0., radians(p.get("yaw_deg", 0.) + delta[3])]


class WorldPanel(QWidget):
    """Load Qt Quick 3D only on demand. Keep all flight actions outside the viewer."""

    warning = Signal(str)
    demo_pose = Signal(object, float)

    def __init__(self, map_view):
        super().__init__()
        self.map = map_view
        self.world = self.scene = self.camera = self.camera_rig = None
        self.assembly = self.optics_state = None
        self.sensors = "all"
        self.pose = self.preview = None
        self.rows = {}
        self.tracks = None
        self.live_drive = None
        self.demo_sample = None
        self.clock = 0.
        self.dirty = self.fit = True
        self.mode = combo(["二维", "自由", "跟随", "俯视", "侧视", "下视", "云台", "机体"],
                          tip="三维下视为理想针孔预览。原始记录和镜头效果在右侧。")
        self.mode.currentIndexChanged.connect(self.refresh)
        self.optic = combo([], tip="按装配的相机 ID 切换云台，镜头位置和视场来自当前关节及标定")
        self.optic.hide()
        self.optic.activated.connect(self.refresh)
        self.hint = label("蓝线计划 · 黄点航点 · 绿框下视 · 橙框云台")
        self.hint.hide()
        self.cutaway = button("剖面", checkable=True, tip="移除屋顶，侧视和自由时同时隐藏近侧货架及墙体")
        self.cutaway.setChecked(True)
        self.cutaway.hide()
        self.annotations = button("标注", checkable=True, tip="航点、相机视锥、轨迹与点云，仅在观察视角可见")
        self.annotations.setChecked(True)
        self.annotations.toggled.connect(self._hint)
        self.annotations.hide()
        self.envelope = button("包络", checkable=True, tip="红色为主判据五球，橙色为草莓场景追加的护栏检查盒")
        self.envelope.hide()
        self.wind = button("气流", checkable=True, tip="青色风速、橙色受力、粉色位移、蓝色桨盘与尾流宽度，仅观察画面")
        self.wind.hide()
        self.demo = button("演示", checkable=True, tip="11 秒合成气流演示，不连接飞行进程，不修改场景")
        self.demo.hide()
        self.demo.toggled.connect(self._demo)
        self.timer = QTimer(self, timerType=Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self._step)
        self.stack = QStackedWidget()
        self.stack.addWidget(map_view)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        toolbar = row(self.mode, self.optic, self.cutaway, self.annotations, self.envelope, self.wind, self.demo, self.hint)
        self.unreal = None
        try:
            from .unreal import UnrealPreview

            # The external observer requires no local UE installation. No listener until opt-in.
            self.unreal = UnrealPreview(self)
            toolbar.addWidget(self.unreal.target)
            toolbar.addWidget(self.unreal.button)
        except ImportError as exc:
            QTimer.singleShot(0, lambda reason=str(exc): self.warning.emit(f"UE 观察不可用  {reason}"))
        self.map_controls = QWidget()
        self.map_controls.setLayout(self.map.toolbar)
        self.map.toolbar.setContentsMargins(0, 0, 0, 0)
        toolbar.addWidget(self.map_controls)
        toolbar.addStretch()
        layout.addLayout(toolbar)
        layout.addWidget(self.stack, 1)
        layout.addLayout(map_view.legend)
        self.plan_info = label("")
        self.plan_info.hide()
        layout.addWidget(self.plan_info)

    def _hint(self):
        if self.mode.currentText() in ("下视", "云台"):
            text = "几何预览 · 理想针孔"
        elif not self.annotations.isChecked():
            text = "仅几何外观"
        elif self.map.other:
            text = "轨迹 A 绿 · B 紫"
        else:
            text = "蓝线计划 · 绿框下视 · 橙框云台"
        self.hint.setText(text)

    def set_scene(self, scene, camera, *, fit=True, rig=None, sensors="all"):
        self.demo.setChecked(False)
        if self.unreal:
            self.unreal.configure(scene.get("world", {}))
        if self.scene and self.scene.get("world") != scene.get("world"):
            self.pose = self.preview = self.tracks = None
            self.rows = {}
            self.clock = 0.
        if self.scene is None or self.scene.get("name") != scene["name"]:
            self.envelope.setChecked("lidar" in scene.get("world", {}))
        self.scene, self.camera, self.camera_rig = scene, camera, rig
        self.dirty, self.fit = True, fit
        self.sensors, self.assembly, self.optics_state = sensors, None, None
        mounted = camera is not None and "gimbal" in scene.get("world", {}).get("cameras", {})
        with QSignalBlocker(self.optic):
            previous = self.optic.currentText()
            self.optic.clear()
            if rig:
                from ..camera_rig import CameraRig

                self.assembly = CameraRig(rig, sensors)
                self.cameras = self.assembly.cameras
                for name in self.assembly.body_poses():
                    if self.cameras[name]["role"] == "inspection":
                        self.optic.addItem(name)
                if previous:
                    self.optic.setCurrentText(previous)
                mounted = self.optic.count() > 0
        self.mode.model().item(5).setEnabled(camera is not None)
        self.mode.model().item(6).setEnabled(mounted)
        if self.mode.currentText() in ("下视", "云台") and camera is None:
            self.mode.setCurrentIndex(0)
        if self.mode.currentIndex():
            self.refresh()
        else:
            self.demo.setVisible(self._can_demo())

    def _can_demo(self):
        return bool(self.scene and self.scene.get("world", {}).get("crop")
                    and not self.map.record and not self.map.read_only)

    def refresh(self):
        """Report unsupported graphics or missing digital assets without closing 2D."""
        self.optic.setVisible(self.mode.currentText() == "云台" and self.optic.count() > 0)
        if self.mode.currentIndex() == 0:
            self.demo.setChecked(False)
            self.demo.setVisible(self._can_demo())
            self.stack.setCurrentWidget(self.map)
            self.map_controls.show()
            self.hint.hide()
            self.cutaway.hide()
            self.annotations.hide()
            self.envelope.hide()
            self.wind.hide()
            return
        if self.mode.currentText() == "云台" and not self.mode.model().item(6).isEnabled():
            self.mode.setCurrentIndex(1)
            self.warning.emit("此场景没有云台安装参数，已切换到自由视角。")
            return
        try:
            if self.world is None:
                from PySide6.QtQuick import QSGRendererInterface

                from ..render3d import WorldView

                view = WorldView(self)
                if not QSGRendererInterface.isApiRhiBased(view.quickWindow().rendererInterface().graphicsApi()):
                    view.deleteLater()
                    raise RuntimeError("当前 Qt 后端不支持三维图形")
                self.world = view
                self.world.warning.connect(self.warning)
                self.cutaway.toggled.connect(lambda active: self.world.root.setProperty("cutaway", active))
                self.annotations.toggled.connect(lambda active: self.world.root.setProperty("annotations", active))
                self.envelope.toggled.connect(lambda active: self.world.root.setProperty("envelope", active))
                self.wind.toggled.connect(self._wind_changed)
                self.world.root.setProperty("envelope", self.envelope.isChecked())
                self.stack.addWidget(view)
            if self.dirty:
                # Aircraft meshes follow the selected assembly without editing the portable survey.
                scene = self.scene
                if self.camera_rig and "world" in scene:
                    scene = dict(scene, world=dict(scene["world"], camera_rig=self.camera_rig, sensors=self.sensors))
                self.world.root.setProperty("mountedOptic", None)
                self.world.root.setProperty("mountedFrusta", None)
                self.world.set_scene(scene, self.camera, fit=self.fit)
                self.dirty = False
            self.world.set_view(self.mode.currentText())
            self.stack.setCurrentWidget(self.world)
            self.map_controls.hide()
            self.cutaway.setVisible(self.mode.currentText() in ("自由", "侧视", "俯视"))
            onboard = self.mode.currentText() in ("下视", "云台")
            self.annotations.setVisible(not onboard)
            self.envelope.setVisible(not onboard)
            self.wind.setVisible(not onboard and self.world.farm is not None)
            self._hint()
            self.hint.show()
            self.display(self.pose, self.rows, self.preview)
        except (ImportError, RuntimeError, ValueError, TypeError, OSError, KeyError, AttributeError) as exc:
            self.mode.setCurrentIndex(0)
            self.warning.emit(f"三维观察不可用，已保留二维和下视  {exc}")

    def _wind_changed(self, enabled):
        self.world.root.setProperty("windDebug", enabled)
        self.display(self.pose, self.rows, self.preview)

    def _sync_mounts(self, pose, clock):
        """Resolve physical camera centres and frusta once per changed joint state."""
        if not self.assembly:
            return
        from ..render3d import _frustum_edges, frustum

        sample = self.map.record.at("rig", clock, max_age=None) if self.map.record and clock >= 0 else None
        if sample and sample.get("gimbals"):
            joints = sample["gimbals"]
        elif clock >= 0 and self.world.farm and self.world.farm.motion.camera_rig:
            joints = self.world.farm.motion.camera_rig.gimbals
        else:
            self.assembly.reset()
            if pose is not None:
                self.assembly.poses(pose, allow_missing=True)
            joints = self.assembly.gimbals
        current = self.optic.currentText()
        state = (current, joints)
        if self.optics_state == state:
            return
        try:
            transforms = self.assembly.body_poses(joints)
        except (TypeError, ValueError) as exc:
            self.optics_state = None
            self.mode.setCurrentIndex(0)
            self.warning.emit(f"三维云台实录无效，已保留二维与独立原片  {exc}")
            return
        self.optics_state = state
        guides = []
        for name, transform in transforms.items():
            camera = self.cameras[name]
            lens = frustum(camera["width"], camera["height"], camera["K"], transform)
            if name == current:
                # The solved pose already contains the joint rotation and lever arm.
                self.world.root.setProperty("mountedOptic", lens)
            color = "#009c67" if camera["role"] == "navigation" else "#ef8523"
            guides.extend(_frustum_edges(lens, color))
        self.world.root.setProperty("mountedFrusta", guides)

    def _demo(self, enabled):
        """Run a local observer timeline. It cannot submit poses to the session."""
        if enabled:
            from ..factory.evaluate import demonstration

            self.samples = [demonstration(self.scene["world"], i/60) for i in range(661)]
            self.demo_sample = None
            self.started = time.perf_counter()
            self.timer.start(16)
            self._step()
        else:
            self.timer.stop()
            self.demo_sample = None
            if self.world and self.world.farm:
                self.world.farm.motion.seek([], 0.)
                self.world.farm.last = None
                self.world.root.setProperty("windGlyphs", [])
            if self.unreal and self.unreal.motion:
                self.unreal.motion.seek([], 0.)
            self._hint()
            if self.pose is not None and not self.map.record and not self.map.read_only:
                self.demo_pose.emit(self.pose, 0.)
            self.display(self.pose, self.rows, self.preview)

    def _step(self):
        t = time.perf_counter() - self.started
        if t >= 11:
            self.demo.setChecked(False)
            return
        sample = self.samples[int(t*60)]
        pose = sample["pose"]
        if self.demo_sample is sample:
            return
        self.demo_sample = sample
        self.clock = sample["t"]
        self.demo_pose.emit(pose, self.clock)
        if self.stack.currentWidget() is self.world and self.world.farm:
            self.world.display(pose)
            self.world.animate(pose, self.clock, timeline=self.samples)
            self._sync_mounts(pose, self.clock)
        if self.unreal:
            self.unreal.present()
        rpm = sample["rpm"]
        self.hint.setText(f"合成演示 · {t:.1f} s · {np.mean(rpm):.0f} RPM")

    def display(self, pose, rows, preview=None, t=None):
        self.pose, self.rows, self.preview = pose, rows, preview
        if self.demo.isChecked():
            if self._can_demo():
                self._step()
            else:
                self.demo.setChecked(False)
            return
        planning = self.map.planning
        if planning.scan or (self.map.record and self.map.record.streams.get("scans")):
            count = "缺测" if planning.xyz is None else f'{len(planning.xyz)} 点 · {planning.scan["t"]:.3f} s'
            if planning.executed:
                plan = "机载执行路径" if planning.lines is not None else "无执行路径"
            else:
                plan = f'规划输出 #{planning.plan["sequence"]}' if planning.lines is not None else "无有效轨迹"
            self.plan_info.setText(f"青色 · 估计配准点云 {count}    洋红 · {plan}")
            self.plan_info.show()
        else:
            self.plan_info.hide()
        self.clock = self.map.t if t is None else t
        if self.stack.currentWidget() is self.world:
            from ..render3d import solid

            self.demo.setVisible(self.world.farm is not None and self._can_demo())
            marks = [solid(value["pose"][:3], [.07] * 3, STREAMS[key][1], shape="#Sphere", lit=False)
                     for key, value in rows.items() if value and key != "truth" and self.map.visible_layer(key)]
            self.world.display(pose, preview, marks)
            if self.tracks is not self.map.tracks:
                self.tracks = self.map.tracks
                self.world.tracks(_track(self.map.record), _track(self.map.other))
                self._hint()
            clock = self.clock if self.map.record or self.map.read_only or t is not None else -1
            if clock >= 0 and self.world.farm and pose is not None:
                self.world.animate(pose, clock, record=self.map.record, timeline=self.live_drive)
                status = self.world.farm.motion.plants
                source = {"rpm": "转速", "pwm": "PWM 估算", "estimate": "高度估算", "missing": "缺失"}
                self.hint.setText(f"电机 {source[status.source]} · {np.mean(status.rpm):.0f} RPM")
            self.world.planning(clock, planning.xyz, planning.lines,
                                anchor=planning.anchor, cylinder=planning.cylinder)
            self._sync_mounts(preview if preview is not None else pose, -1 if preview is not None else clock)
        if self.unreal:
            self.unreal.present()
