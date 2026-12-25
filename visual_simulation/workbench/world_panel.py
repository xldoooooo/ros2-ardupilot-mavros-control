"""Optional read-only 3D observer and 2D map sharing a single cursor."""

from __future__ import annotations

import os
import time
from math import radians

import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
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

    def __init__(self, map_view):
        super().__init__()
        self.map = map_view
        self.world = self.scene = self.camera = None
        self.pose = self.preview = None
        self.rows = {}
        self.tracks = None
        self.live_drive = None
        self.clock = 0.
        self.dirty = self.fit = True
        self.mode = combo(["二维", "自由", "跟随", "俯视", "侧视", "下视", "云台", "机体"],
                          tip="三维下视为理想针孔预览。原始记录和镜头效果在右侧。")
        self.mode.currentIndexChanged.connect(self.refresh)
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
        toolbar = row(self.mode, self.cutaway, self.annotations, self.envelope, self.wind, self.demo, self.hint)
        self.unreal = None
        if os.getenv("VISUAL_SIM_UE") or os.getenv("VISUAL_SIM_UE_PORT"):
            try:
                from .unreal import UnrealPreview

                self.unreal = UnrealPreview(self)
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

    def set_scene(self, scene, camera, *, fit=True):
        self.demo.setChecked(False)
        if self.unreal:
            self.unreal.configure(scene.get("world", {}))
        if self.scene is None or self.scene.get("name") != scene["name"]:
            self.envelope.setChecked("lidar" in scene.get("world", {}))
        self.scene, self.camera = scene, camera
        self.dirty, self.fit = True, fit
        self.mode.model().item(6).setEnabled("gimbal" in scene.get("world", {}).get("cameras", {}))
        if self.mode.currentIndex():
            self.refresh()

    def refresh(self):
        """Report unsupported graphics or missing digital assets without closing 2D."""
        if self.mode.currentIndex() == 0:
            self.demo.setChecked(False)
            self.demo.hide()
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
                self.world.set_scene(self.scene, self.camera, fit=self.fit)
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

    def _demo(self, enabled):
        """Run a local observer timeline. It cannot submit poses to the session."""
        if enabled:
            from ..factory.evaluate import demonstration

            self.samples = [demonstration(self.scene["world"], i/60) for i in range(661)]
            self.started = time.perf_counter()
            self.timer.start(16)
            self._step()
        else:
            self.timer.stop()
            farm = self.world.farm
            farm.motion.seek([], 0.)
            farm.last = None
            self.world.root.setProperty("windGlyphs", [])
            self._hint()
            self.display(self.pose, self.rows, self.preview)

    def _step(self):
        t = time.perf_counter() - self.started
        if t >= 11:
            self.demo.setChecked(False)
            return
        sample = self.samples[int(t*60)]
        pose = sample["pose"]
        if self.world.farm.last == sample["t"] and self.world.farm.motion.rows is self.samples:
            return
        self.world.display(pose)
        self.world.animate(pose, t, timeline=self.samples)
        if self.unreal:
            self.unreal.present()
        rpm = self.world.farm.motion.plants.rpm
        self.hint.setText(f"合成演示 · {t:.1f} s · {np.mean(rpm):.0f} RPM")

    def display(self, pose, rows, preview=None, t=None):
        self.pose, self.rows, self.preview = pose, rows, preview
        planning = self.map.planning
        if self.map.record and self.map.record.streams.get("scans"):
            count = "缺测" if planning.xyz is None else f'{len(planning.xyz)} 点 · {planning.scan["t"]:.3f} s'
            plan = f'#{planning.plan["sequence"]}' if planning.lines is not None else "无有效轨迹"
            self.plan_info.setText(f"青色 · 估计配准点云 {count}    洋红 · 规划输出 {plan}")
            self.plan_info.show()
        else:
            self.plan_info.hide()
        self.clock = self.map.t if t is None else t
        if self.stack.currentWidget() is self.world:
            from ..render3d import solid

            editor = self.world.farm is not None and not (self.map.record or self.map.read_only)
            self.demo.setVisible(editor)
            if self.demo.isChecked():
                if editor:
                    self._step()
                else:
                    self.demo.setChecked(False)
                return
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
            self.world.planning(clock, self.map.planning.xyz,
                                self.map.planning.lines)
        if self.unreal:
            self.unreal.present()
