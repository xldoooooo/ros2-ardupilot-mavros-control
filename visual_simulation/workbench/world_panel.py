"""Optional read-only 3D observer and 2D map sharing a single cursor."""

from __future__ import annotations

from math import radians

from PySide6.QtCore import Signal
from PySide6.QtWidgets import QStackedWidget, QVBoxLayout, QWidget

from .ui import STREAMS, button, combo, label, row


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
        self.dirty = self.fit = True
        self.mode = combo(["二维", "自由", "跟随", "俯视", "侧视", "下视", "云台"],
                          tip="三维下视为理想针孔预览。原始记录和镜头效果在右侧。")
        self.mode.currentIndexChanged.connect(self.refresh)
        self.hint = label("蓝线计划 · 黄点航点 · 绿框下视 · 橙框云台")
        self.hint.hide()
        self.cutaway = button("剖面", checkable=True, tip="自由和侧视时隐藏近侧货架与墙体。仅影响三维观察。")
        self.cutaway.setChecked(True)
        self.cutaway.hide()
        self.stack = QStackedWidget()
        self.stack.addWidget(map_view)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        toolbar = row(self.mode, self.cutaway, self.hint)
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

    def set_scene(self, scene, camera, *, fit=True):
        self.scene, self.camera = scene, camera
        self.dirty, self.fit = True, fit
        self.mode.model().item(6).setEnabled("gimbal" in scene.get("world", {}).get("cameras", {}))
        if self.mode.currentIndex():
            self.refresh()

    def refresh(self):
        """Report unsupported graphics or missing digital assets without closing 2D."""
        if self.mode.currentIndex() == 0:
            self.stack.setCurrentWidget(self.map)
            self.map_controls.show()
            self.hint.hide()
            self.cutaway.hide()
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
                self.stack.addWidget(view)
            if self.dirty:
                self.world.set_scene(self.scene, self.camera, fit=self.fit)
                self.dirty = False
            self.world.set_view(self.mode.currentText())
            self.stack.setCurrentWidget(self.world)
            self.map_controls.hide()
            self.cutaway.setVisible(self.mode.currentText() in ("自由", "侧视"))
            onboard = self.mode.currentText() in ("下视", "云台")
            self.hint.setText("几何预览 · 理想针孔" if onboard else "蓝线计划 · 黄点航点 · 绿框下视 · 橙框云台")
            self.hint.show()
            self.display(self.pose, self.rows, self.preview)
        except (ImportError, RuntimeError, ValueError, TypeError, OSError, KeyError, AttributeError) as exc:
            self.mode.setCurrentIndex(0)
            self.warning.emit(f"三维观察不可用，已保留二维和下视  {exc}")

    def display(self, pose, rows, preview=None):
        self.pose, self.rows, self.preview = pose, rows, preview
        planning = self.map.planning
        if self.map.record and self.map.record.streams.get("scans"):
            count = "缺测" if planning.xyz is None else f'{len(planning.xyz)} 点 · {planning.scan["t"]:.3f} s'
            plan = f'#{planning.plan["sequence"]}' if planning.lines is not None else "无有效轨迹"
            self.plan_info.setText(f"青色 · 估计配准点云 {count}    洋红 · 规划输出 {plan}")
            self.plan_info.show()
        else:
            self.plan_info.hide()
        if self.stack.currentWidget() is self.world:
            from ..render3d import solid

            marks = [solid(value["pose"][:3], [.07] * 3, STREAMS[key][1], shape="#Sphere", lit=False)
                     for key, value in rows.items() if value and key != "truth" and self.map.visible_layer(key)]
            self.world.display(pose, preview, marks)
            self.world.planning(self.map.t if self.map.record else -1, self.map.planning.xyz,
                                self.map.planning.lines)
