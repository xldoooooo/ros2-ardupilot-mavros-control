"""Headless draft editing and preview tests for physical Tag and tape layers."""

import os
from copy import deepcopy

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PySide6.QtCore import QTimer
from PySide6.QtWidgets import QApplication, QDialog, QPushButton

from visual_simulation.camera import Renderer
from visual_simulation.defects import preset, tape_length
from visual_simulation.layout import default_layout
from visual_simulation.scene import load_scene, save_scene
from visual_simulation.workbench.defect_dialog import DefectDialog
from visual_simulation.workbench.editor import SceneTable


@pytest.mark.parametrize(
    ("layer", "obj", "mark"),
    [
        ("lines", {"id": "A01-L1", "start": [0.0, 0.0], "end": [5.0, 0.0]}, "line"),
        ("tags", {"id": 3, "x": 1.0, "y": 0.0, "size": 0.15}, "tag"),
    ],
)
def test_dialog_presets_validation_and_reset_keep_source_independent(layer, obj, mark):
    app = QApplication.instance() or QApplication([])
    obj["defects"] = [{"kind": "dust", "strength": 0.5}]
    original = deepcopy(obj)
    length = tape_length(obj) if mark == "line" else None
    dialog = DefectDialog(None, obj, layer)
    dialog.show()
    app.processEvents()
    buttons = {widget.text(): widget for widget in dialog.findChildren(QPushButton)}
    assert dialog.value == original["defects"]
    assert not dialog.image.pixmap().isNull()
    buttons["重度"].click()
    assert dialog.value == preset(mark, True, length_m=length)
    buttons["轻度"].click()
    assert dialog.value == preset(mark, False, length_m=length)
    buttons["干净"].click()
    assert not dialog.value and not dialog.remove.isEnabled()
    dialog.add()
    dialog.table.cellWidget(0, 0).setCurrentIndex(1)
    dialog.table.item(0, 6).setText("7")
    assert dialog.value == [{"kind": "wear", "rect": [0.25, 0.25, 0.75, 0.75], "strength": 0.5, "seed": 7}]
    dialog.table.item(0, 1).setText("1")
    dialog.accept()
    assert not dialog.apply.isEnabled() and dialog.warning.isVisible() and dialog.isVisible()
    buttons["还原本次编辑"].click()
    assert dialog.apply.isEnabled() and dialog.value == original["defects"]
    dialog.remove.click()
    dialog.apply.click()
    assert dialog.result() == QDialog.DialogCode.Accepted and dialog.value == []
    assert obj == original
    dialog.close()
    app.processEvents()


@pytest.mark.parametrize("layout", [False, True])
def test_edit_through_scene_table_and_replay_saved_print(tmp_path, layout):
    """Use the editor button, including a legacy waypoint interval and an L1 line."""
    app = QApplication.instance() or QApplication([])
    editor = SceneTable()
    scene = load_scene(default_layout(aisles=2, bays=3) if layout else "broken")
    editor.set_scene(scene)
    index, x = (1, 1.15 + 7.45 * 0.55) if layout else (0, 0.4 + 0.8 * 0.55)
    pose = [x, 0, 1.25, 0, 0, 0]
    baseline = Renderer(scene, "standard").jpeg(pose)

    def choose(text):
        editor.select("lines", index)

        def click():
            dialog = app.activeModalWidget()
            if isinstance(dialog, DefectDialog):
                buttons = {b.text(): b for b in dialog.findChildren(QPushButton)}
                buttons[text].click()
                dialog.apply.click()
            if isinstance(dialog, QDialog) and dialog.isVisible():
                dialog.reject()

        timer = QTimer(editor)
        timer.setSingleShot(True)
        timer.timeout.connect(click)
        timer.start(0)
        editor.defects.click()
        timer.stop()

    choose("重度")
    assert editor.scene["lines"][index]["defects"]
    if layout:
        assert editor.scene["layout_digests"]["route_hash"] == scene["layout_digests"]["route_hash"]
        assert editor.scene["layout_digests"]["appearance_hash"] != scene["layout_digests"]["appearance_hash"]
    damaged = Renderer(editor.scene, "standard").jpeg(pose)
    assert baseline != damaged
    path = tmp_path / "edited.json"
    save_scene(editor.scene, path)
    assert Renderer(path, "standard").jpeg(pose) == damaged
    editor.undo.click()
    assert Renderer(editor.scene, "standard").jpeg(pose) == baseline
    editor.redo.click()
    assert Renderer(editor.scene, "standard").jpeg(pose) == damaged
    choose("干净")
    assert "defects" not in editor.scene["lines"][index]
    assert Renderer(editor.scene, "standard").jpeg(pose) == baseline
    editor.close()
    app.processEvents()
