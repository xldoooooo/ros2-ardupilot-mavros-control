"""Capture actual Qt Quick 3D framebuffers for asset, orientation and layer review."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtCore import QEventLoop, Qt, QTimer
from PySide6.QtWidgets import QApplication

from ..camera import image_camera, scene_camera
from ..render3d import WorldView
from ..render_bench import _bgr, _geometry
from ..scene import load_scene


def _settle():
    loop = QEventLoop()
    QTimer.singleShot(170, loop.quit)
    loop.exec()


def capture(path, output):
    """Observe a single local window, with no flight stack, telemetry or GPU benchmark."""
    app = QApplication.instance() or QApplication([])
    view = WorldView()
    warnings = []
    view.warning.connect(warnings.append)
    view.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
    view.resize(*(round(v / view.devicePixelRatioF()) for v in (1280, 720)))
    view.show()
    root = view.root
    output.mkdir(parents=True, exist_ok=False)
    report = {"captures": {}, "warnings": warnings}
    scene = load_scene(path)
    lens = image_camera(scene_camera(scene, "refresh"), {"rectify": True, "residual_px": 0})

    def shot(name, mode, pose, annotations=False, **options):
        view.set_view(mode)
        view.display(pose)
        root.resetView()
        root.setProperty("annotations", annotations)
        for key, value in options.items():
            root.setProperty(key, value)
        _settle()
        image = _bgr(view.grabFramebuffer())
        if int(np.ptp(image)) == 0 or not cv2.imwrite(str(output / f"{name}.png"), image):
            raise ValueError(f"无有效画面 {name}")
        report["captures"][name] = {
            "mode": mode,
            "pose": pose,
            "loaded": root.property("imported"),
            "annotations": annotations,
            "size": list(image.shape[:2]),
            **options,
        }
        return image

    view.set_scene(scene, lens)
    _settle()
    if not view.quickWindow().rhi():
        raise RuntimeError("Qt 未初始化图形后端")
    driver = view.quickWindow().rhi().driverInfo()
    report["gpu"] = bytes(driver.deviceName).decode(errors="replace")
    pose = [-0.1, 0.0, 1.25, 0.0, 0.0, 0.0]
    shot("overview", "自由", pose, True)
    if not root.property("imported"):
        raise ValueError(f"厂房 GLB 加载失败 {warnings}")
    hall = shot("hall", "跟随", pose)
    shot("drone", "机体", pose)
    shot("close", "跟随", [6.0, 0.0, 2.15, 0.0, 0.0, 0.0])
    if scene["world"].get("crop"):
        shot("canopy", "云台", [6.1, 0.0, 2.25, 0.0, 0.0, 0.0])
        shot("aisle", "跟随", [3.0, 0.0, 1.75, 0.0, 0.0, 0.0])
    shot("clearance", "机体", pose, True, envelope=True)
    root.setProperty("envelope", False)
    original = shot("gimbal", "云台", pose)
    dirty = shot("gimbal-overlay-test", "云台", pose, True)
    report["gimbal_overlay_error"] = int(cv2.absdiff(original, dirty).max())
    view.resize(*(round(v / view.devicePixelRatioF()) for v in (1920, 1200)))
    original = shot("down", "下视", pose)
    dirty = shot("down-overlay-test", "下视", pose, True)
    report["down_overlay_error"] = int(cv2.absdiff(original, dirty).max())
    shot("down-yaw90", "下视", [*pose[:5], np.pi / 2])
    report["tags"] = _geometry(view, scene, lens)
    view.resize(*(round(v / view.devicePixelRatioF()) for v in (1280, 720)))
    light = load_scene("fuyang")
    view.set_scene(light, scene_camera(light, "refresh"))
    simple = shot("light", "跟随", pose)
    report["changed_pixels"] = int(np.count_nonzero(np.any(hall != simple, axis=2)))
    view.close()
    app.processEvents()
    (output / "capture.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
    if (
        warnings
        or any(not item["detected"] for item in report["tags"])
        or not report["changed_pixels"]
        or report["gimbal_overlay_error"]
        or report["down_overlay_error"]
    ):
        raise ValueError(f"观察端核验未通过 {report}")
    print(report["gpu"], output)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="factory")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    capture(args.scene, args.output)
