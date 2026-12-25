"""Measure physical output, readback, conversion and JPEG on the synthetic aisle.

No ROS or flight processes are started. All cameras run on one Qt GUI thread.
"""

from __future__ import annotations

import argparse
import json
import os
import resource
import subprocess
import threading
import time
from collections import defaultdict
from pathlib import Path

import cv2
import numpy as np
from PySide6 import __version__ as qt_version
from PySide6.QtCore import Qt
from PySide6.QtGui import QImage
from PySide6.QtWidgets import QApplication

from .camera import Projection, image_camera, scene_camera
from .recording import revision, sha256
from .render3d import WorldView
from .scene import SCENES, load_scene, tag_corners

# Requested physical resolutions. Qt's logical widget size is divided by actual DPR.
SIZES = {"main": (1280, 720), "down": (1920, 1200), "gimbal": (1920, 1080)}
MODES = {"main": "跟随", "down": "下视", "gimbal": "云台"}


def _stats(values):
    median, p95, maximum = np.percentile(values, [50, 95, 100])
    return {"median": median, "p95": p95, "max": maximum}


def _gpu(samples):
    """Keep system-wide load separate from this process's CPU and RSS."""
    try:
        with subprocess.Popen(
            [
                "nvidia-smi",
                "--id=0",
                "--loop-ms=150",
                "--query-gpu=utilization.gpu,memory.used",
                "--format=csv,noheader,nounits",
            ],
            stdout=subprocess.PIPE,
            text=True,
        ) as proc:
            try:
                for line in proc.stdout:
                    if samples["stop"]:
                        break
                    load, memory = map(float, line.split(","))
                    samples["data"].append((time.perf_counter(), load, memory))
            finally:
                proc.terminate()
    except (OSError, ValueError):
        pass


def _view(name, scene, camera):
    view = WorldView()
    view.setAttribute(Qt.WidgetAttribute.WA_DontShowOnScreen)
    ratio = view.devicePixelRatioF()
    view.resize(*(round(v / ratio) for v in SIZES[name]))
    view.set_view(MODES[name])
    view.set_scene(scene, camera)
    view.display([-0.1, 0.0, 1.25, 0.0, 0.0, 0.0])
    view.show()
    QApplication.processEvents()
    return view


def _bgr(image):
    if image.isNull():
        raise RuntimeError("读回空图像")
    if image.format() != QImage.Format.Format_RGBA8888_Premultiplied:
        image = image.convertToFormat(QImage.Format.Format_RGBA8888)
    data = np.frombuffer(image.constBits(), dtype=np.uint8).reshape(image.height(), -1)
    pixels = data[:, : image.width() * 4].reshape(image.height(), image.width(), 4)
    return cv2.cvtColor(pixels, cv2.COLOR_RGBA2BGR)


def _motion(view, name, output):
    """Blank or stale readback cannot certify a renderer, regardless of speed."""
    samples = []
    for index, x in enumerate((-0.1, 0.15)):
        view.display([x, 0.0, 1.25, 0.0, 0.0, 0.0])
        QApplication.processEvents()
        frame = _bgr(view.grabFramebuffer())
        if not cv2.imwrite(str(output / f"{name}-{index}.png"), frame):
            raise OSError("无法保存样帧")
        samples.append(frame)
    shape = samples[0].shape[:2][::-1]
    ranges = [int(np.ptp(frame, axis=(0, 1)).max()) for frame in samples]
    changes = int(np.count_nonzero(samples[0] != samples[1]))
    rhi = view.quickWindow().rhi()
    device = None
    if rhi:
        driver = rhi.driverInfo()
        device = bytes(driver.deviceName).decode(errors="replace")
    software = not device or any(s in device.lower() for s in ("llvmpipe", "swiftshader", "softpipe", "swrast"))
    return {
        "pixels": shape,
        "dpr": view.devicePixelRatioF(),
        "spatial_range": ranges,
        "changed_channels": changes,
        "backend": rhi.backendName() if rhi else None,
        "device": device,
        "valid": bool(not software and min(ranges) and changes and shape == SIZES[name]),
    }


def _geometry(view, scene, camera):
    """Compare actual rendered marker edges and the analytic OpenCV pinhole view."""
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    params = getattr(cv2.aruco, "DetectorParameters_create", None)
    options = params() if params else cv2.aruco.DetectorParameters()
    options.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    rows = []
    for yaw, height in ((0.0, 1.25), (np.pi / 2, 1.25), (0.0, 2.75)):
        pose = [-0.10, 0.0, height, 0.0, 0.0, yaw]
        view.display(pose)
        QApplication.processEvents()
        image = _bgr(view.grabFramebuffer())
        detected, ids, _ = cv2.aruco.detectMarkers(image, dictionary, parameters=options)
        truth = Projection(pose, camera, scene["ground_z"]).project(tag_corners(scene["tags"][0]))
        row = {"pose": pose, "projected": truth.tolist(), "detected": None, "error_px": None}
        if ids is not None and 0 in ids:
            # The physical print top is opposite OpenCV's internal first corner.
            corners = detected[ids.ravel().tolist().index(0)][0][[2, 3, 0, 1]]
            row.update(detected=corners.tolist(), error_px=np.linalg.norm(corners - truth, axis=1).tolist())
        rows.append(row)
    return rows


def _measure(views, names, frames, samples):
    """Time one complete exposure group, with the same pose for every view."""
    timings = defaultdict(list)
    first, last = {}, {}
    for i in range(-6, frames):
        if i == 0:
            cpu = time.process_time()
            start = time.perf_counter()
        elapsed = time.perf_counter()
        pose = [-0.1 + i * 0.35 / frames, 0.0, 1.25, 0.0, 0.0, 0.0]
        for name in names:
            view = views[name]
            view.display(pose)
            if view.farm:
                view.animate(pose, (i+6)/60)
            begin = time.perf_counter()
            image = view.grabFramebuffer()
            read = time.perf_counter()
            if i == 0:
                first[name] = image
            if i == frames - 1:
                last[name] = image
            if i >= 0:
                timings[name + "_render_read"].append((read - begin) * 1000)
            if name == "main":
                continue
            pixels = _bgr(image)
            converted = time.perf_counter()
            success, encoded = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 95])
            end = time.perf_counter()
            if not success or encoded.size == 0:
                raise RuntimeError(f"JPEG 编码失败 {name}")
            if i >= 0:
                timings[name + "_bgr"].append((converted - read) * 1000)
                timings[name + "_jpeg"].append((end - converted) * 1000)
        if i >= 0:
            timings["group"].append((time.perf_counter() - elapsed) * 1000)
    stop = time.perf_counter()
    seconds = stop - start
    load = [(u, v) for t, u, v in samples["data"] if start <= t <= stop]
    cpu_pct = (time.process_time() - cpu) * 100 / seconds
    for name in names:
        if first[name] == last[name]:
            raise RuntimeError(f"{name} 首末帧不变，拒绝记录静帧性能")
    return {
        "frames": frames,
        "seconds": seconds,
        "fps": frames / seconds,
        "cpu_pct": cpu_pct,
        "peak_rss_mib": resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024,
        "gpu_samples": len(load),
        "gpu_pct": _stats([u for u, _ in load]) if load else None,
        "peak_gpu_mib": max((v for _, v in load), default=None),
        "timing_ms": {k: _stats(v) for k, v in timings.items()},
    }


def benchmark(app, output, frames, scene_name="fuyang"):
    """Measure independent views, both cameras and both cameras with observation."""
    camera_options = {"rectify": True, "residual_px": 0.0}
    scene = load_scene(scene_name)
    camera = image_camera(scene_camera(scene, "refresh"), camera_options)
    source = revision()
    source.update(
        scene=sha256(Path(scene_name) if Path(scene_name).is_file() else SCENES / f"{scene_name}.yaml"),
        qml=sha256(Path(__file__).with_name("workbench") / "World.qml")
    )
    result = {
        "source": source,
        "scene": scene_name,
        "camera": camera,
        "platform": app.platformName(),
        "display": os.environ.get("DISPLAY"),
        "wayland": os.environ.get("WAYLAND_DISPLAY"),
        "qt": qt_version,
        "views": {},
        "cases": {},
    }
    views = {}
    samples = {"stop": False, "data": []}
    sampler = threading.Thread(target=_gpu, args=(samples,), daemon=True)
    sampler.start()
    try:
        for name in SIZES:
            views[name] = _view(name, scene, camera)
            result["views"][name] = probe = _motion(views[name], name, output)
            if scene.get("world", {}).get("model") == "factory":
                probe["imported"] = bool(views[name].root.property("imported"))
                probe["valid"] &= probe["imported"]
        if not all(v["valid"] for v in result["views"].values()):
            result["error"] = "缺少硬件渲染设备、GLB 导入失败、输出分辨率错误、纯色或姿态变化后画面没有更新"
            return result
        result["geometry"] = _geometry(views["down"], scene, camera)
        if any(not row["detected"] for row in result["geometry"]):
            result["error"] = "某个三维下视姿态没有检出 Tag 0"
        for names in (["main"], ["down"], ["gimbal"], ["down", "gimbal"], list(SIZES)):
            result["cases"]["+".join(names)] = _measure(views, names, frames, samples)
    except (RuntimeError, ValueError, cv2.error, OSError) as exc:
        result["error"] = str(exc)
    finally:
        samples["stop"] = True
        sampler.join(timeout=2)
        for view in views.values():
            view.close()
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--scene", default="fuyang", help="场景名或导出后的 YAML")
    args = parser.parse_args()
    if args.frames < 2:
        parser.error("--frames 至少为 2")
    if not any(os.environ.get(k) for k in ("DISPLAY", "WAYLAND_DISPLAY")):
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    args.output.mkdir(parents=True)
    app = QApplication.instance() or QApplication([])
    result = benchmark(app, args.output, args.frames, args.scene)
    report = json.dumps(result, indent=2, ensure_ascii=False)
    (args.output / "benchmark.json").write_text(report + "\n", encoding="utf-8")
    print(report)
    return 1 if "error" in result else 0


if __name__ == "__main__":
    raise SystemExit(main())
