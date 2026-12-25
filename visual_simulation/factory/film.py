"""Record actual Quick 3D framebuffers at fixed source-time intervals.

A flight uses only its recorded drive rows. The other views are repeatable
bench experiments with synthetic inputs. FFmpeg adds no audio or new frames.
"""

import argparse
import json
import math
import subprocess
from bisect import bisect_right
from pathlib import Path

import cv2
import numpy as np
from PySide6.QtWidgets import QApplication

from ..camera import image_camera, scene_camera
from ..recording import sha256, write_json
from ..render3d import position
from ..render_bench import _bgr, _view
from ..scene import load_scene
from .capture import _settle
from .evaluate import demonstration


def _frame(view, rows, times, t):
    """Select the last causal pose and apply all intervening motor inputs."""
    pose = rows[bisect_right(times, t) - 1]["pose"]
    view.display(pose)
    view.animate(pose, t, timeline=rows)
    return _bgr(view.grabFramebuffer())


def _setup(view, shot, pose):
    root = view.root
    mode = {"rotors": "机体", "follow": "跟随"}.get(shot, "自由")
    view.set_view(mode)
    root.resetView()
    root.setProperty("annotations", False)
    root.setProperty("cutaway", False)
    if mode == "机体":
        root.setProperty("distance", 108.0)
        root.setProperty("tilt", -53.0)
        root.setProperty("yaw", 50.0)
    if mode == "自由":
        close = shot == "leaves"
        x, _, z = pose[:3]
        root.setProperty("pivot", position([x + 0.14, 0.48, z - 0.32] if close else [x + 0.44, 0.32, z - 0.075]))
        root.setProperty("orbitFov", 43.0 if close else 62.0)
        root.setProperty("radius", 42.0 if close else 76.0)
        root.setProperty("yaw", 4.0 if close else -5.0)
        root.setProperty("tilt", -8.0 if close else -4.0)
    view.display(pose)
    _settle()


def film(args):
    """Export one clip and representative frames with the same scene, lens and clock."""
    out = args.output
    follow = args.shot == "follow"
    if follow:
        if not args.record:
            raise ValueError("跟随录像需要 --record 指定巡检记录")
        scene = load_scene(args.record / "scene.yaml")
        with (args.record / "timeline.jsonl").open("rb") as stream:
            rows = [json.loads(line) for line in stream if line.startswith(b'{"stream":"drive",')]
        if not rows:
            raise ValueError("巡检记录没有 drive 流")
    else:
        scene = load_scene(args.scene)
        rows = [demonstration(scene["world"], i / 60) for i in range(661)]
    times = [row["t"] for row in rows]
    fps = 30 if follow else 60
    total = math.floor((times[-1] - times[0]) * fps) + 1
    camera = image_camera(scene_camera(scene, "refresh"), {"rectify": True, "residual_px": 0})
    app = QApplication.instance() or QApplication([])
    view = _view("main", scene, camera)
    if not view.farm:
        raise ValueError("动态模型未加载")
    _setup(view, args.shot, rows[0]["pose"])
    out.mkdir(parents=True, exist_ok=False)
    first = _frame(view, rows, times, times[0])
    h, w = first.shape[:2]
    codec = (
        ["-c:v", "h264_nvenc", "-preset", "p5", "-cq", "17", "-b:v", "0"]
        if args.nvenc
        else ["-c:v", "libx264", "-preset", "fast", "-crf", "17"]
    )
    options = [
        "ffmpeg",
        "-loglevel",
        "error",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-video_size",
        f"{w}x{h}",
        "-framerate",
        str(fps),
        "-i",
        "pipe:0",
        "-an",
        *codec,
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(out / "film.mp4"),
    ]
    info = {
        "shot": args.shot,
        "frames": total,
        "fps": fps,
        "size": [w, h],
        "start_s": times[0],
        "end_s": times[-1],
        "scene": scene["name"],
        "asset": sha256(scene["world"]["asset"]),
        "samples": {},
    }
    samples = [0, 0.8, 1.5, 3.2, 4.5, 5, 6.6, 7.5, 8.5, 11] if not follow else list(range(0, total // fps, 10))
    if args.stills:
        indices = [round(t * fps) for t in samples]
        proc = None
    else:
        indices = range(total)
        proc = subprocess.Popen(options, stdin=subprocess.PIPE)
    try:
        for i in indices:
            image = _frame(view, rows, times, times[0] + i / fps)
            if i / fps in samples:
                if not cv2.imwrite(str(out / f"{i}.png"), image) or np.ptp(image) == 0:
                    raise ValueError("Qt 抓图失败")
                info["samples"][str(i)] = dict(
                    view.farm.motion.diagnostics(), changed=int(np.any(image != first, axis=2).sum())
                )
            if proc:
                proc.stdin.write(image)
    finally:
        if proc:
            proc.stdin.close()
            proc.wait()
        view.close()
        app.processEvents()
    if proc and proc.returncode:
        raise RuntimeError(f"FFmpeg 退出码 {proc.returncode}")
    write_json(out / "film.json", info)
    print(out, total, fps)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", default="strawberry_fuyang")
    parser.add_argument("--record", type=Path)
    parser.add_argument("--shot", choices=["rotors", "leaves", "pass", "follow"], required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--nvenc", action="store_true")
    parser.add_argument("--stills", action="store_true")
    film(parser.parse_args())
