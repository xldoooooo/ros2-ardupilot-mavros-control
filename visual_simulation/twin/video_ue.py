"""Short, single-lens UE redraws on the existing local research transport.
Only a dedicated offline process receives the selected installation environment.
"""

import hashlib
import json
import os
import subprocess
import sys
import time
from pathlib import Path
from uuid import uuid4

import cv2 as cv
import numpy as np

from ..factory import checked_asset
from ..recording import iter_streams
from ..ue.multicam import Backend
from ..ue.sensor import MAX_JPEG, Downcam
from ..ue.transport import check_delivery
from .assets import installed_sensor

# Same viewer log allowance as the standalone replay, plus bounded original JPEGs.
VIEWER_BYTES = 64 * 2**20


def isolated(source, output, **options):
    """Select the verified station package without changing even temporarily the caller's environment."""
    index = source / "manifest.json" if source.is_dir() else source
    if index.suffix != ".json":
        raise ValueError("UE 重绘需要有曝光和标定的记录目录或视频 JSON，旧巡线索引请移除 --ue")
    scene = json.loads(index.read_text())["scene"]
    if not scene.get("world", {}).get("crop"):
        raise ValueError("UE 重绘需要已有原生层的厂房场景，简化场景请移除 --ue")
    env = {**os.environ, **installed_sensor(scene)}
    args = json.dumps(dict(options, source=str(source), output=str(output)), allow_nan=False)
    result = subprocess.run([sys.executable, "-B", "-m", __name__, args], env=env, text=True,
                            stderr=subprocess.PIPE, check=False)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or f"UE 离线重绘进程退出码 {result.returncode}")
    if result.stderr:
        print(result.stderr, file=sys.stderr, end="")
    return json.loads((output / "summary.json").read_text())


class Redraw:
    """The first verified pair opens the viewer. Unmatched frames never enter its queue."""

    def __init__(self, source, output, scene, rig, meta):
        self.folder = output / "ue"
        self.source, self.scene, self.rig = source, scene, rig
        self.camera = meta["camera_id"]
        self.lens = meta.get("image_camera")
        self.session = uuid4().hex
        self.backend = None
        self.receipts = []
        self.info = {"session_id": self.session, "submitted": 0, "verified": 0}
        meta["redraw"] = self.info
        meta["clocks"].update(redraw="offline_ue_monotonic_s", redraw_host="offline_host_monotonic_ns")

    @staticmethod
    def budget(count):
        return VIEWER_BYTES + count * MAX_JPEG

    def _prepare(self, match):
        """Use only existing assets. Missing geometry must not trigger an implicit GLB build."""
        checked_asset(self.scene["world"], "hall", prepare_missing=False)
        self.folder.mkdir()
        if self.rig:
            self.backend = Backend(self.scene, self.rig.snapshot, [self.camera], self.folder, self.session)
        else:
            self.backend = Downcam(self.scene, self.lens, self.folder, False)
        mode = self.backend.prepare()
        self.motion = self.backend.motion if self.rig else self.backend.factory.motion
        self.drive = list(iter_streams(self.source, ("drive",))) if self.source.is_dir() else []
        self.info.update(mode=mode, origin_ns=match["query_ns"], drive="recorded" if self.drive else "static")
        self.previous = -1

    def capture(self, row, match, optical):
        """Send the computed optical pose. Relative V2 stamps stay exact below the JSON 2^53 limit."""
        if self.backend is None:
            self._prepare(match)
        relative = match["query_ns"] - self.info["origin_ns"]
        if not self.previous < relative < 2**53:
            raise ValueError("重绘曝光回拨或超出单段范围，请按连续时钟段分别导出")
        self.previous = relative
        t = row.get("t", relative * 1e-9)
        if self.drive:
            self.motion.seek(self.drive, t)
            if self.motion.clock > row.get("source_s", self.motion.clock):
                raise ValueError("植株驱动晚于曝光，拒绝跨时钟段重绘")
        number = len(self.receipts) + 1
        pose = match["pose"]
        begin = time.monotonic_ns()
        if self.rig:
            event = {"camera_id": self.camera, "seq": number, "exposure_ns": relative,
                     "T_world_camera": optical.tolist()}
            replies = self.backend.submit(number, pose, t, (), [event], None, gimbals=row.get("gimbals"))
            jpeg, diagnostics = replies[self.camera].result(timeout=60)
        else:
            jpeg = self.backend.expose(number, pose, t)
            diagnostics = self.backend.gpu_times
        end = time.monotonic_ns()
        image = cv.imdecode(np.frombuffer(jpeg, np.uint8), cv.IMREAD_COLOR)
        if image is None or image.shape[:2] != (self.lens["height"], self.lens["width"]):
            raise ValueError(f"UE 重绘图像尺寸或解码异常 #{row['seq']}")
        path = self.folder / f"redraw-{number:06d}.jpeg"
        path.write_bytes(jpeg)
        receipt = {"session_id": self.session, "frame": number, "seq": number, "t": t,
                   "scheduled_ns": relative, "source_seq": row["seq"], "host_begin_ns": begin, "host_end_ns": end,
                   "path": "ue/" + path.name, "sha256": hashlib.sha256(jpeg).hexdigest(), "diagnostics": diagnostics}
        self.receipts.append(receipt)
        self.info["submitted"] = len(self.receipts)
        return image, receipt

    def close(self):
        if self.backend is not None:
            self.backend.close()

    def verify(self, summary):
        """Only certify a reply after the native viewer has flushed its timing logs."""
        from .video import _delivery

        if self.backend is None:
            return
        if self.rig:
            stats = self.backend.mux.statistics()
            check_delivery(stats)
            if stats["outstanding"] or stats["received"].get(self.camera) != len(self.receipts):
                raise ValueError("UE 重绘回包覆盖不全")
        _delivery(self.folder, self.camera, self.receipts, self.rig)
        records = {r["source_seq"]: r for r in self.receipts}
        for row in summary:
            shot = records.get(row["seq"])
            if not shot:
                continue
            times = shot.get("ue", {})
            if not 0 <= times.get("request_s", -1) <= times.get("done_s", -1):
                raise ValueError(f"UE 重绘投递时刻缺失或错路 #{row['seq']}")
            self.info["verified"] += 1
            for key in times:
                row["redraw_" + key] = times[key]
        if self.info["verified"] != sum(not r["reason"] for r in summary):
            raise ValueError("UE 实际重绘数与有效匹配数不同")


if __name__ == "__main__":
    from .video import _analyze

    args = json.loads(sys.argv[1])
    try:
        _analyze(Path(args.pop("source")), Path(args.pop("output")), renderer=Redraw, **args)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError, cv.error) as error:
        sys.exit(str(error))
