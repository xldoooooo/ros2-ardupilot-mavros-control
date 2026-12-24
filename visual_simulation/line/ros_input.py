#!/usr/bin/env python3
"""Virtual ROS or shared camera for the production line estimator.

The input boundary is the camera calibration, ROS image and private controller
socket. The experiment record is write-only. No truth or scene is loaded here.
"""

import json
import os
import socket
import sys
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

from line_follow.config import LineSettings
from line_follow.worker import FRAME_AGE_NS, Vision, connected, drain, send


def pipeline(calibration, settings=None):
    """Use the recorded algorithm inputs, independent of the physical scene."""
    intrinsics = SimpleNamespace(
        width=calibration["width"],
        height=calibration["height"],
        camera_matrix=np.asarray(calibration["K"]),
        distortion=np.asarray(calibration["D"]),
    )
    return Vision(
        SimpleNamespace(intrinsics=intrinsics, t_fcu_camera=np.asarray(calibration["T_fcu_camera"])),
        settings=LineSettings(**(settings or {})),
    )


def observe(vision, state, jpeg, stamp):
    """Use exactly the same byte input and evidence representation during offline replay."""
    metrics = {}

    def spans(gray, detection, metrics):
        metrics.update(segments=detection.segments, width_px=detection.width_px)

    reply = vision.process(jpeg, stamp, state, metrics=metrics, preview=spans)
    return reply, metrics


class Inputs:
    """Persist the *delivered* pose sequence and acknowledgements for exact offline replay."""

    def __init__(self, vision, output):
        self.vision = vision
        self.output = output

    def push(self, state):
        self.vision.estimator.push(state)
        self.write(state=state)

    def write(self, **row):
        self.output.write(json.dumps(row, ensure_ascii=False, allow_nan=False, separators=(",", ":")) + "\n")


def receive(sock, node, images, log):
    """Drain control history between deliveries, skipping superseded images before decode."""
    import rclpy
    from _correction_native import CaptureRateLimiter

    limit = CaptureRateLimiter(log.vision.settings.processing_rate_hz)
    state = None
    since = last = time.time_ns()
    exit_after = float(os.environ.get("LINE_EXIT_AFTER_S", "0"))
    log.write(event="open", ns=since)
    while True:
        if node is None:
            frame = images.latest()
        else:
            rclpy.spin_once(node, timeout_sec=0.01)
            frame = images.pop() if images else None
        state = drain(sock, log, state)
        now = time.time_ns()
        if exit_after and now >= since + exit_after * 1.0e9:
            log.write(event="injected_exit", ns=now)
            return
        if frame is None:
            if now - last > 300_000_000:
                send(sock, {"status": "巡线图像中断"})
                last = now
            continue
        last = now
        if node is None:
            # Production Reader has already selected a frame at the requested cadence.
            stamp, pixels = frame.stamp_ns, frame.gray
        else:
            stamp = frame.header.stamp.sec * 1_000_000_000 + frame.header.stamp.nanosec
            pixels = frame.data
        if stamp < since or state is None or (node is not None and not limit.accept(stamp)):
            continue
        if not 0 <= now - stamp <= FRAME_AGE_NS:
            send(sock, {"status": "巡线图像过期或时钟异常"})
            identity = {"metrics": {"sequence": frame.sequence, "mono_ns": frame.mono_ns}} if node is None else {}
            log.write(stamp_ns=stamp, ready_ns=now, reason="图像过期或时钟异常", sent=False, **identity)
            continue
        reply, metrics = observe(log.vision, state, pixels, stamp)
        if node is None:
            metrics.update(sequence=frame.sequence, mono_ns=frame.mono_ns)
        ready = time.time_ns()
        sent = ready - stamp <= FRAME_AGE_NS and send(sock, reply)
        log.write(stamp_ns=stamp, ready_ns=ready, reply=reply, metrics=metrics, sent=sent)


def main(sock):
    """A subscriber with no publication or command endpoints inside isolated SITL."""
    from collections import deque

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage

    if (
        os.environ.get("ROS_DOMAIN_ID") != "231"
        or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
        or [n for _, n in socket.if_nameindex()] != ["lo"]
    ):
        raise RuntimeError("虚拟巡线输入仅支持隔离本机 231")
    calibration = yaml.safe_load(Path(os.environ["LINE_ALGORITHM_CAMERA"]).read_text())
    vision = pipeline(calibration, json.loads(os.environ["LINE_SETTINGS"]))
    if not sock.recv(1, socket.MSG_PEEK):
        return
    if shared := os.environ.get("VISUAL_SIM_SHARED_CAMERA"):
        from contextlib import closing

        from correction_service.config import load_camera_profile

        from line_follow.camera import Camera

        # This file is directly executed by the controller in an isolated overlay.
        sys.path.append(str(Path(__file__).resolve().parents[2]))
        from visual_simulation.sitl.shared import virtual_profile

        profile = virtual_profile(load_camera_profile(shared))
        with Path(os.environ["LINE_INPUT_TRACE"]).open("a", encoding="utf-8") as output:
            log = Inputs(vision, output)
            with closing(Camera(profile, vision.settings.processing_rate_hz)) as camera:
                try:
                    receive(sock, None, camera, log)
                finally:
                    log.write(event="close", ns=time.time_ns())
        return
    rclpy.init(domain_id=231)
    node = rclpy.create_node("line_camera_reader", enable_rosout=False, start_parameter_services=False)
    images = deque(maxlen=1)
    # rclpy inspects the callback signature, which deque.append does not expose.
    node.create_subscription(
        CompressedImage,
        "/correction_service/image_raw/compressed",
        lambda msg: images.append(msg),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
    )
    with Path(os.environ["LINE_INPUT_TRACE"]).open("a", encoding="utf-8") as output:
        log = Inputs(vision, output)
        try:
            receive(sock, node, images, log)
        finally:
            node.destroy_node()
            rclpy.shutdown()
            log.write(event="close", ns=time.time_ns())


if __name__ == "__main__":
    connected(main)
