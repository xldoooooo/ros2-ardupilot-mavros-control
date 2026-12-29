#!/usr/bin/env python3
"""Private protocol peer with synthetic JPEGs or controlled faults. No camera or ROS."""
import json
import os
import signal
import socket
import time
from pathlib import Path


def synthetic_vision(sock, directory, event):
    """Record the first proposal adopted and echoed by the actual C++ controller."""
    from line_follow.config import LineSettings
    from line_follow.worker import Vision, drain, send
    from tests.support.line_geometry import PROFILE, packet

    vision = Vision(PROFILE, settings=LineSettings(tape_width_mm=25))
    jpeg = packet(width=25)
    initial = sock.recv(4096, socket.MSG_PEEK).decode()
    sent = {}
    last = 0
    while sock.recv(1, socket.MSG_PEEK):
        data = drain(sock, vision.estimator, None)
        seed = data.get("seed")
        if seed and seed["stamp_ns"] in sent:
            record = initial, sent[seed["stamp_ns"]], seed, vision.estimator._history
            (directory / "echo").write_text(json.dumps(record))
            event("echo")
            while sock.recv(4096):
                pass
            return
        if data["raw_ns"] <= last:
            continue
        last = data["raw_ns"]
        reply = vision.process(jpeg, last, data)
        if send(sock, reply) and "geometry" in reply:
            sent[last] = reply["geometry"]


def moving_vision(sock, event):
    """Project a fixed 15 mm tape into the level synthetic camera, then remove it after 2.3 m."""
    import numpy as np
    from line_follow.worker import Vision, drain, send
    from tests.support.line_geometry import PROFILE, SHAPE

    vision = Vision(PROFILE)
    last = 0
    anchored = blind = False
    while sock.recv(1, socket.MSG_PEEK):
        data = drain(sock, vision.estimator, None)
        if not anchored and data.get("seed", {}).get("anchor"):
            anchored = True
            event("anchor")
        stamp = data["raw_ns"]
        if stamp - last < 60_000_000:  # 40 Hz poses yield an exposure every three samples.
            continue
        last = stamp
        x, y, z = data["raw"]
        image = np.full(SHAPE, 210, dtype=np.uint8)
        if x < 2.3:
            # At height one metre the fixture has 1 mm/px. The tape is at raw Y = .15 m.
            centre = 500 + round((y - .15) * 1000 / (z - .015))
            image[60:940, max(0, centre - 7):max(0, centre + 8)] = 25
        elif not blind:
            blind = True
            event("blind")
        send(sock, vision.process(image, stamp, data))


def main():
    """Record actual process ownership and supply one of several controlled faults."""
    directory = Path(os.environ["TEST_LINE_DIR"])
    mode = directory / "mode"
    with socket.socket(fileno=0) as sock, (directory / "events").open("a") as events:
        def event(name):
            print(name, os.getpid(), time.monotonic_ns(), file=events, flush=True)

        with (directory / "started").open("a") as started:
            print(os.getpid(), file=started)
        if not sock.recv(1, socket.MSG_PEEK):
            return
        event("open")
        old = None
        try:
            if mode.read_text().strip() == "vision":
                synthetic_vision(sock, directory, event)
                return
            if mode.read_text().strip() == "moving":
                moving_vision(sock, event)
                return
            while packet := sock.recv(4096):
                data = json.loads(packet)
                action = mode.read_text().strip()
                if action == "bad_json":
                    sock.send(b"{")
                    continue
                if action in ("boundary", "oversize"):
                    size = 4096 if action == "boundary" else 4097
                    sock.send(b'{"status":"boundary","geometry":null}'.ljust(size))
                    continue
                if action == "crash":
                    os._exit(1)
                if action == "stall":
                    time.sleep(10)
                if action == "stuck_owner":
                    signal.signal(signal.SIGTERM, signal.SIG_IGN)
                    event("stuck")
                    time.sleep(10)
                if action == "config":
                    sock.send(json.dumps({"status": "巡线视觉不可用 · 标定无效"}).encode())
                    sock.shutdown(socket.SHUT_WR)
                    while sock.recv(4096):
                        pass
                    return
                obs = {key: data[key] for key in ("task", "segment", "generation", "session", "revision")}
                stamp = data["now_ns"] - (500_000_000 if action == "late" else 0)
                obs.update(stamp_ns=stamp, reason="无黑线" if action == "empty" else "")
                if action != "empty":
                    obs["geometry"] = {"point": [data["raw"][0], .2], "direction": [-1., 0.],
                                           "observed_at": data["raw"][:2], "position_quality": .99,
                                           "direction_quality": .95, "span": 1., "sigma_rad": .01, "stamp_ns": stamp}
                    if action == "confirmed":
                        g = obs["geometry"]
                        g["anchor"] = {"point": g["point"], "direction": g["direction"]}
                    if action == "bad_shape":
                        obs["geometry"]["point"] = [0.]
                if old is None:
                    old = obs
                sock.send(json.dumps(old if action == "repeat" else obs).encode())
        except (ConnectionError, EOFError):
            pass
        finally:
            event("close")


if __name__ == "__main__":
    main()
