#!/usr/bin/env python3
"""Protocol double. No camera, ROS, estimator, network or simulation dependencies."""
import json
import os
import signal
import socket
import time
from pathlib import Path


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
            while packet := sock.recv(4096):
                data = json.loads(packet)
                action = mode.read_text().strip()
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
                if old is None:
                    old = obs
                sock.send(json.dumps(old if action == "repeat" else obs).encode())
        except ConnectionError:
            pass
        finally:
            event("close")


if __name__ == "__main__":
    main()
