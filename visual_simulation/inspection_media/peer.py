"""One loopback WebSocket server, sequential simulated 02/03 exchanges.

The peer has no address configuration and accepts only its own subscription.
Wire evidence is logged at the receiver, including after a transport retry.
"""

import json
import os
import queue
import socket
import threading
import time
from pathlib import Path
from uuid import uuid4

from websockets.exceptions import ConnectionClosed
from websockets.sync.client import connect
from websockets.sync.server import serve

from ground_station_core.upstream.mapping import parse_command
from ground_station_core.upstream.protocol import (
    command_ack,
    command_topic,
    decode_object,
    make_status,
    publish_envelope,
    subscribe_envelope,
)
from ground_station_core.upstream.route_adapter import adapt_route

from ..recording import ROOT, sha256, write_json


def parse_frame(frame, client, expected):
    """Reject a different UUID, client, topic, mode or command before any execution."""
    if (frame.get("type") != "BROADCAST" or frame.get("topic") != command_topic(client)):
        raise ValueError("非本轮上位机主题")
    message = parse_command(frame["data"], client)
    if (message.flight_type != 1 or not message.command_id or frame["data"] != expected):
        raise ValueError("上位机只接受本轮仿真 type=1 任务")
    return message


def prepare_route(command, scene, root):
    """Freeze the original 02, effective profile and actual 03 execution copy."""
    route_id = command.raw_payload["routeId"]
    if route_id in ("short", "mixed"):
        profile = Path(__file__).with_name("profiles") / f"{route_id}.yaml"
    elif route_id == "fuyang":
        profile = ROOT / "config/ground/route_profiles/round2.yaml"
    else:
        raise ValueError("只允许合成巡检航线")
    # Use the selected profile only. An unrelated local profile cannot shadow it.
    directory = root / "profile"
    directory.mkdir()
    (directory / profile.name).write_bytes(profile.read_bytes())
    route = adapt_route(command.waypoints, command.point_indexes, command.photo_nos, route_id,
                        directory=directory)
    for row, point in zip(scene["waypoints"], route.waypoints, strict=True):
        if row.get("inserted") and [row[key] for key in "xyz"] != [point.x, point.y, point.z]:
            raise ValueError("适配插入点位置与场景不一致")
        actual = point.calibration_tag_id if point.is_calibration else None
        if (row.get("tag_id") != actual or row.get("continue_window", False) != point.continue_window
                or row.get("inspection", False) != point.is_inspection):
            raise ValueError("02 适配与测试计划属性不符，停止执行")
    write_json(root / "route.json", {
        "payload": command.raw_payload, "profile": route.name,
        "profile_sha256": sha256(directory / profile.name),
        "points": [dict(p._asdict(), pointNo=index, photoNo=photo)
                   for p, index, photo in zip(route.waypoints, route.point_indexes, route.photo_nos)],
    })
    return route


class LocalPeer:
    """Private WebSocket endpoint with a fresh topic and port for each run."""

    def __init__(self, root, scene):
        if ([name for _, name in socket.if_nameindex()] != ["lo"]
                or os.environ.get("ROS_DOMAIN_ID") != "231"
                or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
            raise RuntimeError("本机模拟上位机仅允许在隔离网络运行")
        self.client = "SITL-" + uuid4().hex
        self.uri_path = "/" + uuid4().hex
        self.server = serve(self._serve, "127.0.0.1", 0, compression=None, close_timeout=2)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.station = self.log = None
        self.disconnect_on_terminal = False
        try:
            self.begin(root, scene)
        except Exception:
            self.close()
            raise

    def begin(self, root, scene):
        """Start a fresh subscription only after the previous terminal was observed."""
        if self.station:
            if not self.terminal or not self.observed.empty():
                raise RuntimeError("前轮未可靠交付，禁止复用上位机会话")
            self.station.close()
            self.log.close()
        self.root = root
        # Insertions belong to the local adaptation profile only. Never send
        # them in the upstream 02, even if their execution pose is known.
        points = [p for p in scene["waypoints"] if not p.get("inserted")]
        route = "short" if len(points) == 2 else "fuyang"
        if len(points) != len(scene["waypoints"]):
            route = "mixed"
        self.stage, self.execute = [
            {"commandNo": number, "clientNo": self.client, "type": 1,
                 "id": str(uuid4()), "timestamp": time.time_ns() // 1_000_000}
            for number in ("02", "03")
        ]
        self.stage.update(
            routeId=route,
            taskPoints=[{"index": p["index"], "x": p["x"], "y": p["y"], "z": p["z"],
                             "forwardAngle": p.get("yaw_deg", 0), "cameraAngle": 0,
                             "photoNo": p.get("photo_no", p["index"])} for p in points],
        )
        self.commands_sent = False
        self.executing = False
        self.observed = queue.Queue()
        self.terminal = self.generated = None
        self.reports = []
        self.log = (root / "wire.jsonl").open("x", encoding="utf8", buffering=1)
        self.station = None
        try:
            self._connect()
            command = self._receive(self.stage)
            self.route = prepare_route(command, scene, root)
            self.publish(make_status(self.client, "02", command_id=command.command_id, flight_type=1))
            self._receive(self.execute)
            self.executing = True
        except Exception as exc:
            if self.station:
                self.publish(make_status(self.client, "0D", {"reason": "航线未被接受"},
                                         command_id=self.stage["id"], flight_type=1))
            raise RuntimeError(f"隔离上位机建立任务失败: {exc}") from exc

    def _log(self, receiver, frame):
        self.log.write(json.dumps({"arrival_ns": time.time_ns(), "receiver": receiver, "frame": frame},
                                  ensure_ascii=False) + "\n")

    def _serve(self, socket):
        """A reconnect may flush status but cannot submit a second execution."""
        if socket.remote_address[0] != "127.0.0.1" or socket.request.path != self.uri_path:
            return
        subscription = decode_object(socket.recv(timeout=5))
        if (not self.station or socket.remote_address != self.station.local_address
                or subscription != subscribe_envelope(self.client)):
            return
        self._log("peer", subscription)
        initial = not self.commands_sent
        if initial:
            self.commands_sent = True
            socket.send(json.dumps({"type": "BROADCAST", "topic": subscription["topic"], "data": self.stage}))
        for raw in socket:
            frame = decode_object(raw)
            data = frame["data"]
            if frame != publish_envelope(self.client, data) or data.get("type") != 1:
                return
            self._log("peer", frame)
            self.observed.put((socket.remote_address, frame))
            if initial and data.get("uavStatus") == "02" and data.get("id") == self.stage["id"]:
                initial = False
                socket.send(json.dumps({"type": "BROADCAST", "topic": subscription["topic"], "data": self.execute}))

    def _connect(self):
        address, port = self.server.socket.getsockname()
        if address != "127.0.0.1":
            raise RuntimeError("上位机未绑定回环")
        self.station = connect(f"ws://127.0.0.1:{port}{self.uri_path}", proxy=None, compression=None,
                               open_timeout=5, close_timeout=2)
        if self.station.remote_address != (address, port) or self.station.local_address[0] != address:
            raise RuntimeError("上位机端点不匹配")
        self.endpoint = {"pid": os.getpid(), "address": address, "port": port,
                             "client_port": self.station.local_address[1], "client": self.client,
                             "command_id": self.execute["id"]}
        self.station.send(json.dumps(subscribe_envelope(self.client)))

    def _receive(self, expected):
        frame = decode_object(self.station.recv(timeout=5))
        self._log("station", frame)
        command = parse_frame(frame, self.client, expected)
        self.publish(command_ack(self.client, command.command_no, command_id=command.command_id, flight_type=1))
        return command

    def publish(self, data):
        """Retain the terminal before sending. Observation is local evidence, not a wire ACK."""
        code = data.get("uavStatus")
        staging = (code or data.get("commandNo")) == "02" or code == "0D" and not self.executing
        expected = self.stage if staging else self.execute
        if (data.get("clientNo") != self.client or data.get("type") != 1
                or data.get("id") != expected["id"]):
            raise RuntimeError("拒绝非当前 02/03 的业务回执")
        if self.generated and code not in ("08", "0D") and not (self.terminal == "08" and code == "09"):
            raise RuntimeError("已终止轮次不接受该回执")
        if code in {"08", "0D"}:
            if self.generated is not None:
                raise RuntimeError("一轮只能生成一个业务终态")
            write_json(self.root / "terminal.json", {"payload": data, "delivered": False})
            self.generated = code
            if self.disconnect_on_terminal:
                self.station.close()
                self.disconnect_on_terminal = False
        envelope = publish_envelope(self.client, data)
        for attempt in range(2):
            try:
                self.station.send(json.dumps(envelope))
                # A late observation from the old connection cannot acknowledge
                # a retry, or become the next command's local observation.
                deadline = time.monotonic() + 5
                while True:
                    address, frame = self.observed.get(timeout=max(0, deadline - time.monotonic()))
                    if address == self.station.local_address:
                        break
                if frame != envelope:
                    raise RuntimeError("上位机接收与发送不一致")
                break
            except (ConnectionClosed, queue.Empty):
                if attempt:
                    raise RuntimeError("本轮上位机重连补发失败")
                self.station.close()
                self._connect()
                if code in {"08", "0D"}:
                    # Recover only this round's persisted terminal, never another UUID.
                    saved = json.loads((self.root / "terminal.json").read_text())
                    if saved != {"payload": data, "delivered": False}:
                        raise RuntimeError("待发终态与当前任务不符")
                    envelope = publish_envelope(self.client, saved["payload"])
        if code in {"08", "0D"}:
            write_json(self.root / "terminal.json", {"payload": data, "delivered": True})
            self.terminal = code
        if code == "09":
            self.reports.append(data["data"]["pointNo"])
        return True

    def close(self):
        if self.station:
            self.station.close()
        self.server.shutdown()
        self.thread.join()
        if self.log:
            self.log.close()
