"""Virtual camera geometry, strict command identity and isolated media delivery."""

import json
import math
import os
import subprocess
import sys
from pathlib import Path
from uuid import uuid4

import cv2
import numpy as np
import pytest

from ground_station_core.models import CommandResult
from ground_station_core.upstream.protocol import command_topic
from visual_simulation.inspection_media.gimbal import HEIGHT, WIDTH, Gimbal
from visual_simulation.inspection_media.peer import LocalPeer, parse_frame
from visual_simulation.inspection_media.storage import Storage
from visual_simulation.inspection_media.worker import SOURCE, Delivery
from visual_simulation.recording import ROOT, sha256
from visual_simulation.scene import load_scene
from visual_simulation.sitl.isolation import check_namespace, local_env


def test_gimbal_follows_physical_pose_and_rack_occlusion():
    scene = load_scene("fuyang")
    world = scene["world"]
    camera = Gimbal(world)
    pose = [-0.10, 0, 1.25, 0, 0, 0]
    front, targets = camera.render(pose)
    assert front.shape == (HEIGHT, WIDTH, 3)
    assert targets[1] == pytest.approx((WIDTH/2, HEIGHT/2 + 0.03 * camera.k[0, 0] / 1.97))
    turned, turned_targets = camera.render([*pose[:5], math.pi/2])
    assert not turned_targets and not np.array_equal(turned, front)
    for point in scene["waypoints"]:
        for yaw in [-0.05, 0.05]:
            _, labels = camera.render([point["x"], point["y"], point["z"], 0.01, -0.02, yaw])
            assert point["index"] in labels
    world["boxes"].append({"kind": "column", "center": [-0.10, 1, 1.25], "size": [0.5, 0.1, 0.5]})
    covered, labels = Gimbal(world).render(pose)
    assert 1 not in labels and not np.array_equal(covered, front)


def test_only_exact_simulated_topic_and_command():
    body = {"id": str(uuid4()), "type": 1, "clientNo": "sim", "commandNo": "03"}
    frame = {"type": "BROADCAST", "topic": command_topic("sim"), "data": body}
    assert parse_frame(frame, "sim", body).flight_type == 1
    for wrong in ({"type": 0}, {"clientNo": "other"}, {"id": str(uuid4())}):
        with pytest.raises(ValueError):
            parse_frame({**frame, "data": {**body, **wrong}}, "sim", body)
    with pytest.raises(ValueError):
        parse_frame({**frame, "topic": command_topic("other")}, "sim", body)


def test_rejects_peer_outside_private_loopback(tmp_path, monkeypatch):
    monkeypatch.setattr("socket.if_nameindex", lambda: [(1, "lo"), (2, "eth0")])
    with pytest.raises(RuntimeError, match="隔离网络"):
        LocalPeer(tmp_path, load_scene("fuyang"))
    assert not list(tmp_path.iterdir())


def _reject_wrong_type(folder, scene):
    """Let the loopback server broadcast a real 03 for the wrong flight type."""
    class WrongTypePeer(LocalPeer):
        def _serve(self, socket):
            self.execute["type"] = 0
            super()._serve(socket)

    folder.mkdir()
    with pytest.raises(RuntimeError, match="type=1"):
        WrongTypePeer(folder, scene)
    wire = [json.loads(line)["frame"] for line in (folder / "wire.jsonl").read_text().splitlines()]
    commands = [f["data"] for f in wire if f["type"] == "BROADCAST"]
    assert [(c["commandNo"], c["type"]) for c in commands] == [("02", 1), ("03", 0)]
    reports = [f["data"] for f in wire if f["type"] == "PUBLISH"]
    assert all(r["id"] == commands[0]["id"] for r in reports)
    assert not any(r.get("commandNo") == "03" or r.get("uavStatus") in ("03", "08", "09")
                   for r in reports)


def _exercise(root):
    """Inject synthetic callbacks into the media boundary, with no ROS or flight commands."""
    class DisconnectAfterLand(LocalPeer):
        def publish(self, data):
            observed = super().publish(data)
            if data.get("uavStatus") == "07":
                self.station.close()  # The next publish must reconnect for 08.
            return observed

    check_namespace()
    cv2.setNumThreads(1)
    scene = load_scene("fuyang")
    scene["waypoints"][0]["photo_no"] = "A/001"
    _reject_wrong_type(root / "wrong-type", scene)
    seen = set()
    for name in ("first", "second", "interrupted", "missing"):
        folder = root / name
        folder.mkdir()
        peer = (DisconnectAfterLand if name == "second" else LocalPeer)(folder, scene)
        storage = Storage(folder, name, scene["world"])
        try:
            delivery = Delivery(peer, storage)
            assert delivery.uuid not in seen
            seen.add(delivery.uuid)
            assert [p.calibration_tag_id for p in peer.route.waypoints if p.is_calibration] == [0, 2, 4]
            delivery.bind(17)
            with pytest.raises(ValueError, match="已绑定票据"):
                delivery.bind(18)
            assert delivery.ticket == 17
            delivery.running(17)
            delivery.control(True)
            if name == "interrupted":
                state = delivery.finish({"error": "取消", "landed": False, "dropped": 0})
                assert state["terminal"] == "0D"
                assert not peer.reports
                continue
            if name == "missing":
                delivery.result(CommandResult(0, 17, "waypoints", True, "completed"))
                delivery.control(False)
                delivery.result(CommandResult(1, 18, "land", True, "landed"))
                state = delivery.finish({"error": None, "landed": True, "dropped": 0})
                assert state["terminal"] == "0D" and "录像处理失败" in state["error"]
                continue
            if name == "first":
                peer.station.close()  # A reconnect must not submit another 03.
            for i, point in enumerate(scene["waypoints"], 1):
                request = {"kind": 2, "mission_sequence": 17, "source_id": SOURCE, "waypoint_index": i,
                           "photo_no": point.get("photo_no", str(i)), "arrival_ns": i, "sequence": i}
                with pytest.raises(ValueError):
                    delivery.capture({**request, "mission_sequence": 16})
                delivery.capture(request)
                with pytest.raises(ValueError):
                    delivery.capture(request)
                delivery.frame({"pose": [point["x"], 0, point["z"], 0, 0, 0], "sample_ns": i,
                                "frame": i, "source_s": i/30})
            delivery.result(CommandResult(0, 17, "waypoints", True, "completed"))
            delivery.control(False)
            delivery.result(CommandResult(1, 18, "land", True, "landed"))
            assert peer.terminal is None
            summary = delivery.finish({"landed": True, "dropped": 0, "error": None})
            assert summary["terminal"] == "08"
            assert summary["point_nos"] == list(map(str, range(1, 11)))
            assert len(storage.inventory) == 11
            assert storage.inventory[0]["metadata"]["photo_no"] == "A/001"
            assert storage.inventory[0]["metadata"]["point_no"] == 1
            assert "A%2F001" in storage.inventory[0]["filename"]
            for item in storage.inventory:
                assert item["metadata"]["command_id"] == delivery.uuid
                assert sha256(item["path"]) == item["processed_sha256"]
            wire = [json.loads(line)["frame"] for line in (folder / "wire.jsonl").read_text().splitlines()]
            commands = [f["data"]["commandNo"] for f in wire if f["type"] == "BROADCAST"]
            assert commands == ["02", "03"]
            assert sum(f["type"] == "SUBSCRIBE" for f in wire) == 2
            if name == "second":
                assert wire[-3]["data"]["uavStatus"] == "07"
                assert wire[-2]["type"] == "SUBSCRIBE"
                assert wire[-1]["data"]["uavStatus"] == "08"
            reports = [f["data"] for f in wire if f["type"] == "PUBLISH"
                       and f["data"].get("uavStatus") in ("08", "0D")]
            assert len(reports) == 1 and reports[0]["id"] == delivery.uuid
            with pytest.raises(RuntimeError, match="业务终态"):
                peer.publish(reports[0])
        finally:
            storage.close()
            peer.close()
        terminal = json.loads((folder / "terminal.json").read_text())
        assert terminal["delivered"] and terminal["payload"]["id"] == delivery.uuid


@pytest.mark.integration
def test_two_rounds_and_cancel_in_private_network(tmp_path):
    """Exercise the WebSocket, encoding and inventory in a private loopback namespace."""
    env = {**local_env(), "PYTHONPATH": str(ROOT)}
    command = [
        "unshare", "--map-root-user", "--net", "--ipc", "--mount", "--pid", "--fork",
        "--kill-child", "--mount-proc", "--", "bash", "-ec",
        'ip link set lo up; mount -t tmpfs -o mode=1777 tmpfs /dev/shm; exec "$@"',
        "test-media", sys.executable, os.path.abspath(__file__), str(tmp_path),
    ]
    subprocess.run(command, check=True, env=env, cwd=ROOT, timeout=60)


if __name__ == "__main__":
    _exercise(Path(sys.argv[1]))
