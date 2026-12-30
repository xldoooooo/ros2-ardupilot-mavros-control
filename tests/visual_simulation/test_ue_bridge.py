"""UE state protocol and a real loopback Qt replay, without UE, a GPU or an autopilot."""

import io
import json
import select
import socket
import struct

import numpy as np
import pytest

from visual_simulation.factory.dynamics import _binary
from visual_simulation.ue.bridge import observed_pose, replay_packets, world_geometry


def read_packet(stream):
    size, = struct.unpack("<I", stream.read(4))
    header = json.loads(stream.read(size))
    payload = stream.read(20 * header["count"])
    assert len(payload) == 20 * header["count"]
    return header, payload


def receive_packet(stream):
    """Keep serving Qt until data arrives. WSL can complete connect before Qt sees the peer."""
    from tests.visual_simulation.test_workbench import until

    until(lambda: select.select([stream], [], [], 0)[0])
    return read_packet(stream)


def test_replay_uses_file_offsets_and_guards_organ_binding(tmp_path):
    path = tmp_path / "demo.jsonl"
    row = {"t": 3.2, "frame": 192, "offset_bytes": 20, "count": 1}
    path.write_text(json.dumps(row) + "\n")
    change = struct.pack("<I4f", 10, .01, -.02, .003, .12)
    path.with_suffix(".bin").write_bytes(bytes(20) + change)
    (t, packet), = replay_packets(path, "fuyang", sensor="down")
    assert t == 3.2
    assert read_packet(io.BytesIO(packet)) == (dict(row, scene="fuyang", sensor="down", offset_bytes=0), change)
    with pytest.raises(ValueError, match="跨场景"):
        list(replay_packets(path, "jiande"))
    path.write_text(json.dumps(dict(row, sensor="down", protocol_version=2, captures=[{}], path="private")) + "\n")
    (_, packet), = replay_packets(path, "fuyang")
    assert read_packet(io.BytesIO(packet)) == (dict(row, scene="fuyang", offset_bytes=0), change)
    path.with_suffix(".bin").write_bytes(change)
    with pytest.raises(ValueError, match="不完整"):
        list(replay_packets(path, "fuyang"))


def test_between_ticks_keeps_plant_clock_and_selects_only_matched_exposure(tmp_path):
    from visual_simulation.camera import load_camera
    from visual_simulation.experiment import load_experiment
    from visual_simulation.recording import Recorder, Recording
    from visual_simulation.scene import load_scene

    lens = load_camera("standard")
    writer = Recorder(tmp_path / "record", load_scene("standard"), lens, lens, load_experiment(), 42, "sample")
    tick = {"t": 1., "source_s": 3., "pose": [0., 0., 1., 0., 0., 0.]}
    pose = [.01, 0., 1., 0., 0., 0.]
    writer.append("truth", **tick, seq=14)
    writer.append("truth", t=1.01, source_s=3.01, seq=15, pose=pose)
    writer.append("rig", t=1.01, source_s=3.01, frame=15, gimbals={"left": [0., .1, 0.]})
    writer.close("complete")
    record = Recording(writer.path)
    before = {}
    assert observed_pose(record, tick, 1.009, before) == tick
    assert before == {"source_frame": 14}
    after = {}
    assert observed_pose(record, tick, 1.01, after) == {"t": 1.01, "pose": pose, "source_s": 3.01}
    assert after == {"source_frame": 15, "gimbal_source_s": 3.01, "gimbals": {"left": [0., .1, 0.]}}
    assert tick["source_s"] == 3. and tick["pose"][0] == 0.
    record.streams["rig"][0]["frame"] = 14
    with pytest.raises(ValueError, match="云台源帧"):
        observed_pose(record, tick, 1.01, {})


@pytest.mark.integration
@pytest.mark.skipif(not _binary().is_file(), reason="请先构建可选植株动力学库")
def test_hz_observer_never_starts_local_ue_or_changes_live_input(monkeypatch, tmp_path):
    """The research executable and data deliberately cannot be used by this observer."""
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.setenv("VISUAL_SIM_UE", str(tmp_path / "research"))
    monkeypatch.setenv("VISUAL_SIM_UE_DATA", str(tmp_path / "unavailable"))
    monkeypatch.delenv("VISUAL_SIM_UE_PORT", raising=False)
    from PySide6.QtWidgets import QApplication

    from visual_simulation.experiment import load_experiment
    from visual_simulation.factory.evaluate import demonstration
    from visual_simulation.workbench import unreal
    from visual_simulation.workbench.window import LAYOUTS, WorkbenchWindow

    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow(LAYOUTS / "two.json")
    try:
        panel = window.world
        link = panel.unreal
        world = panel.scene["world"]
        config = load_experiment("inspection04-ue")
        link.bind(config, "ground_station", identity={"session_id": "capture", "run_id": "flight", "local_path": "private"})
        panel.live_drive = [demonstration(world, i/60) for i in range(3)]
        panel.display(panel.live_drive[0]["pose"], {}, t=0.)
        launches = []
        monkeypatch.setattr(link.process, "start", lambda *args: launches.append(args))
        assert link.target.currentData() == "local"
        link.target.setCurrentIndex(link.target.findData("hz"))
        assert not link.isListening()
        assert unreal.PORT == 18785
        monkeypatch.setattr(unreal, "PORT", 0)  # Test on a private ephemeral socket.
        link.button.click()
        assert not launches and link.isListening() and link.serverAddress().toString() == "127.0.0.1"
        address = ("127.0.0.1", link.serverPort())

        with socket.create_connection(address, timeout=5) as peer, peer.makefile("rb") as f:
            header, _ = receive_packet(f)
            assert header["source"] == "sitl" and not header["paused"]
            assert header["session_id"] == "capture" and header["run_id"] == "flight"
            assert header["binding_hash"] == world["crop"]["binding_hash"]
            assert world_geometry(world).items() <= header.items()
            assert header["rig_hash"] == config["camera_rig"]["rig_hash"]
            assert not {"sensor", "captures", "local_path", "protocol_version"} & header.keys()
            with monkeypatch.context() as busy:
                busy.setattr(link.peer, "bytesToWrite", lambda: 1)
                for row in panel.live_drive[1:]:
                    panel.display(row["pose"], {}, t=row["t"])
                assert link.pending and read_packet(io.BytesIO(link.pending))[0]["frame"] == 2
            link._flush()
            assert receive_packet(f)[0]["frame"] == 2
            with monkeypatch.context() as fault:
                fault.setattr(link.peer, "write", lambda data: len(data) - 1)
                link.live_pause = True
                link.present()
                assert not link.peer and "重连" in link.button.text()
                assert not window.banner.isHidden() and "重连" in window.message.text()
        with socket.create_connection(address, timeout=5) as peer, peer.makefile("rb") as f:
            held, _ = receive_packet(f)
            assert held["paused"] and held["frame"] == 2 and held["session_id"] == "capture"
            assert window.banner.isHidden()
            window.warn("原片读取失败")
            link.target.setCurrentIndex(link.target.findData("local"))
            assert not link.isListening() and not link.button.isChecked() and f.read(1) == b""
            assert not window.banner.isHidden() and window.message.text() == "原片读取失败"
        link.button.click()  # Missing local data disables only the viewer.
        assert not link.isListening() and not launches and not link.running
        assert panel.live_drive[-1]["t"] == 2 / 60 and config == load_experiment("inspection04-ue")
    finally:
        window.close()
        app.processEvents()


@pytest.mark.integration
@pytest.mark.skipif(not _binary().is_file(), reason="请先构建可选植株动力学库")
def test_workbench_ue_pause_speed_seek_and_close(monkeypatch, tmp_path):
    monkeypatch.setenv("QT_QPA_PLATFORM", "offscreen")
    monkeypatch.delenv("VISUAL_SIM_UE", raising=False)
    monkeypatch.setenv("VISUAL_SIM_UE_PORT", "0")
    from PySide6.QtWidgets import QApplication

    from visual_simulation.camera import load_camera
    from visual_simulation.experiment import load_experiment
    from visual_simulation.factory.evaluate import demonstration
    from visual_simulation.recording import Recorder
    from visual_simulation.scene import load_scene
    from visual_simulation.workbench.window import WorkbenchWindow

    scene = load_scene("strawberry_fuyang")
    camera = load_camera("standard")
    rec = Recorder(tmp_path / "record", scene, camera, camera, load_experiment(), 1, "sample")
    for i in range(241):
        row = demonstration(scene["world"], i / 60)
        rec.append("drive", **row, source_s=10 + row["t"])
        # The map may contain a different truth sample. The packet must use the drive pose.
        rec.append("truth", t=row["t"], pose=[1, 0, 1, 0, 0, 0], velocity=[0, 0, 0])
    rec.close("complete")
    app = QApplication.instance() or QApplication([])
    window = WorkbenchWindow(camera="standard")
    try:
        link = window.world.unreal
        assert not link.isListening() and window.open_record(rec.path)
        window.transport.seek(3.2)
        link.button.click()
        assert link.serverAddress().toString() == "127.0.0.1"
        with socket.create_connection(("127.0.0.1", link.serverPort()), timeout=5) as peer, peer.makefile("rb") as f:
            header, data = receive_packet(f)
            assert (header["frame"], header["t"], header["plant_source_s"]) == (192, 3.2, 13.2)
            assert header["pose"] == demonstration(scene["world"], 3.2)["pose"]
            assert header["scene"] == "fuyang" and header["offset_bytes"] == 0
            changes = np.frombuffer(data, dtype=[("id", "<u4"), ("delta", "<f4", 4)])
            assert len(changes) > 0
            assert np.linalg.norm(changes["delta"][:, :3], axis=1).max() == header["max_bend_m"]
            window.transport.seek(3.2)  # Paused redraw must not enqueue a stale frame.
            window.transport.speed.setCurrentText("4×")
            window.transport.toggle()
            window.transport.started -= .2
            window.transport.advance()
            assert receive_packet(f)[0]["frame"] == 240
            window.transport.seek(0.)
            assert receive_packet(f)[1] == b""
            window.transport.seek(3.2)
            assert receive_packet(f) == (header, data)
            window.close()
            assert not link.isListening() and f.read(1) == b""
    finally:
        window.close()
        app.processEvents()
