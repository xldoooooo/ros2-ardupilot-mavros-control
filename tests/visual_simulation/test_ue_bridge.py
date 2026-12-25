"""UE state protocol and a real loopback Qt replay, without UE, a GPU or an autopilot."""

import io
import json
import socket
import struct

import numpy as np
import pytest

from visual_simulation.factory.dynamics import _binary
from visual_simulation.ue.bridge import replay_packets


def read_packet(stream):
    size, = struct.unpack("<I", stream.read(4))
    header = json.loads(stream.read(size))
    payload = stream.read(20 * header["count"])
    assert len(payload) == 20 * header["count"]
    return header, payload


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
    path.with_suffix(".bin").write_bytes(change)
    with pytest.raises(ValueError, match="不完整"):
        list(replay_packets(path, "fuyang"))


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
            def receive():
                app.processEvents()  # Accept or queue.
                app.processEvents()  # Flush the Qt socket.
                return read_packet(f)

            header, data = receive()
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
            assert receive()[0]["frame"] == 240
            window.transport.seek(0.)
            assert receive()[1] == b""
            window.transport.seek(3.2)
            assert receive() == (header, data)
            window.close()
            assert not link.isListening() and f.read(1) == b""
    finally:
        window.close()
        app.processEvents()
