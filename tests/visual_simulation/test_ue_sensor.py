"""UE image transport, native exposure identity and failure handling without a GPU."""

import io
import json
import multiprocessing
import socket
import struct
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext

import cv2
import numpy as np
import pytest

from visual_simulation.camera import image_camera, scene_camera
from visual_simulation.experiment import load_experiment
from visual_simulation.factory.dynamics import _binary
from visual_simulation.factory.evaluate import demonstration
from visual_simulation.inspection_media.gimbal import _plate
from visual_simulation.scene import load_scene
from visual_simulation.ue import sensor


def test_sensor_config_is_opt_in():
    assert load_experiment()["video"]["backend"] == "opencv"
    assert "ue_mega" not in load_experiment()["video"]
    for grid in (0, 1, 2):
        ue = {"backend": "ue", "residual_px": 0, "ue_mega": grid}
        assert load_experiment({"video": ue})["video"]["ue_mega"] == grid
    for args in ({"ue_mega": 0}, {"backend": "ue", "ue_mega": True}, {"backend": "ue", "ue_mega": 3}):
        with pytest.raises(ValueError, match="ue_mega"):
            load_experiment({"video": args})
    with pytest.raises(ValueError, match="residual_px"):
        load_experiment({"video": {"backend": "ue"}})
    with pytest.raises(ValueError, match="JPEG"):
        load_experiment({"video": {"backend": "ue", "residual_px": 0, "effects": {"blur_px": 2}}})


def test_reject_wrong_frame_or_broken_reply():
    with pytest.raises(ValueError, match="期望帧"):
        sensor._read_reply(io.BytesIO(struct.pack("<II", 3, 0)), 2)
    with pytest.raises(ValueError, match="不完整"):
        sensor._read_reply(io.BytesIO(struct.pack("<II", 2, 20) + b"\xff\xd8"), 2)
    with pytest.raises(ConnectionError):
        sensor._read_reply(io.BytesIO(b"\0"), 1)


def _jpeg(name):
    w, h = sensor.SIZES[name]
    image = np.zeros((h, w, 3), np.uint8)
    if name == "gimbal":
        image[450:630, 870:1050] = cv2.resize(_plate(8), (180, 180))
    return cv2.imencode(".jpg", image)[1].tobytes()


def _peer(server, images):
    """Reply in fragments, using different images for equal down/gimbal frame numbers."""
    received = []
    with socket.create_connection(server.getsockname(), timeout=5) as sock, sock.makefile("rb") as stream:
        for _ in images:
            size, = struct.unpack("<I", stream.read(4))
            row = json.loads(stream.read(size))
            assert len(stream.read(row["count"] * 20)) == row["count"] * 20
            received.append(row)
            data = images[row["sensor"]]
            packet = struct.pack("<II", row["frame"], len(data)) + data
            for chunk in (packet[:3], packet[3:19], packet[19:]):
                sock.sendall(chunk)
    return received


def test_original_loopback_delivery_and_size(tmp_path):
    source = tmp_path / "demo.jsonl"
    source.write_text(json.dumps({"frame": 192, "t": 3.2, "count": 0, "offset_bytes": 0}))
    source.with_suffix(".bin").touch()
    images = {name: _jpeg(name) for name in sensor.SIZES}
    with socket.create_server(("127.0.0.1", 0)) as server, ThreadPoolExecutor() as pool:
        peer = pool.submit(_peer, server, images)
        connection, _ = server.accept()
        channel = sensor.Channel(connection)
        with connection, channel.stream:
            summary = sensor.replay(channel, source, "fuyang", "both", tmp_path)
        for row in peer.result():
            camera = row["sensor"]
            assert summary[camera]["frames"] == 1 and row["frame"] == 192
            assert (tmp_path / f"{camera}_000192.jpg").read_bytes() == images[camera]
    with pytest.raises(ValueError, match="分辨率"):
        sensor._decode(images["gimbal"], "down")


@pytest.mark.skipif(not _binary().is_file(), reason="先构建可选植株动力学库")
def test_led_glare_preserves_light_ink_and_rejects_blank_plate():
    """The global split misses the full panel when the fixture reflects in its border."""
    side = sensor.SideCamera(load_scene("strawberry_fuyang"), None)
    gray = np.full((270, 480), 42, dtype="u1")
    gray[:, 240:] = 180
    plate = cv2.resize(cv2.cvtColor(_plate(8), cv2.COLOR_BGR2GRAY), (60, 60), interpolation=cv2.INTER_AREA)
    gray[100:160, 300:360] = 205 + plate * (50 / 255)
    assert set(side.visible(gray)) == {8}
    gray[100:160, 300:360] = 255
    assert not side.visible(gray)


@pytest.mark.integration
@pytest.mark.skipif(not _binary().is_file(), reason="先构建可选植株动力学库")
def test_two_exposure_clocks_share_one_connection(monkeypatch, tmp_path):
    scene = load_scene("strawberry_fuyang")
    video = load_experiment({"video": {"backend": "ue", "residual_px": 0}})["video"]
    down = sensor.Downcam(scene, image_camera(scene_camera(scene, "refresh"), video), tmp_path, True)
    images = {name: _jpeg(name) for name in sensor.SIZES}
    with socket.create_server(("127.0.0.1", 0)) as server, ThreadPoolExecutor() as pool:
        peer = pool.submit(_peer, server, images)
        connection, _ = server.accept()
        channel = sensor.Channel(connection)
        monkeypatch.setattr(sensor, "viewer", lambda *args, **kwargs: nullcontext(channel))
        with connection, channel.stream, down.stack:
            down.prepare()
            with down.gimbal_pipe(multiprocessing.get_context("spawn")) as pipe:
                side = sensor.SideCamera(scene, pipe)
                drive = [demonstration(scene["world"], i / 60) for i in range(193)]
                down.factory.inputs, side.factory.inputs = drive, drive[:-1]
                raw = down.expose(30, drive[-1]["pose"], 3.2)
                assert down.jpeg(None, effects={}, seed=0, t=3.2, frame=raw, timing={}) == images["down"]
                jpeg, visible = side.expose(11, drive[-2]["pose"], drive[-2]["t"])
                assert jpeg.tobytes() == images["gimbal"]
                assert set(visible) == {8}
                assert not side.visible(np.zeros((270, 480), np.uint8))
        a, b = peer.result()
        assert (a["sensor"], a["frame"], a["plant_source_s"]) == ("down", 30, 3.2)
        assert (b["sensor"], b["frame"], b["plant_source_s"]) == ("gimbal", 11, drive[-2]["t"])
        assert a["count"] and a["phase_rad"] != b["phase_rad"]
