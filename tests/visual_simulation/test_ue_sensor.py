"""UE image transport, native exposure identity and failure handling without a GPU."""

import io
import json
import multiprocessing
import os
import socket
import struct
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from pathlib import Path
from unittest.mock import MagicMock, Mock

import cv2
import numpy as np
import pytest

from visual_simulation.camera import image_camera, scene_camera
from visual_simulation.experiment import load_experiment, select_backend
from visual_simulation.factory.dynamics import _binary
from visual_simulation.factory.evaluate import demonstration
from visual_simulation.inspection_media.gimbal import _plate
from visual_simulation.scene import load_scene
from visual_simulation.ue import multicam, sensor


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


def test_capture_overrides_require_ue_rig_and_do_not_follow_egl():
    keys = {"ue_opaque", "ue_wpo_cm", "ue_world_shadows", "ue_no_ssao", "ue_core_limit"}
    assert keys.isdisjoint(load_experiment("inspection04-ue")["video"])
    video = {"backend": "ue", "ue_mega": 2, "ue_opaque": True, "ue_wpo_cm": 300,
             "ue_world_shadows": True, "ue_no_ssao": True}
    config = {"base": "inspection04", "camera_rig": "04-ue", "video": video}
    tuned = dict(video, ue_core_limit=4)
    fields = load_experiment(dict(config, video=tuned))
    assert all(fields["video"][key] == tuned[key] for key in keys)
    select_backend(fields, "egl")
    assert (keys | {"ue_mega"}).isdisjoint(fields["video"])
    for invalid in ({"video": video}, dict(config, video=dict(video, ue_opaque=1)),
                    dict(config, video={"backend": "ue", "ue_opaque": True})):
        with pytest.raises(ValueError, match="ue_opaque"):
            load_experiment(invalid)
    for radius in (None, True, 0, -1, 300.1, "300"):
        with pytest.raises(ValueError, match="ue_wpo_cm"):
            load_experiment(dict(config, video=dict(video, ue_wpo_cm=radius)))
        with pytest.raises(ValueError, match="ue_core_limit"):
            load_experiment(dict(config, video=dict(video, ue_core_limit=radius)))
    with pytest.raises(ValueError, match="ue_world_shadows"):
        load_experiment(dict(config, video=dict(video, ue_world_shadows="false")))
    with pytest.raises(ValueError, match="ue_no_ssao"):
        load_experiment(dict(config, video=dict(video, ue_no_ssao=1)))


@pytest.mark.parametrize("extra", [{"port": 12345}, {"observer": True}, {"mega": None}, {"camera_rig": None}])
@pytest.mark.parametrize("setting", [{"opaque": True}, {"wpo_cm": 300}, {"world_shadows": True}, {"no_ssao": True}])
def test_capture_overrides_reject_other_viewers_before_binding(tmp_path, extra, setting):
    options = {**setting, "camera_rig": "04-ue", "mega": 2, **extra}
    with pytest.raises(ValueError, match="--opaque"), sensor.viewer("jiande", "all", tmp_path, **options):
        pytest.fail("不应启动 UE")
    assert not list(tmp_path.iterdir())


def test_reject_wrong_frame_or_broken_reply():
    with pytest.raises(ValueError, match="期望帧"):
        sensor._read_reply(io.BytesIO(struct.pack("<II", 3, 0)), 2)
    with pytest.raises(ValueError, match="不完整"):
        sensor._read_reply(io.BytesIO(struct.pack("<II", 2, 20) + b"\xff\xd8"), 2)
    with pytest.raises(ConnectionError):
        sensor._read_reply(io.BytesIO(b"\0"), 1)


@pytest.mark.parametrize("options", [[], ["--camera-rig", "04", "--port", "3210"],
                                     ["--camera-rig", "04", "--observer"]])
def test_bounce_requires_local_rig_replay(monkeypatch, capsys, options):
    monkeypatch.setattr("sys.argv", ["sensor", "--replay", "unused", "--output", "unused", "--bounce", *options])
    with pytest.raises(SystemExit):
        sensor.main()
    assert "--bounce 仅用于本机" in capsys.readouterr().err


@pytest.mark.parametrize(("opaque", "wpo_cm", "world_shadows", "no_ssao"), [
    (False, None, False, False), (False, None, True, False), (True, None, False, False),
    (False, 300, False, False), (True, 220, True, False), (True, 220, True, True), (False, None, False, True),
])
def test_replay_bounce_binds_bake_before_launch(tmp_path, monkeypatch, opaque, wpo_cm, world_shadows, no_ssao):
    """The L1 snapshot, the exact bake bytes and the launched diagnostic must agree."""
    from visual_simulation.recording import sha256, write_json

    site = tmp_path / "fuyang"
    site.mkdir()
    monkeypatch.setenv("VISUAL_SIM_UE_DATA", str(tmp_path))
    monkeypatch.setenv("VISUAL_SIM_UE", str(tmp_path / "renderer"))
    (tmp_path / "renderer").touch()
    (site / "scene.json").touch()
    native = dict(scene_sha256="a"*64, geometry_sha256="b"*64, layout_hash="c"*64)
    light = dict(surface="bed", center=[0, 1, 2], normal=[0, 0, 1], width=2, height=1, radius=3,
                 contributors=[dict(group=2, rgb=[.1, .2, .3])])
    bake = dict(native, throw=3.2, inner_throw=1.35, lights=[light])
    path = site / "bounce.json"
    with pytest.raises(ValueError, match="L1"):
        multicam._bounce_digest("fuyang", None)
    for bad in ({"scene_sha256": "0"*64}, {"geometry_sha256": "0"*64}, {"layout_hash": None},
                {"throw": 1}, {"inner_throw": 2}, {"lights": []}, {"lights": [dict(light, contributors=[])]},
                {"lights": [dict(light, normal=[0, 0, 0])]}):
        write_json(path, bake | bad)
        with pytest.raises(ValueError, match="bounce.json"):
            multicam._bounce_digest("fuyang", native)

    write_json(path, bake)
    monkeypatch.setattr(multicam, "check_data", lambda *a, **kw: native.copy())
    monkeypatch.setattr(multicam, "Multiplexer", Mock(return_value=Mock(statistics=Mock(return_value={}))))
    monkeypatch.setattr(sensor.os, "getuid", lambda: 1000)
    server = MagicMock()
    server.getsockname.return_value = ("127.0.0.1", 12345)
    server.accept.return_value = (MagicMock(), ("127.0.0.1", 23456))
    monkeypatch.setattr(sensor.socket, "create_server", lambda *a, **kw: nullcontext(server))
    monkeypatch.setattr(sensor.subprocess, "Popen", Mock(return_value=Mock(wait=Mock(return_value=0))))
    cores = 4 if no_ssao else None
    with multicam.session("fuyang", native["layout_hash"], multicam.load_rig("04"), "all", tmp_path,
                          "replay", recorded={}, mega=2, bounce=True, opaque=opaque, wpo_cm=wpo_cm,
                          world_shadows=world_shadows, no_ssao=no_ssao, core_limit=cores):
        record = json.loads((tmp_path / "native.json").read_bytes())
        assert record["bounce_sha256"] == sha256(path)
        flags = sensor.subprocess.Popen.call_args.args[0]
        assert ("-WorldShadows" in flags) == world_shadows
        assert [flag for flag in flags if flag.startswith("-corelimit=")] == (["-corelimit=4"] if cores else [])
        assert record.get("requested_core_limit") == cores
        assert record.get("requested_world_shadows", False) == world_shadows
        assert {"-Research", "-Mega", "-LightDownsample=2", "-Bounce", "-BedOcclusion", "-FloorOcclusion"} <= set(flags)
        user = tmp_path / "ue-user"
        if opaque or wpo_cm or no_ssao:
            expected = {"r.TranslucentLightingVolume": 0} if opaque else {}
            if wpo_cm:
                expected["r.RayTracing.Geometry.StaticMeshes.WPO.CullingRadius"] = wpo_cm
            if no_ssao:
                expected["r.AmbientOcclusionLevels"] = 0
            assert record["requested_system_settings"] == expected
            assert f"-UserDir={user}" in flags
            assert (user / "requested-Engine.ini").read_bytes() == (user / "Saved/Config/Linux/Engine.ini").read_bytes()
            assert (user / "Saved/Config/Linux/Engine.ini").read_text().splitlines() == [
                "[SystemSettings]", *(f"{k}={v}" for k, v in expected.items())]
        else:
            assert "requested_system_settings" not in record and not user.exists()


@pytest.mark.parametrize(("isolated", "exit_code"), [(True, -15), (False, 0), (False, 1)])
def test_parent_eof_during_first_ue_connection(tmp_path, monkeypatch, isolated, exit_code):
    """Only the isolated worker owns a cancellation pipe. Offline stdin may already be closed."""
    from visual_simulation.sitl import isolation

    site = tmp_path / "fuyang"
    site.mkdir()
    (site / "scene.json").touch()
    program = tmp_path / "renderer"
    program.touch()
    monkeypatch.setenv("VISUAL_SIM_UE", str(program))
    monkeypatch.setenv("VISUAL_SIM_UE_DATA", str(tmp_path))
    monkeypatch.setattr(sensor.os, "getuid", lambda: 0 if isolated else 1000)
    ids = tmp_path / "mapping"
    ids.write_text("0 1000 1")
    monkeypatch.setattr(sensor, "Path", lambda p: ids if str(p).startswith("/proc/self/") else Path(p))
    namespace = Mock()
    monkeypatch.setattr(isolation, "check_namespace", namespace)
    server = Mock()
    server.getsockname.return_value = ("127.0.0.1", 12345)
    monkeypatch.setattr(sensor.socket, "create_server", lambda *a, **kw: nullcontext(server))
    child = Mock()
    child.poll.return_value = None
    child.wait.return_value = exit_code
    monkeypatch.setattr(sensor.subprocess, "Popen", Mock(return_value=child))

    read_fd, write_fd = os.pipe()
    with os.fdopen(read_fd, "rb") as reader, os.fdopen(write_fd, "wb") as owner:
        monkeypatch.setattr(isolation.sys, "stdin", reader)

        def accept():
            if not owner.closed:
                owner.close()
                raise TimeoutError
            return MagicMock(), ("127.0.0.1", 23456)

        server.accept.side_effect = accept
        expected = pytest.raises(isolation.StopRequested) if isolated else nullcontext()
        if not isolated and exit_code:
            expected = pytest.raises(RuntimeError, match="退出码 1.*ue-stdout.log")
        with expected, sensor.viewer("fuyang", "down", tmp_path):
            assert not isolated
    if isolated:
        namespace.assert_called_once()
        child.terminate.assert_called_once()
        server.accept.assert_called_once()
    else:
        namespace.assert_not_called()
        child.terminate.assert_not_called()
        assert server.accept.call_count == 2
    child.wait.assert_called_once_with(timeout=sensor.VIEWER_EXIT_GRACE_S)
    child.kill.assert_not_called()
    assert int((tmp_path / "ue.rc").read_text()) == child.wait.return_value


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
