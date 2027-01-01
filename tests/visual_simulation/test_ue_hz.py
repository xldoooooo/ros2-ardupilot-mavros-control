"""Exercise HZ file selection and delivery accounting without remote access."""

import sys
from types import SimpleNamespace

import pytest

from visual_simulation.ue import bench, hz


def test_observer_is_a_dedicated_loopback_tunnel(monkeypatch):
    """An observer verifies the cable and host without requiring a remote developer workspace."""
    calls = []

    def verify_host(command):
        calls.append(command)
        return SimpleNamespace(stdout="verified")

    monkeypatch.setattr(hz, "ps", verify_host)
    monkeypatch.setattr(hz, "sftp", lambda *a: pytest.fail("remote files"))
    monkeypatch.setattr(hz.os, "execvp", lambda name, argv: calls.append((name, argv)))
    monkeypatch.setattr(hz, "sync", lambda *a, **kw: pytest.fail("unexpected sync"))
    for extra in (["--output", "out"], ["--run", "unsafe"], ["--tunnel", "18786"], ["--", "-game"]):
        monkeypatch.setattr(sys, "argv", ["hz", "--observer-only", *extra])
        with pytest.raises(SystemExit) as exc:
            hz.main()
        assert exc.value.code == 2
    assert not calls
    monkeypatch.setattr(sys, "argv", ["hz", "--observer-only"])
    monkeypatch.setattr(hz.subprocess, "check_output", lambda *a, **kw: " dev wlan0 ")
    with pytest.raises(RuntimeError, match="wlan0"):
        hz.main()
    assert not calls
    monkeypatch.setattr(hz.subprocess, "check_output", lambda *a, **kw: " dev enp5s0 ")
    hz.main()
    assert calls == ["hostname; $env:SSH_CONNECTION",
                     ("ssh", ["ssh", "-T", "-N", *hz.LINK, "-o", "ExitOnForwardFailure=yes",
                              "-R", "127.0.0.1:18785:127.0.0.1:18785", hz.HOST])]


def test_sync_conflicts_do_not_overwrite_edits():
    assert hz.changed({"mesh": "new"}, {"mesh": "before", "extra": "hz"}, {"mesh": "before"}) == {"mesh": "new"}
    for baseline in ({}, {"mesh": "before"}):
        with pytest.raises(RuntimeError, match="保留"):
            hz.changed({"mesh": "new"}, {"mesh": "elsewhere"}, baseline)


def test_explore_previews_and_fonts_are_scoped_to_the_menu(tmp_path):
    """Stage the Chinese typefaces and local UE stills, not unrelated project media."""
    for folder in ("Content/Explore", "Content/Farm"):
        target = tmp_path / folder
        target.mkdir(parents=True)
        for name in ("aisle.jpg", "Bold.otf", "OFL.txt", "notes.txt", "original.mp4", "demo.bin"):
            (target / name).write_bytes(b"fixture")
    # Fresh cooks also require the /Project shader path used by FarmDistortion.cpp.
    shader = tmp_path / "Shaders/Private/FarmRaw.usf"
    shader.parent.mkdir(parents=True)
    shader.write_bytes(b"shader")
    assert set(hz.files_at(tmp_path, hz.SOURCES)) == {
        "Content/Explore/aisle.jpg", "Content/Explore/Bold.otf", "Content/Explore/OFL.txt",
        "Shaders/Private/FarmRaw.usf",
    }


def test_only_generated_data_is_synced(tmp_path):
    for model in ("01", "03", "04", "other"):
        folder = tmp_path / "fuyang" / "aircraft" / model
        folder.mkdir(parents=True)
        for item in ("geometry.bin", "scene.json", "private.jpg"):
            (folder / item).write_bytes(b"fixture")
    assert set(hz.files_at(tmp_path, ("fuyang",))) == {
        f"fuyang/aircraft/{model}/{item}" for model in ("03", "04") for item in ("geometry.bin", "scene.json")
    }
    farm = tmp_path / "jiande"
    (farm / "detail").mkdir(parents=True)
    for name in ("geometry.bin", "organs.bin", "detail/scene.json", "hall-relief.png", "private.jpg", "bake.json"):
        (farm / name).write_bytes(b"fixture")
    assert set(hz.files_at(tmp_path, ("jiande",))) == {
        "jiande/geometry.bin", "jiande/organs.bin", "jiande/detail/scene.json", "jiande/hall-relief.png"
    }
    (farm / "slab.jpg").symlink_to(farm / "private.jpg")
    with pytest.raises(ValueError):
        hz.files_at(tmp_path, ("jiande",))
    for unsafe in ("../a", "a/../b", "/data", "a//b", "x\\y"):
        with pytest.raises(ValueError):
            hz.safe_name(unsafe)


def test_jpeg_completion_order_and_missing_camera(tmp_path):
    (tmp_path / "options.txt").write_text("-Sensors=both\n")
    (tmp_path / "frames.csv").write_text("frame,t,wall_s\n0,0,0\n1,0.5,1\n2,1,2\n")
    (tmp_path / "delivery.csv").write_text(
        "sensor,frame,request_s,done_s,readback_ms,encode_ms,deliver_ms\n"
        "down,0,10,12.5,1,2,3\ndown,1,11,12,1,2,3\ndown,1,12,13,1,2,3\n"
    )
    report = bench.summarize(tmp_path)
    assert report["render"]["replay_ratio"] == 0.5
    assert report["down"]["effective_hz"] == 2
    assert report["down"]["missing"] == report["down"]["extra"] == report["down"]["reordered"] == 1
    assert report["gimbal"]["missing"] == 3
    assert report["gimbal"]["interval_ms"] is None


def test_exchange_is_scoped_and_immutable(tmp_path, monkeypatch):
    """Reject path traversal, accidental media and conflicting deliveries before SFTP."""
    from visual_simulation.ue import exchange

    monkeypatch.setattr(exchange, "LOCAL", tmp_path)
    monkeypatch.setattr(hz, "preflight", lambda: None)
    for name in ["../foo.tar", "nested/a.zip", "a'.tar", "aux.tar", "raw.mp4", "a.tar.partial"]:
        with pytest.raises(ValueError):
            exchange.transfer("pull", name)
    outgoing = tmp_path / "from-ubuntu"
    outgoing.mkdir()
    payload = outgoing / "data-08.tar"
    payload.write_bytes(b"archive")
    (outgoing / "link.tar").symlink_to(payload)
    with pytest.raises(ValueError):
        exchange.transfer("push", "link.tar")
    expected = hz.digest(payload)
    monkeypatch.setattr(exchange, "_remote_hash", lambda path: expected)
    assert exchange.transfer("push", payload.name) == expected
    payload.write_bytes(b"changed")
    with pytest.raises(FileExistsError):
        exchange.transfer("push", payload.name)


def test_exchange_download_checks_bytes_before_publish(tmp_path, monkeypatch):
    from pathlib import Path

    from visual_simulation.ue import exchange

    monkeypatch.setattr(exchange, "LOCAL", tmp_path)
    monkeypatch.setattr(hz, "preflight", lambda: None)
    source = tmp_path / "source"
    source.write_bytes(b"good")
    monkeypatch.setattr(exchange, "_remote_hash", lambda path: f"{hz.digest(source)}\n{source.stat().st_size}")
    received = tmp_path / "from-hz" / "linux-08.tar"

    def receive(lines):
        assert lines[0].startswith(f'get "/{exchange.REMOTE}/from-hz/linux-08.tar"')
        Path(lines[0].split('"')[3]).write_bytes(data)

    monkeypatch.setattr(hz, "sftp", receive)
    data = b"incomplete"
    with pytest.raises(RuntimeError, match="校验"):
        exchange.transfer("pull", received.name)
    assert not received.exists()
    data = source.read_bytes()
    assert exchange.transfer("pull", received.name) == hz.digest(received)
    assert received.read_bytes() == data
