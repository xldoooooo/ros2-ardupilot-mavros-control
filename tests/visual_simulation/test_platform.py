"""Shared simulation selection, input freezing and exclusive control. Never start a vehicle."""

import json
import subprocess
import sys
from copy import deepcopy

import pytest
import yaml

from visual_simulation import __main__ as cli
from visual_simulation.camera_rig import editable_rig, load_rig
from visual_simulation.experiment import load_experiment
from visual_simulation.layout import LAYOUTS
from visual_simulation.preflight import describe, prepare
from visual_simulation.recording import write_json
from visual_simulation.scene import load_scene, save_scene
from visual_simulation.sitl import isolation


def test_preflight_matches_batch_without_opening_a_worker(tmp_path, monkeypatch, capsys):
    """No output or control lease is created by a dry run, even for a full 04 mission."""
    from visual_simulation import capacity, preflight

    # Concurrent recordings can change free space between the batch and single-run queries.
    monkeypatch.setattr(capacity, "_volume", lambda _: (1, 2**40))
    monkeypatch.setattr(isolation, "spawn", lambda *a, **k: pytest.fail("preflight tried to obtain control"))
    monkeypatch.setattr(isolation, "runtime_paths", lambda _: (tmp_path, {}, []))
    monkeypatch.setattr(cli, "resources", lambda spec: [])
    monkeypatch.setattr(preflight, "resources", lambda spec: [])
    source = LAYOUTS / "pair-closed.json"
    case = {"name": "trial", "mode": "sitl", "scene": str(source), "experiment": "inspection04"}
    path = tmp_path / "plan.yaml"
    path.write_text(yaml.safe_dump({"cases": [case], "matrix": {"backend": ["egl", "ue"]}}))
    output = tmp_path / "unused"
    batch = ["batch", str(path), "--preflight", "--output", str(output)]
    assert cli.main(batch) == 0
    lines = capsys.readouterr().out
    for backend in ("egl", "ue"):
        args = ["run", "--mode", "sitl", "--experiment", "inspection04", "--backend", backend,
                "--scene", str(source), "--preflight", "--output", str(output)]
        assert cli.main(args) == 0
        text = capsys.readouterr().out
        assert text in lines
        assert ("8333.333 µs" if backend == "egl" else "2564.884 µs") in text
    assert not output.exists()


def test_one_changed_mount_drives_the_plan_and_the_frozen_reload(tmp_path, monkeypatch):
    """The portable layout has no baked-in default lens or patched route."""
    from visual_simulation import inspection_plan

    source = LAYOUTS / "pair-closed.json"
    original = load_scene(source)
    rig = editable_rig("04")
    down = next(c for c in rig["instances"] if c["role"] == "navigation")
    down["T_mount_camera"][0][3] += .003
    opts = load_experiment("inspection04", camera_rig=rig)
    spec = prepare("sitl", original, "refresh", opts, 42)
    changed = spec["scene"]
    assert original["layout_hash"] == changed["layout_hash"]
    assert original["inspection_plan"]["plan_hash"] != changed["inspection_plan"]["plan_hash"]
    assert changed == prepare("sitl", source, "refresh", opts, 42)["scene"]
    row = next(c for c in changed["waypoints"] if c["kind"] == "calibration")
    prior = next(c for c in original["waypoints"] if c["kind"] == "calibration")
    assert row["x"] == pytest.approx(prior["x"] - .003)
    assembly, plan = tmp_path / "rig.json", tmp_path / "plan.json"
    write_json(assembly, opts["camera_rig"])
    monkeypatch.setattr(sys, "argv", ["inspection_plan", str(source), "--camera-rig", str(assembly),
                                     "--output", str(plan)])
    inspection_plan.main()
    assert json.loads(plan.read_text()) == changed["inspection_plan"]
    path = tmp_path / "layout.json"
    save_scene(changed, path)
    assert prepare("sitl", path, "refresh", opts, 42) == spec
    from visual_simulation.recording import Recorder

    with monkeypatch.context() as scoped:
        scoped.setattr(inspection_plan, "build_plan", lambda *_: pytest.fail("recorder replanned the frozen route"))
        writer = Recorder(tmp_path / "record", **spec)
        writer.close("cancelled")
    assert load_scene(writer.path / "scene.yaml", rig=opts["camera_rig"]) == changed
    opts["camera_rig"] = load_rig("04")
    assert "belly ΔXYZ (3, 0, 0) mm" in describe(spec, missing=[])
    broken = deepcopy(original)
    broken["inspection_plan"]["plan_hash"] = "0" * 64
    with pytest.raises(ValueError, match="冻结计划"):
        prepare("sitl", broken, "refresh", opts, 42)


@pytest.mark.parametrize("mesh", [1, 2])
def test_portable_record_reproduces_its_original_mesh(tmp_path, mesh):
    from visual_simulation.layout import layout_scene, load_layout, save_layout

    scene = layout_scene(LAYOUTS / "pair-closed.json", mesh_version=mesh)
    path = tmp_path / "scene.yaml"
    save_layout(scene["world"]["layout"], path)
    write_json(tmp_path / "manifest.json", {"scene": scene})
    layout = load_layout(path)
    assert layout == scene["world"]["layout"]
    assert load_scene(path) == scene
    # A loose L1 still selects the current generator. Never pair an edited L1 with this manifest.
    assert load_scene(layout) == load_scene(LAYOUTS / "pair-closed.json")
    save_layout(dict(layout, revision=layout["revision"] + 1), path)
    with pytest.raises(ValueError, match="冻结布局"):
        load_scene(path)


@pytest.mark.integration
def test_worker_keeps_lease_after_launcher_closes_its_copy(monkeypatch, tmp_path):
    """Use a non-vehicle child to exercise the actual inherited file description."""
    monkeypatch.setattr(isolation, "CONTROL_LOCK", tmp_path / "lock")
    with isolation._control_lock() as lock:
        child = subprocess.Popen([sys.executable, "-c", "input()"], stdin=subprocess.PIPE,
                                 pass_fds=(lock.fileno(),))
    try:
        with pytest.raises(RuntimeError, match="控制权"):
            isolation._control_lock()
    finally:
        child.communicate(b"done\n", timeout=10)
    with isolation._control_lock():
        assert child.returncode == 0


def test_exit_without_terminal_record_is_interrupted(tmp_path):
    assert isolation.worker_result(tmp_path, 0) == (None, 1)
    write_json(tmp_path / "manifest.json", [])
    with pytest.raises(ValueError, match="有效的航次清单"):
        isolation.worker_result(tmp_path, 1)
    write_json(tmp_path / "manifest.json", {"status": "running", "run_id": "ours"})
    state, code = isolation.worker_result(tmp_path, -9)
    assert code == -9 and state["status"] == "interrupted" and "-9" in state["error"]
    assert json.loads((tmp_path / "manifest.json").read_text()) == state
    assert isolation.worker_result(tmp_path, -9) == (state, -9)
