"""Offline checks for namespace gates and the evidence in closed-loop recordings."""

import csv
import stat
import subprocess
from types import SimpleNamespace

import pytest
import yaml

from visual_simulation.__main__ import _case_result
from visual_simulation.camera import load_camera
from visual_simulation.experiment import load_experiment
from visual_simulation.phases import motion, phases
from visual_simulation.recording import ROOT, Recorder, Recording, write_json
from visual_simulation.rviz import view_config
from visual_simulation.scene import load_scene
from visual_simulation.sitl import isolation, stack
from visual_simulation.sitl.parameters import write_configs


def test_cli_namespace_probe_reports_host_policy_denial(monkeypatch):
    def denied(args, **kwargs):
        assert args[-1] == "--probe" and kwargs["cwd"] == ROOT
        return SimpleNamespace(returncode=1, stderr="unshare: /proc/self/uid_map: Operation not permitted")

    monkeypatch.setattr(isolation.subprocess, "run", denied)
    with pytest.raises(RuntimeError, match="AppArmor.*uid_map"):
        isolation.probe_namespace()


def test_namespace_launcher_rejects_arbitrary_commands_and_wrong_installations(tmp_path, monkeypatch):
    path = tmp_path / "launcher"
    monkeypatch.setattr(isolation, "_INSTALLED", path)
    cmd = isolation._namespace_command()
    assert cmd[-1] == str(isolation._LAUNCHER)
    assert subprocess.run([*cmd, "--probe", "unexpected"], capture_output=True, check=False).returncode == 2
    path.write_bytes(b"old")
    path.chmod(0o750)
    metadata = SimpleNamespace(st_uid=0, st_mode=stat.S_IFREG | 0o750)
    lstat = type(path).lstat
    monkeypatch.setattr(type(path), "lstat", lambda item: metadata if item == path else lstat(item))
    with pytest.raises(RuntimeError, match="版本不符"):
        isolation._namespace_command()
    path.write_bytes(isolation._LAUNCHER.read_bytes())
    assert isolation._namespace_command() == [str(path)]
    metadata.st_mode |= stat.S_IWGRP
    with pytest.raises(RuntimeError, match="权限"):
        isolation._namespace_command()


def test_no_inherited_network_options_or_direct_worker(monkeypatch):
    for key in (
        "ROS_STATIC_PEERS",
        "ROS_DISCOVERY_SERVER",
        "CYCLONEDDS_URI",
        "ROS_LOCALHOST_ONLY",
        "RMW_IMPLEMENTATION",
        "GCS_URL",
        "FCU_URL",
        "ROS_DOMAIN_ID",
        "PYTHONPATH",
    ):
        monkeypatch.setenv(key, "unexpected")
    env = isolation.local_env()
    assert "unexpected" not in env.values()
    assert env["ROS_DOMAIN_ID"] == "231" and env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    with pytest.raises(RuntimeError, match="隔离"):
        isolation.check_namespace()


def test_wsl_egl_only_inherits_explicit_d3d12_selection(monkeypatch):
    monkeypatch.setenv("GALLIUM_DRIVER", "d3d12")
    monkeypatch.setenv("MESA_D3D12_DEFAULT_ADAPTER_NAME", "RX 9070 XT")
    monkeypatch.setenv("LIBGL_DRIVERS_PATH", "/untrusted")
    env = isolation.local_env()
    assert env["GALLIUM_DRIVER"] == "d3d12"
    assert env["MESA_D3D12_DEFAULT_ADAPTER_NAME"] == "RX 9070 XT"
    assert "LIBGL_DRIVERS_PATH" not in env
    monkeypatch.setenv("GALLIUM_DRIVER", "llvmpipe")
    env = isolation.local_env()
    assert "GALLIUM_DRIVER" not in env and "MESA_D3D12_DEFAULT_ADAPTER_NAME" not in env


def test_fcu_listeners_checked_before_first_private_process_only(tmp_path, monkeypatch):
    """The first component must not attach to a pre-existing simulator on either port."""
    calls = []
    listeners = iter((b"LISTEN 0 1 127.0.0.1:5762", b""))

    def inspect(args):
        assert args == ["ss", "-Hntl", "sport = :5760 or sport = :5762"]
        calls.append("listeners")
        return next(listeners)

    def launch(command, **kwargs):
        calls.append(command[0])
        return SimpleNamespace(pid=12)

    monkeypatch.setattr(stack, "check_namespace", lambda: calls.append("namespace"))
    monkeypatch.setattr(stack.subprocess, "check_output", inspect)
    monkeypatch.setattr(stack.subprocess, "Popen", launch)
    monkeypatch.setattr(stack, "sha256", lambda _: "digest")
    graph = stack.Stack(SimpleNamespace(path=tmp_path, manifest={"experiment": {}}), tmp_path)
    graph.spawn("diagnostic", ["diagnostic"])
    assert calls == ["diagnostic"]
    calls.clear()
    with pytest.raises(RuntimeError, match="已有飞控端口"):
        graph.spawn("odin", ["odom"])
    assert calls == ["namespace", "listeners"]
    calls.clear()
    graph.spawn("odin", ["odom"])
    graph.spawn("sitl", ["arducopter"])
    assert calls == ["namespace", "listeners", "odom", "arducopter"]


@pytest.mark.parametrize("domain, discovery, context", [
    (230, "LOCALHOST", 231), (231, "SUBNET", 231), (231, "LOCALHOST", 230),
])
def test_fcu_rejects_unmatched_ros_context(monkeypatch, domain, discovery, context):
    monkeypatch.setattr(isolation, "check_namespace", lambda: None)
    monkeypatch.setattr(isolation.subprocess, "check_output", lambda *_a, **_kw: pytest.fail("unexpected ss"))
    ctrl = SimpleNamespace(domain_id=domain, discovery_range=discovery)
    node = SimpleNamespace(context=SimpleNamespace(get_domain_id=lambda: context))
    with pytest.raises(RuntimeError, match="ROS context"):
        isolation.verify_sockets({}, ctrl, node)


def test_both_fcu_endpoint_owners_and_no_remote_links_or_media(monkeypatch):
    ctrl = SimpleNamespace(domain_id=231, discovery_range="LOCALHOST")
    node = SimpleNamespace(context=SimpleNamespace(get_domain_id=lambda: 231), get_node_names=list)
    processes = {"sitl": SimpleNamespace(pid=12), "mavros": SimpleNamespace(pid=34)}
    rows = [
        '0 0 127.0.0.1:5762 127.0.0.1:32123 users:(("arducopter",pid=12,fd=3))',
        '0 0 127.0.0.1:5760 127.0.0.1:32120 users:(("arducopter",pid=12,fd=5))',
        '0 0 127.0.0.1:32120 127.0.0.1:5760 users:(("python",pid=1,fd=6))',
        '0 0 127.0.0.1:32123 127.0.0.1:5762 users:(("mavros",pid=34,fd=4))',
    ]
    monkeypatch.setattr(isolation, "check_namespace", lambda: None)
    monkeypatch.setattr(isolation.os, "getpid", lambda: 1)
    udp = []
    monkeypatch.setattr(
        isolation.subprocess,
        "check_output",
        lambda args, **kw: "\n".join(udp if args[1] == "-Hnup" else rows),
    )
    assert isolation.verify_sockets(processes, ctrl, node)["devices"] == ["lo"]
    valid = rows.copy()
    for i, row in enumerate(valid):
        for invalid in (
            [], [row, row], [row.partition(" users:")[0]], [row.replace("pid=", "pid=9")],
            [row.replace("users:(", 'users:(("other",pid=87,fd=9),')], [row.replace(":321", ":322")],
        ):
            rows[:] = valid[:i] + invalid + valid[i + 1:]
            with pytest.raises(RuntimeError, match="归属"):
                isolation.verify_sockets(processes, ctrl, node)
    rows[:] = valid
    processes["sitl"].pid = 2
    with pytest.raises(RuntimeError, match="归属"):
        isolation.verify_sockets(processes, ctrl, node)
    processes["sitl"].pid = 12
    rows[-1] = rows[-1].replace("32123", "32124")
    with pytest.raises(RuntimeError, match="归属"):
        isolation.verify_sockets(processes, ctrl, node)
    rows[-1] = rows[-1].replace("32124", "32123")
    rows.append("0 0 127.0.0.1:4000 192.0.2.1:7900")
    with pytest.raises(RuntimeError, match="非回环"):
        isolation.verify_sockets(processes, ctrl, node)
    rows.pop()
    udp.append("0 0 127.0.0.1:4000 192.0.2.1:7900")
    with pytest.raises(RuntimeError, match="非回环 UDP"):
        isolation.verify_sockets(processes, ctrl, node)
    udp.clear()
    node.get_node_names = lambda: ["video_service"]
    with pytest.raises(RuntimeError, match="媒体"):
        isolation.verify_sockets(processes, ctrl, node)


def test_generated_config_uses_only_service_table_and_assumed_calibration(tmp_path, monkeypatch):
    monkeypatch.setenv("VISUAL_SIM_STACK", str(ROOT))
    scene = load_scene("standard")
    scene["configured_tags"] = [{"id": 0, "size": 0.15, "x": 0.2, "y": 0}]
    record = SimpleNamespace(
        path=tmp_path,
        manifest={
            "scene": scene,
            "camera": load_camera("refresh"),
            "calibration": load_camera("standard"),
            "experiment": load_experiment({"fault": "slow_fusion"}),
        },
    )
    root = write_configs(record)
    assert root.parent == tmp_path
    table = list(csv.DictReader((root / "correction/tag_pose.csv").read_text().splitlines()))
    assert len(table) == 1 and float(table[0]["x"]) == 0.2 and scene["tags"][0]["x"] == 0
    intrinsics = yaml.safe_load((root / "correction/intrinsics.yaml").read_text())
    assert intrinsics["image_width"] == 640
    params = dict(line.split() for line in (root / "sitl.parm").read_text().splitlines())
    for key in ("GPS1_TYPE", "GPS2_TYPE", "SIM_JSON_MASTER", "EK3_SRC1_VELXY", "EK3_SRC1_VELZ"):
        assert params[key] == "0"
    for key in ("EK3_SRC1_POSXY", "EK3_SRC1_POSZ", "EK3_SRC1_YAW"):
        assert params[key] == "6"
    assert params["VISO_POS_M_NSE"] == "0.45"
    bridge = yaml.safe_load((root / "odin_extrinsics.yaml").read_text())["/**"]["ros__parameters"]
    assert not bridge["auto_installation"] and bridge["pitch_cam"] == 0
    assert [bridge[k] for k in ("odin_x", "odin_y", "odin_z")] == [0.085, -0.0315, 0.060]
    view_config(scene, tmp_path / "example.rviz")
    view = yaml.safe_load((tmp_path / "example.rviz").read_text())["Visualization Manager"]
    assert view["Global Options"]["Fixed Frame"] == "visual_world"
    assert view["Views"]["Current"]["Focal Point"]["X"] == 3.0


def _recorder(path):
    profile = load_camera("standard")
    return Recorder(path, load_scene("standard"), profile, profile, load_experiment("single"), 42, "sitl")


def test_ack_does_not_imply_a_matching_sample_or_fusion(tmp_path):
    recorder = _recorder(tmp_path)
    recorder.event("job", "FIRST", job="a", tag_id=0, t=1.0, session="new")
    recorder.event("ack", "accepted", job="a", t=1.2)
    recorder.event(
        "active",
        "new",
        job="a",
        t=1.2,
        session="new",
        valid=True,
        revision=2,
        final_available=True,
        final_valid=True,
        final_session="old",
        final_revision=1,
    )
    r = Recording(tmp_path)
    job = phases(r)["jobs"][0]
    assert job["initial_final_revision"] == 1 and job["initial_final_session"] == "old"
    assert job["identity_matched"] is None and job["ack_to_fused_s"] is None
    assert job["times"]["next_leg"] is None and job["hover"].get("stable") is None
    recorder.event(
        "final_sample",
        "new",
        job="a",
        t=1.5,
        final_available=True,
        final_valid=True,
        final_revision=2,
        final_session="new",
    )
    r.refresh()
    assert phases(r)["jobs"][0]["identity_matched"] is True
    assert phases(r)["jobs"][0]["ack_to_fused_s"] is None
    recorder.event("fused", "confirmed by controller", job="a", t=2.0)
    recorder.close("complete")
    job = phases(r.refresh())["jobs"][0]
    assert job["ack_to_fused_s"] == pytest.approx(0.8)
    assert job["ack_to_sample_s"] == pytest.approx(0.3)
    assert job["ack_to_advance_s"] is None


def test_double_offset_and_unknown_samples_are_distinguished(tmp_path):
    rec = _recorder(tmp_path)
    stamp = rec.started_ns + 1_000_000_000
    rec.event("active", "active", session="a", valid=True, revision=1, transform=[0.085, -0.2315, 0], t=0.8)
    rec.append("truth", 1, pose=[2, 3, 1.5, 0, 0, 0], stamp_ns=stamp)
    rec.append(
        "raw", 1, pose=[1.915, 3.2315, 1.44, 0, 0, 0], bias=[0, 0.2, 0], stamp_ns=stamp, arrival_ns=stamp
    )
    rec.append("corrected", 1, pose=[2, 3, 1.44, 0, 0, 0], stamp_ns=stamp, arrival_ns=stamp + 1)
    rec.append("extnav", 1, pose=[2, 3, 1.5, 0, 0, 0], stamp_ns=stamp, arrival_ns=stamp + 2)
    rec.close("complete")
    r = Recording(tmp_path)
    assert all(
        v["matched"] == 1 and v["max_xy_m"] < 1e-12 and v["max_z_m"] < 1e-12
        for v in phases(r)["invariants"].values()
    )
    r.streams["extnav"][0]["pose"][0] += 0.085
    assert phases(r)["invariants"]["extnav"]["max_xy_m"] == pytest.approx(0.085)
    r.streams["raw"].clear()
    assert phases(r)["invariants"]["extnav"]["max_xy_m"] is None


def test_motion_is_only_physical_and_waypoints_remain_absolute(tmp_path):
    rec = _recorder(tmp_path)
    rec.event("leg", "first", waypoint=0, t=0.0)
    for i in (0, 1, 2, 3):
        t = i / 100
        stamp = rec.started_ns + i * 10_000_000
        rec.append("truth", t, pose=[0, t, 1.5, 0, 0, 0], velocity=[0, 1, 0], stamp_ns=stamp)
        rec.append(
            "reference", t, pose=[0, 0.20 if i > 1 else 0, 1.5, 0, 0, 0], calibration=i > 1, stamp_ns=stamp
        )
    rec.event("leg", "second", waypoint=1, t=0.031)
    rec.close("complete")
    r = Recording(tmp_path)
    wp = phases(r)["waypoints"][0]
    assert wp["approach_reference"]["xy_m"] == 0
    assert wp["truth"]["xy_m"] == pytest.approx(0.03)
    assert motion(r, 0.0, 0.03)["peak_xy_m"] == pytest.approx(0.03)
    assert motion(r, 0.0, 0.05) is None


def test_batch_rejects_unrelated_failures_and_missing_evidence(tmp_path):
    case = {
        "expect": "failed",
        "reason": ["资源未完整释放", "独占服务掉线"],
        "name": "restart",
        "check": {"instances": 2, "jobs": 0},
    }
    rec = _recorder(tmp_path)
    rec.close("failed", error="独占服务掉线")
    summary = {"mode": "sitl", "status": "failed", "waypoints": [], "instances": ["a"], "sessions": []}
    write_json(tmp_path / "metrics.json", summary)
    assert _case_result(case, tmp_path, 1)["unmet"] == {"instances": 2}
    summary["instances"].append("b")
    write_json(tmp_path / "metrics.json", summary)
    assert _case_result(case, tmp_path, 1)["passed"]
    assert not _case_result(dict(case, reason="其他错误"), tmp_path, 1)["passed"]


def test_original_match_can_be_far_from_the_exposure(tmp_path):
    """A slow delivery can conceal a shifted camera header without changing truth."""
    import json

    from visual_simulation.metrics import synchronization

    rec = _recorder(tmp_path)
    stamp = rec.started_ns + 350_000_000
    rec.append("frames", 0, frame=1, sample_ns=rec.started_ns, stamp_ns=stamp)
    rec.append("raw", 0.351, valid=True, stamp_ns=stamp + 1_000_000)
    rec.close("complete")
    log = tmp_path / "service/job-20260101-120000-example.jsonl"
    log.parent.mkdir()
    log.write_text(
        json.dumps(
            {
                "timestamp": "2026-01-01T12:00:00+08:00",
                "event": "sample_accepted",
                "image_stamp_ns": stamp,
                "odom_time_source": "header",
                "odom_match_error_ms": 1.0,
                "single_tag_correction": [0.085, -0.0315, 0],
            }
        )
        + "\n"
    )
    r = Recording(tmp_path)
    (row,) = synchronization(r.refresh())
    assert row["frame"] == 1 and row["job"] == "example"
    assert row["reported_delta_ms"] == 1 and row["raw_minus_exposure_ms"] == 351
    r.streams["raw"].append({"stamp_ns": stamp - 1_000_000})
    assert next(synchronization(r))["raw_minus_exposure_ms"] is None
    r.streams["raw"].pop()
    r.streams["frames"].append(dict(r.streams["frames"][0], frame=2))
    assert next(synchronization(r))["raw_minus_exposure_ms"] is None
    r.streams["matches"][0]["source"] = "arrival"
    assert next(synchronization(r))["raw_stamp_ns"] is None
