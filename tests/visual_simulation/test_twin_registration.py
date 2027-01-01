"""Known transforms and localization cuts, with no UE, network or live client."""

import json
import math
from dataclasses import replace

import pytest

from ground_station_core.models import VehicleSnapshot
from ground_station_core.qt_ui.twin_telemetry import project
from visual_simulation.twin import assets
from visual_simulation.twin.registration import VERSION, Alignment, solve
from visual_simulation.twin.source import Source


def test_registration_rotation_height_holdout_and_declared_identity():
    """A non-collinear triangle checks actual ENU orientation as well as map alignment."""
    binding = {"map_id": "A"}
    anchors = [{"id": i, "task_m": p, "scene_m": q} for i, (p, q) in enumerate((
        ((0., 0., 0.), (2., 4., 1.)), ((1., 0., 0.), (2., 5., 1.)), ((0., 3., 1.), (-1., 4., 2.)),
    ))]
    profile = {"version": VERSION, "binding": binding, "method": "tags", "anchors": anchors}
    fit, check = solve(profile, binding)
    assert fit.xyz == pytest.approx((2., 4., 1.)) and fit.yaw == pytest.approx(math.pi / 2)
    assert check["rms_m"] < 1e-12 and max(pt["holdout_m"] for pt in check["residuals"]) < 1e-12
    assert fit.pose([1, 2, 3, .1, .2, math.pi]) == pytest.approx([0, 5, 4, .1, .2, -math.pi/2])
    assert fit.vector([1, 2, 3]) == pytest.approx([-2, 1, 3])
    with pytest.raises(ValueError, match="定位系"):
        solve(profile, {"map_id": "B"})
    with pytest.raises(ValueError, match="航向"):
        solve(dict(profile, method="anchor", anchors=anchors[:1]), binding)
    anchored, quality = solve(dict(profile, method="anchor", yaw_deg=90, anchors=anchors[:1]), binding)
    assert anchored.point([0, 0, 0]) == pytest.approx(fit.xyz) and "rms_m" not in quality
    with pytest.raises(ValueError, match="厘米"):
        solve(dict(profile, anchors=[dict(a, task_m=[x * 100 for x in a["task_m"]]) for a in anchors]), binding)
    with pytest.raises(ValueError, match="本地坐标"):
        solve(dict(profile, method="manual", yaw_deg=0., translation_m=[0., float("nan"), 1e80]), binding)
    anchors[-1]["scene_m"] = (5., 4., 2.)
    with pytest.raises(ValueError, match="镜像"):
        solve(profile, binding)
    anchors[-1]["task_m"] = anchors[1]["task_m"] = anchors[0]["task_m"]
    with pytest.raises(ValueError, match="重合"):
        solve(profile, binding)


def test_packet_transforms_body_lens_and_all_layers_once_then_revokes(monkeypatch):
    """No template or original input moves. A later resumption requires explicit reapplication."""
    monkeypatch.setattr(assets, "_body", lambda *_: None)
    request = {"source": "hardware", "session_id": "test", "scene": "fuyang", "model": "04", "view": "down",
               "layers": ["route", "trace", "path", "reference", "tags", "cloud", "obstacles"],
               "route": [[1, 2, 3]], "path": [[3, 1, 1]], "obstacles": [[1, 2, 3, .1, 2]],
               "tags": [[1, 2, 138, 4]], "cloud": [[2, 1, 3]]}
    source = Source(request)
    snapshot = VehicleSnapshot(onboard_available=True, connected=True, local_position_valid=True,
                               x=1., y=2., z=3., yaw=0., vx=1., controller_active=True, target_x=4.)

    def read(s, t):
        request["telemetry"] = project(s, [(t, round(t * 1e9), s)], t)
        return json.loads(source.packet(request, t)[4:])

    before = read(snapshot, 1.)
    initial = source.registration.metrics()
    assert initial["binding"]["session_id"] == "test"
    profile = {"version": VERSION, "binding": initial["binding"], "method": "manual",
               "translation_m": [2., 4., 1.], "yaw_deg": 90}
    request["registration"] = {"epoch": initial["epoch"], "revision": "apply", "profile": profile}
    after = read(snapshot, 1.1)
    data = after["twin"]
    assert after["pose"] == pytest.approx([0., 5., 4., 0., 0., math.pi / 2])
    assert request["route"] == [[1, 2, 3]] and before["twin"]["boxes"] == data["boxes"]
    assert data["trace"] == data["route"] == [[0, 5, 4]]
    assert data["reference"] == [[2, 8, 1]] and data["path"] == [[1, 7, 2]]
    assert data["tags"] == [[0, 5, source.assets.ground, 4]] and data["cloud"] == [[1, 6, 4]]
    assert request["tags"][0][2] == 138 and "Tag 高度示意" in data["status"]
    assert data["obstacles"] == [[0, 5, 4, .1, 2]] and data["velocity"] == pytest.approx([0, 1, 0])
    assert "未核验" in data["status"]
    for old, new in zip(before["twin"]["cameras"], data["cameras"], strict=True):
        eye = [r[3] for r in old["T_world_camera"][:3]]
        expected = Alignment((2, 4, 1), math.pi / 2).point(eye)
        assert [r[3] for r in new["T_world_camera"][:3]] == pytest.approx(expected)
    read(replace(snapshot, connected=False), 1.2)
    resumed = read(snapshot, 1.3)
    assert "配准失效" in resumed["twin"]["status"] and resumed["pose"] == before["pose"]
    request["registration"]["revision"] = "late"
    assert "配准失效" in read(snapshot, 1.4)["twin"]["status"]
    assert source.registration.epoch != initial["epoch"]


def test_odom_correction_cuts_track_and_a_new_command_only_cuts_the_reference(monkeypatch):
    monkeypatch.setattr(assets, "_body", lambda *_: None)
    request = {"source": "hardware", "session_id": "test", "scene": "fuyang", "model": "04",
               "view": "top", "layers": ["trace", "reference"]}
    source = Source(request)
    sample = VehicleSnapshot(onboard_available=True, connected=True, local_position_valid=True,
                             controller_active=True, target_x=8., active_command_sequence=7)
    rows = []

    def read(current):
        t = 10. + len(rows) * .1
        rows.append((t, round(t * 1e9), current))
        request["telemetry"] = project(current, rows, t)
        return json.loads(source.packet(request, t)[4:])["twin"]

    read(sample)
    context = source.registration.metrics()
    request["registration"] = {"epoch": context["epoch"], "revision": "apply",
                                   "profile": {"version": VERSION, "binding": context["binding"], "method": "manual",
                                                "translation_m": [1., 0., 0.], "yaw_deg": 0}}
    read(replace(sample, x=.1))
    other = replace(sample, active_command_sequence=8, target_x=2., x=.2)
    changed = read(other)
    assert source.registration.active and len(changed["trace"]) == 2
    assert changed["reference"] == [[3., 0., 0.]]
    correction = replace(other, calibration_active=True, calibration_job_id="private-job", x=.4)
    during = read(correction)
    assert not source.registration.active and not source.registration.binding
    assert during["trace"] == [[.4, 0., 0.]] and "private-job" not in json.dumps(request["telemetry"])
    resumed = read(replace(correction, x=.65, calibration_active=False))
    assert resumed["trace"] == [[.65, 0., 0.]] and "配准失效" in resumed["status"]
    with pytest.raises(ValueError, match="定位系"):
        solve(request["registration"]["profile"], source.registration.binding)
