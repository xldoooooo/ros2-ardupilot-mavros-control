"""DataFlash clock, lane, pose and offline replay tests without requiring private logs."""

import csv
import json
from math import radians
from types import SimpleNamespace

import pytest

from visual_simulation import flight
from visual_simulation.__main__ import main
from visual_simulation.frames import inputs
from visual_simulation.metrics import series
from visual_simulation.recording import Recording, sha256


def message(kind, stamp, **data):
    return SimpleNamespace(get_type=lambda: kind, TimeUS=stamp, **data)


def estimate(stamp, lane=0, down=-.9):
    return message("XKF1", stamp, C=lane, PE=1., PN=2., PD=down, Roll=3., Pitch=5., Yaw=115.,
                   VE=.3, VN=.4, VD=-.2)


def flights():
    return flight.split_flights([
        message("ARM", 0, ArmState=0), message("MODE", 100, ModeNum=4),
        message("XKF4", 200, PI=0), estimate(300), message("ARM", 1000000, ArmState=1),
        estimate(1005000), estimate(1005000, 1),
        message("VISP", 1005000, PX=2., PY=1., PZ=-.9, R=3., P=5., Y=115.,
                Ign=1, Rst=7, RTimeUS=123),
        estimate(1105000), estimate(1105000, 1), message("XKF4", 1105000, PI=1),
        message("MODE", 1140000, ModeNum=9), estimate(1205000, 1, down=.1),
        message("ARM", 1300000, ArmState=0), estimate(1400000, 1),
        message("ARM", 1500000, ArmState=1), estimate(1510000, 1),
    ])


def test_interval_edges_lane_selection_and_conventions():
    a, b = flights()
    assert a.summary()["duration_s"] == .3 and a.summary()["max_speed_xy_m_s"] == .5
    assert b.end_us is None and b.summary()["duration_s"] == .01
    assert [r["lane"] for r in a.ekf] == [0, 1, 1]
    assert a.ekf[0]["pose"] == pytest.approx([1., 2., .9, radians(3), -radians(5), radians(-25)])
    assert a.ekf[0]["velocity"] == [.3, .4, .2]
    assert a.extnav[0]["pose"] == a.ekf[0]["pose"]
    assert not a.extnav[0]["valid"] and a.extnav[0]["reset"] == 7
    assert a.events == [(1000000, "mode", 4), (1105000, "lane", 1), (1140000, "mode", 9)]
    with pytest.raises(ValueError, match="没有 ARM"):
        flight.split_flights([estimate(1)])
    with pytest.raises(ValueError, match="本机"):
        flight.read_flights("udp:localhost:14550")


def test_offline_log_import_preserves_unmodified_trajectory(tmp_path, monkeypatch, capsys):
    log = tmp_path / "flight.BIN"
    log.write_bytes(b"fixture")
    monkeypatch.setattr(flight, "read_flights", lambda path: flights())
    output = tmp_path / "out"
    args = ["from-log", str(log), "--camera", "standard", "--output", str(output)]
    assert main([*args, "--list"]) == 0 and not output.exists()
    assert "3 个位姿" in capsys.readouterr().out
    assert main([*args, "--all"]) == 0
    with pytest.raises(FileExistsError):
        main([*args, "--all"])
    assert log.read_bytes() == b"fixture"
    a = Recording(output / "flight-01")
    b = Recording(output / "flight-02")
    assert a.manifest["flight"]["sha256"] == sha256(log)
    assert "from-log" in a.manifest["reproduce"] and "--flight 2" in b.manifest["reproduce"]
    assert a.pose_stream == "ekf" and not ({"truth", "raw", "reference"} & a.streams.keys())
    assert [r["t"] for r in a.streams["frames"]] == [.005, .105]
    assert a.streams["drops"][0]["reason"] == "camera_below_ground"
    assert series(a)["flight_speed"] == [(.005, .5), (.105, .5), (.205, .5)]
    first = next(inputs(a))
    assert first.clock == "fcu_log" and first.stamp_ns == 1005000000 and first.rectified
    assert first.raw is first.extnav is None and first.ekf["pose"] == a.streams["ekf"][0]["pose"]
    assert first.reason == "no_synchronized_odometry"
    with (a.path / "track.csv").open() as stream:
        track = list(csv.DictReader(stream))
    assert len(track) == 3 and float(track[-1]["z_m"]) == -.1
    metrics = json.loads((a.path / "metrics.json").read_text())
    assert metrics["errors"]["ekf"]["xy_m"] is None and "waypoints" not in metrics
    assert "缺少 ARM 结束" in b.streams["events"][-1]["detail"]
