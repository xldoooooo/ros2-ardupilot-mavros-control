"""Synthetic Win64 QPC traces. No display, GPU, farm assets or UE process required."""

import csv
import json
from copy import deepcopy
from itertools import product

import pytest

from visual_simulation.ue.raster_metrics import (
    _intervals, _lifecycle, _stalls, _timeline, analyze, compare, report, rolling,
)

QPC = 4_642_500_000_000


def test_main_chain_and_unique_screen_times():
    rows = [
        dict(ProcessID=pid, SwapChainAddress=chain, QPCTime=QPC+t, Dropped=drop, msUntilDisplayed=wait,
             PresentMode="Flip", SyncInterval="0") for pid, chain, t, drop, wait in [
            (1, "a", -10, "0", "11"), (1, "a", 80, "0", "9"),
            (2, "a", 5, "0", "3"), (1, "b", 6, "0", "4"),
            (1, "a", 70, "0", "10"), (1, "a", 10, "0", "20"),
            (1, "a", 15, "0", "15"), (1, "a", 20, "1", "10"),
            (1, "a", 25, "0", "NA"), (1, "a", 30, "0", "0"), (1, "a", 35, "NA", "3"),
        ]
    ]
    issues = []
    win, shown = _timeline(rows, {"pid": 1, "qpc_hz": 1000}, (QPC, QPC+70), issues)
    assert win["chain_counts"] == {"a": 7, "b": 1}
    assert win["swap_chain"] == "a"
    assert win["present"]["frames"] == 7
    assert win["display"]["frames"] == 2
    assert win["display"]["effective_hz"] == 20
    assert sorted(shown) == [QPC+30, QPC+80]  # Last screen update can follow the segment's end.
    assert win["duplicate_display_times"] == win["dropped"] == 1
    assert win["unconfirmed"] == 3
    assert issues == ["unconfirmed_displays"]


def test_rolling_excludes_the_right_endpoint_and_includes_empty_windows():
    assert rolling([QPC, QPC+999, QPC+1000], QPC, QPC+999, 1000) == ([], 0)
    assert rolling([QPC, QPC+999, QPC+1000], QPC, QPC+1000, 1000) == ([2], .1)
    assert rolling(range(0, 2901, 20), 0, 2899, 1000)[1] == 1.9
    assert rolling(range(0, 2901, 20), 0, 2900, 1000)[1] == 2
    assert rolling(range(0, 3000, 20), 0, 3000, 1100)[1] == 0  # Exactly 55 is not a dip.
    assert rolling([0, 6000], 0, 6000, 1000) == ([1] + [0]*50, 5.1)


def test_budget_and_stall_boundaries_in_integer_ticks():
    ticks = [QPC, QPC+166700, QPC+333401, QPC+533401]
    cadence = _intervals(ticks, 10_000_000)
    assert cadence["over_budget_pct"] == pytest.approx(200/3)
    assert cadence["interval_ms"]["max"] == 20
    events = {QPC+n: QPC+n-5 for n in (0, 333300, 666601, 1166601, 1666602)}
    poses = [dict(qpc=QPC+600000, source_s=45, phase="turn"), dict(qpc=QPC+666600, phase="end")]
    stalls = list(_stalls(events, poses, QPC, 10_000_000))
    assert [s["interval_ms"] for s in stalls] == [33.3301, 50, 50.0001]
    assert stalls[0]["phase"] == "turn" and stalls[0]["source_s"] == 45
    assert stalls[1]["phase"] == "end"


def _write(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as dst:
        out = csv.DictWriter(dst, fieldnames=list(rows[0]))
        out.writeheader()
        out.writerows(rows)


def _capture(folder, *, desktop=True):
    # Synthetic 100 Hz main chain, 90 Hz replay, 1 kHz QPC. Warmup/drain are never scored.
    folder.mkdir()
    if desktop:
        (folder / "gpu.json").write_text(json.dumps(dict(
            pid=9, session=1, qpc_hz=1000, present_requested=True, present_rc=0)))
    (folder / "context.json").write_text(json.dumps(dict(
        driver_frame_generation="off", driver_limit="off", refresh_hz=160)))
    (folder / "process-events.csv").write_text(f"qpc,event\n{QPC-200},game_foreground\n")
    poses, presents, events, cvars, views = [], [], [], [], []
    for start, name in ((QPC, "cold"), (QPC+65000, "hot")):
        for t in range(-10, 64011, 10):
            qpc = start + t
            stage = "warmup" if t < 0 else "run" if t <= 64000 else "drain"
            index = t * 90 // 1000
            poses.append(dict(
                qpc=qpc, qpc_hz=1000, stage=stage, scene="fuyang", route="free", lights="default",
                elapsed_s=t/1000, route_s=t/1000, source_s=287+index/90, frame=index,
                ordinal=t//10 + (6401 if name == "hot" else 0),
                phase=("left_fruit", "right_leaves", "turn_back", "long_view")[min(3, t//5000)],
                body_aisle="A01",
                active=12, eye_x_cm=t, eye_y_cm=0, eye_z_cm=140, pitch_deg=0, yaw_deg=0,
                roll_deg=0, exposure_ev=-6.72, hfov_deg=78, mode="raster", rhi_rt=0,
                session="recording", seed=802, airframe="04", width=1920, height=1080, quality=2,
                scale=100, cap=0, offscreen=int(not desktop), capture_fps=0, **{"pass": name}))
            presents.append(dict(
                ProcessID=9, SwapChainAddress="0xa", QPCTime=qpc, Dropped=0, msUntilDisplayed=5,
                msBetweenDisplayChange=10, SyncInterval=0, PresentMode="Hardware: Independent Flip"))
            if t % 250 == 0:
                events.append(dict(qpc=qpc, event="frame", scale=100, aa=4, vsync=0, max_fps=0,
                                   dynamic_res=0, quality=2, usage_mib=4096, budget_mib=16000))
                views.append(dict(qpc=qpc, width=1920, height=1080))
                cvars.append(dict(qpc=qpc, hwrt=0, megalights=0, raster=1, rt_active=0, no_ray_tracing=1,
                                  plants_per_m=5, vigor=.5, light_count=65,
                                  light_min=.4, light_max=1, light_level=.953846))
    for path, rows in (("benchmark", poses), ("present", presents), ("explore-events", events),
                       ("explore-cvars", cvars), ("explore-views", views)):
        if desktop or path != "present":
            _write(folder / (path + ".csv"), rows)
    return folder


def test_two_pass_route_and_coverage(tmp_path):
    folder = _capture(tmp_path / "run")
    before = (folder / "present.csv").read_bytes()
    out = tmp_path / "results"
    study = report([folder], out)
    cold, hot = study["segments"]
    assert study["native_1080p"] == "unverified"  # One run cannot pass the full matrix.
    assert cold["pass"] == "cold" and hot["pass"] == "hot"
    assert cold["seconds"] == hot["seconds"] == 64
    assert cold["status"] == hot["status"] == "pass"
    assert cold["timing_thresholds_met"] is True
    assert cold["source_states"] == 5761
    assert cold["playback"]["same_source_pairs"] == cold["playback"]["moving_camera_on_same_source"] == 640
    assert cold["window"]["display"]["effective_hz"] == 100
    assert cold["window"]["display"]["frames"] == 6401
    assert hot["window"]["present_span_pct"] == 100
    assert hot["rolling_min_fps"] == 100
    assert hot["longest_under_55_s"] == hot["over_33_count"] == 0
    assert json.loads((out / "summary.json").read_text(encoding="utf-8")) == study
    assert len((out / "windows.csv").read_text(encoding="utf-8-sig").splitlines()) == 2*631+1
    assert len((out / "segments.csv").read_text(encoding="utf-8-sig").splitlines()) == 3
    assert not (out / "stalls.csv").exists()
    assert (folder / "present.csv").read_bytes() == before
    with pytest.raises(ValueError):
        report([folder, folder])
    with pytest.raises(FileExistsError):
        report([folder], out)


def test_previous_inspection_levels_do_not_count_as_default(tmp_path):
    folder = _capture(tmp_path / "run")
    path = folder / "explore-cvars.csv"
    with path.open(encoding="utf-8-sig", newline="") as src:
        rows = list(csv.DictReader(src))
    for row in rows:
        row.update(light_min=.41, light_max=.79, light_level=.586154)
    _write(path, rows)
    for segment in report([folder])["segments"]:
        assert segment["status"] == "unverified"
        assert "light_levels" in segment["issues"]


def test_incomplete_foreground_etw_and_driver_evidence(tmp_path):
    folder = _capture(tmp_path / "run")
    (folder / "process-events.csv").write_text(
        f"qpc,event\n{QPC-1},game_foreground\n{QPC+200},game_background\n{QPC+300},game_foreground\n")
    (folder / "context.json").write_text('{"refresh_hz": 60, "driver_limit": "on"}')
    (folder / "window.json").write_text('{"session": 0, "pid": 1}')
    (folder / "present.csv").write_text("ProcessID,CPUStartQPC\n9,15\n")
    a, b = report([folder], driver_limit="off")["segments"]
    assert a["status"] == b["status"] == "unverified"
    assert "foreground_interrupted" in a["issues"] and "foreground_interrupted" not in b["issues"]
    assert {"conflict_driver_limit", "driver_frame_generation", "mismatch_window.json",
            "refresh_unknown_or_limited"}.issubset(b["issues"])
    assert any("invalid_present_csv" in msg for msg in a["issues"])
    assert a["window"] == {} and a["rolling_min_fps"] is None
    assert a["timing_thresholds_met"] is None


def test_isolated_drop_never_hidden_by_average(tmp_path):
    folder = _capture(tmp_path / "run")
    with (folder / "present.csv").open(encoding="utf-8-sig", newline="") as src:
        rows = list(csv.DictReader(src))
    for r in rows:
        t = int(r["QPCTime"]) - QPC
        if 15000 <= t < 15050:
            r["Dropped"] = "1"
        elif t == 15050:
            r["msBetweenDisplayChange"] = "60"
    _write(folder / "present.csv", rows)
    a, b = report([folder], tmp_path / "result")["segments"]
    assert a["window"]["display"]["effective_hz"] > 99
    assert a["window"]["dropped"] == 5
    assert a["status"] == "failed" and a["failures"] == ["display_over_50"]
    assert a["timing_thresholds_met"] is False
    assert b["status"] == "pass"
    with (tmp_path / "result/stalls.csv").open(encoding="utf-8-sig") as src:
        stall, = csv.DictReader(src)
    assert stall["phase"] == "long_view" and stall["pass"] == "cold"
    assert float(stall["interval_ms"]) == 60 and int(stall["ordinal"]) == 1505


def test_profile_alignment_omits_metadata_and_preserves_missing_samples(tmp_path):
    folder = _capture(tmp_path / "run", desktop=False)
    path = folder / "passes.csv"
    columns = "FrameTime,GPU/MegaLights,GPUTime,FarmOrdinal\n"
    path.write_text(columns + "100,90,98,0\n10,0,9,1\n20,8,14,3\n12,1,11,6402\n"
                    + columns + "[HasHeaderRowAtEnd],1\n")
    out = tmp_path / "result"
    a, b = report([folder], out)["segments"]
    assert a["status"] == b["status"] == "unverified"
    assert {"no_main_chain", "no_desktop_session", "offscreen_or_capture"}.issubset(a["issues"])
    assert a["profile_frames"] == 2 and b["profile_frames"] == 1
    assert a["profile"]["GPUTime"]["median"] == 11.5
    assert a["profile"]["GPU/MegaLights"]["median"] == 4
    assert b["profile"]["GPUTime"]["median"] == 11
    with (out / "profile-timeline.csv").open(encoding="utf-8-sig") as src:
        assert [(r["pass"], r["ordinal"]) for r in csv.DictReader(src)] == [
            ("cold", "0"), ("cold", "2"), ("hot", "6401")]
    path.write_text(columns + "10,0,9,1\n12,0,11,1\n")
    with pytest.raises(ValueError, match="FarmOrdinal"):
        analyze(folder)


def test_lifecycle_never_borrows_previous_scene_load_or_future_markers():
    process = [dict(event=k, qpc=t) for k, t in (("launch", 0), ("process_exit", 200), ("release", 205))]
    events = [dict(event=k, qpc=t, usage_mib=t*10) for k, t in (
        ("app_open", 10), ("start", 12), ("index_begin", 13), ("index_end", 17),
        ("control_ready", 30), ("start", 60), ("control_ready", 75),
        ("start", 110), ("control_ready", 130), ("quit", 190))]
    load = _lifecycle(process, events, 80, 1000)
    assert load == {"launch_to_app_open_s": .01, "start_to_control_ready_s": .015, "control_ready_mib": 750,
                    "quit_to_process_exit_s": .01, "process_exit_to_release_s": .005}


def test_no_display_and_manual_diagnostic_never_pass(tmp_path):
    (tmp_path / "gpu.json").write_text('{"pid": 1, "session": 0, "qpc_hz": 1000}')
    with pytest.raises(ValueError):
        analyze(tmp_path)
    with pytest.raises(ValueError):
        analyze(tmp_path, qpc=[1, 1])
    s, = report([tmp_path], qpc=[QPC, QPC+60_000])["segments"]
    assert s["status"] == "unverified"
    assert {"no_benchmark_route", "no_desktop_session", "no_main_chain"}.issubset(s["issues"])
    assert s["longest_under_55_s"] is None


def test_matrix_rejects_reordered_or_short_groups_and_same_operation_hitches(tmp_path):
    cold, hot = analyze(_capture(tmp_path / "run"))
    rows = []
    for scene, route, lights in product(("fuyang", "jiande"), ("free", "follow"), ("full", "default")):
        for i, mode in enumerate(("hardware", "raster", "raster", "hardware")):
            for sample in (cold, hot):
                rows.append(dict(deepcopy(sample), scene=scene, route=route, lights=lights, mode=mode,
                                 start_qpc=sample["start_qpc"]+i*140000, end_qpc=sample["end_qpc"]+i*140000,
                                 run=f"{scene}-{route}-{lights}-{i}"))
    rows[1]["window"]["display"]["effective_hz"] = 20
    rows[7]["window"]["display"]["effective_hz"] = 30
    grouped = compare(rows)
    assert grouped["native_1080p"] == "pass"
    assert grouped["groups"][0]["hot"]["display_effective_hz"] == {
        "hardware": 25, "raster": 100, "delta": 75, "delta_pct": 300, "hardware_range": 10, "raster_range": 0}
    extras = [dict(deepcopy(rows[2]), **change) for change in
              ({"spot": "1"}, {"offscreen": "1"}, {"route_end_s": 8})]
    assert compare(rows + extras)["native_1080p"] == "pass"
    assert compare(rows[:2] + rows[4:6] + rows[2:4] + rows[6:])["native_1080p"] == "unverified"
    assert compare(rows[2:4] + rows[:2] + rows[4:])["native_1080p"] == "unverified"
    assert compare(rows[1:])["native_1080p"] == "unverified"
    rows[2]["stalls"].append(dict(phase="turn", route_s=15, repeat=False))
    rows[2]["stalls"].append(dict(phase="turn", route_s=15.01, repeat=False))
    rows[3]["stalls"].append(dict(phase="other", route_s=15, repeat=False))
    rows[5]["stalls"].append(dict(phase="turn", route_s=16, repeat=False))
    assert compare(rows)["native_1080p"] == "pass"
    rows[4]["stalls"].append(dict(phase="turn", route_s=15.25, repeat=False))
    study = compare(rows)
    assert study["native_1080p"] == "failed"
    assert study["groups"][0]["raster_cold_stall"]
    assert rows[2]["repeat_count"] == 2 and rows[4]["repeat_count"] == 1
    assert rows[3]["repeat_count"] == rows[5]["repeat_count"] == 0
