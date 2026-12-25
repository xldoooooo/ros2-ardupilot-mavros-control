"""Check WDDM and PresentMon alignment without a GPU or a remote computer."""

import csv
import json
from importlib.util import find_spec

import pytest

from visual_simulation.ue.gpu import _desktop, _seconds, analyze


def test_qpc_selects_renderer_and_keeps_shortfalls(tmp_path):
    (tmp_path / "gpu.json").write_text(json.dumps({
        "pid": 12, "session": 1, "qpc_hz": 1000, "present_requested": True, "present_rc": 0,
        "adapters": {"card_a": "Integrated", "card_b": "Discrete"},
    }), encoding="utf-8-sig")
    (tmp_path / "frames.csv").write_text("frame,qpc\n0,1000\n1,1100\n2,1200\n3,1300\n4,1400\n")
    (tmp_path / "gpu.csv").write_text(
        "start_qpc,end_qpc,elapsed_100ns,adapter,engine,kind,ue_100ns,total_100ns,"
        "ue_dedicated,ue_local,dedicated,shared\n"
        # The first and last intervals straddle the source window. Ignore both.
        "900,1100,2000000,card_a,0,3D,2000000,2000000,0,0,0,0\n"
        "1100,1200,1000000,card_a,0,3D,10000,1000000,0,0,0,0\n"
        "1100,1200,1000000,card_b,0,3D,500000,700000,1048576,0,2097152,0\n"
        "1100,1200,1000000,card_b,1,Compute 0,200000,800000,1048576,0,2097152,0\n"
        "1200,1400,2000000,card_b,0,3D,2000000,2000000,1048576,0,2097152,0\n"
        "1400,1500,1000000,card_b,0,3D,0,0,0,0,0,0\n", encoding="utf-8-sig")
    (tmp_path / "present.csv").write_text(
        "ProcessID,SwapChainAddress,QPCTime,Dropped,msUntilDisplayed,PresentMode,SyncInterval\n"
        "12,0x1,990,0,15,Composed,0\n"
        "12,0x2,1001,1,0,Composed,0\n"
        "12,0x1,1100,0,12,Composed,0\n"
        "12,0x1,1200,1,0,Composed,0\n"
        "15,0x1,1210,0,15,Composed,0\n"
        "12,0x1,1300,0,25,Composed,0\n")
    report = analyze(tmp_path)
    if find_spec("matplotlib"):
        assert report["warnings"] == [] and (tmp_path / "gpu.svg").is_file()
    else:
        assert "matplotlib" in report["warnings"][0]
    assert report["name"] == "Discrete" and report["samples"] == 2
    assert report["covered_s"] == pytest.approx(0.3)
    assert report["one_second"]["samples"] == 0
    assert report["one_second"]["partial"][0]["duration_s"] == pytest.approx(0.3)
    assert report["one_second"]["uncovered_head_s"] == pytest.approx(0.1)
    assert report["ue_3d_pct"]["mean"] == pytest.approx(250 / 3)
    assert report["ue_3d_pct"]["min"] == 50
    assert report["ue_dedicated_mib"]["max"] == 1
    assert report["dedicated_mib"]["max"] == 2
    assert report["engines"]["1"]["samples"] == 1
    assert report["sustained"]["adapter_engine"] == "0"
    with (tmp_path / "gpu-timeline.csv").open() as stream:
        first, last = csv.DictReader(stream)
    assert float(first["adapter_busy_pct"]) == 80
    assert float(first["adapter_3d_pct"]) == 70
    assert (first["frame_first"], last["frame_first"], last["frame_last"]) == ("2", "3", "4")
    window = report["window"]
    assert window["present"]["frames"] == 3 and window["dropped"] == 1
    assert window["display"]["frames"] == 2
    assert window["display"]["interval_ms"]["median"] == pytest.approx(213)


def test_desktop_does_not_treat_an_idle_gap_as_a_late_frame():
    rows = [{"Application": "dwm.exe", "QPCTime": qpc, "Dropped": dropped, "msUntilDisplayed": delay,
             "msUntilRenderComplete": "0.6"} for qpc, dropped, delay in
            [(9, "0", "120"), (100, "0", "5"), (200, "1", "0"), (500, "0", "7"), (510, "0", "NA")]]
    result = _desktop(rows, [100, 510], 1000)
    assert result["presents"] == 4 and result["dropped"] == result["unconfirmed"] == 1
    assert result["until_displayed_ms"]["max"] == 7
    assert result["display_interval_ms"]["max"] == 402


def test_one_second_weights_boundaries_and_does_not_fill_holes():
    """A long interval contributes exactly its overlap, even above 100%."""
    origin = 3_795_749_043_574
    points = [
        {"start_qpc": origin + start, "end_qpc": origin + end, "ue_3d_pct": pct}
        for start, end, pct in ((100, 1250, 107), (1250, 2000, 95), (2000, 2200, 0), (2400, 2900, 90))
    ]
    bins = _seconds(points, origin, 1000)
    assert [b["second"] for b in bins] == [0, 1, 2, 2]
    assert [b["complete"] for b in bins] == [False, True, False, False]
    assert [b["duration_s"] for b in bins] == pytest.approx([0.9, 1, 0.2, 0.5])
    assert [b["ue_3d_pct"] for b in bins] == pytest.approx([107, 98, 0, 90])
    assert sum(b["duration_s"] * b["ue_3d_pct"] for b in bins) == pytest.approx(
        sum((p["end_qpc"] - p["start_qpc"]) * p["ue_3d_pct"] for p in points) / 1000
    )


def test_sustained_engine_uses_accumulated_timer_not_mean_of_maxima(tmp_path):
    """Alternating bursts and a sparse Copy spike must not inflate the fixed-engine ratio."""
    (tmp_path / "gpu.json").write_text(json.dumps({
        "pid": 12, "session": 0, "qpc_hz": 1000, "present_requested": False, "adapters": {"A": "GPU"},
    }))
    (tmp_path / "frames.csv").write_text("frame,qpc\n0,1000\n1,2000\n2,3000\n")
    (tmp_path / "options.txt").write_text("-Shots=first+second\n")
    (tmp_path / "gpu.csv").write_text(
        "start_qpc,end_qpc,elapsed_100ns,adapter,engine,kind,ue_100ns,total_100ns,"
        "ue_dedicated,ue_local,dedicated,shared\n"
        "1000,2500,15100000,A,0,3D,0,15100000,0,0,0,0\n"
        "2500,3000,4900000,A,0,3D,7350000,7350000,0,0,0,0\n"
        "1000,2500,15100000,A,2,Compute 0,15100000,15100000,0,0,0,0\n"
        "2500,3000,4900000,A,2,Compute 0,0,0,0,0,0,0\n"
        "2500,3000,4900000,A,3,Copy,0,98000000,0,0,0,0\n")
    report = analyze(tmp_path)
    assert report["sustained"] == {
        "ue_engine": "2", "ue_pct": 75.5, "adapter_engine": "0", "adapter_pct": 112.25,
    }
    assert report["engines"]["0"]["adapter_s"] == 2.245
    assert report["engines"]["0"]["one_second"]["adapter_pct"]["mean"] == pytest.approx(112.25)
    assert report["engines"]["3"]["adapter_max_pct"] == 2000
    assert report["engines"]["3"]["adapter_over_100"] == 1
    assert report["adapter_busy_pct"]["mean"] == pytest.approx(565.5)
    assert report["ue_3d_pct"]["mean"] == pytest.approx(36.75)
    assert any("整段" in issue for issue in report["warnings"])
    assert any("截图" in issue for issue in report["warnings"])
    with (tmp_path / "gpu-engine-seconds.csv").open() as stream:
        first, second, *_ = csv.DictReader(stream)
    assert first["kind"] == "3D" and second["second"] == "1"
    assert float(second["ue_pct"]) == pytest.approx(100 * 735 / (1510 / 3 + 490))


def test_present_only_counts_confirmed_and_distinct_screen_times(tmp_path):
    (tmp_path / "gpu.json").write_text(json.dumps({
        "pid": 12, "session": 1, "qpc_hz": 10000000, "present_requested": True, "present_rc": 0,
    }))
    (tmp_path / "frames.csv").write_text("frame,qpc\n0,10000000\n1,11000000\n")
    trace = tmp_path / "present.csv"
    trace.write_text(
        "ProcessID,SwapChainAddress,QPCTime,Dropped,msUntilDisplayed,msBetweenDisplayChange,PresentMode,SyncInterval\n"
        "12,0x1,10100000,0,20.0001,40,Composed,0\n"
        "12,0x1,10400000,0,6.6668,16.6667,Composed,0\n"
        "12,0x1,10200000,1,12,0,Composed,0\n"
        "12,0x1,10300000,0,0,0,Composed,0\n"
        "12,0x1,10450000,0,1.6668,0,Composed,0\n"
        "12,0x1,10500000,NA,20,0,Composed,0\n")
    report = analyze(tmp_path)
    window = report["window"]
    assert window["present"]["frames"] == 6 and window["dropped"] == 1
    assert window["duplicate_display_times"] == 1 and window["unconfirmed"] == 2
    assert window["display"]["frames"] == 2
    assert window["display"]["interval_ms"]["median"] == pytest.approx(16.6667)
    assert window["display_interval_error_ms"]["max"] == pytest.approx(0)
    assert "显示时间缺失或重复" in report["warnings"][-1]
    trace.write_text("ProcessID,CPUStartQPC\n12,10100000\n")
    report = analyze(tmp_path)
    assert report["window"] is None and report["source"]["frames"] == 2
    assert any("--v1_metrics" in warning for warning in report["warnings"])


def test_missing_counters_and_headless_present_are_not_passes(tmp_path):
    (tmp_path / "gpu.json").write_text(json.dumps({
        "pid": 12, "session": 0, "qpc_hz": 1000, "present_requested": True,
        "counter_error": "No GPU Engine", "present_error": "No PresentMon",
    }))
    (tmp_path / "frames.csv").write_text("frame,qpc\n0,1000\n1,1100\n")
    report = analyze(tmp_path)
    assert report["window"] is None and "ue_3d_pct" not in report
    assert report["warnings"][:2] == ["No GPU Engine", "No PresentMon"]
    assert "会话 0" in report["warnings"][-1]
