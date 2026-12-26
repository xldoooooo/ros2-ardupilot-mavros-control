"""Per-pass line evidence must not borrow an entrance, another leg or a previous ticket."""

import json

import pytest

from visual_simulation.coverage import _join_line, _timeline


def _score(tmp_path, mode):
    points = [
        {"index": i, "x": x, "kind": kind, "aisle_id": "A", "level": 2}
        for i, (kind, x) in enumerate((("enter", 0), ("checkpoint", 2), ("checkpoint", 9), ("exit", 11)), 1)
    ]
    if mode == "same_point":
        points[2]["x"] = points[1]["x"]
    if mode.startswith("multi_"):
        points[-1]["kind"] = "checkpoint"
    legs = [
        {"start": i - 1, "end": i, "kind": p["kind"], "length_m": 1, "line_ids": ["mark"]}
        for i, p in enumerate(points[1:], 2)
    ]
    if mode == "unmarked":
        legs[1]["line_ids"] = []
    plan = {"waypoints": points, "legs": legs}
    lanes = [{"aisle_id": "A", "passes": [{"start_t": 0.3, "end_t": 2.7, "direction": 1}]}]
    rows, stamps = [], {}
    for t, i in enumerate((2, 3, 4, None)):
        rows.append(
            {
                "stream": "events",
                "t": t,
                "sequence": 9,
                "command": "waypoints",
                "final": not i,
                "stage": "leg" if i else "command",
                "waypoint": (i or 4) - 1,
            }
        )
    # Same session and route, different ticket. It must not create a second interval.
    rows.append(dict(rows[1], sequence=8, t=1.1))
    for i, t in ((2, 0.4), (3, 1.25), (4, 2.2)):
        ns = round(t * 1e9)
        stamps[ns] = {"source_t": t, "down_seq": i}
        identity = {"task": 7, "segment": i, "session": "S", "revision": 2}
        reply = dict(identity, stamp_ns=ns, geometry={"point": [1, 2]})
        img = {
            "stream": "line_image",
            "t": t,
            "stamp_ns": ns,
            "sent": True,
            "ready_ns": ns + 20_000_000,
            "reply": reply,
            "metrics": {"segments": [[1, 2, 3, 4]]},
        }
        tick = dict(
            stream="line",
            t=t + 0.05,
            time_ns=ns + 50_000_000,
            event="observed",
            frame_ns=ns,
            stamp_ns=ns,
            raw_point=[1, 2],
            age_s=0.05,
            error_m=0.0,
            heading_rad=0.0,
            **identity,
        )
        if mode == "multi_unknown" and i == 4:
            continue
        if mode.startswith("multi_") and (i == 3 or (i == 4 and mode == "multi_zero")):
            tick["event"] = "straight"
        if i == 3:
            if mode == "no_frames":
                continue
            if mode == "no_geometry":
                reply.pop("geometry")
                tick["event"] = "straight"
            elif mode == "fallback":
                tick["event"] = "extension"
            elif mode in {"segment", "task", "session", "revision"}:
                reply[mode] = 1
            elif mode == "wrong_point":
                tick["raw_point"] = [1, 3]
            elif mode == "late":
                tick["event"] = "straight"
                img["ready_ns"] = ns + 60_000_000
            elif mode == "cross_time":
                tick.update(t=2.01, time_ns=2_010_000_000)
            elif mode == "lost_log":
                tick.update(event="straight", log_dropped=1)
            elif mode == "old_image":
                rows.extend(({"stream": "line_image", "t": t}, tick))
                continue
            elif mode == "legacy":
                rows.append(tick)
                continue
        rows.extend((img, tick))
    (tmp_path / "timeline.jsonl").write_text("".join(json.dumps(r) + "\n" for r in rows))
    _, _, line, evidence = _timeline(tmp_path)
    revisions = {"A": ("S", 2)}
    verified = _join_line(plan, line, stamps.copy(), revisions, [])
    return evidence.during(0.0, 3.0, 9).score(plan, lanes, stamps, verified, revisions)


@pytest.mark.parametrize("mode, valid", [("no_geometry", 0), ("fallback", 1)])
def test_edge_recoveries_cannot_hide_zero_adoption(tmp_path, mode, valid):
    report = _score(tmp_path, mode)
    entry, middle, exit_ = report["segments"]
    assert entry["adopted"] == exit_["adopted"] == 1
    assert middle["inputs"] == middle["detections"] == middle["opportunities"] == 1
    assert middle["valid"] == valid and middle["adopted"] == 0
    assert report["zero_adoption"][0]["segments"] == [3]
    assert report["each_section_has_adoption"] is False


def test_current_task_and_verified_source_are_counted_once(tmp_path):
    report = _score(tmp_path, "ok")
    assert report["each_section_has_adoption"] is True
    assert report["segments"][1]["adopted"] == 1


@pytest.mark.parametrize("mode, expected", [("multi_unknown", None), ("multi_zero", False), ("multi_ok", True)])
def test_multiple_checkpoints_require_evidence_to_conclude_zero(tmp_path, mode, expected):
    report = _score(tmp_path, mode)
    assert report["sections"][0]["segments"] == [3, 4]
    assert report["each_section_has_adoption"] is expected


@pytest.mark.parametrize(
    "mode",
    [
        "segment",
        "task",
        "session",
        "revision",
        "wrong_point",
        "cross_time",
        "legacy",
        "unmarked",
        "same_point",
        "no_frames",
        "late",
        "lost_log",
        "old_image",
    ],
)
def test_ambiguous_or_unavailable_evidence_remains_unknown(tmp_path, mode):
    report = _score(tmp_path, mode)
    assert report["each_section_has_adoption"] is None and not report["zero_adoption"]
    if mode == "segment":
        assert report["segments"][1]["cross_segment"] == 1
