"""Offline inspection review using tiny, synthetic receipt fixtures.

There is no vehicle, renderer or video encoder in these tests. The video byte
fixture exercises the archive digest, not decoding or physical coverage.
"""

import json
import shutil
import subprocess
import tarfile
from pathlib import Path
from threading import Event

import cv2
import numpy as np
import pytest

from visual_simulation import inspection_review as review
from visual_simulation.camera_rig import cameras, editable_rig, load_rig
from visual_simulation.inspection_review import evidence
from visual_simulation.inspection_review.evidence import Exposure, group_exposures
from visual_simulation.recording import sha256, write_json


def lines(file, rows):
    file.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")


@pytest.fixture
def demo(tmp_path):
    """Two exposures, one pair of stills, three independent image channels."""
    root = tmp_path / "富阳 复核"
    media = root / "media"
    media.mkdir(parents=True)
    rig = editable_rig("04")
    for item in rig["instances"]:
        item["output_size"] = [96, 60] if item["role"] == "navigation" else [96, 54]
    rig = load_rig(rig)
    write_json(root / "camera_rig.json", rig)
    ids = {"gimbal_left": 1, "gimbal_right": 2}
    lane = {"aisle_id": "A1", "center_y_m": 0, "start_x_m": 1, "end_x_m": 3, "width_m": 1}
    point = {
        "index": 4,
        "aisle_id": "A1",
        "level": 2,
        "photo_no": "A1-B1",
        "x": 2,
        "y": 0,
        "z": 1,
        "target_ids": ids,
    }
    targets = [{"id": 1, "face": "north"}, {"id": 2, "face": "south"}]
    cells = [
        {
            "cell_id": "A1-N",
            "face": "north",
            "aisle_id": "A1",
            "rack_id": "R1",
            "level": 2,
            "start_x_m": 1,
            "end_x_m": 3,
        }
    ]
    plan = {
        "plan_hash": "frozen",
        "aisles": [lane],
        "cells": cells,
        "transitions": [],
        "planned_length_m": 2,
        "checkpoints": [point],
        "targets": targets,
    }
    scene = {"inspection_plan": plan, "world": {"layout": {"farm": "fuyang", "layout_id": "A"}}}
    coverage = {
        "passed": True,
        "plan_hash": "frozen",
        "aisles": [{**lane, "complete": True}],
        "checkpoints": [{"index": 4, "valid": True}],
        "cells": [{**cells[0], "complete": True}],
    }
    write_json(root / "coverage.json", coverage)
    meta = {"command_id": "virtual", "rig_hash": rig["rig_hash"], "plan_hash": "frozen"}
    event = {
        **meta,
        "mission_sequence": 3,
        "waypoint_index": 4,
        "point_no": 4,
        "target_ids": ids,
        "photo_no": "A1-B1",
        "exposure_ns": 0,
        "event_id": "virtual:1",
        "images": {},
    }
    inventory, original, capture = {}, [], {}
    for offset, (name, lens) in enumerate(cameras(rig).items()):
        target = media / "cameras" / name
        target.mkdir(parents=True)
        frames = root / ("frames" if name == "down" else f"rig_frames/{name}")
        frames.mkdir(parents=True)
        width, height = lens["width"], lens["height"]
        indexed = []
        for seq in range(2):
            image = frames / f"{seq + 1:07d}.jpeg"
            pixels = np.full((height, width, 3), 30 + 30 * offset + seq, dtype=np.uint8)
            assert cv2.imwrite(str(image), pixels)
            row = {
                "seq": seq,
                "frame": seq + 10,
                "camera_id": name,
                "session_id": "s01",
                "exposure_ns": 33333333 * seq,
                "arrival_ns": 200000000 + seq * 33000000,
                "width": width,
                "height": height,
                "t": 2 + seq / 30,
                "status": "ok",
                "rig_hash": rig["rig_hash"],
                "path": str(image.relative_to(root)),
                "sha256": sha256(image),
                "jpeg_bytes": image.stat().st_size,
                "latency_s": 0.007,
                "queued": seq,
                "pts_ms": 33 * seq,
            }
            original.append(row)
            indexed.append(row)
            if seq == 0:
                still = target / "original.jpeg"
                still.write_bytes(image.read_bytes())
                event["images"][name] = {**row, "original_path": str(still.relative_to(media))}
        video, index = target / "video.mp4", target / "frames.jsonl"
        video.write_bytes(b"index-only fixture")
        lines(index, indexed)
        inventory[name] = {
            "expected": 2,
            "received": 2,
            "written": 2,
            "decoded": 2,
            "video_path": str(video.relative_to(media)),
            "video_sha256": sha256(video),
            "frames_path": str(index.relative_to(media)),
            "required": True,
        }
        capture[name] = {"expected": 2, "delivered": 2, "decoded": 2}
    lines(media / "events.jsonl", [event])
    lines(root / "exposures.jsonl", original)
    lines(
        root / "timeline.jsonl",
        [{"stream": "truth", "t": t, "pose": [t, 0, 1, 0, 0, 0]} for t in (1, 2, 3)]
        + [{"stream": "control", "t": t, "dt_s": dt} for t, dt in [(1, 0.01), (2, 0.02)]],
    )
    inspection = {
        **meta,
        "ticket": 3,
        "terminal": "08",
        "photos": 1,
        "landed": True,
        "photos_by_camera": {"gimbal_left": 1, "gimbal_right": 1},
        "per_camera": inventory,
    }
    manifest = {
        "mode": "sitl",
        "status": "complete",
        "finished_ns": 10,
        "started_ns": 1,
        "inspection": inspection,
        "scene": scene,
        "experiment": {},
        "rig_hash": rig["rig_hash"],
        "rig_pipeline": {"session_id": "s01"},
        "rig_capture": {"cameras": capture},
    }
    write_json(root / "manifest.json", manifest)
    write_json(root / "metrics.json", {"clearance": {"clearance_m": 0.03, "collision": False, "t": 2}})
    return root


def generate(root, verify=False):
    page = review.generate([root], root.parent / "review", verify_images=verify)
    return json.loads((page.parent / "run-0" / "summary.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("changed", [False, True])
def test_combined_review_publishes_only_a_stable_record(demo, monkeypatch, changed):
    from visual_simulation.inspection_review import __main__ as cli
    from visual_simulation.review_inputs import current
    from visual_simulation.ue import record

    manifest = demo / "manifest.json"
    write_json(manifest, dict(json.loads(manifest.read_text()), schema=1))
    target = demo.parent / "combined"

    def replay(source, output, *, originals):
        data = current(source)
        assert data is not None and data.metrics is not None and originals is None
        assert data.indexes[source / "exposures.jsonl"]
        output.mkdir()
        if changed:
            with manifest.open("ab") as stream:
                stream.write(b" ")

    monkeypatch.setattr(record, "export", replay)
    monkeypatch.setattr("sys.argv", ["review", str(demo), "--output", str(target), "--with-replay"])
    if changed:
        with pytest.raises(SystemExit):
            cli.main()
        assert not target.exists()
    else:
        cli.main()
        assert (target / "index.html").is_file() and (target / "replay").is_dir()
        with pytest.raises(SystemExit):
            cli.main()
        assert (target / "run-0" / "summary.json").is_file()


def test_foreign_metrics_cannot_override_the_same_terminal_status(demo):
    write_json(demo / "metrics.json", {
        "status": "complete", "rig_capture": {"session_id": "other"}, "landed": False,
        "clearance": {"clearance_m": -1, "collision": True, "t": 2},
    })
    report = generate(demo)
    checks = report["rounds"][0]["gates"]
    assert checks["business"] and checks["clearance"] is None
    assert report["landed"] is None and not report["clearance"]
    assert any("metrics.json" in warning and "session_id" in warning for warning in report["warnings"])


def test_media_review_uses_the_verified_sidecar_when_no_assembly_is_embedded(demo, monkeypatch):
    from visual_simulation.inspection_media import __main__ as media

    rig = json.loads((demo / "camera_rig.json").read_text())

    def verify_round(_record, manifest, _root, summary, *_args):
        assert manifest["experiment"]["camera_rig"] == rig
        return {"photos": [], "command_id": summary["command_id"]}

    monkeypatch.setattr(media, "_verify_round", verify_round)
    assert media.verify(demo)["recording"]["rig_hash"] == rig["rig_hash"]
    assert "camera_rig" not in json.loads((demo / "manifest.json").read_text())["experiment"]


def test_synchronized_receipts_and_file_only_chunks(demo, monkeypatch):
    monkeypatch.setattr(review, "CHUNK_SIZE", 1)
    before = sha256(demo / "manifest.json")
    report = generate(demo, True)
    assert any("旧记录缺少独立航次号" in warning for warning in report["warnings"])
    assert sha256(demo / "manifest.json") == before
    assert all(report["rounds"][0]["gates"].values())
    assert "line" not in report["rounds"][0]["gates"]
    assert "line_audit" not in report["rounds"][0]["coverage"]
    assert report["frames"]["count"] == 2
    assert report["periods"]["p99"] == pytest.approx(19.9)
    assert report["periods"]["at"] == 2
    output = demo.parent / "review"
    frame = (output / "run-0" / "frames-1.js").read_text()
    assert frame.startswith("reviewChunk(0,1,") and frame.count("0000002.jpeg") == 3
    assert str(demo.parent) not in frame and "%20" in frame
    assert "https:" not in (output / "index.html").read_text()
    assert "fetch(" not in (output / "review.js").read_text()
    assert "polyline" in (output / "run-0" / "coverage-1.svg").read_text()
    with pytest.raises(FileExistsError):
        review.generate([demo], output)


@pytest.mark.parametrize("fault", [None, "origin", "truth", "event", "movie"])
def test_every_receipt_uses_the_original_fdm_clock(demo, fault):
    manifest = json.loads((demo / "manifest.json").read_text())
    manifest["rig_capture"]["origin_source_ns"] = 1_000_000_001 if fault == "origin" else 1_000_000_000
    write_json(demo / "manifest.json", manifest)
    rows = list(map(json.loads, (demo / "exposures.jsonl").read_text().splitlines()))
    for row in rows:
        row.update(source_s=1 + row["seq"] / 30, source_ns=row["exposure_ns"], sample_delta_ns=0,
                   sample_ns=1_000_000_000 + row["exposure_ns"])
    lines(demo / "exposures.jsonl", rows)
    truth = [{"stream": "truth", "seq": row["frame"], "source_s": row["source_s"], "stamp_ns": row["sample_ns"],
              "t": row["t"], "pose": [2, 0, 1, 0, 0, 0]} for row in rows[:2]]
    if fault == "truth":
        truth[1]["stamp_ns"] += 1
    lines(demo / "timeline.jsonl", truth)
    path = demo / "media/events.jsonl"
    event = json.loads(path.read_text())
    for name, image in event["images"].items():
        frames = [r for r in rows if r["camera_id"] == name]
        image.update(frames[0])
        if name == "gimbal_left":
            if fault == "event":
                image["sample_ns"] += 1
            if fault == "movie":
                frames[1].update(source_ns=33333334, sample_delta_ns=1)
        lines(demo / "media/cameras" / name / "frames.jsonl", frames)
    lines(path, [event])
    report = generate(demo)
    checks = report["rounds"][0]["gates"]
    if fault in ("origin", "truth"):
        assert not checks["capture"] and report["failures"]
    elif fault == "event":
        assert not checks["receipts"] and not report["failures"]
    elif fault == "movie":
        assert not checks["recording"] and not report["failures"]
    else:
        assert checks["capture"] and checks["receipts"] and checks["recording"]
        assert report["origin_source_ns"] == 1_000_000_000


@pytest.mark.parametrize(
    "status,verdict", [("adopted", True), ("zero_adoption", False), ("unknown", None), (None, None)]
)
def test_line_adoption_is_independent_of_complete_coverage(demo, status, verdict):
    path = demo / "coverage.json"
    score = json.loads(path.read_text())
    section = {"aisle_id": "A1", "level": 2, "segments": [4], "status": status}
    score["line_audit"] = {
        "segments": [{"segment": 4, "core": bool(status), "status": status or "zero_adoption"}],
        "sections": [section] if status else [],
        "zero_adoption": [section] if verdict is False else [],
        "each_section_has_adoption": verdict,
    }
    write_json(path, score)
    sortie = generate(demo)["rounds"][0]
    assert sortie["coverage"]["line_audit"] == score["line_audit"]
    assert sortie["gates"].pop("line") is verdict
    assert all(sortie["gates"].values())


@pytest.mark.skipif(not shutil.which("node"), reason="Node.js unavailable for the browser logic test")
def test_line_sections_render_totals_and_missing_windows_without_counting_entry():
    """Exercise the real coverage panel and issue navigation, including an incomplete flight."""
    probe = r"""
const assert = require("assert").strict, vm = require("vm"), nodes = {};
const document = new EventTarget();
document.getElementById = id => nodes[id] ??= {parentElement:{}};
const page = vm.createContext({document});
const run = js => vm.runInContext(js,page);
run(require("fs").readFileSync(process.argv[1],"utf8"));
run('record={failures:[],capture_issues:[]}; sortie={points:[],clearance:{},products:{},receipt_issues:[]};');
const entry = {segment:3,core:false,status:"adopted",inputs:500,adopted:99};
const leg = {segment:4,core:true,status:"zero_adoption",inputs:12,valid:8,matched_valid:5,
  opportunities:7,adopted:0,start_t:4,end_t:8};
const section = {aisle_id:"A1",level:2,segments:[4,5],status:"zero_adoption"};
page.audit = {segments:[entry,leg,{...leg,segment:5,start_t:8,end_t:12},{segment:6,core:true,status:"unknown"}],
  sections:[section,{...section,level:3,segments:[6],status:"unknown"}]};
run('sortie.gates={coverage:true,line:false}; sortie.coverage={line_audit:audit}; coverageTable();');
assert.match(nodes.gates.innerHTML,/覆盖 ✓.*巡线 · 有零采用区间/);
const summary = nodes.lineAudit.innerHTML.split("<details>")[0];
assert.match(summary,/零采用.*<td>24<\/td><td>16<\/td><td>10<\/td><td>14<\/td><td>0<\/td>/);
assert.match(summary,/证据不足.*<td>—<\/td>/);
assert(summary.includes('data-time="4"') && summary.includes('data-time="12"'));
assert.equal(run("issues().length"),2);
assert.match(run("issues()[0].title"),/A1 · 第 2 层/);
assert.equal(run("issues()[0].t"),4);
assert.equal(run("issues()[1].t"),undefined);
page.audit.sections = [{...section,segments:[5,6],status:"unknown"}];
run("sortie.gates.line=null; coverageTable();");
assert.match(nodes.gates.innerHTML,/巡线采用 · 待核/);
assert.match(nodes.lineAudit.innerHTML,/证据不足.*<td>—<\/td>/);
assert.equal(run("issues()[0].badge"),"待核");
page.audit.segments[2] = {...leg,segment:5,status:"adopted",adopted:1};
page.audit.sections = [{...section,status:"adopted"}];
run("sortie.gates.line=true; coverageTable();");
assert.match(nodes.gates.innerHTML,/巡线采用 ✓/);
assert.equal(run("issues().length"),0);
page.audit = {segments:[entry],sections:[]};
run("sortie.coverage.line_audit=audit; sortie.gates.line=null; coverageTable();");
assert.match(nodes.gates.innerHTML,/无适用区间/);
assert.equal(run("issues().length"),0);
run("sortie.coverage={}; delete sortie.gates.line; coverageTable();");
assert.equal(nodes.lineAudit.innerHTML,"");
assert(!nodes.gates.innerHTML.includes("巡线"));
"""
    subprocess.run(["node", "-e", probe, str(Path(review.__file__).with_name("review.js"))], check=True)


def test_08_does_not_mask_missing_files_or_shrunk_coverage(demo):
    score = json.loads((demo / "coverage.json").read_text())
    score["cells"] = []
    write_json(demo / "coverage.json", score)
    (demo / "media/cameras/gimbal_left/video.mp4").write_bytes(b"changed")
    (demo / "rig_frames/gimbal_right/0000001.jpeg").unlink()
    report = generate(demo)
    sortie = report["rounds"][0]
    assert sortie["gates"]["business"] is True
    assert all(sortie["gates"][k] is False for k in ("coverage", "receipts", "capture", "recording"))
    assert len(sortie["coverage"]["cells"]) == report["planned"]["cells"] == 1
    assert not sortie["coverage"]["cells"][0].get("complete")
    assert report["failures"][0]["group"] == 0
    assert "摘要" in sortie["products"]["gimbal_left"]["issues"][0]


def _geometry(root):
    """Two conservative contacts on one plant, with a separate candidate-interval minimum."""
    from visual_simulation.layout import layout_hash

    manifest = json.loads((root / "manifest.json").read_text())
    scene = manifest["scene"]
    scene["world"]["asset"] = "hall.glb"
    scene["layout_hash"] = layout_hash(scene["world"]["layout"])
    manifest.update(code={"git": "demo"}, assets={"hall.glb": "12" * 32})
    write_json(root / "manifest.json", manifest)
    contacts = [{"box": "R1", "clearance_m": -0.003, "t": t, "part": part}
                for t, part in [(2, "rotor A"), (2.01, "rotor B")]]
    g = {
        "clearance_m": 0.03, "collision": False, "t": 2, "samples": 3, "contacts": [],
        "plant_travel": {**contacts[0], "collision": True, "contacts": contacts},
        "airframe_04": {"box": "R1", "separated": False, "lower_bound_m": -0.002, "interval_s": [2.02, 2.023]},
    }
    write_json(root / "metrics.json", {"clearance": g})
    score = json.loads((root / "coverage.json").read_text())
    score.update(passed=False, clearance={**g, "samples": 2}, errors=["需复核"])
    write_json(root / "coverage.json", score)
    return {
        "record": root.name, "status": "complete", "source": manifest["code"], "layout_hash": scene["layout_hash"],
        "original": g, "truth_chords": 2, "all_chords_separated": True, "hall_sha256": "12" * 32,
        "manifest_sha256": sha256(root / "manifest.json"), "metrics_sha256": sha256(root / "metrics.json"),
        "timeline_sha256": sha256(root / "timeline.jsonl"),
        "reviewed": {"R1": {
            "chords": 2, "unresolved_chords": 0, "interval_s": [2.025, 2.028],
            "min_axis_gap_m": 0.033, "component_min_m": {"airframe": 0.033, "rotor1": 0.04},
            "review": [{"part": a["part"], "t": a["t"], "component_min_m": {"airframe": 0.05, "rotor1": 0.041}}
                       for a in contacts],
        }},
    }


@pytest.mark.parametrize("bad", [None, "json", "record", "layout_hash", "metrics_sha256", "manifest_sha256",
                                 "timeline_sha256", "event", "all_chords_separated"])
def test_geometry_is_bound_to_the_whole_run_and_cannot_upgrade_coverage(demo, bad):
    audit = _geometry(demo)
    if bad == "event":
        audit["reviewed"]["R1"]["review"].pop()
    elif bad:
        audit[bad] = False if bad == "all_chords_separated" else "other"
    (demo / "geometry-audit.json").write_text("{" if bad == "json" else json.dumps(audit))
    result = generate(demo)
    sortie = result["rounds"][0]
    assert sortie["gates"]["clearance"] is True and sortie["gates"]["coverage"] is False
    assert sortie["coverage"]["errors"] == ["需复核"]
    assert sortie["clearance"]["plant_travel"] == audit["original"]["plant_travel"]
    if bad:
        assert "geometry_audit" not in result and "geometry-audit.json" not in result["links"]
        assert any("几何复核未采用" in message for message in result["warnings"])
    else:
        assert result["geometry_audit"]["reviewed"] == audit["reviewed"]
        assert result["links"]["geometry-audit.json"].endswith("/geometry-audit.json")


@pytest.mark.parametrize("bad", ["duplicate", "outside", "wrong_role", "no_event", "wrong_time"])
def test_ambiguous_or_wrong_event_cannot_be_accepted(demo, bad):
    path = demo / "media/events.jsonl"
    event = json.loads(path.read_text())
    left = event["images"]["gimbal_left"]
    if bad == "outside":
        left["original_path"] = "../rig_frames/gimbal_left/0000001.jpeg"
    if bad == "wrong_role":
        left["camera_id"] = "gimbal_right"
    if bad == "wrong_time":
        left["exposure_ns"] += 1
    lines(path, [event] * {"no_event": 0, "duplicate": 2}.get(bad, 1))
    sortie = generate(demo)["rounds"][0]
    assert sortie["points"][0]["valid"] is False
    assert sortie["points"][0]["errors"]
    assert not sortie["gates"]["receipts"]


def test_mixed_clock_groups_and_legacy_alignment():
    def image(t, ns, seq, frame, session="A"):
        return Exposure(t, ns, seq, frame, "local", None, None, None, None, session)

    a = image(1.0, 10, 0, 1)
    b = image(1.0, 11, 0, 1)
    c = image(1.0, 10, 0, 1, "B")
    assert len(group_exposures({"left": [a], "right": [b], "down": [c]}, False)) == 3
    groups = group_exposures({"down": [a], "right": [image(1.0, 10, 0, 2)]}, False)
    assert all(r.error and not r.path for r in groups[0][2].values())
    legacy = group_exposures({"down": [image(1.0, 1, 1, 1)], "gimbal": [image(2.0, 2, 2, 2)]}, True)
    assert all(ns is None and len(group) == 1 for _, ns, group in legacy)


def test_visibility_only_credits_associated_in_aisle_frame(demo):
    score = json.loads((demo / "coverage.json").read_text())
    score["visibility_path"] = "visibility.jsonl"
    write_json(demo / "coverage.json", score)
    row = {
        "exposure_ns": 0,
        "camera_id": "gimbal_left",
        "seq": 0,
        "frame": 10,
        "segments": [["A1-N", 2.0, 2.2]],
        "outside_segments": [["A1-N", 1, 3]],
    }
    lines(demo / "visibility.jsonl", [row, {**row, "seq": 9, "segments": [["A1-N", 1, 3]]}])
    report = generate(demo)
    hit = report["rounds"][0]["coverage"]["cells"][0]["witnesses"]["gimbal_left"]
    assert hit["length_m"] == pytest.approx(0.2) and hit["group"] == 0
    assert any("无法关联" in warning for warning in report["warnings"])


def test_partial_frame_index_does_not_hide_movie_or_other_cameras(demo):
    path = demo / "media/cameras/gimbal_right/frames.jsonl"
    path.write_bytes(path.read_bytes() + b'{"camera_i')
    summary = generate(demo)["rounds"][0]
    assert summary["gates"]["recording"] is False
    assert summary["products"]["gimbal_right"]["issues"]
    assert not summary["products"]["gimbal_left"]["issues"]
    assert summary["products"]["gimbal_right"]["video"]


def test_event_retention_allows_pts_without_inventing_a_jpeg(demo):
    manifest = json.loads((demo / "manifest.json").read_text())
    manifest["experiment"]["rig_retention"] = "events"
    write_json(demo / "manifest.json", manifest)
    exposures = demo / "exposures.jsonl"
    rows = [json.loads(row) for row in exposures.read_text().splitlines()]
    for row in rows:
        if row["camera_id"] != "down":
            row["retention"] = "events"
            if row["seq"] == 1:
                (demo / row["path"]).unlink()
    lines(exposures, rows)
    report = generate(demo, verify=True)
    assert report["events_only"] and not report["failures"]
    assert report["rig_retention"] == "events" and report["camera"]["down"]["originals"] == 2
    assert report["rounds"][0]["gates"]["capture"] is None
    assert report["camera"]["gimbal_left"]["originals"] == 1
    assert report["camera"]["gimbal_left"]["available"] == 2
    script = (demo.parent / "review/run-0/frames-0.js").read_text()
    assert script.count('"pts":33') == 2
    assert "rig_frames/gimbal_left/0000002.jpeg" not in script


@pytest.mark.parametrize("fault", [None, "missing_down", "wrong_size", "bad_movie", "wrong_mode"])
def test_checkpoint_retention_never_claims_full_original_coverage(demo, fault):
    manifest = json.loads((demo / "manifest.json").read_text())
    manifest["experiment"].update(inspection=True, rig_retention="checkpoints")
    manifest["inspection"]["rig_retention"] = "checkpoints"
    write_json(demo / "manifest.json", manifest)
    exposures = demo / "exposures.jsonl"
    rows = [json.loads(row) for row in exposures.read_text().splitlines()]
    for row in rows:
        source = demo / row["path"]
        row.update(retention="checkpoints", jpeg_bytes=source.stat().st_size)
        if row["seq"] or (row["camera_id"] == "down" and fault == "missing_down"):
            source.unlink()
    lines(exposures, rows)
    for name in manifest["inspection"]["per_camera"]:
        folder = demo / "media/cameras" / name
        track = [row for row in rows if row["camera_id"] == name]
        if name == "down":
            if fault == "wrong_size":
                track[1]["jpeg_bytes"] += 1
            if fault == "wrong_mode":
                track[1]["retention"] = "events"
            if fault == "bad_movie":
                (folder / "video.mp4").write_bytes(b"corrupt")
        lines(folder / "frames.jsonl", track)
    report = generate(demo, verify=True)
    gates = report["rounds"][0]["gates"]
    if fault:
        assert report["failures"] and gates["capture"] is False
        assert gates["receipts" if fault == "missing_down" else "recording"] is False
    else:
        assert report["rig_retention"] == "checkpoints" and not report["failures"]
        assert gates["capture"] is None and gates["receipts"] and gates["recording"]
        assert all(c["originals"] == 1 and c["available"] == 2 for c in report["camera"].values())
        script = (demo.parent / "review/run-0/frames-0.js").read_text()
        assert script.count('"pts":33') == 3 and "frames/0000002.jpeg" not in script


def test_resident_rounds_reject_receipts_from_an_earlier_flight(demo):
    manifest = json.loads((demo / "manifest.json").read_text())
    summary = manifest.pop("inspection")
    manifest["inspections"] = [{**summary, "start_t": 0, "end_t": 2.01}, {**summary, "start_t": 2.02, "end_t": 3}]
    write_json(demo / "manifest.json", manifest)
    score = json.loads((demo / "coverage.json").read_text())
    write_json(demo / "coverage.json", {"rounds": [score, score]})
    original = demo / "media"
    original.rename(demo / "stage")
    for i in (1, 2):
        shutil.copytree(demo / "stage", original / f"round-{i:02}")
    a, b = generate(demo)["rounds"]
    assert a["frame_range"] == [0, 1] and b["frame_range"] == [1, 2]
    assert a["points"][0]["group"] == 0
    assert b["points"][0]["group"] is None
    assert b["gates"]["receipts"] is False


@pytest.mark.parametrize("fault", ["old", "matching", "session", "parent", "child", "malformed"])
def test_reused_coverage_belongs_to_this_acquisition(demo, fault):
    """A matching plan and rig alone cannot identify a flight."""
    path = demo / "coverage.json"
    score = json.loads(path.read_text())
    if fault != "old":
        score["session_id"] = "s01"
    if fault == "session":
        score["session_id"] = "other"
    if fault in {"parent", "child"}:
        score = {"rounds": [score], "session_id": "s01"}
        (score if fault == "parent" else score["rounds"][0])["session_id"] = "other"
    if fault == "malformed":
        score = {"rounds": [None]}
    write_json(path, score)
    report = generate(demo)
    gates = report["rounds"][0]["gates"]
    assert gates["business"] is True
    if fault in {"old", "matching"}:
        assert gates["coverage"] is True
        assert any("覆盖结果缺少" in w for w in report["warnings"]) == (fault == "old")
    else:
        assert gates["coverage"] is None
        assert report["rounds"][0]["points"][0]["valid"] is None
        assert any("覆盖" in w for w in report["warnings"])


def test_unreadable_plan_progress_remains_visible_and_ungraded(demo):
    score = json.loads((demo / "coverage.json").read_text())
    score["plan_hash"] = "different"
    write_json(demo / "coverage.json", score)
    report = generate(demo)
    assert report["rounds"][0]["gates"]["coverage"] is None
    assert report["rounds"][0]["points"][0]["valid"] is None
    assert report["planned"]["checkpoints"] == 1
    assert any("摘要不符" in item for item in report["warnings"])


@pytest.mark.parametrize("fault", [None, "legacy", "mesh_version", "hall", "aircraft", "malformed"])
def test_coverage_checks_frozen_geometry_without_loading_models(demo, fault):
    manifest = json.loads((demo / "manifest.json").read_text())
    manifest["scene"]["world"]["asset"] = "/archive/hall.glb"
    models = {"hall": "12" * 32, "aircraft": "34" * 32}
    manifest.update(mesh_version=3, assets={f"/archive/{k}.glb": v for k, v in models.items()})
    write_json(demo / "manifest.json", manifest)
    score = json.loads((demo / "coverage.json").read_text())
    if fault != "legacy":
        score.update(mesh_version=2 if fault == "mesh_version" else 3, models_sha256=models)
    if fault in models:
        score["models_sha256"] = {fault: "56" * 32}  # Missing fields cannot excuse a conflicting one.
    if fault == "malformed":
        score["models_sha256"] = []
    write_json(demo / "coverage.json", score)
    report = generate(demo)
    sortie = report["rounds"][0]
    assert sortie["gates"]["business"] is True
    if fault in (None, "legacy"):
        assert sortie["gates"]["coverage"] is True
        assert any("无法完整核对" in item for item in report["warnings"]) == (fault == "legacy")
    else:
        assert sortie["gates"]["coverage"] is None and sortie["points"][0]["valid"] is None
        assert any("几何身份不符" in item for item in report["warnings"])


def test_batch_keeps_missing_attempt_beside_valid_record(demo):
    root = demo.parent
    write_json(root / "batch.json", [{"name": "missing", "outcome": "failed"}, {"name": demo.name}])
    output = root / "summary"
    review.generate([root], output)
    failure = json.loads((output / "run-0/summary.json").read_text())
    assert failure["outcome"] == "failed" and failure["unavailable"]
    assert (output / "run-1/coverage-1.svg").is_file()


def test_wrong_pts_is_a_movie_error_even_when_count_matches(demo):
    index = demo / "media/cameras/gimbal_left/frames.jsonl"
    rows = [json.loads(item) for item in index.read_text().splitlines()]
    rows[-1]["pts_ms"] += 5
    lines(index, rows)
    sortie = generate(demo)["rounds"][0]
    assert sortie["gates"]["recording"] is False
    assert sortie["products"]["gimbal_left"]["first_bad"] == rows[-1]["t"]
    assert sortie["gates"]["capture"] is True


def archived_frame(root, *, camera="gimbal_right", seq=1, keep=False):
    """Register one synthetic JPEG in an absent TAR. Real flight files are never used."""
    row = next(
        r
        for r in map(json.loads, (root / "exposures.jsonl").read_text().splitlines())
        if r["camera_id"] == camera and r["seq"] == seq
    )
    member = {key: row[key] for key in ("path", "sha256", "camera_id", "seq")}
    index = root / "b-images-unit.json"
    write_json(index, {"version": 1, "files": [member]})
    archive = {
        "name": "b-images-unit.tar",
        "sha256": "ab" * 32,
        "bytes": 10240,
        "count": 1,
        "first": {camera: seq},
        "last": {camera: seq},
        "index": index.name,
        "index_sha256": sha256(index),
    }
    metadata = {
        "version": 1,
        "scope": "synthetic-jpeg",
        "exposures_sha256": sha256(root / "exposures.jsonl"),
        "rig_hash": row["rig_hash"],
        "archives": [archive],
    }
    write_json(root / "original-archive.json", metadata)
    if not keep:
        (root / row["path"]).unlink()
    return member, metadata


def test_verified_archive_index_allows_pts_but_never_claims_local_jpeg_verification(demo):
    member, _ = archived_frame(demo)
    report = generate(demo, verify=True)
    inventory = report["original_archive"]
    assert inventory["index_valid"] and not inventory["archive_bytes_verified"]
    assert inventory["exposures_sha256"] == sha256(demo / "exposures.jsonl")
    assert inventory["offline"] == inventory["archives"][0]["offline"] == 1
    assert not report["failures"] and not report["capture_issues"]
    assert report["camera"]["gimbal_right"]["archived"] == 1
    assert report["camera"]["gimbal_right"]["originals"] == 1
    gates = report["rounds"][0]["gates"]
    assert gates["capture"] is None and gates["recording"] and gates["receipts"]
    script = (demo.parent / "review/run-0/frames-0.js").read_text()
    chunk = json.loads("[" + script.removeprefix("reviewChunk(").removesuffix(");\n") + "]")[2]
    frame = chunk[1][2]["gimbal_right"]
    assert frame["archive"] == "b-images-unit.tar" and frame["restore_path"] == member["path"]
    assert frame["seq"] == 1 and frame["sha256"] == member["sha256"]
    assert frame["pts"] == 33 and frame["video"].endswith("/video.mp4") and frame["path"] is None


def test_actual_volume_joins_only_its_live_catalog_and_never_hides_bad_local_jpegs(demo):
    """Use a real USTAR, then withhold it to exercise the in-memory scan shared by all readers."""
    member, catalog = archived_frame(demo, keep=True)
    item = catalog["archives"][0]
    note = demo.parent / "handoff.json"
    write_json(note, {**catalog, "index_sha256": item["index_sha256"], "layout_hash": None})
    volume = demo.parent / item["name"]
    original = demo / member["path"]
    with tarfile.open(volume, "w:", format=tarfile.USTAR_FORMAT) as tar:
        tar.add(note, note.name)
        tar.add(demo / item["index"], item["index"])
        tar.add(original, member["path"])
    item.update(sha256=sha256(volume), bytes=volume.stat().st_size)
    write_json(demo / "original-archive.json", catalog)
    original.unlink()
    page = review.generate([demo], demo.parent / "review", originals=volume.parent)
    report = json.loads((page.parent / "run-0/summary.json").read_text())
    assert report["original_archive"]["archive_bytes_verified"] and report["verify_images"]
    assert report["original_archive"]["offline"] == 1 and report["rounds"][0]["gates"]["capture"] is True
    proof = review.verify_volumes(demo, [volume])
    volume.unlink()
    original.write_bytes(b"corrupt")
    page = review.generate([demo], demo.parent / "damaged", originals=proof)
    report = json.loads((page.parent / "run-0/summary.json").read_text())
    assert report["rounds"][0]["gates"]["capture"] is False
    with pytest.raises(ValueError, match="单个航次"):
        review.generate([demo, demo], demo.parent / "more", originals=proof)
    with pytest.raises(ValueError, match="本航次实测"):
        review.generate([demo], demo.parent / "fake", originals=proof.catalog)
    item["sha256"] = "bb" * 32
    write_json(demo / "original-archive.json", catalog)
    with pytest.raises(ValueError, match="实测分卷"):
        review.generate([demo], demo.parent / "changed", originals=proof)


@pytest.mark.parametrize("damage", ["log", "index", "wrong_hash", "wrong_path", "wrong_session", "range"])
def test_archive_rejects_unbound_or_tampered_member(demo, damage):
    member, metadata = archived_frame(demo)
    archive = metadata["archives"][0]
    if damage == "log":
        metadata["exposures_sha256"] = "12" * 32
    if damage == "index":
        archive["index_sha256"] = "12" * 32
    if damage == "range":
        archive["first"] = {"gimbal_right": 0}
    if damage == "wrong_session":
        path = demo / "exposures.jsonl"
        rows = list(map(json.loads, path.read_text().splitlines()))
        rows[-1]["session_id"] = "foreign"
        lines(path, rows)
        metadata["exposures_sha256"] = sha256(path)
    if damage in ("wrong_hash", "wrong_path"):
        if damage == "wrong_hash":
            member["sha256"] = "12" * 32
        else:
            member["path"] = "../frames/0000002.jpeg"
        index = demo / archive["index"]
        write_json(index, {"version": 1, "files": [member]})
        archive["index_sha256"] = sha256(index)
    write_json(demo / "original-archive.json", metadata)
    report = generate(demo)
    assert not report["original_archive"]["offline"]
    assert report["rounds"][0]["gates"]["capture"] is False
    assert any(r["camera_id"] == "gimbal_right" and r["seq"] == 1 for r in report["failures"])


def test_offline_index_cannot_cover_an_unlisted_frame_or_a_missing_checkpoint(demo):
    archived_frame(demo, camera="down", seq=0)
    (demo / "rig_frames/gimbal_left/0000002.jpeg").unlink()
    report = generate(demo)
    assert report["rounds"][0]["gates"]["receipts"] is False
    assert report["rounds"][0]["gates"]["capture"] is False
    assert {(r["camera_id"], r["seq"]) for r in report["failures"]} == {("down", 0), ("gimbal_left", 1)}


def test_restored_but_damaged_local_copy_cannot_be_hidden_by_archive(demo):
    member, _ = archived_frame(demo, keep=True)
    (demo / member["path"]).write_bytes(b"damaged test image")
    report = generate(demo, verify=True)
    assert not report["original_archive"]["offline"]
    assert "摘要" in report["failures"][0]["reason"]
    assert report["rounds"][0]["gates"]["capture"] is False


def test_valid_original_on_disk_takes_priority_over_archive_registration(demo):
    archived_frame(demo, keep=True)
    report = generate(demo, verify=True)
    assert report["original_archive"]["index_valid"]
    assert report["original_archive"]["offline"] == 0
    assert report["camera"]["gimbal_right"]["originals"] == 2
    assert report["rounds"][0]["gates"]["capture"] is True


def test_damaged_movie_cannot_stand_in_for_an_archived_jpeg(demo):
    archived_frame(demo)
    (demo / "media/cameras/gimbal_right/video.mp4").write_bytes(b"damaged test movie")
    report = generate(demo)
    assert report["rounds"][0]["gates"]["recording"] is False
    script = (demo.parent / "review/run-0/frames-0.js").read_text()
    assert '"archive":"b-images-unit.tar"' in script
    assert "video.mp4" not in script


@pytest.mark.skipif(not shutil.which("node"), reason="Node.js unavailable for the browser logic test")
def test_seek_targets_the_indexed_frame_across_mp4_timescales():
    """Exercise the page's metadata and cached video paths without a browser or decoder."""
    script = Path(review.__file__).with_name("review.js")
    # Native 16 kHz tracks represent 33 ms exactly. At 15,360 ticks/s the same
    # frame starts at 33.0078125 ms, so seeking to 33.000 ms shows the previous one.
    probe = r"""
const assert = require("assert").strict, vm = require("vm");
const video = {duration: 8/30, getAttribute: key => video[key]};
const parts = {video, img:{}, p:{}, ".file-status":{}, "figcaption span":{}};
const panel = {querySelector: key => parts[key]};
const document = {getElementById: () => ({children:[panel]}), addEventListener() {}};
const page = vm.createContext({document});
vm.runInContext(require("fs").readFileSync(process.argv[1], "utf8"), page);
vm.runInContext("record={legacy:false}; revision=1;", page);
page.cameraView("gimbal_left", {seq:0, path:"checkpoint.jpeg"}, 0, 1);
parts.img.onload();
assert(!parts.img.hidden && typeof parts.img.onclick === "function");
for (const archived of [true,false]) {
  for (const seq of [1,2,0,7,6,4,5]) {
    const pts = Math.round(seq*1000/30);
    const row = {seq, pts, video:"preview.mp4", archive:archived ? "b-images-test.tar" : null};
    page.cameraView("gimbal_left", row, 0, 1);
    if (!video.readyState) { video.readyState=1; video.onloadedmetadata(); }
    for (const rate of [16000,15360]) {
      const start = n => Math.round(Math.round(n*1000/30)*rate/1000) / rate;
      assert(video.currentTime >= start(seq) && video.currentTime < start(seq+1));
    }
    video.onseeked();
    assert(!video.hidden && parts.img.hidden);
    assert.equal(parts.img.onclick, null);
    assert.equal(parts.img.onkeydown, null);
    assert(parts["figcaption span"].textContent.includes("PTS "+pts+" ms"));
    assert.strictEqual(parts[".file-status"].hidden, !archived);
  }
}
page.cameraView("gimbal_left", {seq:10, pts:333, video:"preview.mp4"}, 0, 1);
assert(video.hidden && parts.p.textContent.includes("长度不足"));
"""
    subprocess.run(["node", "-e", probe, str(script)], check=True)


@pytest.mark.skipif(not shutil.which("node"), reason="Node.js unavailable for the browser logic test")
def test_camera_focus_preserves_exposure_and_filters_the_active_list():
    """Run the actual change handler against synthetic camera, point, turn and failure controls."""
    script = Path(review.__file__).with_name("review.js")
    probe = r"""
const assert = require("assert").strict, vm = require("vm");
const nodes = new Map(), document = new EventTarget();
const el = document.getElementById = id => {
  if (!nodes.has(id)) nodes.set(id, {value:"", innerHTML:""});
  return nodes.get(id);
};
function styled() {
  const classes = new Set();
  return {classes,classList:{toggle:(name,on)=>on ? classes.add(name) : classes.delete(name)}};
}
const tabs = ["points","turns","issues"].map(tab=>({...styled(),dataset:{tab}}));
document.querySelectorAll = selector => { assert.equal(selector,"[data-tab]"); return tabs; };
const panels = el("film").children = [styled(),styled(),styled()];
el("point").insertAdjacentHTML = (_,html)=>el("point").innerHTML += html;
el("list").querySelector = selector => {
  assert.equal(selector,".active");
  return el("list").innerHTML.includes('class="active"') ? {offsetTop:12} : null;
};
const page = vm.createContext({document});
const run = source => vm.runInContext(source,page);
run(require("fs").readFileSync(process.argv[1],"utf8"));
run(`
  record={rounds:[{}],failures:[{camera_id:"right",seq:9,group:23,t:8,reason:"lost"}],capture_issues:[]};
  sortie={points:[{index:4,group:11,t:4,photo_no:"A-N-1",aisle_id:"A",level:1,faces:{left:"north",right:"south"}}],
    clearance:{},coverage:{transitions:[{from_aisle:"A",to_aisle:"B",start_t:8}]},products:{},receipt_issues:[]};
  cameraIDs=["left","down","right"];position=23;revision=5;selected=null;
`);
el("slider").value=23;
el("time").textContent="00:08.000";
function focus(camera) {
  const prior = run("[position,revision,tab,selected]");
  el("lens").value=camera;el("lens").onchange();
  assert.deepEqual(run("[position,revision,tab,selected]"),prior);
  assert.equal(el("slider").value,23);
  assert.equal(el("time").textContent,"00:08.000");
  assert.deepEqual(panels.map(p=>p.classes.has("focused")),["left","down","right"].map(k=>k===camera));
}
run('tab="turns"'); focus("right");
assert(el("list").innerHTML.includes("A → B"));
run('tab="issues"'); focus("right");
assert(el("list").innerHTML.includes('data-group="23"'));
focus("down"); assert(el("list").innerHTML.includes("没有匹配的异常记录"));
el("clear").onclick();
assert.equal(run("tab"),"issues");
assert.equal(run("revision"),5);
assert(el("list").innerHTML.includes("lost"));
run('tab="points"'); el("lane").value="A";el("face").value="north";el("level").value="1";
focus("right");assert(el("list").innerHTML.includes("没有匹配的检查点"));
run("selected=sortie.points[0]");focus("right");
assert(el("point").innerHTML.includes("筛选外") && el("point").value==4);
focus("left");
assert(!el("point").innerHTML.includes("筛选外") && el("point").value==4);
assert(el("list").innerHTML.includes('class="active"'));
run("selected=null; sortie.points=[]");focus("right");
assert(el("list").innerHTML.includes("本轮没有检查点记录"));
"""
    subprocess.run(["node", "-e", probe, str(script)], check=True)


def test_bounded_image_workers_preserve_source_order(monkeypatch):
    """Force the second decoder to finish first, without relying on sleep timing."""
    monkeypatch.setattr(evidence, "_workers", lambda: 2)
    second = Event()
    requested = []

    def records():
        for seq in range(10):
            requested.append(seq)
            cap = Exposure(0, 0, seq, seq, "photo", None, None, None, None)
            yield "down", cap, Path(str(seq)), {"width": 96, "height": 60}

    def decode(path, digest, width, height):
        if path.name == "0":
            assert second.wait(5)
        if path.name == "1":
            second.set()
            return "bad JPEG"
        return None

    monkeypatch.setattr(evidence, "_jpeg_error", decode)
    stream = evidence.checked_frames(records(), True)
    _, first = next(stream)
    assert first.seq == 0 and not first.error
    assert requested == list(range(4))
    remaining = [cap for _, cap in stream]
    assert [cap.seq for cap in remaining] == list(range(1, 10))
    assert remaining[0].error == "bad JPEG" and remaining[0].path is None


def test_worker_error_precedes_later_malformed_index(monkeypatch):
    def rows():
        cap = Exposure(0, 0, 0, 1, "photo", None, None, None, None)
        yield "down", cap, Path("fake"), {"width": 96, "height": 60}
        raise ValueError("later index failure")

    def broken(*args):
        raise OSError("earlier decoder failure")

    monkeypatch.setattr(evidence, "_jpeg_error", broken)
    with pytest.raises(OSError, match="earlier decoder"):
        list(evidence.checked_frames(rows(), True))
    with pytest.raises(ValueError, match="later index"):
        list(evidence.checked_frames(rows(), False))


def test_parallel_verification_matches_one_worker_with_mixed_sources(demo, monkeypatch):
    """Verify only local files. Compare output with an archive, a missing file and a bad JPEG."""
    archived_frame(demo)
    (demo / "rig_frames/gimbal_left/0000002.jpeg").unlink()
    (demo / "frames/0000002.jpeg").write_bytes(b"invalid")
    results = []
    for n in (1, 3):
        monkeypatch.setattr(evidence, "_workers", lambda n=n: n)
        page = review.generate([demo], demo.parent / f"thread-{n}", verify_images=True)
        out = page.parent / "run-0"
        results.append(((out / "summary.json").read_bytes(), (out / "frames-0.js").read_bytes()))
    assert results[0] == results[1]
    record = json.loads(results[0][0])
    assert record["original_archive"]["offline"] == 1
    assert len(record["failures"]) == 2
