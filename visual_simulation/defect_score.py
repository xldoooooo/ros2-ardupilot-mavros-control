"""Score a recorded line/Tag campaign, including failed searches and missing samples.

Join the detector reports to the archived exposures by camera stamp. Use
the exposure's physical timestamp for the independent FDM comparison.
"""

import csv
import io
import json

import numpy as np

from .camera import camera_transform
from .line import audit
from .line.collect import reacquisitions
from .line.score import evaluate
from .metrics import stats
from .recording import Recording, batch_records


def _pose_error(pose, tag, mount, measured):
    """Recover ENU←FCU from the configured print and the service's measured transform."""
    world = np.eye(4)
    layout = [tag["x"], tag["y"], tag.get("z", 0), 0, 0, np.radians(tag.get("yaw_deg", 0))]
    world[:3, :3], world[:3, 3] = camera_transform(layout, np.eye(4))
    estimated = world @ np.linalg.inv(mount @ measured)
    rotation, position = camera_transform(pose, np.eye(4))
    cosine = (np.trace(rotation.T @ estimated[:3, :3]) - 1) / 2
    return (np.linalg.norm(position - estimated[:3, 3]) * 1000, np.degrees(np.arccos(np.clip(cosine, -1, 1))))


def _tables(record):
    """Follow ground_station's confirmed table readbacks, leaving mere cache-use notices unchanged."""
    scene = record.manifest["scene"]
    initial = {
        tag["id"]: {"z": scene.get("ground_z", 0.0), **tag} for tag in scene.get("configured_tags", scene["tags"])
    }
    tables = [(-np.inf, initial)]
    for event in record.streams.get("events", []):
        if event["stage"] == "tag_cache" and event.get("csv"):
            entries = csv.DictReader(io.StringIO(event["csv"]))
            table = {int(row["tag_id"]): {k: float(row[k]) for k in ("x", "y", "z", "yaw_deg")} for row in entries}
            tables.append((record.manifest["started_ns"] + round(event["t"] * 1e9), table))
    return tables


def _tags(record, stream, frames, truth):
    """Count requested-ID misses even under complete cover. Prechecks return only a flag."""
    formal = stream == "results"
    tables = _tables(record) if formal else []
    corners, positions, rotations, fractions = [], [], [], []
    total = unmatched = partial = absent = hit = false = unexpected = unconfigured = accepted = 0
    for row in record.streams[stream]:
        if formal and row["kind"] != "tag":
            continue
        total += 1
        if formal:
            accepted += int(row["valid"])
        frame = frames.get(row["stamp_ns"], {})
        labels = frame.get("annotations", {})
        if not labels.get("valid"):
            unmatched += 1
            continue
        tags = {tag["id"]: tag for tag in labels["tags"]}
        target = row["tag_id"]
        if formal:
            delivered = frame.get("arrival_ns", row["stamp_ns"])
            configured = next(table for start, table in reversed(tables) if start <= delivered)
            seen = set(row["quality"]["seen_ids"])
            unexpected += len(seen - tags.keys())
            unconfigured += len(seen - configured.keys())
            detected = target in seen
        else:
            detected = row["visible"]
        if target not in tags:
            absent += 1
            false += int(detected)
            continue
        tag = tags[target]
        if not tag["in_frame"]:
            partial += 1
            continue
        fractions.append(1 - tag["occlusion"])
        hit += int(detected)
        estimate = row.get("estimate", {})
        if detected and estimate.get("id") == target:
            error = np.array(estimate["corners"]) - tag["corners"]
            corners.extend(np.linalg.norm(error, axis=1))
            if target in configured and frame["sample_ns"] in truth:
                position, rotation = _pose_error(
                    truth[frame["sample_ns"]],
                    configured[target],
                    np.asarray(record.manifest["calibration"]["T_fcu_camera"]),
                    estimate["camera_from_tag"],
                )
                positions.append(position)
                rotations.append(rotation)
    summary = {
        "samples": total,
        "unmatched": unmatched,
        "absent": absent,
        "partial": partial,
        "full": len(fractions),
        "detected": hit,
        "detection_rate": hit / len(fractions) if fractions else None,
        "false_target": false,
        "visible_fraction": stats(fractions),
    }
    if formal:
        summary.update(
            unexpected_ids=unexpected,
            unconfigured_ids=unconfigured,
            accepted=accepted,
            corner_error_px=stats(corners),
            position_error_mm=stats(positions),
            rotation_error_deg=stats(rotations),
        )
    return summary


def _score(record, summary):
    """Keep actual mission status separate from the batch's expected protection verdict."""
    if record.manifest["mode"] != "sitl":
        raise ValueError("闭环评分仅适用于 SITL 仿真记录")
    jobs = summary.get("jobs", [])
    line = evaluate(record)
    frames = {row["stamp_ns"]: row for row in record.streams["frames"]}
    truth = {row["stamp_ns"]: row["pose"] for row in record.streams["truth"]}
    events = record.streams["events"]
    recovered = [dict(row, elapsed_s=row["adopted_s"] - row["lost_s"]) for row in reacquisitions(events)]
    annotations = (frames.get(row["stamp_ns"], {}).get("annotations", {}) for row in record.streams["line_image"])
    lengths = [sum(part["length_m"] for part in label["lines"]) for label in annotations if label.get("valid")]
    visible = sum(length > 0 for length in lengths)
    line.update(
        adoption_rate=line["adopted"] / line["images"] if line.get("images") else None,
        visible_inputs=visible,
        visible_input_rate=visible / len(lengths) if lengths else None,
        visible_length_m=stats(lengths),
        losses=[row["t"] for row in events if row["stage"] == "line_gap"],
        reacquisitions=recovered,
    )
    # A failed calibration may have no physical solution to re-express.
    audit_jobs = [dict(job, transform_error=job.get("transform_error") or {}) for job in jobs]
    line["audit"] = audit.inspect(record, audit_jobs)
    return {
        "status": summary["status"],
        "landed": summary.get("landed"),
        "error": record.manifest.get("error"),
        "line": line,
        "precheck": _tags(record, "precheck", frames, truth),
        "formal": _tags(record, "results", frames, truth),
        "applied": sum(job["times"]["active"] is not None for job in jobs),
        "fused": sum(job["times"]["fused"] is not None for job in jobs),
        "released": sum(bool(job.get("camera_released")) for job in jobs),
    }


def score(path):
    """Read a single recording or the selected attempts named in a batch index."""
    records = batch_records(path) if (path / "batch.json").is_file() else [({}, path)]
    rows = {}
    for case, folder in records:
        row = rows[case.get("name", folder.name)] = {"record": folder.name}
        if case:
            row.update(
                outcome=case["outcome"],
                passed=case["passed"],
                unmet=case["unmet"],
                missing=case.get("missing", []),
                expected=case.get("expected"),
                batch_error=case.get("error"),
            )
        try:
            record = Recording(folder)
            summary = json.loads((folder / "metrics.json").read_text())
            row.update(_score(record, summary))
        except (OSError, KeyError, TypeError, ValueError, np.linalg.LinAlgError) as exc:
            row.update(score_error=str(exc))
    return rows
