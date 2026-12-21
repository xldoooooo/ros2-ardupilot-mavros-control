"""Read the production calibration journal on the timeline's wall clock.

Keep the decision and its source intact. In particular a service result does
not establish that an extnav ACK, a matching final sample or fusion occurred.
"""

import json
from datetime import datetime

STAGES = {
    "job_started": ("job", "校准服务建立作业"),
    "camera_ready": ("camera_ready", "相机已就绪"),
    "sample_accepted": ("sample", "生产服务接收样本"),
    "candidate_frozen": ("estimate", "服务冻结候选变换"),
    "extnav_request_sent": ("apply_request", "提交 extnav 修正"),
    "extnav_applied_ack": ("ack", "extnav 返回应用应答"),
    "window_committed": ("window", "服务提交滑窗"),
    "window_cleared": ("clear", "服务清空滑窗"),
    "job_finished": ("job_finished", "服务本次作业结束"),
}


def read_journals(directory, start_ns, offsets):
    """Tail complete lines from job logs, grouping even events preceding ROS callbacks."""
    for path in sorted(directory.glob("job-*.jsonl")):
        job = "" if "-service-" in path.name else path.stem.rsplit("-", 1)[-1]
        position, context = offsets.get(path, (0, {"job": job}))
        with path.open("rb") as stream:
            stream.seek(position)
            for line in stream:
                if not line.endswith(b"\n"):
                    break
                position += len(line)
                data = json.loads(line)
                event = data.get("event")
                if event not in STAGES:
                    continue
                stage, label = STAGES[event]
                if event == "job_started":
                    context.update(
                        tag_id=data["expected_tag_id"],
                        session=data["odin_session_id"],
                        operation=data["operation"].upper(),
                        instance=data["service_instance_id"],
                        window_revision=data["window_revision"],
                        revision=data["extnav_revision"],
                    )
                stamp = round(datetime.fromisoformat(data["timestamp"]).timestamp() * 1e6) * 1000
                fields = dict(
                    context,
                    t=(stamp - start_ns) * 1e-9,
                    stage=stage,
                    detail=data.get("message", label),
                    stamp_ns=stamp,
                    journal=path.name,
                )
                if event == "candidate_frozen":
                    fields["transform"] = data["candidate"]["correction"]
                if event == "sample_accepted":
                    fields.update(
                        image_stamp_ns=data["image_stamp_ns"],
                        match_ms=data["odom_match_error_ms"],
                        source=data["odom_time_source"],
                        correction=data["single_tag_correction"],
                    )
                for key in (
                    "revision",
                    "window_revision",
                    "extnav_untouched",
                    "outcome",
                    "resources_released",
                    "expected_fcu_jump",
                ):
                    if key in data:
                        fields[key] = data[key]
                if "extnav_revision" in data:
                    fields["revision"] = data["extnav_revision"]
                for key in ("window", "window_before"):
                    if key in data:
                        fields[key] = [row["tag_id"] for row in data[key]]
                yield fields
        offsets[path] = (position, context)


def read_fusion(directory, start_ns, offsets):
    """Observe the flight controller's own sparse gate diagnostics, not reconstructed votes."""
    for path in directory.glob("onboard-control-diagnostics-*.log"):
        with path.open("rb") as stream:
            position = offsets.get(path, 0)
            stream.seek(position)
            for line in stream:
                if not line.endswith(b"\n"):
                    break
                position += len(line)
                if not line.startswith(b"[CALIBRATION_FUSION]"):
                    continue
                row = dict(pair.split("=", 1) for pair in line.decode().split() if "=" in pair)
                try:
                    stamp = int(row["event_ns"])
                    fields = {
                        k: float(row[k]) for k in ("elapsed_s", "stable_s", "xy_error_m", "yaw_error_rad")
                    }
                    for k in ("speeds_mps", "post_apply_ms", "ages_ms"):
                        fields[k] = [float(v) for v in row[k].strip("()").split(",")]
                    yield dict(
                        stage="fusion_sample",
                        t=(stamp - start_ns) * 1e-9,
                        stamp_ns=stamp,
                        detail="机载融合门限实测",
                        revision=int(row["revision"]),
                        **fields,
                    )
                except (KeyError, ValueError):
                    # Older optional log formats cannot be promoted to evidence.
                    continue
            offsets[path] = position
