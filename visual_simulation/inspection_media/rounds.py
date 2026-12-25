"""Resident SITL inspection plans and evidence for a safe next sortie."""

from ..recording import write_json
from ..sitl.isolation import verify_sockets

# Each entry drives a new 02/03 over the same private server and flight graph.
REJECTED = ("failed_photo", "failed_video")
SCENARIOS = ("normal", "reconnect", "late_photo", *REJECTED)


def validate_rounds(cfg):
    """Ground recovery applies only to explicitly planned media failures."""
    cases = cfg.get("inspection_rounds", [])
    if not isinstance(cases, list) or any(case not in SCENARIOS for case in cases):
        raise ValueError(f"inspection_rounds 必须是场景列表，可选 {SCENARIOS}")
    if cases and not cfg.get("inspection"):
        raise ValueError("inspection_rounds 需要 inspection: true")


def aggregate(rows):
    """Retain every 0D even if a subsequent independent task succeeds."""
    return {
        "terminal": rows[-1]["terminal"], "terminals": [r["terminal"] for r in rows],
        "rounds": len(rows), "command_ids": [r.get("command_id") for r in rows],
        **{key: sum(r.get(key, 0) for r in rows) for key in ("photos", "frames", "dropped")},
    }


def save_round(rec, rows, summary):
    """Publish independently verifiable records before allowing the next 02."""
    rows.append(summary)
    report = aggregate(rows)
    write_json(rec.path / "media/summary.json", report)
    rec.update(inspections=rows, inspection=report)


def prepare_relaunch(mission):
    """Confirm landing and clear the previous calibration window, retaining active extnav."""
    from correction_interfaces.srv import ClearWindow

    node, ctrl = mission.node, mission.ctrl
    verify_sockets(mission.stack.processes, ctrl, node)
    snapshot = ctrl.snapshot()
    if snapshot.armed or not snapshot.on_ground or not snapshot.control_authority:
        raise RuntimeError("未确认上一轮可靠停桨落地及本会话控制权")
    mission.wait(lambda: (node.tag and node.tag.service_available and not node.tag.active
                          and not node.tag.automatic_owner and mission.telemetry.prearm),
                 60, "前轮校准资源释放及 SITL 飞前复检")
    tag, ext = node.tag, node.extnav
    last = mission.rec.manifest["inspections"][-1]
    if (not ext or not ext.correction_valid or not ext.final_sample_correction_valid
            or ext.odin_session_id != last["session"] or ext.final_sample_odin_session_id != last["session"]
            or ext.revision != last["revision"] or ext.final_sample_revision != ext.revision
            or tag.service_instance_id != last["service_instance"]
            or tag.application_state == tag.APPLICATION_UNKNOWN):
        raise RuntimeError("前轮定位最终样本、修正或服务身份变化，停止连续巡检")
    service = "/correction_service/clear_window"
    if node.count_services(service) != 1:
        raise RuntimeError("未确认唯一仿真滑窗清空服务")
    client = node.create_client(ClearWindow, service)
    try:
        mission.wait(client.service_is_ready, 6, "仿真滑窗清空服务")
        request = ClearWindow.Request(
            stamp=node.get_clock().now().to_msg(), source_id=ctrl.source_id, sequence=mission.sorties,
            expected_service_instance_id=tag.service_instance_id, expected_window_revision=tag.window_revision,
        )
        future = client.call_async(request)
        mission.wait(future.done, 6, "清空上一轮滑窗")
        result = future.result()
        if not result.accepted or result.service_instance_id != tag.service_instance_id:
            raise RuntimeError(f"上一轮滑窗未清空 {result.message}")
        mission.wait(lambda: (node.tag.service_instance_id == result.service_instance_id
                              and node.tag.window_revision == result.window_revision
                              and node.tag.window_count == 0), 6, "清空滑窗后读回")
        if node.extnav.revision != ext.revision or node.extnav.odin_session_id != ext.odin_session_id:
            raise RuntimeError("滑窗清空期间定位身份变化")
        mission.rec.event("inspection_reset", result.message, after=mission.sorties,
                          window_before=tag.window_count, window_after=node.tag.window_count,
                          window_revision=result.window_revision, session=ext.odin_session_id,
                          revision=ext.revision, service_instance=result.service_instance_id)
    finally:
        node.destroy_client(client)
    node.waypoint, node.last_leg = -1, None
    node.trigger = node.release = node.first_application = None
