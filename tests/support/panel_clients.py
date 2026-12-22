"""相机与标记校准主窗、独立面板共用的离线客户端，不创建 ROS 或真实设备连接。"""

from __future__ import annotations

from typing import Any


class _FakeCorrectionClient:
    """不创建 DDS participant 的 2.0 面板客户端替身。"""

    def __init__(self) -> None:
        self.started = 0
        self.closed = 0
        self.start_requests: list[tuple[int, int, int, bool, str, int, int]] = []
        self.stop_requests: list[tuple[str, str]] = []
        self.clear_requests: list[tuple[str, int]] = []
        self.apply_saved_requests: list[tuple[str, int, int]] = []
        self.current_status: dict[str, Any] = {
            "correction": {
                "fresh": True,
                "interface_version": "2.0",
                "service_available": True,
                "service_instance_id": "instance-test",
                "window_revision": 0,
                "window_size": 5,
                "window_count": 0,
                "success_count": 0,
                "next_calibration": 1,
                "window_state": "empty",
                "window_message": "窗口为空",
                "keyframes": [],
                "active": False,
                "state": "idle",
                "operation": "none",
                "message": "服务空闲；下视相机关闭",
                "application_state": "none",
                "candidate_saved": False,
                "candidate_valid": False,
                "candidate_stale": False,
            },
            "extnav": {
                "fresh": True,
                "interface_version": "2.0",
                "service_available": True,
                "odin_available": True,
                "valid": False,
                "session": "odin-test",
                "revision": 0,
                "last_event": "identity passthrough",
                "reference_mode": "local_identity_origin",
                "lever_arm_m": (0.06, -0.03, 0.05),
                "final_sample_available": True,
                "final_sample_valid": False,
                "final_sample_revision": 0,
                "final_sample_session": "odin-test",
                "final_sample_reference_mode": "local_identity_origin",
            },
            "raw": {
                "fresh": True,
                "age_seconds": 0.1,
                "x_m": 1.0,
                "y_m": 2.0,
                "z_m": 0.1,
                "yaw_deg": 3.0,
            },
            "corrected": {
                "fresh": True,
                "age_seconds": 0.1,
                "x_m": 1.0,
                "y_m": 2.0,
                "z_m": 0.1,
                "yaw_deg": 3.0,
            },
            "pose_fcu": {
                "fresh": True,
                "age_seconds": 0.1,
                "x_m": 1.1,
                "y_m": 2.1,
                "z_m": 0.1,
                "yaw_deg": 3.2,
            },
            "final": {
                "fresh": True,
                "age_seconds": 0.2,
                "x_m": 1.2,
                "y_m": 2.2,
                "z_m": 0.1,
                "yaw_deg": 3.3,
            },
            "result": {},
            "startup_error": "",
        }

    def start(self) -> None:
        self.started += 1

    def close(self) -> None:
        self.closed += 1

    def status(self) -> dict[str, Any]:
        return self.current_status

    def request_tags(self, *, save=False, csv="", service_instance_id="",
                     window_revision=0, callback=None) -> None:
        """模拟当前飞机的配置读取，避免 UI 测试创建真实 DDS。"""
        if callback:
            callback({"accepted": True, "csv": csv if save else
                      "tag_id,x,y,z,yaw_deg,size_m\n0,0,0,0,0,0.1\n",
                      "service_instance_id": "instance-test",
                      "config_path": "/aircraft/correction/tag_pose.csv", "message": "ok"}, "")

    def request_start(
        self,
        operation: int,
        tag_id: int,
        window_size: int,
        apply: bool,
        instance: str,
        window_revision: int,
        extnav_revision: int,
        callback=None,
    ) -> None:
        self.start_requests.append(
            (
                operation,
                tag_id,
                window_size,
                apply,
                instance,
                window_revision,
                extnav_revision,
            )
        )
        if callback is not None:
            callback({"accepted": True, "job_id": "job-test", "message": "ok"}, "")

    def request_stop(self, job_id: str, instance: str, callback=None) -> None:
        self.stop_requests.append((job_id, instance))
        if callback is not None:
            callback({"accepted": True, "message": "stopping"}, "")

    def request_clear(self, instance: str, revision: int, callback=None) -> None:
        self.clear_requests.append((instance, revision))
        if callback is not None:
            callback({"accepted": True, "message": "cleared"}, "")

    def request_apply_saved(
        self, instance: str, window_revision: int, extnav_revision: int, callback=None
    ) -> None:
        self.apply_saved_requests.append((instance, window_revision, extnav_revision))
        if callback is not None:
            callback({"accepted": True, "job_id": "apply-job", "message": "ok"}, "")


class _FakeOnboardVideoClient:
    """不创建 DDS participant 的三模式面板测试替身。"""

    def __init__(self) -> None:
        self.started = 0
        self.closed = 0
        self.state_requests: list[bool] = []
        self.snapshot_requests = 0
        self.current_status: dict[str, object] = {
            "interface_version": "3.2",
            "service_available": True,
            "running": True,
            "state": "running",
            "rtsp_url": "rtsp://aircraft.test:8554/camera",
        }

    def start(self) -> None:
        self.started += 1

    def close(self) -> None:
        self.closed += 1

    def status(self) -> dict[str, object]:
        return dict(self.current_status)

    def request_state(self, enabled: bool, callback=None) -> None:
        self.state_requests.append(enabled)
        if callback is not None:
            callback({"accepted": True}, "")

    def request_snapshot(self, callback=None) -> None:
        self.snapshot_requests += 1
        if callback is not None:
            callback({"published": True}, "")
