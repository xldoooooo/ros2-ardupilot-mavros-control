"""只读航线预览的实机标记表、仿真示例与坐标依据。独立于校准窗口的编辑草稿。"""

from __future__ import annotations

import queue
import threading
from typing import TYPE_CHECKING

from ..config import HARDWARE_DOMAIN_ID, PROJECT_ROOT, SIMULATION_DOMAIN_ID
from ..models import VehicleSnapshot

if TYPE_CHECKING:
    from correction_service.config import TagPose

# 仅给 ground_station 的 SITL 画布提供示意点，不写入仿真校准服务或飞机配置。
_SIMULATION_TAGS = PROJECT_ROOT / "examples" / "sitl-preview-tags.csv"

# extnav 对有效修正的实际水平参考。任务高度仍是 FCU local。
_TAG_XY = "tag_world_xy_local_z"


def _client_for_hardware():
    """只在实机会话显式查看标记时加载可选校准包。"""
    from correction_service.ros_client import CorrectionPanelClient

    return CorrectionPanelClient(domain_id=HARDWARE_DOMAIN_ID)


def _parse_response(responses: queue.SimpleQueue, payload: dict, error: str) -> None:
    """客户端回调线程内复用校准包解析器，避免在 Qt 循环首次加载数值库。"""
    tags = {}
    usable = None
    if not error and payload.get("accepted"):
        try:
            from correction_service.config import parse_tag_csv
            from correction_service.tag_dictionary import dictionary_ids

            tags = parse_tag_csv(payload.get("csv", ""))
            if ids := dictionary_ids():
                usable = sorted(tag for tag in tags if tag in ids)
        except (ImportError, OSError, ValueError) as exc:
            error = f"标记表不可用 · {exc}"
    responses.put((payload, error, tags, usable))


def _alignment(snapshot: VehicleSnapshot, correction: dict, extnav: dict) -> str:
    """只信同一自动任务、窗口、Odin 会话与最终样本，不由 ACK 推断融合。"""
    if not snapshot.navigation_ready or not snapshot.local_position_valid:
        return "未对齐 · 定位无效"
    if snapshot.calibration_active:
        return "未对齐 · 校准中"
    job = snapshot.calibration_job_id
    if not job:
        return "未对齐 · 尚未自动校准"
    if job != correction.get("job_id") or job != extnav.get("job_id"):
        return "未对齐 · 未核对同机任务"
    # 当前接口没有融合标志。只接受机载明确的完成回读，未知文案时保留未对齐示意。
    if not snapshot.calibration_detail.startswith("自动校准完成，飞控已融合"):
        return "未对齐 · 飞控融合未确认"
    session = correction.get("service_session")
    if not (
        extnav.get("fresh") and extnav.get("service_available") and extnav.get("odin_available")
        and session and session == correction.get("window_session") == extnav.get("session")
        and session == extnav.get("final_sample_session")
        and correction.get("window_saved") and correction.get("extnav_applied")
        and extnav.get("valid") and extnav.get("final_sample_available")
        and extnav.get("final_sample_valid") and extnav.get("revision") is not None
        and correction.get("revision") == extnav.get("revision") == extnav.get("final_sample_revision")
        and extnav.get("reference_mode") == extnav.get("final_sample_reference_mode") == _TAG_XY
    ):
        return "未对齐 · 修正依据不足"
    return ""


class PreviewTags:
    """在 Qt 刷新时消费只读结果；跨会话、服务重启或版本变化立即撤销旧数据。"""

    def __init__(self) -> None:
        self.table: dict[int, TagPose] = {}
        self.source = ""
        self.reason = "未读取"
        self._client = None
        self._simulation = False
        self._key = None
        self._error = ""
        self._responses = queue.SimpleQueue()

    @property
    def aligned(self) -> bool:
        """有可信的水平参考时才显示实心标记、关联线和间距。"""
        return bool(self.table) and not self.reason

    def invalidate(self) -> None:
        """抛弃回调队列本身，防止相同版本重新读取时收到上次请求的结果。"""
        self.table = {}
        self.source = ""
        self._simulation = False
        self._key = None
        self._error = ""
        self._responses = queue.SimpleQueue()

    def close(self) -> None:
        """断开只读订阅，服务发现期间不能阻塞主窗 100 ms 刷新。"""
        if self._client is not None:
            threading.Thread(target=self._client.close, daemon=True).start()
            self._client = None
        self.invalidate()

    def _load_simulation(self) -> None:
        """仿真只读取一次示例表，可用标记表的刷新按钮重读。"""
        if self._simulation:
            return
        self.close()
        self._simulation = True
        try:
            from correction_service.config import parse_tag_csv

            self.table = parse_tag_csv(_SIMULATION_TAGS.read_text(encoding="utf-8-sig"))
        except (ImportError, OSError, ValueError) as exc:
            self.reason = f"SITL 标记表示例不可用 · {exc}"
            return
        self.source = str(_SIMULATION_TAGS)
        self.reason = "未对齐 · SITL 示例"

    def refresh(self, snapshot: VehicleSnapshot, mode: str, domain_id: int | None) -> None:
        """仿真表仅在明确的仿真域与 odom 下显示，实机绝不以示例补齐。"""
        if mode == "simulation" and domain_id == SIMULATION_DOMAIN_ID and snapshot.navigation_frame == "odom":
            self._load_simulation()
            return
        if self._simulation:
            self.close()
        if mode not in ("hardware", "simulation"):
            reason = "需启动仿真或连接实机"
        elif snapshot.navigation_frame != "odom":
            reason = "map 不支持 Tag 校准"
        elif mode == "simulation":
            reason = "未核对仿真通信域"
        elif not snapshot.onboard_available or not snapshot.connected or snapshot.endpoint_conflict:
            reason = "飞机连接不可用或冲突"
        elif domain_id != HARDWARE_DOMAIN_ID:
            reason = "未核对通信域"
        else:
            reason = ""
        if reason:
            if self._client is not None or self._error:
                self.close()
            self.reason = reason
            return

        try:
            if self._client is None and not self._error:
                self._client = _client_for_hardware()
                self._client.start()
            if self._client is not None:
                self._poll(snapshot, self._client.status())
        except Exception as exc:  # noqa: BLE001 - 可选模块缺失或旧版本客户端不能中断飞行状态刷新。
            self.close()
            self._error = f"标记表不可用 · {exc}"
        if self._error:
            self.reason = self._error

    def _poll(self, snapshot: VehicleSnapshot, status: dict) -> None:
        """检查只读请求前后的实例和窗口版本，避免在换机或切换配置后沿用坐标。"""
        correction = status.get("correction", {})
        instance = correction.get("service_instance_id")
        revision = correction.get("window_revision")
        fingerprint = correction.get("config_fingerprint")
        if not (
            status.get("domain_id") == HARDWARE_DOMAIN_ID and correction.get("fresh")
            and correction.get("service_available") and instance and revision is not None
            and fingerprint
        ):
            if self._key is not None:
                self.invalidate()
            self.reason = status.get("startup_error") or "等待有效校准服务"
            return
        key = instance, revision, fingerprint, correction.get("service_session")
        if self._key != key:
            self.invalidate()
            self._key = key
            self.reason = "读取标记表中…"
            responses = self._responses
            self._client.request_tags(
                save=False, service_instance_id=instance, window_revision=revision,
                callback=lambda payload, error: _parse_response(responses, payload, error),
            )
        if not self._responses.empty():
            payload, error, tags, usable = self._responses.get_nowait()
            if error or not payload.get("accepted"):
                self._error = error or payload.get("message") or "读取失败"
            elif (payload.get("service_instance_id"), payload.get("window_revision")) != key[:2]:
                self._error = "实例或版本不一致，请刷新"
            # 旧服务发布全表；新服务只发布字典可识别的完整子集。
            elif ("configured_tag_ids" not in correction
                  or sorted(correction["configured_tag_ids"]) not in (sorted(tags), usable)):
                self._error = "标记表与生效 ID 不一致"
            else:
                self.table = tags
                if not usable:
                    self._error = "未对齐 · 字典不可用或无可识别的 Tag"
                self.source = (
                    f"域 {HARDWARE_DOMAIN_ID} · 服务 {instance} · 窗口 {revision}\n"
                    f"{payload.get('config_path', '')}\n配置 {fingerprint}"
                )
        if self.table:
            self.reason = _alignment(snapshot, correction, status.get("extnav", {}))
