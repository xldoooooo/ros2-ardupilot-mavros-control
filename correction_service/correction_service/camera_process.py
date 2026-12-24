"""统一管理开流后的镜头控制和标定核验。"""

from __future__ import annotations

import logging
import re
import shutil
import subprocess
import time

from .config import CameraSettings

_CONTROL_VALUE = re.compile(r":\s*(-?\d+)(?:\s|$)")

# 自动曝光模式切换和写曝光值后需要短暂稳定，时序与 video_service 实机路径一致。
_LENS_CONTROL_SETTLE_SECONDS = 0.2


def parse_v4l2_control_value(output: str) -> int:
    """解析 `name: value`，允许 v4l2-ctl 在数值后附带枚举说明。"""
    matched = _CONTROL_VALUE.search(str(output))
    if matched is None:
        raise ValueError(f"无法解析 V4L2 控制读回：{str(output).strip()}")
    return int(matched.group(1))


class CameraProcessError(RuntimeError):
    """相机被占用、驱动失败或镜头参数未能读回。"""


class LensControls:
    """仅由共享采集端在首帧之后写入配置并核对最终读回。"""

    def __init__(self, settings: CameraSettings, lens_controls: dict[str, int]) -> None:
        self._settings = settings
        self._lens_controls = dict(lens_controls)
        self._logger = logging.getLogger("shared_camera")

    def apply_lens_controls(self) -> dict[str, int]:
        """开流后分步写入并最终读回全部镜头参数，任一不一致即失败。"""
        executable = shutil.which("v4l2-ctl")
        if executable is None:
            raise CameraProcessError("找不到 v4l2-ctl，无法锁定标定镜头参数")
        for name, expected in self._lens_controls.items():
            try:
                changed = subprocess.run(
                    [
                        executable,
                        "-d",
                        self._settings.device,
                        "--set-ctrl",
                        f"{name}={expected}",
                    ],
                    capture_output=True,
                    text=True,
                    timeout=3.0,
                    check=False,
                )
                if changed.returncode != 0:
                    raise CameraProcessError(
                        f"镜头参数 {name} 写入失败：{changed.stderr.strip()}"
                    )
                if name in {"auto_exposure", "exposure_time_absolute"}:
                    time.sleep(_LENS_CONTROL_SETTLE_SECONDS)
            except subprocess.TimeoutExpired as exc:
                raise CameraProcessError(f"镜头参数 {name} 操作超时") from exc

        # 全部写入后再逐项读回，避免只验证尚未被后续控制项影响的瞬时值。
        actual_controls: dict[str, int] = {}
        for name, expected in self._lens_controls.items():
            try:
                readback = subprocess.run(
                    [executable, "-d", self._settings.device, "--get-ctrl", name],
                    capture_output=True,
                    text=True,
                    timeout=3.0,
                    check=False,
                )
            except subprocess.TimeoutExpired as exc:
                raise CameraProcessError(f"镜头参数 {name} 操作超时") from exc
            if readback.returncode != 0:
                raise CameraProcessError(
                    f"镜头参数 {name} 读回失败：{readback.stderr.strip()}"
                )
            try:
                actual = parse_v4l2_control_value(readback.stdout)
            except ValueError as exc:
                raise CameraProcessError(
                    f"镜头参数 {name} 读回格式异常：{readback.stdout.strip()}"
                ) from exc
            if actual != expected:
                raise CameraProcessError(
                    f"镜头参数 {name} 读回 {actual}，期望 {expected}"
                )
            actual_controls[name] = actual
        self._logger.info("下视相机镜头参数已全部写入并读回确认：%s", actual_controls)
        return actual_controls
