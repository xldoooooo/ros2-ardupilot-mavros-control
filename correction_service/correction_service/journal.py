"""correction_service 轮转服务日志和逐任务 JSONL 审计记录。"""

from __future__ import annotations

import json
import logging
import math
import threading
from datetime import datetime, timezone
from logging.handlers import RotatingFileHandler
from pathlib import Path
from typing import Any

from .config import LoggingSettings

# 日志盘故障时走标准警告通道，不再写回同一目录。
_DIAGNOSTICS = logging.getLogger("correction_audit")


def _json_safe(value: Any) -> Any:
    """递归把非有限浮点投影为 null，保证每行都是严格 JSON。"""
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return value


def configure_service_logger(settings: LoggingSettings) -> logging.Logger:
    """建立模块私有轮转日志，重复构造节点时不叠加 handler。"""
    logger = logging.getLogger("correction_service")
    logger.setLevel(logging.INFO)
    logger.propagate = False
    for handler in tuple(logger.handlers):
        handler.close()
        logger.removeHandler(handler)
    try:
        settings.directory.mkdir(parents=True, exist_ok=True)
        handler = RotatingFileHandler(
            settings.directory / "correction_service.log",
            maxBytes=settings.service_log_max_bytes,
            backupCount=settings.service_log_backups,
            encoding="utf-8",
        )
    except OSError as exc:
        _DIAGNOSTICS.warning("校准日志目录不可写，改用标准错误输出：%s", exc)
        handler = logging.StreamHandler()
    handler.setFormatter(
        logging.Formatter("%(asctime)s %(levelname)s %(threadName)s %(message)s")
    )
    logger.addHandler(handler)
    return logger


class JobJournal:
    """每行一个结构化事件，保留 Tag、候选、质量、ACK 和错误。"""

    def __init__(self, directory: Path, job_id: str) -> None:
        """保留预期日志路径，目录故障不影响校准服务。"""
        timestamp = datetime.now().astimezone().strftime("%Y%m%d-%H%M%S")
        self.path = directory / f"job-{timestamp}-{job_id}.jsonl"
        self._lock = threading.Lock()
        self._failed = False
        try:
            self.path.parent.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            self._warn_once(exc)

    def _warn_once(self, exc: Exception) -> None:
        """持续写满时只告警一次，避免逐帧刷屏。"""
        if not self._failed:
            _DIAGNOSTICS.warning("校准审计未写入 %s：%s", self.path, exc)
            self._failed = True

    def record(self, event: str, **fields: Any) -> None:
        """业务事件尽力记录，磁盘和 JSON 编码故障不能中止应用、结果发布或释放。"""
        try:
            self.write(event, **fields)
        except (OSError, ValueError, TypeError) as exc:
            self._warn_once(exc)
        else:
            self._failed = False

    def write(self, event: str, **fields: Any) -> None:
        """原子追加一个 UTF-8 JSON 对象并立即刷盘。"""
        record = {
            "timestamp": datetime.now(timezone.utc).astimezone().isoformat(),
            "event": event,
            **fields,
        }
        encoded = json.dumps(
            _json_safe(record),
            ensure_ascii=False,
            sort_keys=True,
            allow_nan=False,
        )
        with self._lock, self.path.open("a", encoding="utf-8") as stream:
            stream.write(encoded + "\n")
            stream.flush()
