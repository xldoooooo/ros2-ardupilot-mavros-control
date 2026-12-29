"""隔离上位机媒体后台，并为主窗口的业务动作提供替身。"""

import json
from functools import partial

import pytest

from ground_station_core.ground_media_reader import GroundMediaReader
from ground_station_core.upstream import service


@pytest.fixture
def make_window(tmp_path):
    """使用真实主窗、临时偏好及内存后端。"""
    from tests.support.qt import _window, _window_factory

    return partial(_window, factory=_window_factory(tmp_path))


@pytest.fixture(autouse=True)
def isolate_upstream_media_reader(tmp_path, monkeypatch):
    """会话测试不启动媒体轮询；独立reader测试保留真实线程实现。"""
    config = tmp_path / "isolated-media.json"
    config.write_text(json.dumps({"api_url": "http://media.invalid", "root": str(tmp_path / "media")}),
                      encoding="utf-8")
    monkeypatch.setenv("GROUND_MEDIA_CONFIG", str(config))
    # 即使未启动线程，通讯服务构造时也会另读仿真媒体配置。
    monkeypatch.setattr(service, "SimulationMedia",
                        partial(service.SimulationMedia, config_path=tmp_path / "simulation.json"))

    def session_reader(*args, **kwargs):
        """仅替换会话持有实例的启动入口，保留失败通知内存排队。"""
        reader = GroundMediaReader(*args, **kwargs)
        monkeypatch.setattr(reader, "start", lambda: None)
        return reader

    monkeypatch.setattr(service, "GroundMediaReader", session_reader)
