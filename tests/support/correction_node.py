"""在独立 ROS 域和仿真配置副本上创建实际校准服务节点。"""

import shutil
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

# 只复制仿真档案，所有测试写入均落在本次临时目录。
CONFIG_DIR = Path(__file__).resolve().parents[2] / "config" / "aircraft" / "simulation" / "correction"


@pytest.fixture
def correction_node(monkeypatch, tmp_path):
    """在 localhost-only 独立 domain 创建不启动相机的真实节点实例。"""
    import rclpy
    from correction_service.node import CorrectionServiceNode, _ExtnavSnapshot
    from rclpy.context import Context
    from rclpy.parameter import Parameter

    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    context = Context()
    rclpy.init(args=[], context=context, domain_id=226)
    config_dir = tmp_path / "node-profile" / "correction"
    shutil.copytree(CONFIG_DIR, config_dir)
    shutil.copy2(CONFIG_DIR.parent / "odin_extrinsics.yaml", config_dir.parent / "odin_extrinsics.yaml")
    settings_path = config_dir / "general_settings.yaml"
    settings = yaml.safe_load(settings_path.read_text())
    settings["logging"]["directory"] = str(tmp_path / "logs")
    settings_path.write_text(yaml.safe_dump(settings))
    node = CorrectionServiceNode(
        context=context,
        parameter_overrides=[Parameter("config_dir", value=str(config_dir))],
    )
    node._extnav = _ExtnavSnapshot(
        received_monotonic=time.monotonic(),
        interface_version="2.0",
        service_available=True,
        odin_available=True,
        odin_session_id="odin-a",
        correction_valid=False,
        revision=0,
        lever_arm_m=node.config.fcu_reference.lever_arm_m.copy(),
        installation_rpy=np.zeros(3),
    )
    yield node
    node.close()
    node.destroy_node()
    context.shutdown()
