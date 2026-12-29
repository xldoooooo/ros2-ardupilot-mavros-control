"""Restart evidence is scoped to one attempt, without Qt or ROS."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from ground_station_core import navigation_restart
from ground_station_core.models import VehicleSnapshot


@pytest.mark.parametrize("loss", ["onboard_available", "connected", "lease_active"])
def test_clear_prevents_a_late_recovery_from_confirming_a_new_attempt(monkeypatch, loss):
    clock = SimpleNamespace(now=20.0)
    monkeypatch.setattr(navigation_restart, "time", SimpleNamespace(monotonic=lambda: clock.now))
    ready = VehicleSnapshot(onboard_available=True, connected=True, lease_active=True,
                            control_authority=True, navigation_frame="odom", navigation_ready=True)
    restart = navigation_restart.NavigationRestart()
    restart.start("odom", same_mode=True)
    assert restart.observe(replace(ready, **{loss: False})) is None
    restart.clear()
    assert restart.target is None and restart.observe(ready) is None
    restart.start("odom", same_mode=True)
    clock.now += 3
    assert restart.observe(ready) is None and restart.target == "odom"
    assert restart.observe(replace(ready, **{loss: False}, control_authority=False)) is None
    assert restart.observe(replace(ready, navigation_ready=False)) is None
    assert restart.observe(ready) == (True, "机载服务已重新连接并恢复控制权，请核对 odom 定位和原点")
    assert restart.target is None and restart.observe(ready) is None
