"""Exercise the inherited editor, immutable route table and actual station packets offline."""

import json
import socket
import time
from copy import deepcopy
from dataclasses import replace
from unittest.mock import Mock

import pytest
from PySide6.QtWidgets import QApplication, QFileDialog

from ground_station_core.waypoint_io import RouteTag, Waypoint
from tests.support.qt import _close_window, _operational_snapshot, _wait_for
from visual_simulation.session import Session
from visual_simulation.sitl import station_link


@pytest.mark.parametrize("mode", ["off", "timed", "multi", "csv", "edited", "cache"])
def test_station_freezes_only_the_effective_table(tmp_path, monkeypatch, mode, prepared_window):
    """Manual requests keep point semantics and never mutate the physical scene."""
    app = QApplication.instance() or QApplication([])
    config = {"video": {"backend": "none"}} if mode == "off" else "timed" if mode == "timed" else "fuyang"
    client = Session(tmp_path, experiment=config)
    physical = deepcopy(client.scene["tags"])
    window = prepared_window(client)
    point = Waypoint(.1, 0., 1.2, 0., is_inspection=True, is_calibration=True, calibration_tag_id=2)
    route_tag = RouteTag(.1, 0., 0., 0., .18)
    local, peer = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
    with local, peer:
        peer.settimeout(1)
        try:
            client.id, client.path, client.channel = "ui", tmp_path, local
            client.client_instance, client.connection_generation = 5, 2
            client._received_at = time.monotonic()
            client._snapshot = replace(
                _operational_snapshot(armed=True), lease_owner=client.source_id, lease_client_instance=5,
                waypoint_configuration_locked=True, flight_strategy=station_link.Strategy.STRAIGHT,
                locked_reference_generator=station_link.Generator.TRAPEZOIDAL_PROFILE,
                locked_tracking_controller=station_link.Tracker.TRAJECTORY_PD_DOB,
            )
            window._connection_mode, window._environment_active = "simulation", True
            panel = window.waypoints
            panel.replace_waypoints((point,), "route", tags={} if mode == "cache" else {2: route_tag})
            if mode in ("csv", "edited"):
                path = tmp_path / "bound.csv"
                path.write_text("tag_id,x,y,z,yaw_deg,size_m\n2,1.5,0,0,0,0.22\n")
                monkeypatch.setattr(QFileDialog, "getOpenFileName", lambda *_: (str(path), ""))
                window._refresh()
                window._simulation.research.import_tags()
                assert window._editor_route().tags[2].x == 1.5
                if mode == "edited":
                    panel.replace_waypoints((point._replace(x=.2),), "edited")
                    panel.replace_waypoints((point,), "undo", tags={2: route_tag})
                    assert window._simulation.research.bound_tags is None
            window._refresh()
            app.processEvents()
            assert panel.send_button.isEnabled()
            panel.send_button.click()
            if mode == "off":
                assert client.number == 0
                assert "关闭校准" in window.activity_banner.message_label.text()
                return
            request = json.loads(peer.recv(262144))
            assert request["points"] == [list(point)]
            if mode == "csv":
                assert request["tags"] == {"2": [1.5, 0., 0., 0., .22]}
            elif mode in ("multi", "edited"):
                assert request["tags"] == {"2": list(route_tag)}
            else:
                assert not request["tags"]
            assert request["profile"] == [0, 2, 1, 0] and not request["search"]
            assert client.scene["tags"] == physical
        finally:
            client._received_at = None
            _close_window(window)


def test_timed_calibration_never_contacts_tag_service(tmp_path):
    client = Session(tmp_path, experiment="timed")
    assert set(client.strategies) == {"straight"}
    point = Waypoint(0., 0., 1., 0., is_calibration=True)
    mission = Mock(options=client.options)
    station_link._configure(mission, (point,), {}, 1)
    with pytest.raises(ValueError, match="不写入"):
        station_link._configure(mission, (point,), {"0": []}, 2)
    assert not mission.node.method_calls


def test_file_picker_cannot_rebind_after_edit_and_undo(tmp_path, monkeypatch, prepared_window):
    """Nested Qt events may have changed the route while the CSV dialog was open."""
    client = Session(tmp_path)
    window = prepared_window(client)
    tools = window._simulation.research
    path = tmp_path / "tags.csv"
    path.write_text("tag_id,x,y,z,yaw_deg,size_m\n0,-0.05,0,0,0,0.15\n")

    def modify(*args):
        panel = window.waypoints
        points = panel.waypoints
        panel.replace_waypoints(points[:1], "edit")
        panel.replace_waypoints(points, "undo")
        return str(path), ""

    try:
        client.id, client.path = "ui", tmp_path
        client._snapshot = _operational_snapshot(armed=False)
        client._received_at = time.monotonic()
        window._refresh()
        assert tools.import_csv.isEnabled()
        monkeypatch.setattr(QFileDialog, "getOpenFileName", modify)
        tools.import_csv.trigger()
        assert not tools.bound_tags and "未绑定" in window.activity_banner.message_label.text()
        assert not client.number
    finally:
        _close_window(window)


def test_cli_uses_frozen_experiment_and_observation_stays_local(tmp_path, monkeypatch, prepared_window):
    """A viewer error must not dispatch commands, change the actual draft or enable hardware."""
    prefs = tmp_path / "isolated-simulation.json"
    text = json.dumps({"options": {"business": True}, "drafts": {"fuyang": {}}})
    prefs.write_text(text)
    client = Session(tmp_path, experiment={"strategy": "line", "correction": "multi", "tag_search": True})
    window = prepared_window(client)
    tools = window._simulation.research
    try:
        client.id, client.path = "cli", tmp_path
        client._snapshot = _operational_snapshot(armed=False)
        client._received_at = time.monotonic()
        window._refresh()
        assert window.waypoints.selected_strategy() == station_link.Strategy.LINE_FOLLOW
        assert window.waypoints.tag_search.isEnabled()
        assert not window.operations.hardware_button.isEnabled()
        assert not window.operations.communication_test_button.isEnabled()
        window._initialize_hardware()
        window._test_hardware_communication()
        window._auto_connect_hardware()
        assert window._ros is client and window._simulation.blocks_commands
        monkeypatch.setattr(client, "open_workbench", Mock(side_effect=OSError("no viewer")))
        tools.viewer.trigger()
        assert "no viewer" in window.activity_banner.message_label.text()
        window.waypoints.tag_search.setChecked(True)
        window._refresh()
        draft = json.loads((tmp_path / "draft.json").read_text())
        assert draft["profile"] == [3, 2, 1, 0] and draft["search"] and not client.number
        window._simulation.save()
        assert prefs.read_text() == text
        assert len(window.waypoints.waypoints) == len(client.scene["waypoints"])
    finally:
        _close_window(window)


def test_stale_actions_and_unavailable_imaging_cannot_send(tmp_path, monkeypatch, prepared_window):
    client = Session(tmp_path, experiment="timed")
    window = prepared_window(client)
    tools = window._simulation.research
    send = Mock()
    monkeypatch.setattr(client, "_send", send)
    try:
        client.id, client.path = "timed", tmp_path
        client._snapshot = _operational_snapshot(armed=False)
        client._received_at = time.monotonic()
        window._refresh()
        assert not window.waypoints.tag_search.isEnabled()
        tools.inject("hide_tags")
        tools.inject("camera_stop")
        send.assert_not_called()
        tools.inject("odin_outage")
        send.assert_called_once_with("inject", action="odin_outage", duration_s=2)
        monkeypatch.setattr(window, "_confirm_action", lambda *a, **kw: True)
        window._stop_simulation()
        _wait_for(lambda: not window._simulation.active)
        tools.inject("odin_freeze")
        assert send.call_count == 1 and not window._simulation.active
        assert all(a.text() != "科研操作" for a in window._simulation.info.menu().actions())
        assert window.preview.layer_actions["cloud"].text() == "感知点云"
    finally:
        _close_window(window)
