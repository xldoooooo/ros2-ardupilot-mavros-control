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
from tests.support.qt import _close_window, _operational_snapshot
from visual_simulation.session import Session
from visual_simulation.sitl import station_link
from visual_simulation.station import StationWindow


@pytest.mark.parametrize("mode", ["off", "timed", "multi", "csv", "edited", "cache"])
def test_station_freezes_only_the_effective_table(tmp_path, monkeypatch, mode):
    """Manual requests keep point semantics and never mutate the physical scene."""
    app = QApplication.instance() or QApplication([])
    config = {"video": {"backend": "none"}} if mode == "off" else "timed" if mode == "timed" else "fuyang"
    client = Session(tmp_path, experiment=config)
    physical = deepcopy(client.scene["tags"])
    window = StationWindow(client, watch=False)
    window._timer.stop()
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
                window._import_tags()
                assert window._editor_route().tags[2].x == 1.5
                if mode == "edited":
                    panel.replace_waypoints((point._replace(x=.2),), "edited")
                    panel.replace_waypoints((point,), "undo", tags={2: route_tag})
                    assert window.bound_tags is None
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
            assert request["profile"] == [0, 2, 1] and not request["search"]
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
