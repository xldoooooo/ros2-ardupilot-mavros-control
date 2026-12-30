"""Exercise the loopback acceptance peer with real transports and an inert command sink."""

import shutil
import time
from ftplib import FTP, error_perm
from functools import partial
from io import BytesIO

import pytest

from ground_station_core.event_log import EventLog
from ground_station_core.models import VehicleSnapshot
from ground_station_core.upstream import service
from ground_station_core.upstream.route_adapter import adapt_route
from ground_station_core.upstream.simulation_media import SimulationMedia
from tests.support.simulation_peer import simulation_peer


def _wait(check):
    deadline = time.monotonic() + 10
    while not check():
        if time.monotonic() >= deadline:
            pytest.fail("Timed out waiting for loopback transport")
        time.sleep(.05)


@pytest.mark.integration
@pytest.mark.skipif(not all(map(shutil.which, ["mediamtx", "ffmpeg", "ffprobe"])), reason="MediaMTX and FFmpeg")
def test_private_station_peer(monkeypatch):
    """Check exact WS acknowledgements, local route adaptation and read-only sample access."""
    with simulation_peer() as peer:
        for key, value in peer.env.items():
            monkeypatch.setenv(key, value)
        monkeypatch.setattr(service, "SimulationMedia", partial(SimulationMedia, config_path=peer.media_config))
        inbox = []
        station = service.UpstreamCommunicationService(event_log=EventLog(), on_command=inbox.append)
        station.observe_vehicle(VehicleSnapshot(connected=True, onboard_available=True), "simulation")
        try:
            station.connect(peer.url, peer.client)
            assert peer.connected.wait(5)
            peer.send("02", type=0)
            staged = peer.send("02")
            executed = peer.send("03")
            peer.send("03", id=executed)
            _wait(lambda: sum("commandNo" in r for r in peer.reports) >= 3)
            assert [r["id"] for r in peer.reports if "commandNo" in r] == [staged, executed, executed]
            assert [cmd.command_id for cmd in inbox] == [staged, executed]
            route = inbox[0]
            copy = adapt_route(route.waypoints, route.point_indexes, route.photo_nos,
                               route.raw_payload["routeId"], directory=peer.profile_dir)
            assert copy.point_indexes == (1, 0, 2, 97)
            assert copy.photo_nos == ("plain", "", "photo-A", "photo-B")
            assert [(p.is_inspection, p.is_calibration) for p in copy.waypoints] == [
                (False, False), (False, True), (True, True), (True, False),
            ]
            peer.disconnect()
            station.restart(peer.url, peer.client)
            assert peer.connected.wait(5)
            peer.send("03", id=executed)
            _wait(lambda: sum(r.get("id") == executed for r in peer.reports) == 3)
            assert len(inbox) == 2
            media = station._simulation_media
            assert peer.download(media.photo_path()) == peer.picture.read_bytes()
            assert peer.download(media.completion_payload()["videoPath"]) == peer.video.read_bytes()
            with FTP(timeout=3) as ftp:
                ftp.connect("127.0.0.1", peer.ftp_port)
                ftp.login()
                with pytest.raises(error_perm):
                    ftp.storbinary("STOR forbidden", BytesIO(b"test"))
            assert not peer.stream_ready()
            media.start()
            _wait(peer.stream_ready)
            media.stop()
            _wait(lambda: not peer.stream_ready())
        finally:
            station.stop()
    assert not peer.root.exists()
