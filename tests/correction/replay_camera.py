"""Order the two halves of the real shared-camera handshake on a private Unix socket."""

from contextlib import closing
from dataclasses import replace
from pathlib import Path
import socket
from uuid import uuid4

import pytest

from correction_service import shared_camera as camera
from correction_service.config import load_camera_profile


@pytest.mark.integration
@pytest.mark.parametrize("reject_first", [False, True], ids=["query-first", "rejection-first"])
def test_calibration_diagnostic_survives_peer_close(monkeypatch, reject_first):
    """A queued calibration rejection must reach the reader whichever side runs first."""
    profile = load_camera_profile(Path(__file__).resolve().parents[2] / "config/aircraft/simulation/correction")
    # Non-device names cannot start the UVC worker, even on unintended reconnect.
    profile = replace(profile, camera=replace(profile.camera, device=f"synthetic-{uuid4().hex}"))
    wrong = replace(profile, lens_controls={"gain": 127})
    source = camera.Source(profile)
    with socket.socket(socket.AF_UNIX) as listener:
        listener.bind(camera._address(profile))
        listener.listen()
        with closing(camera.Reader(wrong)) as reader, listener.accept()[0] as peer:
            def reject():
                """Run the real rejection and verify its bytes without consuming them."""
                source.serve(peer)
                assert "标定".encode() in reader.sock.recv(1024, socket.MSG_PEEK)

            if reject_first:
                reject()
            else:
                # At the first reply read, the actual query has already been sent.
                read = camera._read

                def read_after_query(sock, size):
                    if sock is reader.sock and peer.fileno() != -1:
                        reject()
                    return read(sock, size)

                monkeypatch.setattr(camera, "_read", read_after_query)
            with pytest.raises(RuntimeError, match="标定"):
                reader.latest()
