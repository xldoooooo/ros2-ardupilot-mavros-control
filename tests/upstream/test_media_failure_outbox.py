"""Exercise failure notices and catalog polling in a single worker iteration."""

import io
import json

import pytest

from ground_station_core.ground_media_reader import GroundMediaReader


def _reader(tmp_path, snapshots):
    """Let the normal poller persist, send and read once without a background thread."""
    def observe(records, warning):
        snapshots.append((records, warning))
        reader._stop.set()
        reader._wake.set()

    reader = GroundMediaReader(observe, config_path=tmp_path / "media.json")
    return reader


def _notice(session, error="timeout"):
    return dict(aircraft_id="plane", session_id=session, source_id="station",
                mission_sequence=7, error=error, action="fail")


@pytest.mark.parametrize("failure", ["offline", "bad-json", "no-confirmation"])
def test_bad_post_does_not_hide_other_sessions_or_catalog(tmp_path, monkeypatch, failure):
    """A bad POST is retained, a second session is confirmed and GET still publishes."""
    calls, snapshots = [], []
    reader = _reader(tmp_path, snapshots)
    reader.fail_delivery(_notice("old"))
    reader.fail_delivery(_notice("new"))

    def respond(target, timeout):
        if isinstance(target, str):
            calls.append("GET")
            return io.StringIO('{"records":[{"id":"ready"}],"error":"disk warning"}')
        session = json.loads(target.data)["session_id"]
        calls.append(session)
        if session == "old":
            if failure == "offline":
                raise OSError("offline")
            return io.StringIO("{" if failure == "bad-json" else '{"ok":false}')
        return io.StringIO('{"state":"failed"}')

    monkeypatch.setattr("ground_station_core.ground_media_reader.urlopen", respond)
    reader._run()
    assert calls == ["old", "new", "GET"]
    records, warning = snapshots[0]
    assert records[0] == {"id": "ready"}
    assert "disk warning" in warning and "old" in warning
    assert json.loads(reader._spool_path.read_text()) == [_notice("old")]

    resumed = _reader(tmp_path, snapshots)
    resumed._restore_failures()
    assert list(resumed._pending_failures.values()) == [_notice("old")]


def test_old_reply_does_not_ack_newer_notice_for_same_session(tmp_path, monkeypatch):
    """An update can arrive on the UI thread while the worker waits for HTTP."""
    reader = _reader(tmp_path, [])
    reader.fail_delivery(_notice("same"))

    def respond(target, timeout):
        if isinstance(target, str):
            return io.StringIO('{"records":[]}')
        reader.fail_delivery(_notice("same", "updated"))
        return io.StringIO('{"ok":true}')

    monkeypatch.setattr("ground_station_core.ground_media_reader.urlopen", respond)
    reader._run()
    assert json.loads(reader._spool_path.read_text()) == [_notice("same", "updated")]
