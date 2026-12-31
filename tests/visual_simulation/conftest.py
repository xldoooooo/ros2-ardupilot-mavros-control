"""Keep offline launch tests independent of other agents' live recordings and leases."""

from types import SimpleNamespace

import pytest


@pytest.fixture(autouse=True)
def simulation_storage(tmp_path, monkeypatch):
    """Use a per-test ledger outside the recording directory under test."""
    from visual_simulation import capacity
    from visual_simulation.ue.StrawberrySim.Source import storage_guard

    # The mocked ground_station worker never writes the 30 minutes of video it must budget for.
    disk = SimpleNamespace(disk_usage=lambda _: SimpleNamespace(total=2**40, free=2**39))
    monkeypatch.setattr(capacity, "shutil", disk)
    monkeypatch.setattr(storage_guard, "shutil", disk)
    monkeypatch.setattr(storage_guard, "LOCAL", tmp_path)
    monkeypatch.setattr(storage_guard, "DB", tmp_path.parent / (tmp_path.name + ".sqlite3"))


@pytest.fixture
def prepared_window(monkeypatch):
    """Drive the actual CLI startup through the primary window, without creating a worker."""
    from tests.support.qt import _application
    from visual_simulation.station import create_window

    app = _application()

    def create(session, *, watch=False):
        started = []

        def initialize(_status, done):
            started.append(done)
            return True

        monkeypatch.setattr(session, "initialize_simulation", initialize)
        session.draft, session.revision = None, 0
        window = create_window(session, watch)
        window._timer.stop()
        window.show()
        app.processEvents()
        assert len(started) == 1 and window._ros is session
        assert not session.worker and not window._auto_connect_timer.isActive()
        assert window._upstream.snapshot().state == "离线仿真" and window._upstream._thread is None
        started[0](True, "模拟就绪")
        return window

    return create
