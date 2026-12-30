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
