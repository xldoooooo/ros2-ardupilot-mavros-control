"""Exercise disk admission before any output, worker, vehicle transport or SFTP command."""

import os
from concurrent.futures import ThreadPoolExecutor
from threading import Barrier
from types import SimpleNamespace

import pytest

from visual_simulation import __main__ as cli
from visual_simulation import capacity
from visual_simulation.ue import exchange
from visual_simulation.ue.StrawberrySim.Source import storage_guard as guard


def space(monkeypatch, free, *, floor=100, limit=1000):
    """Model the ledger's disk without changing the free space on the test host."""
    monkeypatch.setattr(guard.shutil, "disk_usage", lambda p: SimpleNamespace(total=2000, free=free))
    monkeypatch.setattr(guard, "_policy", lambda *args: (floor, limit, []))


def test_shared_floor_rounding_and_concurrent_claims(tmp_path, monkeypatch):
    space(monkeypatch, 200)
    a, b = tmp_path / "a", tmp_path / "b"
    guard.claim([(a, 40), (b, 40)])
    assert not guard.DB.exists() and not a.exists()
    with pytest.raises(ValueError, match="盘余不足"):
        guard.claim([(a, 40), (b, 41)])
    gate = Barrier(2, timeout=10)

    def compete(path):
        gate.wait()
        try:
            guard.claim([(path, 41)], path.name)
        except ValueError as exc:
            assert "盘余不足" in str(exc)
            return False
        return True

    with ThreadPoolExecutor(2) as pool:
        assert sorted(pool.map(compete, (a, b))) == [False, True]
    guard.release("a")
    guard.release("b")
    with pytest.raises(RuntimeError, match="writer"), guard.reserve([(b, 80)]):
        raise RuntimeError("writer")
    guard.claim([(a, 80)])


def test_stale_reservations_and_existing_artifacts(tmp_path, monkeypatch, capsys):
    gb = guard.GB
    space(monkeypatch, 500 * gb, limit=100 * gb)
    monkeypatch.setattr(guard, "_policy", lambda *a: (0, 100 * gb, [tmp_path]))
    monkeypatch.setattr(guard, "_usage", lambda *a: 70 * gb)
    guard.claim([(tmp_path, 12 * gb)], "owner")
    assert "容量预警" in capsys.readouterr().err
    with pytest.raises(ValueError, match="临时数据预算"):
        guard.claim([(tmp_path, gb)])
    monkeypatch.setattr(guard, "_active", lambda *a: False)
    before = guard.DB.read_bytes()
    guard.claim([(tmp_path, 24 * gb)])
    assert guard.DB.read_bytes() == before
    with pytest.raises(ValueError, match="临时数据预算"):
        guard.claim([(tmp_path, 24 * gb + 1)])


def test_first_denied_launch_keeps_preview_available(tmp_path, monkeypatch):
    space(monkeypatch, 200)
    with pytest.raises(ValueError, match="盘余不足"):
        guard.claim([(tmp_path, 81)], "first")
    guard.claim([(tmp_path, 80)])


@pytest.mark.skipif(os.name != "posix", reason="POSIX block allocation and hard links")
def test_budget_ignores_links_and_other_directories(tmp_path):
    root = tmp_path / "managed"
    root.mkdir()
    f = root / "one"
    f.write_bytes(b"x" * 10000)
    (root / "two").hardlink_to(f)
    other = tmp_path / "archive"
    other.mkdir()
    archived = other / "saved"
    archived.write_bytes(b"frame")
    (root / "frames").symlink_to(other)
    (root / "cycle").symlink_to(tmp_path)
    assert guard._usage(root, f.stat().st_dev, set()) == f.stat().st_blocks * 512
    device = f.stat().st_dev
    used, spare = guard.usage([root, root / "frames"], device)
    assert used == (f.stat().st_blocks + archived.stat().st_blocks) * 512 and spare > 0
    with pytest.raises(ValueError, match="存储设备已变化"):
        guard.usage([root], device + 1)


@pytest.mark.parametrize("dry", [False, True])
def test_block_single_and_aggregate_before_any_output(tmp_path, monkeypatch, dry):
    monkeypatch.setattr(cli, "resources", lambda spec: [])
    monkeypatch.setattr(cli, "_execute", lambda *a: pytest.fail("started a writer"))
    monkeypatch.setattr(cli, "_parallel", lambda *a: pytest.fail("dispatched a batch"))
    monkeypatch.setattr(capacity, "_volume", lambda _: (1, 10**12))
    monkeypatch.setattr(capacity, "_LOG_BYTES", 0)
    monkeypatch.setattr(capacity, "_payload", lambda *a: ("sample", {"frames": 80}, {"frames": 1}))
    plan = tmp_path / "cases.yaml"
    plan.write_text("cases: [{name: a}, {name: b}]")
    folder = tmp_path / "run"
    opts = ["--output", str(folder)] + (["--preflight"] if dry else [])
    space(monkeypatch, 199)
    with pytest.raises(ValueError, match="盘余不足"):
        cli.main(["run", *opts])
    space(monkeypatch, 200)
    with pytest.raises(ValueError, match="盘余不足"):
        cli.main(["batch", str(plan), *opts])
    assert not folder.exists()


def test_unknown_space_is_not_permission_to_write(tmp_path, monkeypatch):
    def unavailable(_):
        raise OSError("unavailable")

    monkeypatch.setattr(capacity, "_volume", unavailable)
    folder = tmp_path / "failed"
    with pytest.raises(ValueError, match="可用空间未知"):
        cli.main(["run", "--output", str(folder)])
    assert not folder.exists()


def test_transfer_checks_receiving_end_before_sftp(tmp_path, monkeypatch):
    monkeypatch.setattr(exchange, "LOCAL", tmp_path)
    monkeypatch.setattr(exchange.hz, "preflight", lambda: None)
    monkeypatch.setattr(exchange.hz, "sftp", lambda *a: pytest.fail("unexpected SFTP"))
    monkeypatch.setattr(exchange, "_remote_hash", lambda p: "1" * 64 + "\n81")
    space(monkeypatch, 200)
    with pytest.raises(ValueError, match="盘余不足"):
        exchange.transfer("pull", "image.tar")
    assert not (tmp_path / "from-hz").exists()

    def reject(command):
        assert "--claim" in command and "--write F:/UE/Exchange 81" in command
        raise RuntimeError("remote budget")

    monkeypatch.setattr(exchange.hz, "ps", reject)
    monkeypatch.setattr(exchange, "_remote_hash", lambda p: "")
    (tmp_path / "from-ubuntu").mkdir()
    (tmp_path / "from-ubuntu/image.tar").write_bytes(b"x" * 81)
    with pytest.raises(RuntimeError, match="remote budget"):
        exchange.transfer("push", "image.tar")
