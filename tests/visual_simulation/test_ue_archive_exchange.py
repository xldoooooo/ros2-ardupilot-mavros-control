"""Exercise the fixed HZ producer-directory recovery path with a simulated cable only."""

import hashlib
import os
import shlex
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import ANY, Mock, patch

import pytest

from visual_simulation.ue import exchange

_NAME = "b-images-fuyang-01-a12bc34-001.tar"
_DATA = b"synthetic archive fixture"
_SHA = hashlib.sha256(_DATA).hexdigest()


@pytest.fixture
def cable(tmp_path, monkeypatch):
    """Replace every HZ entry point, including host and strict key preflight."""
    link = Mock()
    link.ps.return_value = SimpleNamespace(stdout=_SHA + "\n")
    monkeypatch.setattr(exchange, "LOCAL", tmp_path)
    for method in ("preflight", "ps", "sftp"):
        monkeypatch.setattr(exchange.hz, method, getattr(link, method))
    return link


def test_exchange_own_archive_verifies_before_download_and_repeated_pull(tmp_path, cable, capsys):
    local = tmp_path / "from-ubuntu" / _NAME
    remote = f"{exchange.REMOTE}/from-ubuntu/{_NAME}"

    def receive(lines):
        line, = lines
        method, source, destination = shlex.split(line)
        assert method == "get" and source == "/" + remote
        temp = Path(destination)
        assert temp.name == _NAME and temp.parent.parent == local.parent
        assert not local.exists()
        temp.write_bytes(_DATA)

    cable.sftp.side_effect = receive
    with patch.object(Path, "chmod", autospec=True, side_effect=Path.chmod) as permissions:
        exchange.main(["pull", "--own-archive", _SHA, _NAME])
    permissions.assert_called_once_with(ANY, 0o600)
    assert permissions.call_args.args[0].name == _NAME
    assert capsys.readouterr().out.strip() == f"{_SHA} {_NAME}"
    assert [call[0] for call in cable.mock_calls] == ["preflight", "ps", "sftp"]
    script, = cable.ps.call_args.args
    assert f"$target='{remote}'" in script and "ReparsePoint" in script and "-Algorithm SHA256" in script
    assert "New-Item" not in script
    assert local.read_bytes() == _DATA
    # Windows st_mode exposes the read-only attribute, not the effective ACL.
    if os.name == "posix":
        assert local.stat().st_mode & 0o777 == 0o600
    assert not (tmp_path / "from-hz").exists()
    assert exchange.transfer("pull", _NAME, own_archive=_SHA) == _SHA
    assert cable.preflight.call_count == 2 and cable.ps.call_count == 2
    cable.sftp.assert_called_once()


@pytest.mark.parametrize("name", [
    "b-images-invalid.tar", "b-images-test-01.tar", "b-images-test-1234.tar", "b-images-test-001.zip",
    "b-images-Test-001.tar", "b-other-test-001.tar", "b-images-...-001.tar", "b-images-001.tar",
    "../" + _NAME, "from-ubuntu/" + _NAME, _NAME + ".partial", _NAME + "\n",
])
def test_exchange_rejects_unscoped_recovery_names(cable, name):
    with pytest.raises(ValueError):
        exchange.transfer("pull", name, own_archive=_SHA)
    assert not cable.mock_calls


@pytest.mark.parametrize("digest", ["", "1"*63, "2"*65, "z"*64, "A"*64, _SHA + "\n", " " + _SHA])
def test_exchange_rejects_noncanonical_known_digest(cable, digest):
    with pytest.raises(ValueError):
        exchange.transfer("pull", _NAME, own_archive=digest)
    assert not cable.mock_calls


@pytest.mark.parametrize("name", ["b-jiande-record-a12bc34.tar", "b-fuyang-complete-f3cc461.tar"])
def test_exchange_replay_uses_its_own_name_scope_and_pins_remote_digest(tmp_path, cable, name):
    with pytest.raises(ValueError):
        exchange.transfer("pull", name, own_archive=_SHA)
    with pytest.raises(ValueError):
        exchange.transfer("pull", name, own_replay=_SHA, own_archive=_SHA)
    for other in (_NAME, "b-fuyang-record-123.tar", "b-other-record-a12bc34.tar", name + ".partial"):
        with pytest.raises(ValueError):
            exchange.transfer("pull", other, own_replay=_SHA)
    with pytest.raises(ValueError):
        exchange.transfer("push", name, own_replay=_SHA)
    assert not cable.mock_calls
    with pytest.raises(RuntimeError, match="SHA-256"):
        exchange.transfer("pull", name, own_replay="0"*64)
    cable.sftp.assert_not_called()

    def receive(lines):
        method, source, target = shlex.split(lines[0])
        assert method == "get" and source == f"/{exchange.REMOTE}/from-ubuntu/{name}"
        Path(target).write_bytes(_DATA)

    cable.sftp.side_effect = receive
    exchange.main(["pull", "--own-replay", _SHA, name])
    assert (tmp_path / "from-ubuntu" / name).read_bytes() == _DATA
    assert exchange.transfer("pull", name, own_replay=_SHA) == _SHA
    cable.sftp.assert_called_once()


def test_exchange_recovery_is_pull_only_and_still_requires_cable(cable):
    for argv in (["push", "--own-archive", _SHA, _NAME], ["pull", "--own", _SHA, _NAME],
                 ["pull", "--own-archive", _SHA, _NAME, "other.tar"],
                 ["pull", "--own-replay", _SHA, "--own-archive", _SHA, _NAME],
                 ["pull", "--own-replay", _SHA, "--own-replay", _SHA, _NAME],
                 ["pull", "--own-archive", _SHA, "--own-archive", _SHA, _NAME]):
        with pytest.raises(SystemExit) as error:
            exchange.main(argv)
        assert error.value.code == 2
    assert not cable.mock_calls
    cable.preflight.side_effect = RuntimeError("wrong host")
    with pytest.raises(RuntimeError, match="wrong host"):
        exchange.transfer("pull", _NAME, own_archive=_SHA)
    cable.ps.assert_not_called()
    cable.sftp.assert_not_called()


def test_exchange_refuses_wrong_remote_or_local_before_sftp(tmp_path, cable):
    local = tmp_path / "from-ubuntu" / _NAME
    local.parent.mkdir()
    local.write_bytes(_DATA)
    cable.ps.return_value.stdout = "0"*64
    with pytest.raises(RuntimeError, match="SHA-256"):
        exchange.transfer("pull", _NAME, own_archive=_SHA)
    cable.ps.return_value.stdout = ""
    with pytest.raises(FileNotFoundError):
        exchange.transfer("pull", _NAME, own_archive=_SHA)
    cable.ps.return_value.stdout = _SHA
    local.write_bytes(b"retained")
    with pytest.raises(FileExistsError):
        exchange.transfer("pull", _NAME, own_archive=_SHA)
    assert local.read_bytes() == b"retained"
    cable.sftp.assert_not_called()


def test_exchange_rejects_existing_symlink_or_directory_without_connecting(tmp_path, cable):
    local = tmp_path / "from-ubuntu" / _NAME
    local.parent.mkdir()
    local.symlink_to(tmp_path / "missing")
    with pytest.raises(ValueError, match="符号链接"):
        exchange.transfer("pull", _NAME, own_archive=_SHA)
    other = local.with_name(_NAME.replace("001", "002"))
    other.mkdir()
    with pytest.raises(FileExistsError):
        exchange.transfer("pull", other.name, own_archive=_SHA)
    assert not cable.mock_calls


@pytest.mark.parametrize("fault", ["truncated", "symlink", "concurrent"])
def test_exchange_never_publishes_unverified_or_replaces_another_receiver(tmp_path, cable, fault):
    local = tmp_path / "from-ubuntu" / _NAME

    def receive(lines):
        temp = Path(shlex.split(lines[0])[-1])
        if fault == "concurrent":
            temp.write_bytes(_DATA)
            local.write_bytes(b"concurrent receiver")
        elif fault == "symlink":
            other = tmp_path / "unrelated"
            other.write_bytes(_DATA)
            temp.symlink_to(other)
        else:
            temp.write_bytes(_DATA[:4])

    cable.sftp.side_effect = receive
    with pytest.raises(FileExistsError if fault == "concurrent" else RuntimeError):
        exchange.transfer("pull", _NAME, own_archive=_SHA)
    if fault == "concurrent":
        assert local.read_bytes() == b"concurrent receiver"
    else:
        assert not local.exists() and not local.is_symlink()


def test_exchange_push_still_uses_ubuntu_and_default_pull_still_uses_hz(tmp_path, cable):
    local = tmp_path / "from-ubuntu" / _NAME
    local.parent.mkdir()
    local.write_bytes(_DATA)
    cable.ps.return_value.stdout = ""
    assert exchange.transfer("push", _NAME) == _SHA
    put, = cable.sftp.call_args.args[0]
    assert put.startswith(f'put "{local}" "/{exchange.REMOTE}/from-ubuntu/{_NAME}.')
    assert "[IO.File]::Move" in cable.ps.call_args.args[0]
    assert _SHA in cable.ps.call_args.args[0]
    cable.ps.return_value.stdout = _SHA
    cable.sftp.side_effect = lambda lines: Path(shlex.split(lines[0])[-1]).write_bytes(_DATA)
    assert exchange.transfer("pull", _NAME) == _SHA
    get, = cable.sftp.call_args.args[0]
    assert get.startswith(f'get "/{exchange.REMOTE}/from-hz/{_NAME}"')
    assert (tmp_path / "from-hz" / _NAME).read_bytes() == _DATA


def test_task_separates_both_producers_and_preserves_existing_deliveries(tmp_path, cable):
    legacy = tmp_path / "from-ubuntu" / _NAME
    legacy.parent.mkdir()
    legacy.write_bytes(b"previous task")
    local = tmp_path / "Task10/from-ubuntu" / _NAME
    local.parent.mkdir(parents=True)
    local.write_bytes(_DATA)
    remote = "F:/UE/Exchange/Task10"
    cable.ps.return_value.stdout = ""
    exchange.main(["push", "--task", "10", _NAME])
    check = cable.ps.call_args_list[0].args[0]
    assert f"@('F:/UE/Exchange','{remote}',$dir,$target)" in check
    assert "ReparsePoint" in check and exchange.REMOTE not in check
    put, = cable.sftp.call_args.args[0]
    assert put.startswith(f'put "{local}" "/{remote}/from-ubuntu/{_NAME}.')
    assert f"'{remote}/from-ubuntu/{_NAME}')" in cable.ps.call_args.args[0]
    cable.ps.return_value.stdout = _SHA
    assert exchange.transfer("pull", _NAME, task=10, own_archive=_SHA) == _SHA
    assert f"$target='{remote}/from-ubuntu/{_NAME}'" in cable.ps.call_args.args[0]
    cable.sftp.assert_called_once()
    cable.sftp.side_effect = lambda lines: Path(shlex.split(lines[0])[-1]).write_bytes(_DATA)
    assert exchange.transfer("pull", _NAME, task=10) == _SHA
    get, = cable.sftp.call_args.args[0]
    assert get.startswith(f'get "/{remote}/from-hz/{_NAME}"')
    assert (tmp_path / "Task10/from-hz" / _NAME).read_bytes() == _DATA
    cable.ps.return_value.stdout = "0"*64
    with pytest.raises(FileExistsError):
        exchange.transfer("push", _NAME, task=10)
    assert cable.sftp.call_count == 2 and legacy.read_bytes() == b"previous task"
    assert local.read_bytes() == _DATA and not (tmp_path / "from-hz").exists()


def test_task_rejects_unsafe_numbers_paths_and_redirects_before_preflight(tmp_path, cable):
    for task in (True, False, 0, -1, 10.0, "10", "../10", "10/other", "10';exit"):
        with pytest.raises(ValueError, match="任务号"):
            exchange.transfer("pull", _NAME, task=task)
    for arg in ("", "010", "0", "-1", "+10", "10_1", "１０", "10\n", "../10", "10';exit"):
        with pytest.raises(SystemExit) as exc:
            exchange.main(["pull", "--task", arg, _NAME])
        assert exc.value.code == 2
    with pytest.raises(ValueError, match="文件名"):
        exchange.transfer("pull", "../" + _NAME, task=10)
    (tmp_path / "Task10").symlink_to(tmp_path, target_is_directory=True)
    with pytest.raises(ValueError, match="符号链接"):
        exchange.transfer("pull", _NAME, task=10)
    assert not cable.mock_calls
