"""Exercise the fixed HZ producer-directory recovery path with a simulated cable only."""

import base64
import hashlib
import os
import shlex
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Barrier
from types import SimpleNamespace
from unittest.mock import ANY, MagicMock, Mock, patch

import pytest

from visual_simulation.ue import exchange

_NAME = "b-images-fuyang-01-a12bc34-001.tar"
_DATA = b"synthetic archive fixture"
_SHA = hashlib.sha256(_DATA).hexdigest()
_REMOTE_INFO = f"{_SHA}\n{len(_DATA)}"


@pytest.fixture
def cable(tmp_path, monkeypatch):
    """Replace every HZ entry point, including host and strict key preflight."""
    link = Mock()
    link.ps.return_value = SimpleNamespace(stdout=_REMOTE_INFO + "\n")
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
    assert f"--write F:/UE/Exchange {len(_DATA)}" in cable.ps.call_args_list[1].args[0]
    assert "[IO.File]::Move" in cable.ps.call_args_list[-2].args[0]
    assert _SHA in cable.ps.call_args_list[-2].args[0]
    assert "--release" in cable.ps.call_args.args[0]
    cable.ps.return_value.stdout = _REMOTE_INFO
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
    assert f"'{remote}/from-ubuntu/{_NAME}')" in cable.ps.call_args_list[-2].args[0]
    cable.ps.return_value.stdout = _REMOTE_INFO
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


@pytest.fixture
def batch_cable(tmp_path, monkeypatch):
    """Inspect the real OpenSSH argument construction, never starting a subprocess."""
    state = SimpleNamespace(masters=[], calls=[], marker="HZ-CABLE-OK", sha=_SHA, overlap=None)
    state.route = Mock(return_value=" dev enp5s0 ")
    outgoing = tmp_path / "Task10/from-ubuntu"
    outgoing.mkdir(parents=True)
    for name in (_NAME, "second.tar"):
        (outgoing / name).write_bytes(_DATA)

    def socket_path(args):
        assert {"HostName=10.10.10.2", "BindAddress=10.10.10.1", "HostKeyAlias=192.168.112.162",
                "StrictHostKeyChecking=yes", "BatchMode=yes", "ClearAllForwardings=yes"} <= set(args)
        control, = [Path(arg.split("=", 1)[1]) for arg in args if arg.startswith("ControlPath=")]
        assert control.is_absolute() and control.parent.stat().st_mode & 0o777 == 0o700
        return control

    def script(args):
        text = base64.b64decode(args[-1].split()[-1]).decode("utf-16-le")
        assert text.startswith(exchange.hz.GUARD)
        return text

    def start(args, **kwargs):
        assert "ControlMaster=yes" in args and "ControlPersist=no" in args and "ProxyCommand=none" in args
        assert "HZ-CABLE-OK" in script(args) and kwargs["stdin"] == subprocess.PIPE
        master = MagicMock()
        master.__enter__.return_value = master
        master.control = socket_path(args)
        master.stdout.readline.return_value = state.marker + "\n"
        master.poll.return_value = None
        state.masters.append(master)
        return master

    def run(args, **kwargs):
        assert "ProxyCommand=/bin/false" in args and "ControlMaster=no" in args and kwargs["check"]
        control = socket_path(args)
        if args[0] == "sftp":
            op = kwargs["input"].split()[0]
            if op == "ls":
                assert "SHA256SUMS.txt" in kwargs["input"] and "Build.bat" in kwargs["input"]
        else:
            command = script(args)
            op = "hash" if "$target=" in command else "mkdir" if "New-Item" in command else "publish"
            if "--claim" in command or "--release" in command:
                op = "claim" if "--claim" in command else "release"
            if op == "hash":
                assert "ReparsePoint" in command and "Task10/from-ubuntu" in command
                if state.overlap:
                    state.overlap.wait()
        state.calls.append((control, op))
        if op == "publish":
            assert "[IO.File]::Move" in command and _SHA in command
            state.sha = _SHA  # The server committed the upload before the reply was lost.
            raise subprocess.CalledProcessError(255, args)
        return SimpleNamespace(stdout=state.sha)

    monkeypatch.setattr(exchange, "LOCAL", tmp_path)
    monkeypatch.setattr(subprocess, "check_output", state.route)
    monkeypatch.setattr(subprocess, "Popen", start)
    monkeypatch.setattr(subprocess, "run", run)
    monkeypatch.setattr(Path, "is_socket", lambda path: any(path == m.control for m in state.masters))
    return state


def test_batch_cli_reuses_the_cable_only_after_validating_all_names(batch_cable):
    for names in ([_NAME, _NAME], [_NAME, "../bad.json"]):
        with pytest.raises(SystemExit):
            exchange.main(["push", "--task", "10", *names])
    with pytest.raises(SystemExit):
        exchange.main(["pull", "--own-archive", _SHA, _NAME, "second.tar"])
    assert not batch_cable.masters
    exchange.main(["push", "--task", "10", _NAME, "second.tar"])
    master, = batch_cable.masters
    assert batch_cable.calls == [(master.control, op) for op in ("ls", "hash", "hash")]


def test_batch_shares_only_preflight_and_rechecks_after_disconnect(batch_cable):
    state = batch_cable
    with exchange.Batch() as batch:
        state.overlap = Barrier(2, timeout=10)
        with ThreadPoolExecutor(max_workers=2) as pool:
            jobs = [pool.submit(exchange.transfer, "push", name, task=10, batch=batch) for name in (_NAME, "second.tar")]
            assert [job.result() for job in jobs] == [_SHA, _SHA]
        first, = state.masters
        assert state.calls == [(first.control, op) for op in ("ls", "hash", "hash")]
        state.overlap = None
        first.poll.return_value = 255
        state.marker = "wrong host"
        with pytest.raises(RuntimeError, match="核验"):
            exchange.transfer("push", _NAME, task=10, batch=batch)
        assert state.route.call_count == len(state.masters) == 2 and len(state.calls) == 3
        state.route.return_value = " dev wlan0 "
        with pytest.raises(RuntimeError, match="wlan0"):
            exchange.transfer("push", _NAME, task=10, batch=batch)
        assert len(state.masters) == 2
    state.masters[-1].terminate.assert_called_once()
    assert all(not master.control.parent.exists() for master in state.masters)


def test_batch_never_replays_a_lost_publish_reply(batch_cable):
    state = batch_cable
    state.sha = ""
    with exchange.Batch() as batch:
        with pytest.raises(RuntimeError, match="未重投"):
            exchange.transfer("push", _NAME, task=10, batch=batch)
        first, = state.masters
        assert state.calls == [(first.control, op) for op in ("ls", "hash", "claim", "mkdir", "put", "publish", "release")]
        assert exchange.transfer("push", _NAME, task=10, batch=batch) == _SHA
        second = state.masters[1]
        assert first.control != second.control and state.route.call_count == 2
        assert state.calls[7:] == [(second.control, "ls"), (second.control, "hash")]
    for master in state.masters:
        master.terminate.assert_called_once()
        master.__exit__.assert_called_once()
    with pytest.raises(RuntimeError, match="Batch"):
        exchange.transfer("push", _NAME, task=10, batch=batch)
