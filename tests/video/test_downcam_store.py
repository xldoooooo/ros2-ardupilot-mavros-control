"""Check retention and file boundaries in an isolated aircraft recording directory."""

import json
from types import SimpleNamespace

import pytest

from video_service import downcam_store
from video_service.downcam_store import RESERVE, DowncamStore


@pytest.fixture
def store(tmp_path, monkeypatch):
    """Disk pressure is simulated independently of the host's own free space."""
    monkeypatch.setattr(downcam_store.shutil, 'disk_usage',
                        lambda _: SimpleNamespace(total=200 * 10**9, used=95 * 10**9, free=100 * 10**9))
    return DowncamStore(tmp_path / 'auto', 'uav003')


def flight(store, size=16):
    """Use sparse files so quota tests do not consume gigabytes on the host."""
    folder = store.begin(width=1920)
    with (folder / 'down_00000.mkv').open('wb') as movie:
        movie.truncate(size)
    (folder / 'frames.csv').write_text('stamp_ns\n')
    store.finish(frames=1)
    return folder


def test_settings_apply_atomically_and_survive_restart(store, monkeypatch):
    assert store.settings == {'enabled': False, 'cleanup': True, 'days': 30, 'quota_gb': 50}
    assert store.check()['used_bytes'] == 95 * 10**9
    saved = store.configure({'enabled': True, 'days': 45})
    for changes in ({'cleanup': 1}, {'days': False}, {'quota_gb': 0}, {'other': True}):
        with pytest.raises(ValueError):
            store.configure(changes)

    def fail(*_):
        raise OSError('disk full')

    monkeypatch.setattr(downcam_store, 'atomic_json', fail)
    with pytest.raises(OSError):
        store.configure({'enabled': False})
    assert store.settings == DowncamStore(store.root, 'uav003').settings == saved
    assert not DowncamStore(store.root, 'uav002').settings['enabled']


def test_broken_settings_never_enable_default_cleanup(store):
    old = flight(store, 51 * 10**9)
    (store.root / 'settings.json').write_text('{"enabled":true,')
    restored = DowncamStore(store.root, 'uav003')
    assert not restored.settings['cleanup'] and not restored.settings['enabled']
    assert '设置' in restored.check()['error'] and old.exists()
    restored.configure({'cleanup': True})
    assert not restored.check()['error'] and not old.exists()


def test_expiry_protection_and_download_pins(store, monkeypatch):
    old = flight(store)
    pinned = flight(store)
    kept = flight(store)
    store.protect(kept.name, True)
    store = DowncamStore(store.root, 'uav003')
    now = downcam_store.time.time()
    monkeypatch.setattr(downcam_store.time, 'time', lambda: now + 31 * 86400)
    recent = flight(store)
    active = store.begin()
    with store.download(pinned.name) as paths:
        assert {p.name for p in paths} == {'down_00000.mkv', 'flight.json', 'frames.csv'}
        with store.download(pinned.name):
            pass
        with pytest.raises(ValueError, match='下载'):
            store.protect(pinned.name, True)
        assert not store.check()['error']
        assert not old.exists() and recent.exists()
        for folder in (kept, pinned, active):
            with pytest.raises(ValueError):
                store.delete(folder.name)
        with pytest.raises(ValueError), store.download(active.name):
            pass
    store.protect(kept.name, False)
    store.check()
    assert not kept.exists() and not pinned.exists() and recent.exists() and active.exists()


def test_oldest_first_and_live_quota_even_with_cleanup_disabled(store):
    store.configure({'quota_gb': 1, 'cleanup': False})
    first = flight(store, 600_000_000)
    second = flight(store, 500_000_000)
    assert '配额' in store.check()['error'] and first.exists() and second.exists()
    store.configure({'cleanup': True})
    assert not store.check()['error'] and not first.exists() and second.exists()
    directory = store.begin()
    movie = directory / 'down_00000.mkv'
    with movie.open('wb') as stream:
        stream.truncate(600_000_000)
        assert not store.check()['error'] and not second.exists()
        stream.truncate(1_000_000_000)
        state = store.check()
        assert '配额' in state['error'] and state['recording_bytes'] >= 1_000_000_000
    assert movie.exists()


def test_auto_pinned_quota_stop_avoids_repeated_full_scans(store, monkeypatch):
    store.configure({'quota_gb': 1})
    folder = store.begin()
    with (folder / 'down_00000.mkv').open('wb') as stream:
        stream.truncate(1_000_000_000)
    store.finish(protected=True)
    assert '配额' in store.check()['error'] and folder.exists()

    def unexpected_scan():
        pytest.fail('No removable flights remain')

    monkeypatch.setattr(store, 'records', unexpected_scan)
    assert '配额' in store.check()['error']


def test_low_disk_rechecks_real_space_and_never_removes_active(store, monkeypatch):
    first = flight(store)
    second = flight(store)
    active = store.begin()
    store.check()
    disk = SimpleNamespace(total=100 * 10**9, used=80 * 10**9, free=RESERVE - 1)

    def usage(_):
        if not first.exists():
            disk.free = RESERVE + 1
        return disk

    monkeypatch.setattr(downcam_store.shutil, 'disk_usage', usage)
    assert not store.check()['error'] and second.exists() and not first.exists()
    store.protect(second.name, True)
    disk.free = RESERVE - 1
    monkeypatch.setattr(downcam_store.shutil, 'disk_usage', lambda _: disk)
    assert '10 GiB' in store.check()['error'] and second.exists() and active.exists()


def test_restart_exposes_interrupted_files_without_reusing_them(store):
    folder = store.begin(width=1920)
    (folder / 'down_00000.mkv').write_bytes(b'partial')
    restored = DowncamStore(store.root, 'uav003')
    row, = restored.records()
    assert row['id'] == folder.name and row['interrupted'] and not row['active']
    assert row['files'][0] == {'id': folder.name + '/down_00000.mkv',
                              'filename': 'down_00000.mkv', 'size_bytes': 7}
    assert restored.begin() != folder
    restored.finish()
    restored.delete(folder.name)
    assert not folder.exists()


def test_manual_data_unrelated_aircraft_and_links_never_enter_inventory(store, tmp_path):
    manual = tmp_path / 'manual.mkv'
    manual.write_bytes(b'original')
    linked = flight(store)
    (linked / 'down_00001.mkv').symlink_to(manual)
    mixed = flight(store)
    (mixed / 'notes.txt').write_text('manual')
    other = flight(store)
    manifest = other / 'flight.json'
    manifest.write_text(json.dumps(dict(json.loads(manifest.read_text()), aircraft_id='uav002')))
    alias = store.root / 'flight-20261224-170000-abcdef00'
    alias.symlink_to(other)
    copied = store.root / 'flight-20261224-170000-abcdef01'
    copied.mkdir()
    (copied / 'flight.json').symlink_to(manifest)
    assert not store.records()
    for name in (linked.name, mixed.name, other.name, alias.name, copied.name, '../', str(tmp_path)):
        with pytest.raises(ValueError):
            store.delete(name)
        with pytest.raises(ValueError), store.download(name):
            pass
    assert store.check()['recording_bytes'] == 0
    assert manual.read_bytes() == b'original' and (mixed / 'notes.txt').is_file()
