"""Protect originals across pathname reuse and recovery of pre-fingerprint upload queues."""

from contextlib import closing
import os
import sqlite3
from unittest.mock import Mock, patch

import pytest

from tests.video.support import replace_upload
from video_service.media_store import file_hash
from video_service.media_transfer import UploadQueue


def queue(tmp_path):
    """Keep all queue and media data inside one isolated temporary directory."""
    return UploadQueue(tmp_path / 'cache', 'simulation', 'unused', '/unused', retain_seconds=0)


@pytest.mark.parametrize('operation', ['upload', 'cleanup'])
@pytest.mark.parametrize('reuse', ['rename', 'overwrite'])
def test_reused_original_with_same_size_and_mtime_is_not_transferred_or_deleted(tmp_path, operation, reuse):
    """Replacing and rewriting in place both preserve length and can restore mtime."""
    path = tmp_path / 'recording.mp4'
    path.write_bytes(b'original')
    before = path.stat()
    with closing(queue(tmp_path)) as old:
        old.enqueue(path, 'video', 'old')
        if operation == 'cleanup':
            old.set_delivery('old', 'ready')
    replacement = tmp_path / 'next.mp4' if reuse == 'rename' else path
    replacement.write_bytes(b'new clip')
    os.utime(replacement, ns=(before.st_mtime_ns, before.st_mtime_ns))
    if reuse == 'rename':
        replacement.replace(path)
    after = path.stat()
    assert (before.st_size, before.st_mtime_ns) == (after.st_size, after.st_mtime_ns)
    assert (before.st_ino, before.st_ctime_ns) != (after.st_ino, after.st_ctime_ns)
    with closing(queue(tmp_path)) as current:
        current._ssh = Mock()
        current._rsync = Mock()
        current.tick()
        assert path.read_bytes() == b'new clip'
        current._rsync.assert_not_called()
        record, = current.records()
        assert 'changed' in record['error']


@pytest.mark.parametrize('operation', ['upload', 'cleanup'])
@pytest.mark.parametrize('history', ['unsent', 'different_hash', 'same_hash'])
def test_original_recovery_requires_old_queue_evidence(tmp_path, operation, history):
    """Before file identities, only previously attempted transfers recorded a digest."""
    path = tmp_path / 'recording.mp4'
    path.write_bytes(b'original')
    original = path.stat()
    with closing(queue(tmp_path)) as old:
        old.enqueue(path, 'video', 'old')
        row, = old.records()
        row.pop('source_identity')
        if history == 'unsent':
            row.pop('source_mtime_ns')
            row['size'] = 0
        else:
            row.update(attempts=1, sha256=file_hash(path))
        replace_upload(old, row)
        if operation == 'cleanup':
            old.set_delivery('old', 'ready')

    if history == 'unsent':
        path.write_bytes(b'new and much larger')
    elif history == 'different_hash':
        path.write_bytes(b'replaced')
        os.utime(path, ns=(original.st_mtime_ns, original.st_mtime_ns))
    payload = path.read_bytes()
    with closing(queue(tmp_path)) as current:
        current._ssh = Mock()
        current._rsync = Mock()

        def hash_without_blocking_writers(source):
            with closing(sqlite3.connect(current.root / 'uploads.sqlite3', timeout=0)) as other:
                other.execute('BEGIN IMMEDIATE')
                other.rollback()
            return file_hash(source)

        with patch('video_service.media_transfer.file_hash', side_effect=hash_without_blocking_writers) as digest:
            if operation == 'cleanup':
                current.db.execute('BEGIN')
                current._cleanup()
                digest.assert_not_called()
                current.db.rollback()
                current._cleanup()
                if history == 'different_hash':
                    current._cleanup()
            else:
                current.tick()
        if history == 'same_hash':
            assert not current.records()[0]['error']
            if operation == 'cleanup':
                assert not path.exists()
            else:
                assert current.records()[0]['state'] == 'awaiting_ack'
                assert current._rsync.call_args_list[0].args[0] == path
        else:
            assert path.read_bytes() == payload
            current._rsync.assert_not_called()
            assert current.records()[0]['error']
        if history != 'unsent':
            digest.assert_called_once_with(path)


def test_unverifiable_legacy_source_does_not_disable_sibling(tmp_path):
    """An older unverified item must not fail the whole session or starve another file."""
    path = tmp_path / 'first.jpg'
    path.write_bytes(b'first')
    with closing(queue(tmp_path)) as old:
        old.enqueue(path, 'image', 'round')
        row, = old.records()
        row.pop('source_identity')
        row.pop('source_mtime_ns')
        replace_upload(old, dict(row, size=0))
    with closing(queue(tmp_path)) as current:
        other = tmp_path / 'next.jpg'
        other.write_bytes(b'next')
        current.enqueue(other, 'image', 'round')
        current._ssh = Mock()
        current._rsync = Mock()
        current.tick()
        current._rsync.assert_not_called()
        current.tick()
        assert current._rsync.call_args_list[0].args[0] == other
        first, second = current.records()
        assert first['state'] == 'needs_attention' and first['error']
        assert second['state'] == 'awaiting_ack'
