"""Protect originals across pathname reuse and recovery of pre-fingerprint upload queues."""

from contextlib import closing
import os
from unittest.mock import Mock

import pytest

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
