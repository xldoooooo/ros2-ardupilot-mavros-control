"""Remote publication order, retry deadlines and persisted FTP receipts, without I/O."""

import hashlib
import json
from pathlib import Path
from typing import NamedTuple
from urllib.parse import quote


# Defer only the failed file. Other photos and videos remain eligible on the next poll.
REMOTE_FTP_RETRY_SECONDS = 5.0


class PublishedFile(NamedTuple):
    """The local file identity and remote path from a confirmed receipt."""

    path: str
    size: int | None
    mtime_ns: int | None

    def matching_path(self, size, mtime_ns):
        """A replaced file needs a new transfer even with an unchanged basename."""
        return self.path if (size, mtime_ns) == (self.size, self.mtime_ns) else ''


class RemotePublication:
    """Own one destination's retry and warning state, independent of transport and storage."""

    def __init__(self, host='', port=21, user='', directory='', path_prefix='', *, error=''):
        self._host = host
        self._port = port
        # Preserve the deployed receipt identity, excluding passwords and transport options.
        destination = [host, port, user, directory, str(path_prefix)]
        self._destination = hashlib.sha256(json.dumps(destination).encode()).hexdigest() if host else ''
        self._retry = {}
        self._error = error
        self._queue_error = ''

    @staticmethod
    def ordered(records):
        """Prefer photos over video and newer records over older archives."""
        return sorted(records, key=lambda row: (row['kind'] == 'video', -row['created_at']))

    def due(self, record_id, now):
        return now >= self._retry.get(record_id, 0)

    def uploading(self):
        """The initial receipt must also represent failure before a local stat succeeds."""
        return dict(state='uploading', destination=self._destination, path='', error='')

    def published(self, record_id, attempt, remote_path):
        """Clear only this file's retry and return a fresh receipt for the latest catalog row."""
        self._error = ''
        self._retry.pop(record_id, None)
        return dict(attempt, state='ready', path=remote_path)

    def failed(self, record_id, attempt, error, now):
        """Preserve the attempted file's identity even if the server rejected publication."""
        self._error = f'公网 FTP 上传失败，将重试：{error}'
        self._retry[record_id] = now + REMOTE_FTP_RETRY_SECONDS
        return dict(attempt, state='error', error=str(error))

    def queue_result(self, error=None):
        """Queue recovery cannot erase a configuration or transfer warning."""
        self._queue_error = '' if error is None else f'公网 FTP 队列错误：{error}'

    def warnings(self):
        return self._queue_error, self._error

    def confirmed(self, receipt):
        """Only a successful receipt for this destination justifies checking local identity."""
        if receipt.get('state') != 'ready' or receipt.get('destination') != self._destination:
            return None
        return PublishedFile(receipt.get('path', ''), receipt.get('size'), receipt.get('mtime_ns'))

    def inventory_fields(self, receipt, remote_path):
        """Show the saved transfer state, exposing a directory only for a confirmed path."""
        directory = (f"ftp://{self._host}:{self._port}{quote(str(Path(remote_path).parent))}/"
                     if remote_path else '')
        return dict(remote_ftp_state='ready' if remote_path else receipt.get('state', 'pending'),
                    remote_ftp_error=receipt.get('error', ''), download_directory=directory,
                    ftp_path=remote_path)
