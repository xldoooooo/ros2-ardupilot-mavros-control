"""Aircraft-local preferences, inventory and retention for automatic down-camera flights."""

import json
import logging
import math
import re
import shutil
import stat
import threading
import time
from collections import Counter
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

from scripts.diagnostics.record_downcam import RESERVE
from video_service.media_store import atomic_json

# Quotas are decimal GB. The system reserve is in GiB, shared with the manual recorder.
DEFAULTS = {'enabled': False, 'cleanup': True, 'quota_gb': 50, 'days': 30}
SCAN_SECONDS = 60  # Recount history periodically, but measure live growth every check.
FLIGHT_ID = re.compile(r'flight-[0-9]{8}-[0-9]{6}-[0-9a-f]{8}')
FLIGHT_FILE = re.compile(r'flight\.json(?:\.tmp)?|frames\.csv|down_[0-9]{5}\.mkv')


def _validate(settings):
    """Reject partial documents and ambiguous values before enabling deletion."""
    if (settings.keys() != DEFAULTS.keys()
            or type(settings['enabled']) is not bool or type(settings['cleanup']) is not bool
            or type(settings['quota_gb']) is not int or not 1 <= settings['quota_gb'] <= 10000
            or type(settings['days']) is not int or not 1 <= settings['days'] <= 3650):
        raise ValueError('录像设置无效，配额应为 1–10000 GB，保留期限应为 1–3650 天')


def _save(path, data):
    """The media writer stages a sibling file before its atomic rename."""
    temporary = path.with_name(path.name + '.tmp')
    if temporary.is_symlink() or (temporary.exists() and temporary.stat().st_nlink != 1):
        raise ValueError('录像临时文件存在异常链接')
    atomic_json(path, data)


class DowncamStore:
    """One recorder owns a private per-aircraft root. Readers may run concurrently."""

    def __init__(self, root: Path, aircraft_id: str):
        """Leave damaged settings intact and disable deletion until explicitly repaired."""
        self.root = Path(root)
        if self.root.is_symlink():
            raise ValueError('自动录像目录不能是符号链接')
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.aircraft_id = aircraft_id
        self.active = None
        self._lock = threading.RLock()
        self._downloads = Counter()
        self._next_scan = 0
        self._history_bytes = 0
        self._can_prune = False
        self._settings_path = self.root / 'settings.json'
        self._settings_error = ''
        self._settings = DEFAULTS.copy()
        try:
            if self._settings_path.is_symlink():
                raise ValueError('设置文件不能是符号链接')
            if self._settings_path.exists():
                saved = json.loads(self._settings_path.read_text())
                if not isinstance(saved, dict) or saved.pop('aircraft_id', None) != aircraft_id:
                    raise ValueError('飞机编号不匹配')
                _validate(saved)
                self._settings = saved
        except (ValueError, OSError) as exc:
            self._settings.update(cleanup=False)
            self._settings_error = f'录像设置读取失败，已暂停录像和清理，请重新保存：{exc}'

    @property
    def settings(self):
        """Return a snapshot, never a writable reference to the active policy."""
        return self._settings.copy()

    def configure(self, changes):
        """Apply partial edits only after their complete replacement has reached disk."""
        with self._lock:
            if not isinstance(changes, dict) or not changes:
                raise ValueError('缺少录像设置')
            settings = {**self._settings, **changes}
            _validate(settings)
            _save(self._settings_path, dict(settings, aircraft_id=self.aircraft_id))
            self._settings = settings
            self._settings_error = ''
            self._next_scan = 0
            return self.settings

    def begin(self, **metadata):
        """Mark ownership before the writer creates its first segment."""
        with self._lock:
            if self.active:
                raise ValueError('已有活动录像')
            name = time.strftime('flight-%Y%m%d-%H%M%S-') + uuid4().hex[:8]
            folder = self.root / name
            folder.mkdir(mode=0o700)
            _save(folder / 'flight.json', dict(metadata, id=name, aircraft_id=self.aircraft_id,
                                               started_at=time.time(), ended_at=None, protected=False))
            self.active = folder
            return folder

    def finish(self, **metadata):
        """Release only after all files are closed. A failed final write leaves a recoverable flight."""
        with self._lock:
            if self.active:
                try:
                    data = self._manifest(self.active.name)
                    # A low-space stop may pin a flight, never clear an operator's pin.
                    if data['protected']:
                        metadata['protected'] = True
                    data.update(metadata, ended_at=time.time())
                    _save(self.active / 'flight.json', data)
                finally:
                    self.active = None
                    self._next_scan = 0

    def _manifest(self, name):
        """No caller-supplied paths or unrelated sessions may enter the inventory."""
        if not isinstance(name, str) or not FLIGHT_ID.fullmatch(name):
            raise ValueError('无效的录像编号')
        folder = self.root / name
        path = folder / 'flight.json'
        if folder.is_symlink() or path.is_symlink() or not path.is_file():
            raise ValueError('找不到本机自动录像')
        data = json.loads(path.read_text())
        if (not isinstance(data, dict) or data.get('id') != name
                or data.get('aircraft_id') != self.aircraft_id
                or type(data.get('protected')) is not bool
                or type(data.get('started_at')) not in (float, int)
                or not math.isfinite(data['started_at'])):
            raise ValueError('录像元数据异常')
        return data

    def _files(self, name):
        """Refuse the entire directory if it contains foreign files, subdirectories or links."""
        files = []
        for path in sorted((self.root / name).iterdir()):
            info = path.stat(follow_symlinks=False)
            if (not FLIGHT_FILE.fullmatch(path.name) or not stat.S_ISREG(info.st_mode)
                    or info.st_nlink != 1):
                raise ValueError('录像目录包含外部文件或链接')
            files.append((path, info.st_size))
        return files

    def records(self):
        """List newest first. A missing end time after a restart denotes an interrupted capture."""
        with self._lock:
            results = []
            for folder in self.root.iterdir():
                if not FLIGHT_ID.fullmatch(folder.name):
                    continue
                try:
                    data = self._manifest(folder.name)
                    files = [{'id': f'{folder.name}/{p.name}', 'filename': p.name, 'size_bytes': size}
                             for p, size in self._files(folder.name) if p.suffix != '.tmp']
                except (ValueError, FileNotFoundError) as exc:
                    logging.getLogger(__name__).warning('跳过异常录像 %s：%s', folder.name, exc)
                    continue
                active = folder == self.active
                results.append(dict(data, active=active, files=[] if active else files,
                                    interrupted=not active and data.get('ended_at') is None,
                                    size_bytes=sum(f['size_bytes'] for f in files)))
            return sorted(results, key=lambda r: r['started_at'], reverse=True)

    def protect(self, name, protected):
        """A protection flag survives restart and applies to manual deletion too."""
        with self._lock:
            data = self._manifest(name)
            if type(protected) is not bool:
                raise ValueError('无效的保留标记')
            if self._downloads[name]:
                raise ValueError('录像正在下载，请稍后修改保留标记')
            data['protected'] = protected
            _save(self.root / name / 'flight.json', data)
            self._next_scan = 0

    @contextmanager
    def download(self, name):
        """Pin the session without holding a lock across a network transfer."""
        with self._lock:
            self._manifest(name)
            if self.root / name == self.active:
                raise ValueError('请等待录像结束')
            paths = [p for p, _ in self._files(name) if p.suffix != '.tmp']
            self._downloads[name] += 1
        try:
            yield paths
        finally:
            with self._lock:
                self._downloads[name] -= 1
                if not self._downloads[name]:
                    del self._downloads[name]
                    self._next_scan = 0

    def delete(self, name):
        """Revalidate before removal and leave the manifest until last for crash recovery."""
        with self._lock:
            data = self._manifest(name)
            folder = self.root / name
            if folder == self.active or data['protected'] or self._downloads[name]:
                raise ValueError('录像正在写入、已保留或正在下载，无法删除')
            for path, _ in self._files(name):
                if path.name != 'flight.json':
                    path.unlink()
            (folder / 'flight.json').unlink()
            folder.rmdir()
            self._next_scan = 0

    def check(self):
        """Prune oldest eligible flights on expiry, quota or reserve pressure."""
        with self._lock:
            disk = shutil.disk_usage(self.root)
            policy = self._settings
            quota = policy['quota_gb'] * 10**9
            live = sum(size for _, size in self._files(self.active.name)) if self.active else 0
            used = self._history_bytes + live
            # Once only protected/active files remain, avoid rescanning them every second.
            pressure = used >= quota or disk.free < RESERVE
            if time.monotonic() >= self._next_scan or (pressure and self._can_prune):
                history = [r for r in reversed(self.records()) if not r['active']]
                used = live + sum(r['size_bytes'] for r in history)
                self._can_prune = False
                if policy['cleanup']:
                    cutoff = time.time() - policy['days'] * 86400
                    for row in history:
                        if row['protected'] or self._downloads[row['id']]:
                            continue
                        if row['started_at'] >= cutoff and used < quota and disk.free >= RESERVE:
                            self._can_prune = True
                            break
                        self.delete(row['id'])
                        used -= row['size_bytes']
                        disk = shutil.disk_usage(self.root)
                self._history_bytes = used - live
                self._next_scan = time.monotonic() + SCAN_SECONDS
            error = ''
            if disk.free < RESERVE:
                error = '剩余空间不足 10 GiB，已暂停录像'
            elif used >= quota:
                error = '录像配额已满，请释放空间或提高配额'
            # Filesystem-reserved blocks are neither used data nor available to the recorder.
            return {'total_bytes': disk.total, 'used_bytes': disk.used, 'free_bytes': disk.free,
                    'recording_bytes': used, 'error': self._settings_error or error}
