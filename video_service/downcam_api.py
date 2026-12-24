"""Serve aircraft-local downcam settings and finalized originals to the camera panel."""

import json
import secrets
import shutil
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit
from zipfile import ZipFile


class DowncamServer(ThreadingHTTPServer):
    """Advertise an unguessable per-process path only on the configured ROS domain."""

    def __init__(self, store, host=''):
        self.store = store
        self.prefix = '/' + secrets.token_urlsafe(24)
        super().__init__((host, 0), _Handler)


class _Handler(BaseHTTPRequestHandler):
    timeout = 15  # Release download pins on disconnected or stalled clients.

    def log_message(self, *args):
        # The URL contains the session capability.
        pass

    def _json(self, payload):
        body = json.dumps(payload, ensure_ascii=False).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        """Only accept JSON from the camera client, scoped to this service instance."""
        store = self.server.store
        path = self.path
        try:
            length = int(self.headers.get('Content-Length', 0))
            if (self.headers.get_content_type() != 'application/json'
                    or not 0 < length <= 4096 or not path.startswith(self.server.prefix + '/api/')):
                return self.send_error(400)
            data = json.loads(self.rfile.read(length))
            if not isinstance(data, dict):
                return self._json({'error': '无效的录像请求'})
            if path == self.server.prefix + '/api/settings':
                store.configure(data)
            elif path == self.server.prefix + '/api/keep':
                store.protect(data.get('id'), data.get('protected'))
            elif path == self.server.prefix + '/api/delete':
                store.delete(data.get('id'))
            else:
                return self.send_error(404)
            self._json({'ok': True})
        except (OSError, ValueError) as exc:
            self._json({'error': str(exc)})

    def do_GET(self):
        """Pin the flight for the transfer without queuing a second copy on the aircraft."""
        url = urlsplit(self.path)
        store = self.server.store
        if url.path == self.server.prefix + '/api/flights':
            try:
                self._json({'flights': store.records()})
            except OSError as exc:
                self._json({'error': str(exc)})
            return
        if url.path != self.server.prefix + '/api/file':
            return self.send_error(404)
        name, slash, filename = parse_qs(url.query).get('id', [''])[0].partition('/')
        try:
            with store.download(name) as paths:
                if slash:
                    path = next((p for p in paths if p.name == filename), None)
                    if path is None:
                        return self.send_error(404)
                    with path.open('rb') as source:
                        self.send_response(200)
                        self.send_header('Content-Type', 'application/octet-stream')
                        self.send_header('Content-Length', str(path.stat().st_size))
                        self.end_headers()
                        shutil.copyfileobj(source, self.wfile, 256 * 1024)
                else:
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/zip')
                    self.end_headers()
                    # ZIP_STORED streams existing MKVs directly through a non-seekable socket.
                    with ZipFile(self.wfile, 'w') as archive:
                        for path in paths:
                            archive.write(path, path.name)
        except ValueError as exc:
            self.send_error(409, explain=str(exc))
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
