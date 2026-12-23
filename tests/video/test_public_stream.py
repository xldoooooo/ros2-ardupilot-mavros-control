"""Verify public encoder ownership, retry behavior and real 720p RTSP output."""

import json
import shutil
import socket
import subprocess
import time

import pytest

from video_service import public_stream as module
from video_service.public_stream import PublicStreamRelay


@pytest.mark.parametrize('aircraft', ['uav002', 'uav003'])
def test_ready_sources_retry_without_forwarding_loop(monkeypatch, aircraft):
    """Unavailable WAN does not block local monitoring and never includes the 24-hour loop."""
    processes = []
    now = [10.0]
    monkeypatch.setattr(module.time, 'monotonic', lambda: now[0])

    class Process:
        """Minimal owned process used to drive failure and source-loss transitions."""

        def __init__(self, command, **kwargs):
            """Capture commands without opening any network connection."""
            self.command, self.code = command, None
            processes.append(self)

        def poll(self):
            """Return the simulated child state."""
            return self.code

        def terminate(self):
            """Complete shutdown immediately for this lifecycle check."""
            self.code = -15

        def wait(self, timeout=None):
            """Report the already collected process state."""
            return self.code

    monkeypatch.setattr(module.subprocess, 'Popen', Process)
    relay = PublicStreamRelay({'rtsp_port': 9854, 'public_stream': {
        'enabled': True, 'fps': 15, 'bitrate': '2.5M', 'gop': 30, 'streams': {
        aircraft: 'rtsp://localhost/live/test?secret=private',
        'loop': 'rtsp://localhost/live/loop',
    }}})
    try:
        relay.sync({'loop/rectified': {}})
        assert not processes
        relay.sync({f'{aircraft}/rectified': {}})
        assert len(processes) == 1
        command = processes[0].command
        assert command[command.index('-c:v') + 1] == 'libx264'
        assert command[command.index('-vf') + 1] == 'fps=15,scale=1280:720'
        assert command[command.index('-b:v') + 1] == '2.5M'
        assert command[command.index('-g') + 1] == '30'
        assert '-maxrate' not in command and '-bufsize' not in command
        assert command[command.index('-i') + 1] == f'rtsp://127.0.0.1:9854/{aircraft}/rectified'
        assert 'private' not in str(relay.status())
        processes[0].code = 1
        relay.sync({f'{aircraft}/rectified': {}})
        assert relay.status()[aircraft]['state'] == 'retrying'
        now[0] += module.RETRY_SECONDS
        relay.sync({f'{aircraft}/rectified': {}})
        assert len(processes) == 2
        relay.sync({})
        assert processes[1].code == -15
        relay.sync({})
        assert relay.status()[aircraft]['state'] == 'idle'
    finally:
        relay.close()


def _port():
    """Reserve an available loopback port for the isolated media server."""
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        return sock.getsockname()[1]


@pytest.mark.integration
@pytest.mark.skipif(not shutil.which('mediamtx') or not shutil.which('ffmpeg'), reason='Requires MediaMTX and FFmpeg')
def test_real_public_encode_and_source_stop(tmp_path):
    """Decode 720p20 public video while the original source and its publisher stay unchanged."""
    port = _port()
    config = tmp_path / 'mediamtx.json'
    config.write_text(json.dumps(dict(logLevel='error', rtspAddress=f'127.0.0.1:{port}',
                                     rtspTransports=['tcp'], rtmp=False, hls=False,
                                     webrtc=False, srt=False, moq=False, api=False,
                                     paths={'all_others': {}})))
    server = subprocess.Popen([shutil.which('mediamtx'), str(config)], cwd=tmp_path,
                              stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    publisher = None
    relay = PublicStreamRelay({'rtsp_port': port, 'public_stream': {'enabled': True, 'streams': {
        'uav003': f'rtsp://127.0.0.1:{port}/live/uav003',
    }}})
    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            try:
                with socket.create_connection(('127.0.0.1', port), timeout=0.1):
                    break
            except OSError:
                assert server.poll() is None, server.stderr.read().decode(errors='replace')
                time.sleep(0.05)
        publisher = subprocess.Popen([
            'ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin', '-re', '-f', 'lavfi',
            '-i', 'testsrc2=size=128x72:rate=30', '-t', '20', '-an', '-c:v', 'libx264',
            '-preset', 'ultrafast', '-tune', 'zerolatency', '-threads', '1', '-g', '30',
            '-f', 'rtsp', '-rtsp_transport', 'tcp', f'rtsp://127.0.0.1:{port}/uav003/rectified',
        ], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            relay.sync({'uav003/rectified': {}})
            if relay.status()['uav003']['state'] == 'streaming':
                break
            assert publisher.poll() is None
            time.sleep(0.1)
        assert relay.status()['uav003']['state'] == 'streaming', relay._jobs['uav003']['progress'].read_text()
        output = tmp_path / 'public.mp4'
        result = subprocess.run([
            'ffmpeg', '-hide_banner', '-loglevel', 'error', '-nostdin',
            '-rtsp_transport', 'tcp', '-timeout', '5000000', '-i', f'rtsp://127.0.0.1:{port}/live/uav003',
            '-frames:v', '80', '-c:v', 'copy', str(output),
        ], capture_output=True, timeout=15)
        assert result.returncode == 0, result.stderr.decode(errors='replace')
        probe = subprocess.run([
            'ffprobe', '-v', 'error', '-show_entries',
            'stream=codec_name,width,height,avg_frame_rate,nb_frames', '-of', 'json', str(output),
        ], capture_output=True, text=True, check=True, timeout=5)
        video = json.loads(probe.stdout)['streams'][0]
        assert (video['codec_name'], video['width'], video['height']) == ('h264', 1280, 720)
        assert video['avg_frame_rate'] == '20/1' and int(video['nb_frames']) == 80
        decoded = subprocess.run([
            'ffmpeg', '-v', 'error', '-i', str(output), '-f', 'null', '-',
        ], capture_output=True, timeout=10)
        assert decoded.returncode == 0 and not decoded.stderr
        relay.sync({})
        deadline = time.monotonic() + 5
        while relay.status()['uav003']['state'] != 'idle' and time.monotonic() < deadline:
            relay.sync({})
            time.sleep(0.05)
        assert relay.status()['uav003']['state'] == 'idle'
        assert publisher.poll() is None
    finally:
        relay.close()
        for process in (publisher, server):
            if process is not None:
                if process.poll() is None:
                    process.terminate()
                try:
                    process.communicate(timeout=3)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.communicate()
