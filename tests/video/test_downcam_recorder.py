"""Check automatic recording with synthetic FCU reports and no physical camera."""
import csv
import time
from contextlib import closing
from types import SimpleNamespace

import av
import cv2
import numpy as np
import pytest
from correction_service.shared_camera import Frame
from mavros_msgs.msg import ExtendedState as FCU

from video_service import downcam_recorder as service
from video_service.downcam_store import DowncamStore


def wait_until(predicate):
    """Give worker threads time to report observable state transitions."""
    deadline = time.monotonic() + 5
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(.01)


@pytest.fixture
def rig(tmp_path, monkeypatch):
    """Simulate a shared reader. No device name or flight command client is available."""
    camera = SimpleNamespace(width=64, height=48, fps=60)
    jpeg = cv2.imencode('.jpg', np.full((48, 64, 3), 19, np.uint8))[1].tobytes()
    counter = SimpleNamespace(opens=0, closes=0, frames=0, interrupt=False)

    class FakeReader:
        def __init__(self, profile, *, gray, jpeg):
            assert not gray and jpeg and profile.camera is camera
            counter.opens += 1

        def latest(self):
            if counter.interrupt:
                counter.interrupt = False
                raise ConnectionError('相机离线')
            time.sleep(.01)
            counter.frames += 1
            return Frame(counter.frames, time.monotonic_ns(), time.time_ns(), jpeg)

        def close(self):
            counter.closes += 1

    monkeypatch.setattr(service, 'Reader', FakeReader)
    store = DowncamStore(tmp_path, 'uav003')
    recorder = service.Recorder(store, SimpleNamespace(camera=camera))
    with closing(recorder):
        recorder.start()
        yield recorder, store, counter, jpeg


def test_real_frame_gate_reconnect_and_separate_flights(rig):
    """No mission or ground heartbeat participates in starts, handovers or landings."""
    recorder, store, counter, jpeg = rig
    report = recorder.landed_state
    report(FCU.LANDED_STATE_ON_GROUND)
    store.configure({'enabled': True})
    assert recorder.status()['state'] == 'standby' and counter.opens == 0
    report(FCU.LANDED_STATE_TAKEOFF)
    wait_until(lambda: recorder.status()['fps'] > 0)
    first = store.active
    report(FCU.LANDED_STATE_IN_AIR)
    counter.interrupt = True
    wait_until(lambda: '相机离线' in recorder.status()['error'])
    wait_until(lambda: recorder.status()['state'] == 'recording')
    report(FCU.LANDED_STATE_LANDING)
    report(FCU.LANDED_STATE_ON_GROUND)
    report(FCU.LANDED_STATE_UNDEFINED)
    report(FCU.LANDED_STATE_IN_AIR)
    assert store.active == first and counter.opens == 2
    report(FCU.LANDED_STATE_ON_GROUND)
    report(FCU.LANDED_STATE_ON_GROUND)
    # Even a second takeoff before the writer next runs must split the directories.
    report(FCU.LANDED_STATE_IN_AIR)
    wait_until(lambda: store.active and store.active != first and recorder.status()['fps'])
    report(FCU.LANDED_STATE_ON_GROUND)
    report(FCU.LANDED_STATE_ON_GROUND)
    wait_until(lambda: not store.active)
    assert recorder.status()['state'] == 'standby'
    assert len(store.records()) == 2 and counter.closes == counter.opens
    with av.open(str(first / 'down_00000.mkv')) as movie:
        packets = [p for p in movie.demux(video=0) if p.size]
        assert all(bytes(p) == jpeg for p in packets)
        rows = list(csv.DictReader((first / 'frames.csv').read_text().splitlines()))
        assert len(rows) == len(packets) == store.records()[-1]['frames']
        assert packets[-1].pts == round((int(rows[-1]['mono_ns']) - int(rows[0]['mono_ns'])) / 1e6)


def test_enable_in_air_and_disable_without_landing(rig, monkeypatch):
    recorder, store, counter, _ = rig
    recorder.landed_state(FCU.LANDED_STATE_IN_AIR)
    assert recorder.status()['state'] == 'disabled' and not counter.opens
    store.configure({'enabled': True})
    wait_until(lambda: recorder.status()['fps'])
    monkeypatch.setattr(service, 'TELEMETRY_TIMEOUT', 0)
    assert '继续录像' in recorder.status()['error']
    before = counter.frames
    wait_until(lambda: counter.frames > before + 2)
    store.configure({'enabled': False})
    wait_until(lambda: not store.active)
    assert counter.opens == counter.closes == 1 and recorder.status()['state'] == 'disabled'


def test_disk_failure_stops_and_protects_instead_of_reopening(rig, monkeypatch):
    recorder, store, counter, _ = rig

    def fail(*_):
        raise OSError('磁盘只读')

    monkeypatch.setattr(service.Video, 'write', fail)
    store.configure({'enabled': True})
    recorder.landed_state(FCU.LANDED_STATE_IN_AIR)
    wait_until(lambda: '磁盘只读' in recorder.status()['error'] and not store.active)
    assert recorder.status()['state'] == 'error'
    assert store.records()[0]['protected'] and counter.opens == counter.closes == 1
    recorder.landed_state(FCU.LANDED_STATE_ON_GROUND)
    recorder.landed_state(FCU.LANDED_STATE_ON_GROUND)
    wait_until(lambda: recorder.status()['state'] == 'standby')
