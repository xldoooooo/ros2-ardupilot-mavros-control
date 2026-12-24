"""Keep the shared downcam open in flight and optionally record its MJPEG packets."""

import logging
import threading
import time
from collections import deque
from contextlib import closing

from correction_service.shared_camera import Reader
from mavros_msgs.msg import ExtendedState

from scripts.diagnostics.record_downcam import Video

# MAVROS publishes at 2 Hz. One spurious ground report must not split a flight.
GROUND_REPORTS = 2
TELEMETRY_TIMEOUT = 4.0  # Warn on loss, never infer a landing from silence.
FRAME_TIMEOUT = 3.0  # Covers UVC startup, control readback and the source's stall timeout.
LEASE_PERIOD = .5  # Poll metadata well inside the shared camera's 3 s client timeout.
AIRBORNE = (ExtendedState.LANDED_STATE_IN_AIR, ExtendedState.LANDED_STATE_TAKEOFF,
            ExtendedState.LANDED_STATE_LANDING)


class Recorder:
    """Keep camera, filesystem and mux operations off the ROS executor."""

    def __init__(self, store, profile):
        self.store = store
        self.profile = profile
        self._flight = None
        self._generation = 0
        self._ground_reports = 0
        self._last_report = 0.
        self._stop = threading.Event()
        self._keeper = threading.Thread(target=self._keep_camera, name='downcam-lease', daemon=True)
        self._held_flight = None
        self._camera_error = ''
        self._worker = threading.Thread(target=self._run, name='downcam-writer', daemon=True)
        self._storage = {'total_bytes': 0, 'free_bytes': 0, 'recording_bytes': 0, 'error': ''}
        self._error = ''
        self._started = None
        self._last_frame = None
        self._fps = 0.
        self._frames = 0

    def start(self):
        self._keeper.start()
        self._worker.start()

    def close(self):
        """Flush the index and metadata on normal service shutdown."""
        self._stop.set()
        self._keeper.join()
        self._worker.join()

    def landed_state(self, state):
        """Consume actual FCU reports, regardless of mode, arm command or mission owner."""
        now = time.monotonic()
        if now - self._last_report > TELEMETRY_TIMEOUT:
            self._ground_reports = 0
        if state in AIRBORNE:
            self._ground_reports = 0
            if self._flight is None:
                self._generation += 1
                self._flight = self._generation
        elif state == ExtendedState.LANDED_STATE_ON_GROUND:
            self._ground_reports += 1
            if self._ground_reports >= GROUND_REPORTS:
                self._flight = None
        else:
            self._ground_reports = 0
            return
        self._last_report = now

    def _keep_camera(self):
        """Hold one metadata-only connection across mode changes and recorder failures."""
        while not self._stop.is_set():
            flight = self._flight
            if flight is None:
                self._camera_error = ''
                self._stop.wait(.1)
                continue
            try:
                with closing(Reader(self.profile, gray=False, jpeg=False)) as reader:
                    while not self._stop.is_set() and self._flight == flight:
                        # The source owns UVC startup, lens verification and stall detection.
                        if reader.latest() is not None:
                            self._held_flight = flight
                            self._camera_error = ''
                            self._stop.wait(LEASE_PERIOD)
            except (OSError, RuntimeError, ValueError) as exc:
                error = f'下视相机保活中断，正在重连：{exc}'
                if error != self._camera_error:
                    logging.getLogger(__name__).warning(error)
                self._camera_error = error
            finally:
                self._held_flight = None
            if self._flight == flight:
                self._stop.wait(1.)  # Back off after a device or socket failure.

    def _requested(self):
        return self._flight if self.store.settings['enabled'] else None

    def status(self):
        """Only a recent successfully muxed frame qualifies as recording."""
        now = time.monotonic()
        settings = self.store.settings
        camera = self.profile.camera
        started, last = self._started, self._last_frame
        storage = self._storage
        error = self._error or storage.get('error', '')
        flight = self._flight
        airborne = flight is not None
        state = 'disabled'
        if (airborne or settings['enabled']) and (
                not self._last_report or now - self._last_report > TELEMETRY_TIMEOUT):
            error = error or '未收到飞控起降状态' + ('，继续录像' if last else '')
        if settings['enabled']:
            state = 'standby'
            if last is not None:
                if now - last > FRAME_TIMEOUT:
                    error = error or '录像写入停滞'
                else:
                    state = 'recording'
            elif airborne:
                state = 'starting'
        return dict(storage, aircraft_id=self.store.aircraft_id, settings=settings,
                    camera_held=airborne and self._held_flight == flight,
                    state='error' if error else state,
                    error=error or (self._camera_error if airborne else ''),
                    duration_s=now - started if started is not None else 0.,
                    fps=self._fps if last and now - last < FRAME_TIMEOUT else 0.,
                    width=camera.width, height=camera.height)

    def _run(self):
        """Retry transient failures, but latch a write failure until landing or switch-off."""
        next_check = 0.
        while not self._stop.is_set():
            try:
                flight = self._requested()
                if time.monotonic() >= next_check or flight:
                    self._storage = self.store.check()
                    self._error = ''
                    next_check = time.monotonic() + 1.
                if (flight and not self._storage['error']
                        and time.monotonic() - self._last_report <= TELEMETRY_TIMEOUT):
                    self._record(flight)
                    next_check = 0.
                else:
                    self._stop.wait(.25 if not flight else 1.)
            except Exception as exc:
                self._error = f'录像服务异常：{exc}'
                logging.getLogger(__name__).exception(self._error)
                self._stop.wait(1.)

    def _record(self, flight):
        """One directory per airborne interval, even across consumer reconnects."""
        # Load PyAV before the first read to avoid skipping the initial frames.
        import av

        camera = self.profile.camera
        folder = self.store.begin(width=camera.width, height=camera.height, nominal_fps=camera.fps,
                                  pyav=av.__version__)
        self._frames = 0
        self._error = ''
        failed = False
        try:
            with (closing(Video(folder, camera)) as video,
                  (folder / 'frames.csv').open('x') as trace):
                trace.write('sequence,mono_ns,stamp_ns,segment,age_ms\n')
                self._capture(flight, video, trace)
        except Exception as exc:
            failed = True
            self._error = f'写入失败，已停止并保留本次录像：{exc}'
            logging.getLogger(__name__).exception(self._error)
        finally:
            # A quota-limited flight can be larger than the entire quota. Do not
            # let cleanup erase it as soon as the writer releases the directory.
            self._last_frame = self._started = None
            self._fps = 0.
            self.store.finish(frames=self._frames, error=self._error, protected=failed)
        if failed:
            while self._requested() == flight and not self._stop.wait(.25):
                pass
        self._error = ''

    def _capture(self, flight, video, trace):
        """Read only the newest JPEG. No decoding, queued frames or capture-side disk I/O."""
        reader = None
        recent = deque()
        check = time.monotonic() + 1.
        try:
            while not self._stop.is_set() and self._requested() == flight:
                now = time.monotonic()
                if now >= check:
                    trace.flush()
                    self._storage = self.store.check()
                    if self._storage['error']:
                        raise OSError(self._storage['error'])
                    check = now + 1.
                try:
                    if reader is None:
                        reader = Reader(self.profile, gray=False, jpeg=True)
                        opened = now
                    frame = reader.latest()
                    if frame is None:
                        if now - opened > FRAME_TIMEOUT:
                            raise TimeoutError('未收到下视图像')
                        continue
                except (OSError, RuntimeError) as exc:
                    if reader is not None:
                        reader.close()
                        reader = None
                    self._error = f'下视相机中断，正在重连：{exc}'
                    self._stop.wait(.5)
                    continue
                if self._requested() != flight or frame.mono_ns <= video.last:
                    continue
                # Monotonic acquisition times preserve gaps even if NTP steps the wall clock.
                video.write(frame.mono_ns, frame.jpeg)
                age_ms = (time.monotonic_ns() - frame.mono_ns) / 1e6
                trace.write(f'{frame.sequence},{frame.mono_ns},{frame.stamp_ns},'
                            f'{video.segment - 1},{age_ms:.3f}\n')
                self._frames += 1
                self._error = ''
                opened = self._last_frame = time.monotonic()
                if self._started is None:
                    self._started = self._last_frame
                recent.append(frame.mono_ns)
                while recent[0] < frame.mono_ns - 2_000_000_000:
                    recent.popleft()
                if len(recent) == 1:
                    self._fps = 0.
                else:
                    self._fps = (len(recent) - 1) * 1e9 / (recent[-1] - recent[0])
        finally:
            if reader is not None:
                reader.close()
