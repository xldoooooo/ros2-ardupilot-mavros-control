"""Optional vision process using a private sequenced socket, never a vehicle endpoint.

All sources supply acquisition timestamps and images to the same estimator.
Only its parent can acknowledge raw geometry for use as history.
"""
import json
import socket
import time

from .config import LineSettings, load_settings

# At 0.7 m/s a 0.30 m usable strip gives about six processing opportunities.
DEFAULT_SETTINGS = LineSettings()
PROCESS_HZ = DEFAULT_SETTINGS.processing_rate_hz
FRAME_AGE_NS = 120_000_000  # Same new-observation limit as line::Reference.
IDENTITY = ("task", "segment", "generation", "session", "revision")
REASONS = {
    "no_line": "未见黑线", "unreliable": "候选线不可靠", "ambiguous": "存在多条候选线",
    "image_missing": "图像中断", "bad_image": "图像格式无效", "bad_prediction": "投影预测无效",
}


def send(sock, payload):
    """One packet or drop. A slow controller must not cause a vision backlog."""
    try:
        sock.send(json.dumps(payload, ensure_ascii=False, allow_nan=False,
                             separators=(",", ":")).encode(), socket.MSG_DONTWAIT)
        return True
    except BlockingIOError:
        return False


def drain(sock, estimator, state):
    """Retain enough raw samples to interpolate, but use only the latest epoch."""
    while True:
        try:
            data = sock.recv(4096, socket.MSG_DONTWAIT)
        except BlockingIOError:
            return state
        if not data:
            raise EOFError
        state = json.loads(data)
        estimator.push(state)


class Vision:
    """Source-independent path. Decode only frames selected for processing."""

    def __init__(self, profile, *, settings=DEFAULT_SETTINGS, detector=None, require_ack=True):
        import cv2

        from .detector import Detector
        from .geometry import Estimator

        cv2.setNumThreads(1)
        self.settings = settings
        self.detector = detector if detector is not None else Detector(settings.image_scale, settings.roi_enabled)
        lens = profile.intrinsics
        self.shape = (lens.height, lens.width)
        self.estimator = Estimator(lens.camera_matrix, lens.distortion, profile.t_fcu_camera,
                                   require_ack=require_ack, tape_width_m=settings.tape_width_mm / 1000)

    def process(self, image, stamp_ns, state, *, metrics=None, preview=None, refresh=None):
        """Use original mono8 pixels or an MJPEG buffer and the acquisition time."""
        import cv2
        import numpy as np

        result = {key: state[key] for key in IDENTITY}
        result.update(stamp_ns=stamp_ns, reason="")
        start = time.monotonic_ns()
        try:
            if isinstance(image, np.ndarray) and image.ndim == 2:
                gray = image
            else:
                gray = cv2.imdecode(np.frombuffer(image, np.uint8), cv2.IMREAD_GRAYSCALE)
            if gray is None or gray.shape != self.shape or gray.dtype != np.uint8:
                raise ValueError("图像解码失败或分辨率不匹配")
            decoded = time.monotonic_ns()
            if metrics is not None:
                metrics["decode_ms"] = (decoded - start) * 1e-6
            if refresh is not None:
                # The sample just after capture can arrive during JPEG decode.
                latest = refresh()
                if any(latest[key] != state[key] for key in IDENTITY):
                    raise ValueError("解码期间航段或基准已变更")
            hints = self.estimator.predict(stamp_ns, gray.shape)
            predicted = time.monotonic_ns()
            detection = self.detector.detect(gray, stamp_ns, **hints)
            detected = time.monotonic_ns()
            geometry, reason = self.estimator.update(detection)
            finished = time.monotonic_ns()
            result["reason"] = REASONS.get(reason, reason)
            if self.estimator.unresolved:
                result["unresolved"] = True
                result["unresolved_at"] = self.estimator.unresolved_at
            if geometry is not None:
                result["geometry"] = geometry
            if metrics is not None:
                track = hints.get("track")
                metrics.update(sync=self.estimator.time_source, delta_ms=self.estimator.sync_delta_ms,
                               preprocess_ms=detection.preprocess_ms, detect_ms=detection.detect_ms,
                               geometry_ms=(predicted - decoded + finished - detected) * 1e-6,
                               valid=bool(detection.valid), roi=bool(detection.used_roi),
                               track_confidence=track.at(stamp_ns) if track else 0.,
                               assisted=detection.assisted,
                               fallback=bool(detection.fallback), quality=float(detection.quality))
            if preview is not None:
                preview(gray, detection, metrics)
        except (ValueError, cv2.error) as exc:
            result["reason"] = str(exc)[:180]
        return result


def run(sock, reader, since, vision, *, hz=None, trace=None, preview=None, recording=None):
    """Use the shared frame directly or sample a timed MJPEG replay before decode."""
    from _correction_native import CaptureRateLimiter
    from correction_service.shared_camera import Frame

    limit = CaptureRateLimiter(vision.settings.processing_rate_hz if hz is None else hz)
    state = None

    def refresh():
        nonlocal state
        state = drain(sock, vision.estimator, state)
        return state

    skipped = expired = selected = dropped = 0
    while True:
        item = reader.latest()
        refresh()
        if item is None:
            send(sock, {"status": "巡线图像中断 " + getattr(reader, "error", "")})
            continue
        if isinstance(item, Frame):
            mono, sequence, jpeg = item.mono_ns, item.sequence, item.jpeg
            image = item.gray if item.gray is not None else jpeg
            stamp = item.stamp_ns
        else:
            mono, _, sequence, jpeg = item
            if not limit.accept(mono):
                skipped += 1
                continue
            image = jpeg
            stamp = time.time_ns() - (time.monotonic_ns() - mono)
        if mono < since or state is None:
            skipped += 1
            continue
        now = time.monotonic_ns()
        age = now - mono
        if not 0 <= age <= FRAME_AGE_NS:
            expired += 1
            continue
        selected += 1
        metrics = None
        if trace is not None:
            metrics = {"seq": sequence, "mono_ns": mono, "capture_ms": age * 1e-6, "selected": selected,
                           "received": reader.received, "invalid": reader.invalid, "missing": reader.missing,
                           "skipped": skipped, "expired": expired, "dropped": dropped}
        reply = vision.process(image, stamp, state, metrics=metrics, preview=preview, refresh=refresh)
        refresh()
        ready = time.time_ns()
        sent = (all(reply[key] == state[key] for key in IDENTITY)
                and 0 <= ready - stamp <= FRAME_AGE_NS and send(sock, reply))
        if not sent:
            dropped += 1
        if recording is not None:
            recording.offer(jpeg, stamp, mono, sequence, sent)
        if trace is not None:
            trace(dict(metrics, stamp_ns=stamp, ready_ns=ready, sent_ns=time.time_ns(),
                       dropped=dropped, geometry="geometry" in reply, reason=reply["reason"]))


def connected(main):
    """Report a failed start to the controller without taking down its executor."""
    with socket.socket(fileno=0) as sock:
        try:
            main(sock)
        except (EOFError, ConnectionError):
            return
        except Exception as exc:
            try:
                send(sock, {"status": f"巡线视觉不可用 · {exc}"[:240]})
                # The parent owns the lifetime. Avoid losing a diagnostic on a queued write.
                sock.shutdown(socket.SHUT_WR)
                while sock.recv(4096):
                    pass
            except ConnectionError:
                pass
            raise


def main(sock):
    """Resolve the host profile only when selected. No physical camera on simulation."""
    from contextlib import closing

    from correction_service.config import load_camera_profile

    from project_configuration import config_dir

    from .camera import Camera
    from .recording import requested

    selected = config_dir()
    if selected.name == "simulation":
        raise RuntimeError("仿真未配置巡线图像源")
    settings = load_settings(selected)
    profile = load_camera_profile(selected / "correction")
    vision = Vision(profile, settings=settings)
    # The controller may prime this process before it needs images.
    if not sock.recv(1, socket.MSG_PEEK):
        return
    recording = requested()
    try:
        reader = Camera(profile, settings.processing_rate_hz, jpeg=recording is not None)
        with closing(reader):
            run(sock, reader, time.monotonic_ns(), vision, recording=recording)
    finally:
        if recording is not None:
            recording.close()


if __name__ == "__main__":
    connected(main)
