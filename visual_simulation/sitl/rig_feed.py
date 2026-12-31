"""Source-clock camera fan-out for the isolated SITL worker.

The FDM producer only submits bounded jobs. One render owner advances the
physical state. Each camera validates and delivers original JPEGs independently.
"""

import hashlib
import heapq
import json
import math
import multiprocessing
import queue
import threading
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, wait

import cv2
import numpy as np

from ..camera_rig import CameraRig, ExposureClock, delivery, readout
from ..geometry import boxes_at
from ..inspection_media.handoff import archive_capacity, check_sync, render_capacity, transient_jpeg
from ..inspection_media.volume_writer import BUFFER_SECONDS, VolumeWriter
from ..recording import AsyncLines, capture_identity, sha256
from .rig_outputs import CameraTopics, MjpegStream, PreviewReaders

# Match the existing UE loopback socket timeout; control never waits for it.
REPLY_TIMEOUT_S = 30


def _distribution(samples):
    if len(samples):
        return dict(zip(("median", "p95", "p99", "max"),
                        np.percentile(samples, [50, 95, 99, 100]).tolist()))


def _project_labels(pipe, renderer, blind):
    """Own the frozen CPU renderers. No camera pixels or flight interfaces enter this process."""
    with pipe:
        while True:
            try:
                pose, t, occluded = pipe.recv()
            except EOFError:
                return
            try:
                selected = blind if occluded else renderer
                if selected is None:
                    raise ValueError("缺少遮挡标注场景")
                started = time.monotonic_ns()
                labels = selected.annotations(pose, t=t)
                elapsed = time.monotonic_ns() - started
            except Exception as exc:  # noqa: BLE001 - the archive must settle the failed exposure.
                pipe.send((None, f"{type(exc).__name__} {exc}"))
            else:
                pipe.send((labels, elapsed))


class _AnnotationWorker:
    """One synchronous caller, the UE navigation archive. Leave the flight GIL to the live streams."""

    def __init__(self, renderer, blind):
        context = multiprocessing.get_context("spawn")
        self.pipe, peer = context.Pipe()
        self.process = context.Process(target=_project_labels, args=(peer, renderer, blind),
                                       name="rig-annotations", daemon=True)
        try:
            with peer:
                self.process.start()
            # Warm both existing renderers before the FDM clock starts. This also
            # verifies that the child received the fully resolved scene and lens.
            for occluded, selected in ((False, renderer), (True, blind)):
                if selected is not None:
                    self.project([0., 0., selected.ground.z + 1., 0., 0., 0.], 0., occluded)
        except BaseException:
            self.close()
            raise

    def project(self, pose, t, occluded):
        try:
            self.pipe.send((pose, t, occluded))
            labels, duration = self.pipe.recv()
        except (EOFError, OSError) as exc:
            raise RuntimeError("UE 下视标注进程连接中断") from exc
        if labels is None:
            raise RuntimeError(f"UE 下视标注失败 {duration}")
        return labels, duration

    def close(self):
        if self.pipe.closed:
            return
        self.pipe.close()
        if self.process.pid is not None:
            self.process.join()
        code = self.process.exitcode
        self.process.close()
        if code:
            raise RuntimeError(f"UE 下视标注进程异常退出 {code}")


class _Channel:
    """Bound all in-flight work for this ID, including JPEG workers and delayed deliveries."""

    def __init__(self, rig, camera):
        self.rig, self.camera = rig, camera
        self.name = camera["camera_id"]
        self.down = camera["role"] == "navigation"
        self.outputs = camera["outputs"]
        self.record = self.outputs["record"] or self.outputs["snapshot"]
        self.video_round = None
        self.topics = CameraTopics(rig.feed.node, camera) if self.outputs["ros"] else None
        self.stream = MjpegStream(self.name) if self.outputs["stream"] else None
        self.folder = "frames" if self.down else "rig_frames/" + self.name
        (rig.rec.path / self.folder).mkdir(parents=True, exist_ok=True)
        self.capacity = render_capacity(camera)
        self.inflight = 0
        self.counter = threading.Lock()
        self.jobs = queue.Queue(maxsize=self.capacity)
        self.encoders = ThreadPoolExecutor(2, thread_name_prefix="jpeg-" + self.name)
        self.deliverer = threading.Thread(target=self._deliver, name="deliver-" + self.name, daemon=True)
        # Storage pressure can retain compressed originals, never decoded RGB.
        capacity = math.ceil(camera["fps"] * BUFFER_SECONDS) if rig.volumes else archive_capacity(camera)
        self.archive = queue.Queue(maxsize=capacity)
        self.writer = threading.Thread(target=self._archive, name="save-" + self.name, daemon=True)
        self.archive_peak = 0
        self.archive_wait, self.writes = [], []
        self.annotation_compute, self.annotation_wait = [], []
        self.expected = self.idle = self.peak = self.decoded = self.out_of_order = 0
        self.last = -1
        self.dropped = Counter()
        self.arrivals, self.latencies, self.offsets = [], [], []
        self.worst = {}
        self.disabled = None
        self.writer.start()
        self.deliverer.start()

    def subscribed(self):
        """Only enabled readers, a recording window or planned acquisition create demand."""
        feed = self.rig.feed
        return ((self.down and (not self.rig.finishing or feed.images.get_subscription_count()
                                or feed.shared and feed.shared.readers))
                or (self.record and not feed.cfg["inspection"])
                or (not self.rig.finishing and self.rig.previews and self.name in self.rig.previews.active)
                or (self.stream and self.stream.readers) or (self.topics and self.topics.subscribed()))

    def admit(self, row, media, reason):
        """Never block the physics owner on rendering, file IO or media handoff."""
        with self.counter:
            self.expected += 1
            if self.disabled:
                reason = "disabled_error"
            if not reason and self.inflight >= self.capacity:
                reason = "overload"
            if not reason:
                row["queued"] = self.inflight
                self.inflight += 1
                self.peak = max(self.peak, self.inflight)
        if reason:
            self.rig.drop(row, media, reason)
            return False
        return True

    def _release(self):
        with self.counter:
            self.inflight -= 1

    def _encode(self, batch, row, deadline):
        """Apply readout only to EGL pixels. Validate UE bytes without transcoding."""
        timeout = max(0., deadline - time.monotonic()) if self.rig.feed.ue else None
        results, poses, rates, started = batch.result(timeout=timeout)
        result = results[self.name]
        if isinstance(result, Exception):
            raise result
        row["T_world_camera"] = poses[self.name].tolist()
        packet = gray = None
        if self.rig.feed.ue:
            # A stalled lens has one deadline per exposure, not one wait per queued worker.
            jpeg, diagnostics = result.result(timeout=max(0., deadline - time.monotonic()))
            ready = time.monotonic_ns()
            encoded = ready
        else:
            # CPU lens transfer of raw or depth-dependent pixels can overlap the next draw.
            image, diagnostics = result() if callable(result) else result
            if "_gray" not in diagnostics:
                image = readout(image, self.camera, row["exposure_ns"], rates.get(self.name))
            ready = time.monotonic_ns()
            jpeg, encoded = b"", ready
            if image is not None:
                ok, encoded_jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, self.camera["jpeg_quality"]])
                if not ok:
                    raise RuntimeError("JPEG 编码失败")
                jpeg, encoded = encoded_jpeg.tobytes(), time.monotonic_ns()
        received_ns = time.time_ns()
        # Both backends deliver the same pre-encode navigation pixels and Annex B access unit.
        if "_gray" in diagnostics:
            gray = diagnostics.pop("_gray")
            packet = diagnostics.pop("_h264", None)
            if self.down and (gray is None or gray.shape != (row["height"], row["width"])
                              or gray.dtype != np.uint8 or not gray.flags.c_contiguous):
                raise ValueError(f"{self.name} 直通录像或下视灰度图缺失")
            if packet:
                row.update(encoding="h264", h264_bytes=len(packet), h264_sha256=hashlib.sha256(packet).hexdigest())
            elif self.down and not jpeg:
                row.update(encoding="mono8", retention="navigation", gray_bytes=gray.nbytes,
                           gray_sha256=hashlib.sha256(gray).hexdigest())
            else:
                raise ValueError(f"{self.name} 直通录像缺少 H.264 包")
        for key, value in diagnostics.items():
            if key in row and value != row[key]:
                raise ValueError(f"{self.name} 回包 {key} 与请求不符")
            row[key] = value
        row.update(received_ns=received_ns, image_s=(ready - started) * 1e-9, jpeg_s=(encoded - ready) * 1e-9,
                   render_wait_s=(started - row["queued_mono_ns"]) * 1e-9, render_s=(encoded - started) * 1e-9,
                   jpeg_bytes=len(jpeg))
        if row["lost"]:
            return None
        if row["encoding"] == "jpeg" or jpeg:
            checked = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_GRAYSCALE)
            if checked is None or checked.shape != (row["height"], row["width"]):
                raise ValueError(f"{self.name} JPEG 不完整或尺寸错误")
            if packet is None:
                gray = checked
        row.update(sha256=hashlib.sha256(jpeg).hexdigest() if jpeg else None, validated_ns=time.time_ns())
        # Pair pixels with this exposure through the bounded delivery queue only.
        # Archive and media queues must never retain full-resolution gray images.
        return jpeg, gray if self.down and self.rig.feed.shared else None, packet

    def submit(self, batch, row, media, pose):
        future = self.encoders.submit(self._encode, batch, row, time.monotonic() + REPLY_TIMEOUT_S)
        self.jobs.put_nowait((future, row, media, pose))

    def _deliver(self):
        """Restore sequence order after parallel readback, then apply transport jitter."""
        pending = []
        current = None
        while True:
            now = time.monotonic_ns()
            while pending and pending[0][0] <= now:
                _, _, row, media, pose, (jpeg, gray, packet) = heapq.heappop(pending)
                try:
                    self._publish(row, media, pose, jpeg, gray=gray, packet=packet)
                except Exception as exc:  # noqa: BLE001 - keep other channels and simulated Odin alive.
                    self._fail(row, media, exc)
                finally:
                    self._release()
            timeout = max(0, (pending[0][0] - now) * 1e-9) if pending else None
            if current is None:
                try:
                    current = self.jobs.get(timeout=timeout)
                except queue.Empty:
                    continue
                if current is None:
                    break
            future, row, media, pose = current
            if not future.done() and not wait([future], timeout=timeout).done:
                continue
            try:
                pixels = future.result()
            except BufferError as exc:
                # A full transport lane can recover on receipt of a later reply.
                self.rig.drop(row, media, "transport_overload", error=str(exc))
                self._release()
            except Exception as exc:  # noqa: BLE001 - propagate backend and decoder failures by camera ID.
                self._fail(row, media, exc)
                self._release()
            else:
                if pixels is None:
                    self.rig.drop(row, media, "model")
                    self._release()
                else:
                    self.decoded += 1
                    due = row["sample_mono_ns"] + round(row["delay_s"] * 1e9)
                    heapq.heappush(pending, (due, row["seq"], row, media, pose, pixels))
            current = None
        for _, _, row, media, _, _ in pending:
            self.rig.drop(row, media, "shutdown")
            self._release()

    def _fail(self, row, media, exc, *, offered=False):
        if self.disabled is None:
            self.disabled = f"{self.name} 已停用，{type(exc).__name__} {exc}"
            if self.camera["required"]:
                self.rig.feed.error = self.disabled
            try:
                self.rig.rec.event("camera_error", self.disabled, camera_id=self.name, required=self.camera["required"])
            except (OSError, ValueError) as error:
                self.rig.fatal(media, error)
            print(self.disabled, flush=True)
        if offered and media is not None and self.camera["required"]:
            # The video may already contain the frame. A failed original still vetoes 08.
            media.error = media.error or self.disabled
        self.rig.drop(row, media, "camera_error", offered=offered, error=str(exc))

    def _publish(self, row, media, pose, jpeg, *, gray=None, packet=None):
        """Reserve the lane and shared compressed byte budget before delivering to sensors."""
        volumes = self.rig.volumes if media is not None else None
        if self.archive.full() or (volumes and not volumes.reserve(len(jpeg))):
            self.rig.drop(row, media, "archive_overload")
            return
        try:
            if self._dispatch(row, media, pose, jpeg, gray, volumes, packet):
                volumes = None  # The volume writer now owns the reservation.
        finally:
            if volumes:
                volumes.release(len(jpeg))

    def _dispatch(self, row, media, pose, jpeg, gray, volumes, packet):
        """Only pixels and algorithm intrinsics cross the ROS boundary, never audit labels."""
        feed = self.rig.feed
        if self.rig.direct and media is not None and not packet:
            raise ValueError(f"{self.name} 录像窗口内缺少 H.264 包")
        now = time.monotonic_ns()
        row.update(arrival_ns=time.time_ns(), arrival_mono_ns=now,
                   latency_s=(now - row["sample_mono_ns"]) * 1e-9,
                   path=f"{self.folder}/{row['seq'] + 1:07d}.jpeg")
        nav = None
        if self.down:
            # The production shared reader and legacy frame archive use 1-based numbers.
            nav = dict(row, frame=row["seq"] + 1, source_frame=row["frame"], calibration="calibration.yaml")
            delivered = feed._publish(nav, jpeg) if gray is None else feed._publish(nav, jpeg, gray=gray)
            if not delivered:
                self.rig.drop(row, media, "downcam_stale")
                return
            row.update(arrival_ns=nav["arrival_ns"], arrival_mono_ns=nav["arrival_mono_ns"],
                       latency_s=nav["latency_s"])
        if self.topics and jpeg:
            row["published"] = self.topics.publish(row["stamp_ns"], jpeg)
        if self.stream and jpeg:
            self.stream.publish(row, jpeg)
        row["archive_depth"] = self.archive.qsize()
        self.archive_peak = max(self.archive_peak, row["archive_depth"] + 1)
        if media is not None:
            retention = feed.cfg.get("rig_retention", "full")
            if transient_jpeg(retention, self.camera):
                row["retention"] = retention
            try:
                # Media owns its descriptor copy. Only the archive can stamp saved_ns.
                offer = dict(row, _h264=packet) if packet is not None else row
                media.offer(dict(offer, packed=True) if volumes else offer, jpeg or None)
            except Exception as exc:  # A possibly committed offer must never be retried.
                self.rig.fatal(media, exc)
        payload = volumes.submit(row, jpeg) if volumes else jpeg
        self.archive.put_nowait((row, media, pose, payload, nav, time.monotonic_ns()))
        return True

    def _archive(self):
        """Settle each reserved slot only after its archive and labels are complete."""
        while (job := self.archive.get()) is not None:
            row, media, pose, payload, nav, queued = job
            try:
                if media is not None and self.rig.volumes:
                    row.update(payload.result())
                row["archive_wait_s"] = (time.monotonic_ns() - queued) * 1e-9
                self._store(row, media, pose, payload, nav)
            except Exception as exc:  # noqa: BLE001 - settle this slot and report the failed lane.
                self._fail(row, media, exc, offered=True)

    def _store(self, row, media, pose, jpeg, nav):
        """Publish timing and labels after choosing file or direct JPEG handoff."""
        feed = self.rig.feed
        self.archive_wait.append(row["archive_wait_s"] * 1000)
        if "retention" in row:
            # Only capture events keep an original. Preview readers share its immutable bytes.
            if jpeg and self.rig.previews:
                self.rig.previews.offer(row, jpeg)
        elif "volume" in row:
            self.writes.append(row["write_s"] * 1000)
        else:
            start = time.monotonic_ns()
            # Submit buffered writes. Per-JPEG writeback stalls allocation on a saturated SSD.
            with (self.rig.rec.path / row["path"]).open("xb") as stream:
                stream.write(jpeg)
            row.update(saved_ns=time.time_ns(), write_s=(time.monotonic_ns() - start) * 1e-9)
            self.writes.append(row["write_s"] * 1000)
        if self.down:
            if self.rig.annotator is not None:
                started = time.monotonic_ns()
                nav["annotations"], compute = self.rig.annotator.project(pose, row["t"], row["occluded"])
                elapsed = time.monotonic_ns() - started
                nav.update(annotation_compute_s=compute * 1e-9, annotation_wait_s=(elapsed - compute) * 1e-9)
                self.annotation_compute.append(compute * 1e-6)
                self.annotation_wait.append((elapsed - compute) * 1e-6)
            else:
                labels = feed.blind if row["occluded"] else feed.renderer
                started = time.monotonic_ns()
                nav["annotations"] = labels.annotations(pose, t=row["t"])
                elapsed = time.monotonic_ns() - started
            if "retention" in row:
                nav["retention"] = row["retention"]
            else:
                nav.update(write_s=row["write_s"], saved_ns=row["saved_ns"])
                if "volume" in row:
                    nav.update(volume=row["volume"], jpeg_offset=row["jpeg_offset"])
            nav.update(annotation_s=elapsed * 1e-9,
                       archive_depth=row["archive_depth"], archive_wait_s=row["archive_wait_s"])
            for key in ("gpu_draw", "gpu_read"):
                if key + "_ms" in row:
                    nav[key + "_s"] = row[key + "_ms"] * .001
            self.rig.rec.append("frames", **nav)
        values = {"latency_ms": row["latency_s"] * 1000, "queued": row["queued"]}
        if self.arrivals:
            values["interval_ms"] = (row["arrival_mono_ns"] - self.arrivals[-1]) * 1e-6
        for name, value in values.items():
            if name not in self.worst or value > self.worst[name]["value"]:
                self.worst[name] = {"value": value, "seq": row["seq"], "frame": row["frame"],
                                    "t": row["t"], "source_s": row["source_s"], "pose": pose}
        self.arrivals.append(row["arrival_mono_ns"])
        self.latencies.append(row["latency_s"] * 1000)
        self.offsets.append(row["sample_delta_ns"] * 1e-6)
        self.out_of_order += int(row["seq"] < self.last)
        self.last = max(self.last, row["seq"])
        self.rig.complete(row, media, "ok")

    def summary(self):
        intervals = np.diff(self.arrivals) * 1e-6
        summary = {
            "expected": self.expected, "delivered": len(self.arrivals), "decoded": self.decoded,
            "missing": self.expected - len(self.arrivals), "unsubscribed": self.idle,
            "drops": dict(self.dropped), "out_of_order": self.out_of_order,
            "capacity": self.capacity, "peak": self.peak, "error": self.disabled,
            "archive_capacity": self.archive.maxsize, "archive_peak": self.archive_peak,
            "archive_wait_ms": _distribution(self.archive_wait), "write_ms": _distribution(self.writes),
            "effective_hz": float(1000 / intervals.mean()) if intervals.size and intervals.mean() > 0 else None,
            "interval_ms": _distribution(intervals), "latency_ms": _distribution(self.latencies),
            "source_offset_ms": _distribution(self.offsets), "worst": self.worst,
        }
        if self.down and self.rig.annotator is not None:
            summary.update(annotation_compute_ms=_distribution(self.annotation_compute),
                           annotation_wait_ms=_distribution(self.annotation_wait))
        return summary

    def close(self):
        self.encoders.shutdown()
        if self.deliverer.is_alive():
            self.jobs.put(None)
        self.deliverer.join()
        if self.writer.is_alive():
            self.archive.put(None)
        self.writer.join()
        if self.stream:
            self.stream.close()


class RigFeed:
    """Coordinate a single FDM clock, a thread-affine renderer and independent consumers."""

    def __init__(self, feed):
        self.feed, self.rec = feed, feed.rec
        self.scene = self.rec.manifest["scene"]
        self.rig = CameraRig(feed.cfg["camera_rig"], feed.cfg["sensors"])
        self.clock = ExposureClock(self.rig.cameras)
        self.origin_ns = None
        self.drive = []
        self.media = None
        self.previews = None
        self.latest_status = None
        self.next_status_ns = 0
        self.finishing = False
        self.idle_since = None
        self.drained = threading.Condition()
        self.pending_media = Counter()
        self.channels = {}
        self.volumes = None
        self.direct = feed.cfg.get("rig_video") == "nvenc"
        if self.direct:
            self.paired = check_sync(self.rig.cameras)
        self.log = AsyncLines(self.rec.path / "exposures.jsonl")
        self.owner = ThreadPoolExecutor(1, thread_name_prefix="rig-render")
        self.backend = None
        self.annotator = None
        parents = set(feed.cfg["camera_rig"].get("scene_parents", []))
        self.parents = [b for b in self.scene["world"].get("boxes", []) if b["id"] in parents]
        try:
            if feed.cfg.get("rig_archive") == "tar":
                self.volumes = VolumeWriter(self.rec, self.clock.session_id)
            if feed.ue:
                self.annotator = _AnnotationWorker(feed.renderer, feed.blind)
            device = self.owner.submit(self._prepare).result()
            routes = {}
            for name, camera in self.rig.cameras.items():
                channel = self.channels[name] = _Channel(self, camera)
                route = routes[name] = {"capacity": channel.capacity, "folder": channel.folder,
                                        "archive_capacity": channel.archive.maxsize}
                error = getattr(self.backend, "errors", {}).get(name)
                if error:
                    if camera["required"]:
                        raise RuntimeError(str(error))
                    channel.disabled = route["error"] = str(error)
                    self.rec.event("camera_error", str(error), camera_id=name, required=False)
                if channel.topics:
                    route.update(topics=channel.topics.topics, optical_frame=channel.topics.frame_id)
                if channel.stream:
                    route["stream"] = channel.stream.url
            pipeline = {"session_id": self.clock.session_id, "exposures": "exposures.jsonl", "cameras": routes}
            retention = feed.cfg.get("rig_retention", "full")
            previews = [name for name, ch in self.channels.items()
                        if ch.outputs["preview"] and (not ch.down or retention == "checkpoints")]
            if previews and "batch_jobs" not in self.rec.manifest:
                self.previews = PreviewReaders(self.rec.path, previews, transient=retention != "full")
                if self.previews.endpoint:
                    pipeline["preview_socket"] = self.previews.endpoint
            if self.annotator is not None:
                pipeline["annotation_pid"] = self.annotator.process.pid
            native = self.rec.path / "native.json"
            if feed.ue and native.is_file():
                pipeline["native_sha256"] = sha256(native)
            # Publish the small identity record before announcing a live camera session.
            self.rec.append("capture", 0, **capture_identity(self.rec.manifest, pipeline))
            self.rec.flush()
            self.rec.update(rig_pipeline=pipeline, **{feed.cfg["video"]["backend"] + "_device": device})
        except Exception:
            self.close()
            raise

    def _prepare(self):
        if self.feed.ue:
            from ..ue.multicam import Backend

            video = self.feed.cfg["video"]
            self.backend = Backend(self.scene, self.rig.snapshot, self.feed.cfg["sensors"],
                                   self.rec.path, self.clock.session_id, mega=video.get("ue_mega"),
                                   opaque=video.get("ue_opaque", False), wpo_cm=video.get("ue_wpo_cm"),
                                   world_shadows=video.get("ue_world_shadows", False),
                                   no_ssao=video.get("ue_no_ssao", False), core_limit=video.get("ue_core_limit"),
                                   direct=self.direct)
            return self.backend.prepare()
        from ..egl import RigCamera

        self.backend = RigCamera(self.scene, self.rig.cameras)
        self.backend.warmup(self.rig.cameras if self.direct else None)
        return self.backend.renderer

    def sample(self, frame, source, pose, t, stamp, speed, gyro, drive, *,
               sample_mono_ns, arrival=None, blind=False, stopped=False):
        """Group all exposures at this FDM tick without interpolating over lost samples."""
        if self.idle_since is not None:
            return
        if drive is not None:
            self.drive.append(drive)
        absolute = round(source * 1e9)
        if self.origin_ns is None:
            self.origin_ns = absolute
        now = absolute - self.origin_ns
        due = self.clock.due(now)
        if not due:
            return
        latest = {e["camera_id"]: e["seq"] for e in due}
        group = {}
        with self.drained:
            active = self.media if self.media and self.media.active and not self.media.closed else None
            if self.finishing and active is None and not any(ch.subscribed() for ch in self.channels.values()):
                self.idle_since = t
                self.drive.clear()
                self.rec.event("rig_idle", "本轮已停飞，最后一个相机读者已退出", t=t, source_s=source)
                return
            for row in due:
                name = row["camera_id"]
                channel = self.channels[name]
                media = active if channel.record else None
                if media is None and not channel.subscribed():
                    channel.idle += 1
                    continue
                c = channel.camera
                delay, lost = delivery(c, row["exposure_ns"])
                row.update(frame=frame, source_s=source, source_ns=now, sample_delta_ns=now - row["exposure_ns"],
                           t=t, speed=speed, sample_ns=stamp, sample_mono_ns=sample_mono_ns,
                           fdm_arrival_ns=stamp if arrival is None else arrival,
                           clock="system", encoding="jpeg",
                           session_id=self.clock.session_id, rig_hash=self.rig.rig_hash,
                           width=c["width"], height=c["height"], fps=c["fps"], missed=0, lost=lost,
                           rectified=c["output_mode"] == "rectified", occluded=blind,
                           delay_s=delay * 1e-9, queued_ns=time.time_ns(), queued_mono_ns=time.monotonic_ns(),
                           stamp_ns=stamp + round(self.feed.cfg["video"]["clock_offset_s"] * 1e9))
                if media is not None:
                    try:
                        media.expect(row)
                    except Exception as exc:  # noqa: BLE001 - never stop Odin on a media fault.
                        self.fatal(media, exc)
                        media = None
                    else:
                        self.pending_media[name] += 1
                reason = None
                if row["seq"] != latest[name]:
                    reason = "source_gap"
                elif stopped and channel.down:
                    reason = "camera_stopped"
                if channel.admit(row, media, reason):
                    group[name] = (channel, row, media)
        # Keep reporting even when every exposure was rejected. The FDM thread never polls a queue.
        if now >= self.next_status_ns:
            self.next_status_ns = now + 1_000_000_000  # Once per second of source time.
            self.owner.submit(self._report_status, t, source)
        if group:
            batch = self.owner.submit(self._render, frame, pose, t, self.drive, group, gyro, blind)
            self.drive = []
            for channel, row, media in group.values():
                channel.submit(batch, row, media, pose)

    def _report_status(self, t, source):
        """Read counters on the existing renderer and publish one complete, asynchronous snapshot."""
        cameras = {
            name: {"inflight": ch.inflight, "archive": ch.archive.qsize(), "missing": ch.dropped.total()}
            for name, ch in self.channels.items()
        }
        timeline = self.rec.timeline_status((self.latest_status or {}).get("timeline"))
        self.latest_status = {"t": t, "source_s": source, "cameras": cameras, "timeline": timeline}
        if self.volumes:
            self.latest_status["original_bytes_pending"] = self.volumes.used
        self.rec.append("capture_status", **self.latest_status)

    def _video_jobs(self, group):
        """Read colour only for an eligible synchronized photo or a real JPEG reader."""
        jobs = {}
        media = next((m for _, _, m in group.values() if m is not None), None)
        requested = media.capture_ns if media else 0
        photo = False
        if requested and self.paired <= group.keys():
            rows = [group[n][1] for n in self.paired]
            photo = (len({r["exposure_ns"] for r in rows}) == 1
                     and all(not r["lost"] and min(r["sample_ns"], r["fdm_arrival_ns"]) >= requested for r in rows))
            if photo and media.capture_ns == requested:
                media.capture_ns = 0
        for name, (channel, _, active) in group.items():
            colour = (photo or (channel.down and self.feed.cfg["shared_recording"])
                      or (channel.topics and channel.topics.subscribed())
                      or (channel.stream and channel.stream.readers)
                      or (self.previews and name in self.previews.active))
            if active is None:
                if channel.down and not colour:
                    jobs[name] = (False, False, True, False)
                continue
            jobs[name] = (bool(colour), channel.video_round != media.round, channel.down, True)
            channel.video_round = media.round
        return jobs

    def _render(self, frame, pose, t, drive, group, gyro, blind):
        """Integrate the same history once and give each lens its own final optical pose."""
        started = time.monotonic_ns()
        parents = {}
        for box in boxes_at(self.parents, t):
            transform = np.eye(4)
            transform[:3, 3] = box["center"]
            parents[box["id"]] = transform
        source = next(iter(group.values()))[1]["source_s"]
        all_poses = self.rig.exposed_poses(pose, source, drive, parents=parents, allow_missing=True)
        self.rec.append("rig", t, frame=frame, source_s=source, gimbals=self.rig.gimbals)
        poses = {name: all_poses[name] for name in group if name in all_poses}
        # Even a batch with only missing mounts must consume its physical input once.
        if self.feed.ue:
            captures = [{"camera_id": name, "seq": row["seq"], "exposure_ns": row["exposure_ns"],
                         "T_world_camera": poses[name].tolist()} for name, (_, row, _) in group.items()
                        if name in poses]
            if self.direct:
                jobs = self._video_jobs(group)
                for event in captures:
                    if job := jobs.get(event["camera_id"]):
                        colour, first, gray, record = job
                        event["gpu_video"] = dict(jpeg=colour, first=first, gray=gray, record=record)
            results = self.backend.submit(frame, pose, t, drive, captures, gyro, gimbals=self.rig.gimbals)
        elif self.direct:
            results = self.backend.capture(pose, t, drive, poses, hide=blind, defer_lens=True,
                                           video=self._video_jobs(group))
        else:
            results = self.backend.capture(pose, t, drive, poses, hide=blind, defer_lens=True)
        for name in group.keys() - poses.keys():
            results[name] = ValueError(self.rig.unavailable[name])
        return results, poses, self.rig.rates, started

    def drop(self, row, media, reason, *, offered=False, **details):
        """Separate source loss, injected failures and measured pipeline backpressure."""
        channel = self.channels[row["camera_id"]]
        with channel.counter:
            channel.dropped[reason] += 1
        if channel.down and reason != "downcam_stale":
            try:
                self.rec.append("drops", row["t"], frame=row["seq"] + 1, missed=0, reason=reason,
                                seq=row["seq"], exposure_ns=row["exposure_ns"], camera_id=channel.name)
            except (OSError, ValueError) as exc:
                self.fatal(media, exc)
        self.complete(row, media, "drop", offered=offered, reason=reason, **details)

    def fatal(self, media, exc):
        """Make an unavailable audit trail or failed handoff visible to both finalizers."""
        message = f"相机记录或交付失败 {type(exc).__name__} {exc}"
        if not self.feed.error:
            print(message, flush=True)
            self.feed.error = message
        if media is not None:
            media.error = message

    def complete(self, row, media, status, *, offered=False, **details):
        """Keep each index row atomic and wait only at the media settlement boundary."""
        try:
            line = json.dumps(dict(row, status=status, **details), separators=(",", ":"), allow_nan=False)
            self.log.write(line + "\n")
            if media is not None and status == "drop" and not offered:
                media.drop(row, details["reason"])
        except Exception as exc:  # noqa: BLE001 - never retry a possibly committed offer or settle twice.
            self.fatal(media, exc)
        finally:
            if media is not None:
                with self.drained:
                    name = row["camera_id"]
                    self.pending_media[name] -= 1
                    if not self.pending_media[name]:
                        del self.pending_media[name]
                    if not self.pending_media:
                        self.drained.notify_all()

    def drain_media(self):
        """Detach a finished round, then wait for its already-registered exposures."""
        with self.drained:
            media = self.media
            self.media = None
            while self.pending_media:
                self.drained.wait(timeout=1.)
                for name in list(self.pending_media):
                    lane = self.channels[name]
                    if not lane.deliverer.is_alive() or not lane.writer.is_alive():
                        missing = self.pending_media.pop(name)
                        self.fatal(media, RuntimeError(f"{name} 交付线程已退出，缺失 {missing} 帧"))
        # Settle the admitted prefix before 08. Later non-recorded snapshots are independent.
        for stream in (self.log, self.rec):
            try:
                stream.flush()
            except (OSError, RuntimeError, ValueError) as exc:
                self.fatal(media, exc)
        if self.volumes:
            try:
                self.volumes.seal(self.log.stats()["written_bytes"])
            except (OSError, RuntimeError, ValueError) as exc:
                self.fatal(media, exc)
        self._audit_transport(media)

    def _audit_transport(self, media):
        """Rejected wire traffic may never produce a camera job or a media drop."""
        mux = getattr(self.backend, "mux", None)
        if mux is None:
            return None
        from ..ue.transport import check_delivery

        stats = mux.statistics()
        try:
            check_delivery(stats)
        except RuntimeError as exc:
            self.fatal(media, exc)
        return stats

    def finish_recording(self):
        """Release planned acquisition only after the final, confirmed landing and video stop."""
        with self.drained:
            self.finishing = True

    def close(self):
        """Drain camera workers and release the renderer on the owning thread."""
        try:
            if self.previews:
                self.previews.close()
                self.rec.manifest.get("rig_pipeline", {}).pop("preview_socket", None)
            for channel in self.channels.values():
                channel.close()
            if self.backend is not None:
                self.owner.submit(self.backend.close).result()
        finally:
            self.owner.shutdown()
            if self.annotator is not None:
                try:
                    self.annotator.close()
                except RuntimeError as exc:
                    self.fatal(self.media, exc)
            try:
                self.log.close()
            except RuntimeError as exc:
                self.fatal(self.media, exc)
            if self.volumes:
                try:
                    self.volumes.close()
                except (OSError, RuntimeError, ValueError) as exc:
                    self.fatal(self.media, exc)
            disabled = [c["camera_id"] for c in self.feed.cfg["camera_rig"]["resolved"]
                        if c["camera_id"] not in self.channels]
            capture = {
                "session_id": self.clock.session_id, "origin_source_ns": self.origin_ns, "disabled": disabled,
                "idle_since": self.idle_since,
                "exposure_writer": self.log.stats(),
                "cameras": {name: ch.summary() for name, ch in self.channels.items()},
            }
            if transport := self._audit_transport(self.media):
                capture["ue_transport"] = transport
            if self.volumes:
                capture["original_volumes"] = dict(count=len(self.volumes.parts), peak_bytes=self.volumes.peak,
                                                   capacity_bytes=self.volumes.limit, error=self.volumes.error)
            self.rec.update(rig_capture=capture)
