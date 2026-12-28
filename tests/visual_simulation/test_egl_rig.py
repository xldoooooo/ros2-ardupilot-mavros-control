"""Optical transfer, per-snapshot camera selection and an opt-in EGL raster check."""

import hashlib
import json
import os
import subprocess
import sys
from contextlib import closing
from io import StringIO
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from visual_simulation.camera_rig import CameraRig
from visual_simulation.egl import RigCamera
from visual_simulation.egl.lens import FAR, NEAR, Lens, clip_matrix


def test_optical_pose_projects_both_faces_and_off_axis_downward_principal_point():
    rig = CameraRig("04")
    poses = rig.poses([2., 3., 1.25, .15, -.20, .6])
    for name, transform in poses.items():
        lens = Lens(rig.cameras[name])
        axes, center = transform[:3, :3], transform[:3, 3]
        rays = np.array([[0, 0, 1], [.1, -.08, .6], [-.2, .13, 1.5]])
        xyz = rays @ axes.T + center
        clip = clip_matrix(axes, center, lens.source_k, lens.w, lens.h)
        projected = np.column_stack((xyz, np.ones(len(rays)))) @ clip.T
        pixels = (projected[:, :2] / projected[:, 3:] + 1) * [lens.w/2, lens.h/2] - .5
        reference = rays @ lens.k.T
        np.testing.assert_allclose(pixels, reference[:, :2] / reference[:, 2:])


def test_raw_lens_uses_wider_pinhole_then_distorts_once():
    camera = CameraRig("04").cameras["down"]
    camera["D"] = camera["physical"]["D"]
    with pytest.raises(ValueError, match="有效 D"):
        Lens(camera)
    lens = Lens(dict(camera, output_mode="raw"))
    assert lens.w > lens.width and lens.h > lens.height
    raw = lens.transfer(np.full((lens.h, lens.w, 3), 81, np.uint8))
    assert raw.shape == (1200, 1920, 3) and np.all(raw == 81)
    x, y = 1792, 1060  # A peripheral pixel on the shared four-pixel lens grid.
    uv = cv2.convertMaps(*lens.maps, cv2.CV_32FC2)[0][y, x]
    ray = np.linalg.solve(lens.source_k, [*uv, 1])
    pixel = cv2.projectPoints(ray, np.zeros(3), np.zeros(3), lens.k, lens.d)[0]
    np.testing.assert_allclose(pixel.ravel(), [x, y], atol=1/32)


def test_exposure_white_balance_and_depth_of_field_modify_pixels():
    camera = CameraRig().cameras["gimbal_left"]
    gray = np.full((60, 90, 3), 80, "u1")
    assert np.array_equal(Lens(camera).transfer(gray), gray)
    brighter = Lens(dict(camera, exposure_us=2*camera["exposure_us"])).transfer(gray)
    assert np.all(brighter > gray)
    assert np.array_equal(Lens(dict(camera, gain=2)).transfer(gray), brighter)
    plus_one_ev = dict(camera, reference_ev=camera["reference_ev"] + 1)
    assert np.array_equal(Lens(plus_one_ev).transfer(gray), brighter)
    corrected = Lens(dict(camera, white_balance_k=3000)).transfer(gray)
    assert corrected[0, 0, 0] > corrected[0, 0, 2]
    gray[:, ::2] = 200
    lens = Lens(dict(camera, focus_m=.8, aperture=1.8))
    depth = np.full(gray.shape[:2], (1/.8 - 1/NEAR)/(1/FAR - 1/NEAR), "f4")
    assert np.array_equal(lens.transfer(gray, depth), gray)
    depth.fill((1/.35 - 1/NEAR)/(1/FAR - 1/NEAR))
    assert lens.transfer(gray, depth).std() < gray.std()


def test_one_drive_prefix_for_selected_views(monkeypatch):
    import visual_simulation.egl as egl

    advanced, eyes = [], []
    device = SimpleNamespace(
        view=lambda eye: eyes.append(eye),
        capture=lambda w, h, *_: (np.empty((h, w, 3), "u1"), 1, 2),
        shadow_ms=0,
    )
    factory = SimpleNamespace(renderer="test", device=device, motion=None, plates=[], scene={"ground_z": 0},
                              advance=lambda p, t, d, eye: advanced.append(d),
                              quads=lambda t: np.empty(0),
                              physics_ms=0, print_count=0, cover_count=0)
    monkeypatch.setattr(egl, "Factory", lambda *args, **kwargs: factory)
    rig = CameraRig("04-fixed")
    backend = RigCamera("factory", rig.cameras)
    backend.warmup()
    assert advanced == [[]]
    advanced.clear()
    eyes.clear()
    pose = [1, 0, 1, 0, 0, 0]
    drive = [{"t": i/60, "pose": pose} for i in range(3)]
    poses = rig.poses(pose)
    results = backend.capture(pose, 2/60, drive, poses)
    assert advanced == [drive]
    assert results.keys() == poses.keys() and len(results) == 4
    np.testing.assert_allclose(eyes, [matrix[:3, 3] for matrix in poses.values()])
    assert results["down"][0].shape == (1200, 1920, 3)
    assert results["gimbal_right"][0].shape == (1080, 1920, 3)
    subset = {"gate": poses["gate"], "down": poses["down"]}
    assert backend.capture(pose, 2/60, [], subset).keys() == subset.keys()
    # A non-neutral fixed lens can finish after a later readback and context release.
    backend.lenses["gate"] = Lens(dict(rig.cameras["gate"], gain=2))
    device.capture = lambda w, h, *_: (np.full((h, w, 3), 45, "u1"), 1, 2)
    pending = backend.capture(pose, 2/60, [], subset, defer_lens=True)
    assert callable(pending["gate"]) and not callable(pending["down"])
    device.capture = lambda w, h, *_: (np.full((h, w, 3), 200, "u1"), 1, 2)
    with pytest.warns(RuntimeWarning, match="gate"):
        partial = backend.capture(pose, 2/60, [], dict(subset, gate=np.eye(3)))
    assert isinstance(partial["gate"], RuntimeError)
    assert partial["down"][0].shape == (1200, 1920, 3)
    with pytest.raises(ValueError, match="down"):
        backend.capture(pose, 2/60, [], dict(subset, down=np.eye(3)))
    with pytest.raises(ValueError, match="down"):
        backend.capture(pose, 2/60, [], dict(subset, down=np.diag([-1, 1, 1, 1])))
    backend.close()
    assert factory.device is None
    frame, metrics = pending["gate"]()
    assert np.all(frame == round(45*2**(1/2.2)))
    assert metrics["gpu_read_ms"] == 2 and metrics["lens_ms"] > 0


def test_replay_replaces_sparse_organ_state_and_rejects_bad_indices():
    from visual_simulation.ue.bridge import ORGAN

    table = np.ones((256, 4), dtype="f4")
    device = SimpleNamespace(motion=lambda *args: None)
    plants = SimpleNamespace(params=SimpleNamespace(fan_m_s=0))
    backend = RigCamera.__new__(RigCamera)
    backend.factory = SimpleNamespace(
        motion=SimpleNamespace(buffer=table, plants=plants), device=device,
        scene={"layout_hash": "fuyang-1"}, world={"crop": {"site": "fuyang"}},
        rig=SimpleNamespace(organs=[0, 1]), quads=lambda t: [],
    )
    header = dict(scene="fuyang", layout_hash="fuyang-1", count=1, t=0, pose=[0]*6,
                  plant_source_s=0, rpm=[0]*4, phase_rad=[0]*4, captures=[])
    changes = np.array([(1, [.01, 0, 0, .03])], dtype=ORGAN)
    backend.replay(header, changes.tobytes())
    np.testing.assert_allclose(table[1], [.01, 0, 0, .03])
    assert not table[0].any()
    backend.replay(dict(header, count=0), b"")
    assert not table.any()
    with pytest.raises(ValueError, match="布局"):
        backend.replay(dict(header, layout_hash="older"), changes.tobytes())
    with pytest.raises(ValueError, match="重复"):
        backend.replay(dict(header, count=2), changes.tobytes()*2)
    changes["id"] = 2  # Outside the actual organ table, even though its padded texture is larger.
    with pytest.raises(ValueError, match="越界"):
        backend.replay(header, changes.tobytes())


def test_bench_advances_each_source_tick_once_with_independent_shutters(monkeypatch):
    from visual_simulation.camera_rig import editable_rig
    from visual_simulation.egl import rig_bench

    raw = editable_rig("04")
    for row in raw["instances"]:
        if row["camera_id"] == "gimbal_right":
            row.update(fps=20, phase_ns=2_000_000)
    rig = CameraRig(raw)
    args = SimpleNamespace(start=3, count=9, replay=None, checkpoints=False)
    monkeypatch.setattr(rig_bench, "demonstration", lambda world, t: dict(t=t, pose=[1, 0, 1, 0, 0, 0]))
    consumed, exposures = [], []
    for header, drive in rig_bench._states({"world": {}}, rig, args):
        captures = header["captures"]
        if captures:
            consumed.extend(row["t"] for row in drive)
        exposures.extend((header["frame"], e["exposure_ns"]) for e in captures if e["camera_id"] == "gimbal_right")
    assert consumed == [i/60 for i in range(12)]
    assert exposures == [(4, 2_000_000), (7, 52_000_000), (10, 102_000_000)]


def test_egl_replay_checks_mesh_even_when_layout_matches(tmp_path):
    from visual_simulation.egl import rig_bench

    path = tmp_path / "fixed.jsonl"
    state = {"frame": 0, "t": 0, "count": 0, "offset_bytes": 0, "layout_hash": "same", "mesh_version": 2}
    path.write_text(json.dumps(state) + "\n")
    path.with_suffix(".bin").write_bytes(b"")
    args = SimpleNamespace(start=0, count=1, sensors="all", replay=path)
    scene = {"world": {"layout": {}, "crop": {"site": "fuyang", "mesh_version": 3}}, "layout_hash": "same"}
    with pytest.raises(ValueError, match="mesh_version"):
        list(rig_bench._states(scene, CameraRig(), args))


def test_bench_preserves_fifo_jpegs_while_optional_lens_is_unavailable(tmp_path, monkeypatch):
    from visual_simulation.egl import rig_bench

    settings = CameraRig("04-fixed", "down,gate").cameras
    for camera in settings.values():
        camera.update(width=48, height=24)
    rig = SimpleNamespace(cameras=settings)

    def states(scene, rig, args):
        for seq in range(args.count):
            now = round(seq*1e9/30)
            captures = [dict(camera_id=name, T_world_camera=np.eye(4).tolist(), exposure_ns=now, seq=seq)
                        for name in settings]
            yield dict(frame=seq, t=seq/30, source_ns=now, session_id="unit", pose=[0.]*6, captures=captures), []

    def render(pose, t, drive, transforms):
        return {"down": (np.full((24, 48, 3), round(t*300), "u1"), {}), "gate": RuntimeError("gate unavailable")}

    monkeypatch.setattr(rig_bench, "_states", states)
    args = SimpleNamespace(output=tmp_path, replay=None, checkpoints=False, count=5)
    backend = SimpleNamespace(factory=SimpleNamespace(scene={"tags": []}), capture=render)
    log = StringIO()
    stats = rig_bench._measure(backend, rig, args, log, None)["sensors"]
    rows = list(map(json.loads, log.getvalue().splitlines()))
    assert stats["gate"]["failures"] == 5 and not stats["gate"]["decoded"]
    assert stats["down"]["decoded"] == 5 and stats["down"]["pending_peak"] <= rig_bench.PENDING_LIMIT
    down = [row for row in rows if row["camera_id"] == "down"]
    assert [row["seq"] for row in down] == list(range(5))
    assert all(a["saved_ns"] < b["saved_ns"] for a, b in zip(down, down[1:]))
    for row in down:
        data = (tmp_path / row["path"]).read_bytes()
        assert hashlib.sha256(data).hexdigest() == row["sha256"]
        assert np.all(cv2.imdecode(np.frombuffer(data, "u1"), 0) == 10*row["seq"])


@pytest.mark.integration
@pytest.mark.skipif(os.getenv("VISUAL_SIM_EGL_TEST") != "1", reason="需要可选 EGL 设备与本机原生模块")
def test_egl_worker_can_exit_after_releasing_its_context():
    """A driver thread destructor can crash after Python reports a successful draw."""
    script = """
from concurrent.futures import ThreadPoolExecutor
from visual_simulation.egl import _native

def probe():
    device = _native().Renderer(64, 64, 0)
    return device.renderer

with ThreadPoolExecutor(max_workers=1) as pool:
    print(pool.submit(probe).result(), flush=True)
"""
    subprocess.run([sys.executable, "-c", script], cwd=Path(__file__).resolve().parents[2], check=True)


@pytest.mark.integration
@pytest.mark.skipif(os.getenv("VISUAL_SIM_EGL_TEST") != "1", reason="需要可选 EGL 设备与本机原生模块")
def test_coplanar_prints_do_not_fight_the_slab_at_a_tilt():
    """Reproduce torn tape and Tag 2 at the recorded tilt, preserving geometric occlusion."""
    from visual_simulation.ground import tag_extent
    from visual_simulation.inspection_plan import pixels
    from visual_simulation.scene import load_scene

    scene = load_scene("strawberry_fuyang")
    tag = next(t for t in scene["tags"] if t["id"] == 2)
    rig = CameraRig("04", "down")
    # Synthetic flight row 2450. A level camera does not expose this depth conflict.
    pose = [5.33031, .008547, 1.248535, .000007039969787948, -.009397487635629, .001210546903828]
    views = rig.poses(pose)

    def samples(image, x, y, z):
        xyz = np.broadcast_arrays(x, y, z)
        uv = pixels(rig.cameras["down"], views["down"], np.column_stack(xyz))
        u, v = np.rint(uv).astype(int).T
        return image[v, u]

    with closing(RigCamera(scene, rig.cameras)) as backend:
        def photograph(hide=False):
            return backend.capture(pose, 0., [], views, hide=hide)["down"][0]

        clean = photograph()
        z = scene["ground_z"]
        tape = samples(clean, np.linspace(5.46, 5.72, 650), 0., z)
        # Sample along the centre of the white margin, away from filtering at both edges.
        margin = (tag_extent(tag) + tag["size"]) / 4
        x = tag["x"] + np.linspace(-.07, .07, 350)
        border = samples(clean, x, margin, z)
        np.testing.assert_allclose(tape, 12, atol=1)
        np.testing.assert_allclose(border, 255, atol=1)
        assert not np.array_equal(samples(photograph(True), x, margin, z), border)
        panel = dict(center=[tag["x"], tag["y"], .12], size=[.12, .12, .02])
        backend.factory.dynamic.append(panel)
        blocked = photograph()
        uv = (tag["x"], tag["y"], .12)
        assert not np.array_equal(samples(blocked, *uv), samples(clean, *uv))
        backend.factory.dynamic.remove(panel)
        assert np.array_equal(photograph(), clean)


@pytest.mark.integration
@pytest.mark.skipif(os.getenv("VISUAL_SIM_NVENC_TEST") != "1", reason="需要带 NVENC 的 NVIDIA EGL 主机")
def test_egl_texture_to_nvenc_preserves_eye_orientation_color_and_gray():
    """An asymmetric coloured target catches channel swaps, vertical flips and stale input."""
    import av

    from visual_simulation.egl import _native

    device = _native().Renderer(640, 480, 0)
    device.open_video("down", 640, 480, 60, 1, 6000000)
    texture = device.texture(np.full((8, 8, 3), [26, 68, 207], np.uint8))
    points = np.float32([[-1, -1, 0, 0, 0], [0, -1, 0, 1, 0], [0, 0, 0, 1, 1], [-1, 0, 0, 0, 1]])
    device.mesh(texture, points, np.uint32([0, 1, 2, 0, 2, 3]), 0, False)
    args = (640, 480, np.eye(4), np.empty((0, 3), np.float32), 0, 0, "down")
    image, _, _, packet, key, gray = device.capture(*args, True, True, True)
    assert key and packet
    decoder = av.CodecContext.create("h264", "r")
    frame, = decoder.decode(av.Packet(packet))
    bgr = frame.to_ndarray(format="bgr24")
    np.testing.assert_allclose(gray, cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), atol=1)
    assert image[100, 100, 2] > image[350, 100, 2] + 80
    for y in (100, 350):
        for x in (100, 510):
            np.testing.assert_allclose(bgr[y, x], image[y, x], atol=10)
    image, _, _, packet, key, mono = device.capture(*args, False, False, True, False)
    assert image is None and not packet and not key
    np.testing.assert_array_equal(gray, mono)
    image, _, _, packet, key, mono = device.capture(*args, False, False, False)
    assert image is None and mono is None and len(decoder.decode(av.Packet(packet))) == 1
