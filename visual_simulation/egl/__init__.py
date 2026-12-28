"""Optional Blender-free headless renderer for static and rigged factory assets.

The desktop uses Qt. This probe uses the same metre-space mesh and calibrated
camera frames without starting a GUI, a display server or a control client.
"""

import importlib.util
import time
import warnings
from fractions import Fraction
from functools import partial
from pathlib import Path

import cv2
import numpy as np

from ..camera import Renderer, camera_transform, image_camera, load_camera, scene_camera
from ..cameras.schema import transform as rigid_transform
from ..factory import checked_asset, mesh_buffers
from ..geometry import boxes_at
from ..ground import Ground
from ..inspection_media.gimbal import HEIGHT, WIDTH, Gimbal, _face, _plate
from ..scene import load_scene
from .lens import Lens, clip_matrix

QUAD = np.uint32([0, 1, 2, 0, 2, 3])
UV = np.float32([[0, 0], [1, 0], [1, 1], [0, 1]])


def _native():
    path = Path(__file__).resolve().parents[1] / "local/egl/_warehouse.so"
    if not path.is_file():
        raise RuntimeError("缺少可选模块，请先执行 bash visual_simulation/egl/build.sh")
    spec = importlib.util.spec_from_file_location("_warehouse", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def camera_matrix(pose, mount, k, width, height):
    """Map ENU to OpenGL clip coordinates with OpenCV pixel-centre convention."""
    return clip_matrix(*camera_transform(pose, mount), k, width, height)


def _upload_glb(device, path, origin):
    """Accept the documented factory GLB subset only. Fail on unexpected transforms."""
    meta, view, read = mesh_buffers(path)
    textures = []
    for source in meta["images"]:
        data = cv2.imdecode(np.frombuffer(view(source["bufferView"]), "u1"), cv2.IMREAD_COLOR)
        textures.append(device.texture(data))
    for node in meta["nodes"]:
        if node.keys() & {"matrix", "scale", "rotation", "children"}:
            raise ValueError("仅支持平移，请在导出时应用其他物体变换")
        # Instanced vegetation uses local vertex buffers and glTF Y-up translations.
        translation = np.asarray(node.get("translation", (0, 0, 0)), dtype=float)
        if translation.shape != (3,) or not np.isfinite(translation).all():
            raise ValueError("GLB 物体平移无效")
        for primitive in meta["meshes"][node["mesh"]]["primitives"]:
            if primitive.get("mode", 4) != 4:
                raise ValueError("需要三角面")
            attrs = primitive["attributes"]
            xyz = (read(attrs["POSITION"]) + translation)[:, [0, 2, 1]]
            xyz[:, 1] *= -1  # glTF (east, up, south) to ENU.
            uv = read(attrs["TEXCOORD_0"])
            material = meta["materials"][primitive["material"]]["pbrMetallicRoughness"]
            image = meta["textures"][material["baseColorTexture"]["index"]]["source"]
            device.mesh(textures[image], np.column_stack((xyz + origin, uv)), read(primitive["indices"]))


class Factory:
    """One thread-affine pbuffer and a single shared world. Retain the two legacy lenses."""

    def __init__(self, scene="factory", index=0, down=None, *, buffer_size=None):
        self.scene = load_scene(scene)
        self.world = world = self.scene["world"]
        asset = checked_asset(world, "hall")
        multi = buffer_size is not None or world.get("layout")
        if buffer_size is None:
            down = down or image_camera(scene_camera(self.scene, load_camera()), {"rectify": True, "residual_px": 0.0})
            gimbal = Gimbal(world)
            self.lenses = {
                "down": (down["T_fcu_camera"], np.array(down["K"]), down["width"], down["height"]),
                "gimbal": (gimbal.mount, gimbal.k, WIDTH, HEIGHT),
            }
            buffer_size = max(WIDTH, down["width"]), max(HEIGHT, down["height"])
        self.device = _native().Renderer(*buffer_size, index)
        self.renderer = self.device.renderer
        if multi and not all(hasattr(self.device, key) for key in ("view", "racks", "depth")):
            raise RuntimeError("EGL 多实例需要重新运行 bash visual_simulation/egl/build.sh")
        if any(name in self.renderer.lower() for name in ("llvmpipe", "softpipe", "swrast", "software")):
            raise RuntimeError(f"非 GPU 渲染器 {self.renderer}")
        self.motion = self.inputs = None
        self.physics_ms = 0.
        if world.get("crop") and world.get("quality") != "light":
            self._farm(asset)
        else:
            _upload_glb(self.device, asset, np.asarray(world.get("origin", [0, 0, 0])))
        self.dynamic = [b for b in world["boxes"] if "active_s" in b or "velocity_m_s" in b]
        self._overlay(Ground(self.scene))

    def _farm(self, asset):
        """Keep instance deformation on the GPU. Never modify the print or plate layers."""
        from ..factory.rig import Motion, Rig

        crop = self.world["crop"]
        self.rig = rig = Rig(asset, self.world.get("origin", [0, 0, 0]))
        if not rig.organs:
            raise ValueError("旧草莓资产没有形变权重，请重新导出或设置 world.quality 为 light")
        self.motion = Motion(self.world, rig)
        sheet = cv2.imdecode(np.frombuffer(rig.atlas, "u1"), cv2.IMREAD_COLOR)
        path = Path(__file__).parent
        self.device.farm(self.device.texture(sheet), (path / "crop.vert").read_text(),
                         (path / "crop.frag").read_text(), crop["pitch_m"], crop["first_lip_m"],
                         crop["levels"], crop["aisle_width_m"] / 2, self.world.get("exposure", 1.))
        layout = self.world.get("layout", {})
        racks = layout.get("racks", [])
        rack_ids = {rack["id"]: i for i, rack in enumerate(racks)}
        if racks:
            self.device.racks([(r["y"], r["depth_m"]/2, r["first_lip_m"], r["pitch_m"], r["levels"])
                               for r in racks], layout["lights"])
        for vertices, indices in rig.meshes:
            self.device.prototype(vertices, indices)
        boxes = {box["id"]: box for box in self.world["boxes"]}
        for part in rig.parts:
            box = boxes[part.name]
            margin = .14 if part.count else 0.
            half = np.array(box["size"])*.5 + margin
            instance = (part.mesh, part.begin if part.count else -1, part.center, half)
            if racks:
                self.device.instance(*instance, rack_ids[box["rack_id"]] if "rack_id" in box else -1)
            else:
                self.device.instance(*instance)
        # The blower housing is fixed. The seven pitched vanes rotate on its X axis.
        fan = np.zeros((7, 4, 14), "f4")
        for i, angle in enumerate(np.arange(7)*np.pi*2/7):
            c, s = np.cos(angle), np.sin(angle)
            fan[i, :, 0] = [-.006, -.006, .006, .006]
            fan[i, :, 1:3] = np.array([[.04, -.027], [.14, -.016], [.14, .043], [.04, .026]]) @ [[c,s],[-s,c]]
            fan[i, :, 3] = -1
            fan[i, :, 6:8] = (UV + [2, 7]) / 8
        self.device.prototype(fan.reshape(-1, 14), np.concatenate([QUAD + 4*i for i in range(7)]))
        if not racks:
            racks = [dict(crop, x=crop["start_x_m"], y=side*(crop["aisle_width_m"]+crop["rack_depth_m"])/2)
                     for side in (-1, 1)]
        for rack in racks:
            for tier in range(rack["levels"]):
                center = [rack["x"]-.23, rack["y"], rack["first_lip_m"] + tier*rack["pitch_m"] + .185]
                self.device.instance(len(rig.meshes), -2, center, [.01,.16,.16])

    def optics(self, camera, pose):
        mount, k, w, h = self.lenses[camera]
        if camera == "gimbal" and self.motion:
            from ..factory.rig import suspension

            mount = mount.copy()
            mount[:3, :3] = suspension(pose, self.world) @ mount[:3, :3]
        return mount, k, w, h

    def _overlay(self, ground):
        """Use the physical floor, tape, prints and plates. No configured_tag data."""
        xmin, ymin, xmax, ymax = self.scene["background"]["bounds"]
        xy = [[xmin, ymax], [xmax, ymax], [xmax, ymin], [xmin, ymin]]

        def floor(texture, points, z):
            vertices = np.column_stack((points, np.full(4, z), UV))
            # Elevated papers retain their own depth. Only coincident prints
            # participate in the shared floor pass.
            self.device.mesh(self.device.texture(texture), vertices, QUAD, ground=z == ground.z)

        floor(ground.texture, xy, ground.z)
        for band, color in ground.tape:
            for i in range(len(band)//2 - 1):
                floor(np.full((2, 2, 3), color, "u1"), band[[i, i+1, -i-2, -i-1]], ground.z)
        for texture, corners in ground.tape_patches:
            floor(texture, corners, ground.z)
        self.plates = []
        backing = None
        for i, target in enumerate(self.world.get("targets", []), 1):
            center = np.array(target["center"], float)
            side = target.get("normal_y", -1)
            plate = _face(center, target["size"], 1, side)
            if side > 0:
                plate = plate[[1, 0, 3, 2]]  # Optical right is -X when looking south.
            self.plates.append((target["id"], plate.mean(axis=0)))
            self.device.mesh(self.device.texture(_plate(target["id"])), np.column_stack((plate, UV)), QUAD, i)
            if "normal_y" in target:
                # Keep text on the printed face only. A plate seen from behind is opaque.
                if backing is None:
                    backing = self.device.texture(np.full((2, 2, 3), (181, 182, 177), "u1"))
                back = _face(center, target["size"], 1, -side)
                self.device.mesh(backing, np.column_stack((back, UV)), QUAD)
        if self.motion:
            from ..factory.rig import brackets

            texture = self.device.texture(np.full((2, 2, 3), (105, 94, 81), "u1"))
            for center, size in brackets(self.world):
                for axis in range(3):
                    for sign in (-1, 1):
                        face = _face(np.array(center), size, axis, sign)
                        self.device.mesh(texture, np.column_stack((face, UV)), QUAD)
        self.print_count = len(ground.papers)
        for marker, paper, z in ground.papers:
            floor(marker, paper, z)
        for polygon, color in ground.covers:
            if len(polygon) != 4:
                raise ValueError("EGL 仅支持四角平面遮挡物")
            floor(np.full((2, 2, 3), color, "u1"), polygon, ground.z)
        self.cover_count = len(ground.covers)

    def advance(self, pose, t, inputs, eye):
        """Apply the causal drive prefix and upload a single organ table per source sample."""
        if self.motion:
            start = time.perf_counter()
            if inputs is None:
                self.motion.advance({"pose": pose, "t": t})
            else:
                for sample in inputs:
                    self.motion.advance(sample)
            angle = self.motion.clock * self.motion.plants.params.fan_m_s * 4*np.pi
            self.device.motion(self.motion.pack(), eye, pose[:3], angle)
            self.physics_ms = (time.perf_counter() - start) * 1000

    def quads(self, t):
        """Use the original sample time for moving scene objects, independently of readback."""
        quads = [_face(np.array(b["center"], float), b["size"], axis, sign)
                 for b in boxes_at(self.dynamic, t) for axis in range(3) for sign in (-1, 1)]
        return np.float32(quads)

    def capture(self, camera, pose, t=0.0, hide=False):
        """Return a physical BGR exposure, GPU draw ms and synchronous readback ms."""
        mount, k, w, h = self.optics(camera, pose)
        self.advance(pose, t, self.inputs, camera_transform(pose, mount)[1])
        self.inputs = None
        matrix = camera_matrix(pose, mount, k, w, h)
        return self.device.capture(w, h, matrix.T, self.quads(t),
                                   self.print_count if hide else 0, self.cover_count)

    def visible_plates(self, pose):
        """Only a plate whose centre survived depth testing can count as visible."""
        mount, k, width, height = self.optics("gimbal", pose)
        axes, origin = camera_transform(pose, mount)
        visible = {}
        for i, (number, center) in enumerate(self.plates, 1):
            x, y, z = k @ axes.T @ (center - origin)
            if z <= 0:
                continue
            u, v = round(x/z), round(y/z)
            if 0 <= u < width and 0 <= v < height and self.device.label(u, v) == i:
                visible[number] = (float(x/z), float(y/z))
        return visible


def _finish(lens, image, depth, metrics):
    """Apply CPU lens effects to private arrays. This may run on an encoder thread."""
    start = time.perf_counter()
    result = lens.transfer(image, depth)
    lens_ms = (time.perf_counter() - start)*1000 + metrics["lens_ms"]
    return result, dict(metrics, lens_ms=lens_ms)


class RigCamera:
    """Render the due optical poses on one EGL owner, without touching the control loop."""

    def __init__(self, scene, cameras, index=0):
        self.errors, self.lenses = {}, {}
        self.required = {name for name, camera in cameras.items() if camera["required"]}
        for name, camera in cameras.items():
            try:
                self.lenses[name] = Lens(camera)
            except (ValueError, cv2.error) as exc:
                self._disable(name, exc)
        if not self.lenses:
            raise ValueError("EGL 需要至少一台启用的相机")
        size = max(c.w for c in self.lenses.values()), max(c.h for c in self.lenses.values())
        self.factory = Factory(scene, index, buffer_size=size)
        self.renderer = self.factory.renderer
        self.centers = np.asarray([p for _, p in self.factory.plates], float).reshape(-1, 3)

    def _disable(self, name, error):
        """Fail required cameras explicitly; an optional branch cannot invalidate its peers."""
        if name in self.required:
            raise error
        self.errors[name] = f"EGL 选配相机 {name} 已停用，{error}"
        warnings.warn(self.errors[name], RuntimeWarning)

    def warmup(self, video=None):
        """Prime shader, lens and readback resources without stepping the simulation clock."""
        center = [0., 0., self.factory.scene["ground_z"] + 1.25]
        down = np.array([[0., -1., 0., center[0]], [-1., 0., 0., center[1]],
                         [0., 0., -1., center[2]], [0., 0., 0., 1.]])
        jobs = {}
        for name, camera in (video or {}).items():
            if not hasattr(self.factory.device, "open_video"):
                raise RuntimeError("需要重新构建 bash visual_simulation/egl/build.sh --nvenc")
            rate = Fraction(str(camera["fps"]))
            self.factory.device.open_video(name, camera["width"], camera["height"], rate.numerator,
                                           rate.denominator, camera["outputs"]["bitrate_bps"])
            jobs[name] = (False, True, camera["role"] == "navigation")
        self.capture(center + [0.] * 3, 0., [], dict.fromkeys(self.lenses, down), video=jobs)

    def capture(self, pose, t, drive, poses, *, hide=False, defer_lens=False, video=None):
        """Return BGR and metrics per eye. With defer_lens, CPU effects may return a zero-arg job."""
        world = self.factory
        world.advance(pose, t, drive, pose[:3])
        shared = dict(physics_ms=world.physics_ms)
        if world.motion:
            shared.update(world.motion.diagnostics())
        return self._images(t, poses, shared, hide, defer_lens, video)

    def replay(self, header, payload):
        """Render a validated UE snapshot without reintegrating the recorded organs."""
        from ..ue.bridge import ORGAN
        from ..ue.multicam import legacy_layout

        world = self.factory
        if (not world.motion or header["scene"] != world.world["crop"]["site"]
                or header.get("layout_hash") != world.scene.get("layout_hash", legacy_layout(header["scene"]))):
            raise ValueError("EGL 回放与当前物理场地或布局不匹配")
        if len(payload) != header["count"] * ORGAN.itemsize:
            raise ValueError("植株快照长度错误")
        values = np.frombuffer(payload, dtype=ORGAN)
        ids = values["id"]
        if ((ids >= len(world.rig.organs)).any() or not np.isfinite(values["delta"]).all()
                or len(np.unique(ids)) != len(ids)):
            raise ValueError("植株快照含越界、重复或无效的器官状态")
        table = world.motion.buffer
        table.fill(0)
        table[ids] = values["delta"]
        shared = {key: header[key] for key in ("rpm", "phase_rad", "plant_source_s")}
        angle = header["plant_source_s"] * world.motion.plants.params.fan_m_s * 4*np.pi
        body = header["pose"][:3]
        world.device.motion(table, body, body, angle)
        poses = {c["camera_id"]: c["T_world_camera"] for c in header["captures"]}
        if len(poses) != len(header["captures"]):
            raise ValueError("同一状态重复请求了同一路相机，请提高源记录频率")
        return self._images(header["t"], poses, shared, False)

    def _images(self, t, poses, shared, hide, defer_lens=False, video=None):
        """Render each selected eye before replacing the shared state."""
        quads = self.factory.quads(t)
        images = {}
        for name, transform in poses.items():
            if name not in self.errors:
                try:
                    images[name] = self._draw(name, transform, quads, shared, hide, defer_lens,
                                              (video or {}).get(name))
                    continue
                except (ValueError, RuntimeError, cv2.error) as exc:
                    self._disable(name, exc)
            images[name] = RuntimeError(self.errors[name])
        return images

    def _draw(self, name, transform, quads, shared, hide, defer_lens, video=None):
        """Use the final ENU pose, without applying another mount or stabilizer."""
        world = self.factory
        lens = self.lenses[name]
        transform = rigid_transform(transform, f"{name} 的光学位姿")
        axes, eye = transform[:3, :3], transform[:3, 3]
        matrix = clip_matrix(axes, eye, lens.source_k, lens.w, lens.h)
        world.device.view(eye)
        args = (lens.w, lens.h, matrix.T, quads, world.print_count if hide else 0, world.cover_count)
        if video is not None:
            if lens.aperture or lens.maps or lens.response is not None:
                raise ValueError("显卡直通不能跳过镜头处理")
            image, draw, transfer, packet, key, gray = world.device.capture(*args, name, *video)
            metrics = dict(shared, gpu_draw_ms=draw, gpu_delivery_ms=transfer,
                           shadow_ms=world.device.shadow_ms, visible=self._visible(lens, axes, eye),
                           visible_method="depth_stencil", _gray=gray)
            if packet:
                metrics.update(_h264=packet, keyframe=key)
            return image, metrics
        image, draw, read = world.device.capture(*args)
        start = time.perf_counter()
        depth = world.device.depth(lens.w, lens.h) if lens.aperture else None
        timings = dict(shared, gpu_draw_ms=draw, gpu_read_ms=read,
                       shadow_ms=world.device.shadow_ms, lens_ms=(time.perf_counter() - start)*1000)
        timings.update(visible=self._visible(lens, axes, eye), visible_method="depth_stencil")
        if not (lens.aperture or lens.maps or lens.response is not None):
            return image, timings
        # The native capture and depth calls allocate independent arrays. No EGL
        # context or mutable scene object escapes into the per-camera JPEG FIFO.
        if defer_lens:
            return partial(_finish, lens, image, depth, timings)
        return _finish(lens, image, depth, timings)

    def _visible(self, lens, axes, eye):
        """Audit only. A projected centre must survive depth testing in this exact view."""
        local = (self.centers - eye) @ axes
        points = local @ lens.source_k.T
        x, y, z = points.T
        ok = (z > 0) & (x >= 0) & (x < lens.w*z) & (y >= 0) & (y < lens.h*z)
        visible = {}
        for i in np.flatnonzero(ok):
            u, v = points[i, :2] / z[i]
            col, row = round(u), round(v)
            if col >= lens.w or row >= lens.h or self.factory.device.label(col, row) != i + 1:
                continue
            if lens.maps:
                pixel = cv2.projectPoints(local[i], np.zeros(3), np.zeros(3), lens.k, lens.d)[0]
                u, v = pixel.ravel()
            if 0 <= u < lens.width and 0 <= v < lens.height:
                visible[self.factory.plates[i][0]] = [float(u), float(v)]
        return visible

    def close(self):
        """Release the thread-affine context on its owner after the final view."""
        self.factory.device = None


class Downcam(Renderer):
    """Draw on a single context owner. Each returned BGR array can be encoded independently."""

    def __init__(self, scene, lens):
        super().__init__(scene, lens)
        self.factory = None
        self.hide = False

    def prepare(self):
        if np.any(self.camera["D"]):
            raise ValueError("EGL 下视仅支持无残余畸变的针孔输出")
        self.factory = Factory(self.scene, down=self.camera)
        return self.factory.renderer

    def _image(self, pose, t):
        frame, draw, read = self.factory.capture("down", pose, t, hide=self.hide)
        self.gpu_times = {"gpu_draw_s": draw * .001, "gpu_read_s": read * .001}
        if self.factory.motion:
            self.gpu_times.update(self.factory.motion.diagnostics(), physics_ms=self.factory.physics_ms,
                                  shadow_ms=self.factory.device.shadow_ms)
        return frame

    def close(self):
        self.factory = None


class SideCamera(Gimbal):
    """Run in the isolated media process. No control or calibration feedback."""

    def __init__(self, scene):
        super().__init__(scene["world"])
        self.factory = Factory(scene)

    def render(self, pose, t=0.0):
        frame, draw, read = self.factory.capture("gimbal", pose, t)
        self.gpu_times = {"gpu_draw_ms": draw, "gpu_read_ms": read}
        if self.factory.motion:
            self.gpu_times.update(self.factory.motion.diagnostics(), physics_ms=self.factory.physics_ms,
                                  shadow_ms=self.factory.device.shadow_ms)
        return frame, self.factory.visible_plates(pose)
