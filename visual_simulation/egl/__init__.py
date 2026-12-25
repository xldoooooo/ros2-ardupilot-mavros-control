"""Optional Blender-free headless renderer for static and rigged factory assets.

The desktop uses Qt. This probe uses the same metre-space mesh and calibrated
camera frames without starting a GUI, a display server or a control client.
"""

import importlib.util
import time
from pathlib import Path

import cv2
import numpy as np

from ..camera import Renderer, camera_transform, image_camera, load_camera, scene_camera
from ..factory import checked_asset, mesh_buffers
from ..geometry import boxes_at
from ..ground import Ground
from ..inspection_media.gimbal import HEIGHT, WIDTH, Gimbal, _face, _plate
from ..scene import load_scene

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
    axes, center = camera_transform(pose, mount)
    view = np.eye(4)
    view[:3, :3] = axes.T
    view[:3, 3] = -axes.T @ center
    near, far = 0.01, 150.0  # Metres, covers the synthetic hall.
    clip = np.array([
        [2*k[0, 0]/width, 0, (2*k[0, 2]+1)/width-1, 0],
        [0, 2*k[1, 1]/height, (2*k[1, 2]+1)/height-1, 0],
        [0, 0, (far+near)/(far-near), -2*near*far/(far-near)],
        [0, 0, 1, 0],
    ])
    return clip @ view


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
    """One thread-affine pbuffer, two independently mounted pinhole sensors."""

    def __init__(self, scene="factory", index=0, down=None):
        self.scene = load_scene(scene)
        self.world = world = self.scene["world"]
        asset = checked_asset(world, "hall")
        down = down or image_camera(scene_camera(self.scene, load_camera()), {"rectify": True, "residual_px": 0.0})
        gimbal = Gimbal(world)
        self.lenses = {
            "down": (down["T_fcu_camera"], np.array(down["K"]), down["width"], down["height"]),
            "gimbal": (gimbal.mount, gimbal.k, WIDTH, HEIGHT),
        }
        self.device = _native().Renderer(max(WIDTH, down["width"]), max(HEIGHT, down["height"]), index)
        self.renderer = self.device.renderer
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
        for vertices, indices in rig.meshes:
            self.device.prototype(vertices, indices)
        boxes = {box["id"]: box for box in self.world["boxes"]}
        for part in rig.parts:
            box = boxes[part.name]
            margin = .14 if part.count else 0.
            self.device.instance(part.mesh, part.begin if part.count else -1, box["center"],
                                 np.array(box["size"])*.5 + margin)
        # The blower housing is fixed. The seven pitched vanes rotate on its X axis.
        fan = np.zeros((7, 4, 14), "f4")
        for i, angle in enumerate(np.arange(7)*np.pi*2/7):
            c, s = np.cos(angle), np.sin(angle)
            fan[i, :, 0] = [-.006, -.006, .006, .006]
            fan[i, :, 1:3] = np.array([[.04, -.027], [.14, -.016], [.14, .043], [.04, .026]]) @ [[c,s],[-s,c]]
            fan[i, :, 3] = -1
            fan[i, :, 6:8] = (UV + [2, 7]) / 8
        self.device.prototype(fan.reshape(-1, 14), np.concatenate([QUAD + 4*i for i in range(7)]))
        for tier in range(crop["levels"]):
            for side in (-1, 1):
                center = [crop["start_x_m"]-.23, side*(crop["aisle_width_m"]+crop["rack_depth_m"])/2,
                          crop["first_lip_m"] + tier*crop["pitch_m"] + .185]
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
            self.device.mesh(self.device.texture(texture), vertices, QUAD)

        floor(ground.texture, xy, ground.z)
        for band, color in ground.tape:
            for i in range(len(band)//2 - 1):
                floor(np.full((2, 2, 3), color, "u1"), band[[i, i+1, -i-2, -i-1]], ground.z)
        self.plates = []
        for i, target in enumerate(self.world["targets"], 1):
            if i > 255:
                raise ValueError("EGL 模板最多容纳 255 个巡检目标")
            plate = _face(np.array(target["center"], float), target["size"], 1, -1)
            self.plates.append((target["id"], plate.mean(axis=0)))
            self.device.mesh(self.device.texture(_plate(target["id"])), np.column_stack((plate, UV)), QUAD, i)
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

    def capture(self, camera, pose, t=0.0, hide=False):
        """Return a physical BGR exposure, GPU draw ms and synchronous readback ms."""
        mount, k, w, h = self.optics(camera, pose)
        if self.motion:
            start = time.perf_counter()
            if self.inputs is None:
                self.motion.advance({"pose": pose, "t": t})
            else:
                for sample in self.inputs:
                    self.motion.advance(sample)
                self.inputs = None
            eye = camera_transform(pose, mount)[1]
            angle = self.motion.clock * self.motion.plants.params.fan_m_s * 4*np.pi
            self.device.motion(self.motion.pack(), eye, pose[:3], angle)
            self.physics_ms = (time.perf_counter() - start) * 1000
        quads = [_face(np.array(b["center"], float), b["size"], axis, sign)
                 for b in boxes_at(self.dynamic, t) for axis in range(3) for sign in (-1, 1)]
        matrix = camera_matrix(pose, mount, k, w, h)
        return self.device.capture(w, h, matrix.T, np.float32(quads),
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
