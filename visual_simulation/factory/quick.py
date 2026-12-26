"""Qt Quick 3D adapter for shared greenhouse meshes and the live deformation table."""

import math

import numpy as np
from PySide6.QtCore import QSize, QUrl
from PySide6.QtGui import QVector3D
from PySide6.QtQuick3D import QQuick3DGeometry, QQuick3DTextureData

from ..camera import camera_transform
from ..camera_rig import CameraRig
from ..render3d import BASIS, _quaternion, _section, position
from .propeller import HEIGHT_M, MOTORS, TIP
from .rig import LUT_WIDTH, Motion, Part, Rig, suspension


def _geometry(vertices, triangles):
    """One interleaved indexed buffer per prototype. Keep local pivots intact."""
    data = vertices.copy()
    for start in (0, 3, 10):
        x, y, z = vertices[:, start : start + 3].T
        data[:, start : start + 3] = np.column_stack((x, z, -y))
    mesh = QQuick3DGeometry()
    mesh.setPrimitiveType(mesh.PrimitiveType.Triangles)
    mesh.setStride(data.strides[0])
    sem, types = mesh.Attribute.Semantic, mesh.Attribute.ComponentType
    for attr, offset in (
        (sem.PositionSemantic, 0),
        (sem.NormalSemantic, 3),
        (sem.TexCoordSemantic, 6),
        (sem.TexCoord1Semantic, 8),
        (sem.ColorSemantic, 10),
    ):
        mesh.addAttribute(attr, offset * 4, types.F32Type)
    mesh.addAttribute(sem.IndexSemantic, 0, types.U32Type)
    mesh.setVertexData(data.tobytes())
    mesh.setIndexData(triangles.tobytes())
    margin = 0.14 if data[:, 9].any() else 0.0
    mesh.setBounds(QVector3D(*(data[:, :3].min(axis=0) - margin)), QVector3D(*(data[:, :3].max(axis=0) + margin)))
    return mesh


def _aircraft(path, model):
    """Use the exported FLU pivots. Qt renders swept blades with its own shader."""
    rig = Rig(path)
    if model in ("03", "04"):
        from ..ue.airframe import BLADE, EXPOSURE, GLASS
        from ..ue.airframe03 import components

        parts = components(rig, model)
        rig.meshes, rig.parts = [], []
        for name, (pivot, (v, indices)) in parts.items():
            faces = indices.reshape(-1, 3)
            faces = faces[v[faces[:, 0], 13] != EXPOSURE]
            v[v[:, 13] == BLADE, 13] = 0
            v[v[:, 13] == GLASS, 13] = 1
            rig.parts.append(Part(name, len(rig.meshes), np.asarray(pivot) / 1000, 0, 0))
            rig.meshes.append((v, faces.ravel().astype("<u4")))
    return rig


class Greenhouse:
    """No timer. The caller owns transport, including pause and random access."""

    def __init__(self, world, hall, plane, folder):
        self.world = world
        self.rig = Rig(hall, world.get("origin", [0, 0, 0]))
        if not self.rig.organs:
            raise ValueError("旧模型没有植株绑定")
        assembly = world.get("camera_rig", "04" if world.get("layout") else None)
        camera = CameraRig(assembly, world.get("sensors", "all")) if assembly else None
        model = camera.snapshot["aircraft_id"] if camera else "01"
        self.motion = Motion(world, self.rig, camera_rig=camera)
        self.texture = texture = QQuick3DTextureData()
        texture.setFormat(texture.Format.RGBA32F)
        texture.setSize(QSize(LUT_WIDTH, len(self.motion.buffer) // LUT_WIDTH))
        texture.setTextureData(self.motion.buffer.tobytes())
        self.meshes = []
        boxes = {b["id"]: b for b in world["boxes"]}
        crop = world["crop"]
        self.data = {
            "wind": texture,
            "hall": self._models(self.rig, folder / "farm.jpg", boxes),
            "hull": self._models(_aircraft(plane, model), folder / "frame.jpg") if plane else [],
            "exposure": world.get("exposure", 1.0),
            "pitch": crop["pitch_m"],
            "lip": crop["first_lip_m"],
            "edge": crop["aisle_width_m"] / 2,
            "fans": self._fans(crop),
        }
        self.last = None

    def _models(self, rig, path, boxes=None):
        path.write_bytes(rig.atlas)
        atlas = QUrl.fromLocalFile(str(path))
        meshes = [_geometry(v, f) for v, f in rig.meshes]
        self.meshes.extend(meshes)
        result = []
        for part in rig.parts:
            item = {
                "shape": meshes[part.mesh],
                "base": part.begin if part.count else -1,
                "at": position(part.center),
                "atlas": atlas,
                "rotor": -1,
                "gimbal": part.name == "gimbal",
                "gimbal2": part.name == "gimbal2",
            }
            if boxes:
                item.update(_section(boxes[part.name]))
            elif part.name.startswith("rotor"):
                item["rotor"] = int(part.name[-1]) - 1
            result.append(item)
        return result

    def _fans(self, crop):
        if self.world.get("layout"):
            return [
                position([r["x"] - .23, r["y"], r["first_lip_m"] + i * r["pitch_m"] + .185])
                for r in self.world["layout"]["racks"]
                for i in range(r["levels"])
            ]
        y = (crop["aisle_width_m"] + crop["rack_depth_m"]) / 2
        x = crop["start_x_m"] - 0.23
        return [
            position([x, side * y, crop["first_lip_m"] + i * crop["pitch_m"] + 0.185])
            for i in range(crop["levels"])
            for side in (-1, 1)
        ]

    def sync(self, root, pose):
        """Copy only a joint table per source update. Pose changes can also be static edits."""
        driver = self.motion
        plants = driver.plants
        if self.last != driver.clock or self.last is None:
            self.texture.setTextureData(driver.pack().tobytes())
            self.last = driver.clock
        body = self.world["body"]
        shutter = self.world.get("observer_shutter_s", 1 / 120)
        h = body["hub_xy_m"]
        radius = math.hypot(body["rotor_radius_m"] * TIP[0], TIP[2])
        outputs = []
        for i, (sx, sy, _) in enumerate(MOTORS):
            span = float(plants.rpm[i]) * math.tau / 60 * shutter
            outputs.append(
                {
                    "degrees": math.degrees(plants.phase[i]),
                    "sweep": span,
                    "blend": min(1.0, max(0.0, (span - 0.10) / 0.40)),
                    "at": position([h * sx, h * sy, HEIGHT_M]),
                    "diameter": 2 * radius,
                }
            )
        joints = driver.camera_rig.gimbals if driver.camera_rig else {}
        for prop, name in (("stabilizer", "gimbal"), ("stabilizer2", "gimbal2")):
            level = suspension(pose, self.world)
            angles = joints.get(name, joints.get("legacy_left"))
            if angles is not None:
                level = camera_transform([0, 0, 0, *angles], np.eye(4))[0]
            root.setProperty(prop, _quaternion(BASIS @ level @ BASIS.T))
        root.setProperty("rotors", outputs)
        root.setProperty("fanDegrees", (driver.clock * plants.params.fan_m_s * 720) % 360)
        root.setProperty("running", bool(max(plants.rpm) > 10))

    def vectors(self):
        """Decimate only the observer glyphs. Cyan wind, orange force, magenta deflection."""
        p = self.motion.plants
        wind = np.linalg.norm(p.wind, axis=1)
        indices = np.argpartition(wind, -min(18, len(wind)))[-18:]
        indices = indices[wind[indices] > 0.01]
        tips = np.array([self.rig.organs[i][2] for i in indices]).reshape(-1, 3)
        for field, scale in ((p.wind, 0.032), (p.force, 1.2), (p.displacement, 1.0)):
            yield np.stack((tips, tips + field[indices] * scale), axis=1).reshape(-1, 3)
