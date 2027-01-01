"""Layout checks shared between offline Blender export and a Blender-free observer."""

import hashlib
import json
import struct
from pathlib import Path

import numpy as np


def fixed_boxes(world):
    """Timed or moving objects are always displayed from the simulation clock."""
    return [box for box in world.get("boxes", []) if not (box.get("active_s") or box.get("velocity_m_s"))]


def signature(world, role):
    """Exclude routes, targets and tags. They are always rebuilt from their own layers."""
    if role == "hall":
        data = [fixed_boxes(world), world.get("origin", [0, 0, 0])]
    else:
        data = [world.get("body", {}), world.get("cameras", {})]
    if world.get("crop"):
        data.append(world["crop"] if role == "hall" else "guarded")
    return hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()


def glb_header(path):
    """Read only the glTF description. RuntimeLoader owns mesh decoding."""
    with Path(path).open("rb") as f:
        magic, version, size, length, kind = struct.unpack("<4sIII4s", f.read(20))
        if (
            magic != b"glTF"
            or version != 2
            or size != Path(path).stat().st_size
            or kind != b"JSON"
            or length > size - 20
        ):
            raise ValueError("GLB 文件头无效")
        return json.loads(f.read(length))


def checked_asset(world, role, *, prepare_missing=True):
    """Prevent an edited collision layout from silently retaining a stale mesh."""
    path = Path(world["asset"])
    if world.get("layout") and not (path.is_file() and path.with_name("aircraft.glb").is_file()):
        if not prepare_missing:
            raise ValueError("缺少当前布局的厂房或机体 GLB，请先安装配套模型")
        from .multihall import prepare

        prepare(world)
    if role == "aircraft":
        path = path.with_name("aircraft.glb")
    try:
        data = glb_header(path)
        if data["scenes"][0]["extras"]["layout"] != signature(world, role):
            raise ValueError("场景几何已变更，请重新生成资产")
    except (ValueError, OSError, KeyError, TypeError, IndexError, struct.error) as exc:
        raise ValueError(f"{path.name} 与布局不匹配  {exc}") from exc
    return path


def bounds(path):
    """Return exported mesh bounds in ENU axes, independent of the modelling script."""
    doc = glb_header(path)
    result = {}
    for node in doc["nodes"]:
        if any(key in node for key in ("children", "rotation", "scale", "matrix")):
            raise ValueError("模型只允许平移")
        mesh = doc["meshes"][node["mesh"]]
        attrs = [doc["accessors"][p["attributes"]["POSITION"]] for p in mesh["primitives"]]
        lower = np.min([a["min"] for a in attrs], axis=0) + node.get("translation", 0)
        upper = np.max([a["max"] for a in attrs], axis=0) + node.get("translation", 0)
        result[node["name"]] = np.array([[lower[0], -upper[2], lower[1]], [upper[0], -lower[2], upper[1]]])
    return result


def mesh_buffers(path):
    """Use the same embedded geometry for EGL and independent mesh diagnostics."""
    meta = glb_header(path)
    blob = Path(path).read_bytes()
    offset = 20 + struct.unpack_from("<I", blob, 12)[0]
    size, kind = struct.unpack_from("<I4s", blob, offset)
    if kind != b"BIN\0" or size + offset + 8 != len(blob):
        raise ValueError("需要内嵌几何和纹理的 GLB")
    binary = memoryview(blob)[offset+8:]

    def view(i):
        v = meta["bufferViews"][i]
        start = v.get("byteOffset", 0)
        if "byteStride" in v or v["buffer"] != 0:
            raise ValueError("仅允许导出的连续数组")
        return binary[start:start+v["byteLength"]]

    def read(i):
        item = meta["accessors"][i]
        columns = {"SCALAR": 1, "VEC3": 3, "VEC2": 2}[item["type"]]
        dtype = {5126: "<f4", 5125: "<u4", 5123: "<u2", 5121: "u1"}[item["componentType"]]
        return np.frombuffer(view(item["bufferView"]), dtype, item["count"]*columns,
                             item.get("byteOffset", 0)).reshape(-1, columns)

    return meta, view, read


def airframe_sections(path):
    """Return the complete set of aircraft section bounds in FLU metres."""
    for _, bounds in labelled_sections(path):
        yield bounds


def labelled_sections(path):
    """Partition whole triangles by their lowest FLU height, retaining each full face."""
    meta, _, read = mesh_buffers(path)
    faces = []
    for node in meta["nodes"]:
        if node.keys() & {"matrix", "rotation", "scale", "children"}:
            raise ValueError("机体组件仅支持平移")
        x, z, ny = node.get("translation", (0, 0, 0))
        center = np.array([x, -ny, z])
        for primitive in meta["meshes"][node["mesh"]]["primitives"]:
            if primitive.get("mode", 4) != 4:
                raise ValueError("机体需要三角面")
            points = read(primitive["attributes"]["POSITION"])
            xyz = points[:, [0, 2, 1]] * [1, -1, 1]
            if node["name"].startswith("rotor"):
                radius = np.linalg.norm(xyz[:, :2], axis=1).max()
                low = center + [-radius, -radius, xyz[:, 2].min()]
                high = center + [radius, radius, xyz[:, 2].max()]
                yield node["name"], (low, high)
            elif node["name"] == "gimbal":
                radius = np.linalg.norm(xyz, axis=1).max()
                yield "gimbal", (center - radius, center + radius)
            elif node["name"] == "airframe":
                faces.append((xyz + center)[read(primitive["indices"]).reshape(-1, 3)])
            else:
                raise ValueError("未知机体组件")
    triangles = np.vstack(faces)
    # Twenty-millimetre bins separate the landing gear from rotors. This
    # affects tightness only. Every face remains inside one enclosing box.
    bins = np.floor(triangles[:, :, 2].min(axis=1) / .020)
    for tag in np.unique(bins):
        cloud = triangles[bins == tag].reshape(-1, 3)
        yield "airframe", (cloud.min(axis=0), cloud.max(axis=0))
