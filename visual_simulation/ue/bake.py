"""Offline static vertex visibility for the UE factory interchange format.

Trace in ENU metres on the CPU. Store one byte per static instance vertex,
leaving both texture coordinates and the runtime deformation table intact.
"""

import argparse
import hashlib
import json
import math
import time
from pathlib import Path

import numpy as np

RAYS = 32  # Cosine-weighted directions around each vertex normal.
BIAS = 0.0003  # 0.3 mm, above float noise but below the thin fixtures.
LIGHT_SAMPLES = 16  # Nearest downward-facing light triangles.
BATCH = 32768  # Limit temporary ray and neighbour arrays.


def _static(folder):
    """Expand rigid instances in manifest order, never traversing moving meshes."""
    manifest = (folder / "scene.json").read_bytes()
    scene = json.loads(manifest)
    data = (folder / "geometry.bin").read_bytes()
    points, normals, slots, indices, tiers = [], [], [], [], []
    first = 0
    for part in scene["parts"]:
        if part["body"] or part["count"]:
            continue
        mesh = scene["meshes"][part["mesh"]]
        vertices = np.frombuffer(data, "<f4", 14 * mesh["vertices"], mesh["offset"]).reshape(-1, 14)
        start = mesh["offset"] + vertices.nbytes
        faces = np.frombuffer(data, "<u4", mesh["indices"], start).reshape(-1, 3)
        if len(faces) and faces.max() >= len(vertices):
            raise ValueError(f"{part['name']} 三角形索引越界")
        points.append(vertices[:, :3] + np.float32(part["center"]))
        normals.append(vertices[:, 3:6])
        tiers.append((len(vertices), part.get("pitch_m", scene["pitch"])))
        slot = vertices[:, 13].astype("i1")
        # Reserve the required byte range even for the entire fan assembly.
        if part["name"].startswith(("fan", "blade", "rotor")):
            slot.fill(-1)
        slots.append(slot)
        # No crop, prints, or fan parts in the acceleration structure.
        faces = faces[np.isin(slot[faces], (0, 1, 2, 5)).all(axis=1)]
        indices.append(faces.astype("i4") + first)
        first += len(vertices)
    if not first:
        raise ValueError("没有可烘焙的静态顶点")
    # A mixed layout can have a different spacing on each rack. Preserve the
    # original scalar calculation for uniform layouts and the archived assets.
    pitch = scene["pitch"]
    if any(value != pitch for _, value in tiers):
        pitch = np.concatenate([np.full(n, value, "f4") for n, value in tiers])
    hashes = {"scene_sha256": hashlib.sha256(manifest).hexdigest(), "geometry_sha256": hashlib.sha256(data).hexdigest()}
    if hashes["geometry_sha256"] != scene.get("geometry_sha256", hashes["geometry_sha256"]):
        raise ValueError("几何摘要与场地清单不符，请重新导出")
    return np.vstack(points), np.vstack(normals), np.concatenate(slots), np.vstack(indices), pitch, hashes


def _ambient(scene, origin, normal, radius):
    """Measure short-range occlusion on a deterministic cosine-weighted hemisphere."""
    axis = np.zeros_like(normal)
    axis[:, 0] = 1
    axis[np.abs(normal[:, 0]) > 0.9] = 0, 1, 0
    tangent = np.cross(normal, axis)
    tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
    bitangent = np.cross(normal, tangent)
    blocked = np.zeros(len(origin), "f4")
    for i in range(RAYS):
        phi = i * math.pi * (3 - math.sqrt(5))
        r2 = (i + 0.5) / RAYS
        radial = tangent * math.cos(phi) + bitangent * math.sin(phi)
        direction = normal * math.sqrt(1 - r2) + radial * math.sqrt(r2)
        limit = np.full(len(origin), radius, "f4")
        hit = scene.run(origin, direction, dists=limit, query="DISTANCE")
        blocked += 1 - (hit / radius)**2
    return blocked / RAYS


def _shadows(scene, origin, normal, pitch, lights, area):
    """Weight blocked LED rays by projected emitter area and receiver incidence."""
    if lights is None:
        return np.zeros(len(origin), "f4")
    # Search half a tier above each receiver to avoid choosing only the shelf below.
    above = origin.copy()
    above[:, 2] += 0.5 * pitch
    _, nearest = lights.query(above, k=range(1, min(lights.n, LIGHT_SAMPLES) + 1), workers=-1)
    rays = lights.data[nearest].astype("f4") - origin[:, None, :]
    distance2 = np.einsum("ijk,ijk->ij", rays, rays)
    cosine = np.maximum(np.einsum("ijk,ik->ij", rays, normal), 0)
    power = area[nearest] * cosine * np.maximum(rays[:, :, 2], 0) / np.maximum(distance2, BIAS**2)**2
    i, j = np.nonzero(power)
    if len(i):
        # A non-unit ray reaches its emitter at parameter 1. Stop just in front.
        length = np.sqrt(distance2[i, j])
        stop = np.maximum(0, 1 - BIAS / length)
        blocked = scene.run(origin[i], rays[i, j], dists=stop, query="OCCLUDED") >= 0
        lost = np.bincount(i, weights=power[i, j] * blocked, minlength=len(origin))
        # The diffuse fill prevents a grazing or remote emitter dominating the result.
        return lost / (0.08 + power.sum(axis=1))
    return np.zeros(len(origin), "f4")


def bake(folder: Path, output: Path):
    """Write normalized static visibility. Neither the input scene nor UV1 is modified."""
    from embreex.mesh_construction import TriangleMesh
    from embreex.rtcore_scene import EmbreeScene
    from scipy.spatial import cKDTree

    if output.resolve() in {(folder / name).resolve() for name in ("scene.json", "geometry.bin", "organs.bin")}:
        raise ValueError("烘焙输出不可覆盖输入")
    started = time.perf_counter()
    points, normals, slots, faces, pitch, hashes = _static(folder)
    if (not np.isfinite(points).all() or not np.isfinite(normals).all()
            or not np.isfinite(pitch).all() or np.min(pitch) <= 0):
        raise ValueError("静态几何或层距无效")
    scene = EmbreeScene()
    if len(faces):
        TriangleMesh(scene, points, faces)
    lamps = faces[(slots[faces[:, 0]] == 2) & (normals[faces[:, 0], 2] < -0.9)]
    triangles = points[lamps]
    a, b, c = triangles.transpose(1, 0, 2)
    area = np.linalg.norm(np.cross(b - a, c - a), axis=1) * 0.5
    lights = cKDTree(triangles.mean(axis=1)) if len(lamps) else None

    receivers = np.flatnonzero(np.isin(slots, (0, 1, 5)))
    if not np.allclose(np.linalg.norm(normals[receivers], axis=1), 1, atol=1e-5):
        raise ValueError("静态顶点法线不是单位向量")
    values = np.full(len(points), 255, "u1")
    ambient_sum = shadow_sum = 0.0
    ambient_s = shadow_s = 0.0
    for start in range(0, len(receivers), BATCH):
        ids = receivers[start:start + BATCH]
        n = normals[ids]
        origin = points[ids] + n * BIAS
        before = time.perf_counter()
        spacing = pitch[ids] if isinstance(pitch, np.ndarray) else pitch
        ambient = _ambient(scene, origin, n, 0.45 * spacing)
        after = time.perf_counter()
        shadow = _shadows(scene, origin, n, spacing, lights, area)
        ambient_s += after - before
        shadow_s += time.perf_counter() - after
        ambient_sum += float(ambient.sum())
        shadow_sum += float(shadow.sum())
        # This is a visibility multiplier, not additional illumination.
        visibility = 1 - 0.65 * ambient - 0.35 * shadow
        values[ids] = np.rint(np.clip(visibility, 0, 1) * 255)
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(values.tobytes())
    return {
        "vertices": len(values), "receivers": len(receivers), "triangles": len(faces),
        "emitters": len(lamps), "ambient_rays": RAYS, "lamp_samples": LIGHT_SAMPLES,
        "mean_occlusion": ambient_sum / max(len(receivers), 1),
        "mean_light_loss": shadow_sum / max(len(receivers), 1),
        **hashes, "sha256": hashlib.sha256(values).hexdigest(),
        "ambient_s": ambient_s, "shadow_s": shadow_s,
        "elapsed_s": time.perf_counter() - started,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    try:
        print(json.dumps(bake(**vars(parser.parse_args())), indent=2))
    except ImportError as exc:
        parser.error(f"{exc}，离线烘焙需要 .venv/bin/python -m pip install embreex scipy")
