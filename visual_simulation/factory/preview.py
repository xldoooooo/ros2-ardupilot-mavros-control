"""Standalone Blender Cycles preview of the two exported GLBs. Never loaded by Qt."""

import json
import os
import sys
from math import ceil, pi, radians
from pathlib import Path

import bpy
import numpy as np
from mathutils import Euler, Vector


def sheet(name, image, vertices):
    """Place one metre-scaled textured quad, with the first corner at bottom left."""
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata(vertices, [], [[0, 1, 2, 3]])
    uv = mesh.uv_layers.new(name="UV")
    uv.data.foreach_set("uv", [0.0, 0.0, 1.0, 0.0, 1.0, 1.0, 0.0, 1.0])
    material = bpy.data.materials.new(name)
    material.use_nodes = True
    nodes = material.node_tree
    texture = nodes.nodes.new("ShaderNodeTexImage")
    texture.image = bpy.data.images.load(str(image))
    surface = nodes.nodes.get("Principled BSDF")
    surface.inputs["Roughness"].default_value = 0.62
    nodes.links.new(texture.outputs["Color"], surface.inputs["Base Color"])
    if name == "Slab":
        # Wet patches modulate the LED reflections without changing the Tag print.
        coordinates = nodes.nodes.new("ShaderNodeNewGeometry")
        grain = nodes.nodes.new("ShaderNodeTexNoise")
        grain.inputs["Scale"].default_value = 3.7
        remap = nodes.nodes.new("ShaderNodeMapRange")
        remap.inputs["To Min"].default_value = 0.13
        remap.inputs["To Max"].default_value = 0.68
        nodes.links.new(coordinates.outputs["Position"], grain.inputs["Vector"])
        nodes.links.new(grain.outputs["Fac"], remap.inputs["Value"])
        nodes.links.new(remap.outputs["Result"], surface.inputs["Roughness"])
    mesh.materials.append(material)
    bpy.context.scene.collection.objects.link(bpy.data.objects.new(name, mesh))


def light(position, length, width, watts, color):
    source = bpy.data.lights.new("Panel", "AREA")
    source.shape = "RECTANGLE"
    source.size, source.size_y, source.energy, source.color = length, width, watts, color
    lamp = bpy.data.objects.new("Panel", source)
    lamp.location = position
    bpy.context.scene.collection.objects.link(lamp)


def _surfaces(body):
    """Add Cycles-only thin leaves, cuticle relief, luminaire and small machine highlights."""
    for material in bpy.data.materials:
        kind = material.name.split(".")[0]
        machine = material.name in body.data.materials
        if not machine and kind not in ("Canopy", "Berry", "Lamp"):
            continue
        nodes = material.node_tree
        shader = next(n for n in nodes.nodes if n.type == "BSDF_PRINCIPLED")
        if kind == "Lamp":
            # The area lights supply the power. Keep the visible aperture
            # bright without illuminating the nearby crop a second time.
            rays = nodes.nodes.new("ShaderNodeLightPath")
            visible = nodes.nodes.new("ShaderNodeMath")
            visible.operation = "MAXIMUM"
            nodes.links.new(rays.outputs["Is Camera Ray"], visible.inputs[0])
            nodes.links.new(rays.outputs["Is Glossy Ray"], visible.inputs[1])
            strength = nodes.nodes.new("ShaderNodeMath")
            strength.operation = "MULTIPLY_ADD"
            strength.inputs[1].default_value = 6.0
            strength.inputs[2].default_value = 0.65
            nodes.links.new(visible.outputs[0], strength.inputs[0])
            nodes.links.new(strength.outputs[0], shader.inputs["Emission Strength"])
            continue
        if machine:
            bevel = nodes.nodes.new("ShaderNodeBevel")
            bevel.inputs["Radius"].default_value = 0.00055
            bevel.samples = 3
            nodes.links.new(bevel.outputs[0], shader.inputs["Normal"])
            shader.inputs["Roughness"].default_value = 0.31 if kind == "Alloy" else 0.55
            shader.inputs["Coat Weight"].default_value = 0.1
            shader.inputs["Coat Roughness"].default_value = 0.24
            continue
        color = shader.inputs["Base Color"].links[0].from_socket
        relief = nodes.nodes.new("ShaderNodeBump")
        relief.inputs["Strength"].default_value = 0.22
        relief.inputs["Distance"].default_value = 0.00055 if kind == "Berry" else 0.00038
        nodes.links.new(color, relief.inputs["Height"])
        nodes.links.new(relief.outputs["Normal"], shader.inputs["Normal"])
        if kind == "Berry":
            shader.inputs["Coat Weight"].default_value = 0.13
            shader.inputs["Coat Roughness"].default_value = 0.22
            continue
        leaf = nodes.nodes.new("ShaderNodeBsdfTranslucent")
        mix = nodes.nodes.new("ShaderNodeMixShader")
        output = next(n for n in nodes.nodes if n.type == "OUTPUT_MATERIAL")
        mix.inputs[0].default_value = 0.21
        nodes.links.new(color, leaf.inputs["Color"])
        nodes.links.new(shader.outputs[0], mix.inputs[1])
        nodes.links.new(leaf.outputs[0], mix.inputs[2])
        nodes.links.new(mix.outputs[0], output.inputs["Surface"])


def _deform(mesh, rest, motion):
    """Use the imported binding, independent of how the importer orders the vertices."""
    organs = json.loads(mesh["organs"])
    if motion.shape != (len(organs), 4) or not np.isfinite(motion).all():
        raise ValueError(f"Invalid plant snapshot for {mesh.name}")
    root = np.float32([o[1] for o in organs])
    axis = np.float32([o[2] for o in organs]) - root
    axis /= np.maximum(np.linalg.norm(axis, axis=1, keepdims=True), 1e-8)
    indices = np.empty(len(mesh.loops), np.int32)
    mesh.loops.foreach_get("vertex_index", indices)
    uv = np.empty((len(indices), 2), np.float32)
    mesh.uv_layers[1].data.foreach_get("uv", uv.ravel())
    binding = np.empty((len(rest), 2), np.float32)
    binding[indices] = uv
    if not np.array_equal(binding[indices], uv):
        raise ValueError(f"Blender merged separate plant joints in {mesh.name}")
    joint = binding[:, 0].astype(int)
    weight = 1 - binding[:, 1:2]  # glTF -> Blender reverses the texture V axis.
    change = motion[joint]
    bend = np.cross(axis[joint], rest - root[joint])
    return rest + weight * (change[:, :3] + bend * change[:, 3:4])


def _plant_state(scene, path):
    """Detach only displaced instances and load one segment at a time."""
    with np.load(path, allow_pickle=False) as state:
        changed = 0
        keys = set(state.files)
        for obj in scene.objects:
            key = f"wind_{obj.name}"
            if key not in keys and obj.name not in keys:
                continue
            if obj.type != "MESH" or not obj.data.get("organs"):
                raise ValueError(f"{obj.name} is missing plant bindings")
            current = np.empty((len(obj.data.vertices), 3), np.float32)
            obj.data.vertices.foreach_get("co", current.ravel())
            xyz = _deform(obj.data, current, state[key]) if key in keys else None
            if obj.name in keys:
                expected = state[obj.name] - np.float32(obj.location)
                if expected.shape != current.shape or not np.isfinite(expected).all():
                    raise ValueError(f"Invalid vertex array for {obj.name}")
                if xyz is not None and not np.allclose(xyz, expected, atol=1e-5, rtol=0):
                    raise ValueError(f"Geometry and binding mismatch for {obj.name}")
                if xyz is None:
                    xyz = expected
            keys.discard(key)
            keys.discard(obj.name)
            if np.array_equal(xyz, current):
                continue
            if obj.data.users > 1:
                obj.data = obj.data.copy()
            obj.data.vertices.foreach_set("co", np.ascontiguousarray(xyz, np.float32).ravel())
            obj.data.update()
            changed += 1
        if keys:
            raise ValueError(f"Unmatched plant snapshot fields: {sorted(keys)}")
        print("Plant state", path, "changed instances", changed)


def _fixtures(world):
    """Supplement the emissive covers with downward area lights in each tier."""
    crop = world.get("crop")
    for panel in world["boxes"]:
        x, y, z = panel["center"]
        w, d, h = panel["size"]
        if crop and panel["kind"] in ("trough", "light"):
            sign = 1 if y > 0 else -1
            length = w / panel["bays"]
            for i in range(panel["bays"]):
                xx = x - w / 2 + (i + 0.5) * length
                tint = (1.0, 0.91, 0.95) if crop["site"] == "fuyang" else (1.0, 0.965, 0.92)
                for row, watts_per_m in ((0.067, 2.1), (0.23, 1.4), (d - 0.13, 1.1)):
                    center = (xx, y - sign * (d / 2 - row), z - h / 2 - 0.004)
                    light(center, length - 0.04, 0.05, watts_per_m * length, tint)
        if panel["kind"] != "ceiling":
            continue
        count = max(1, round(w / 3))
        for i in range(count):
            cx = x + ((i + 0.5) / count - 0.5) * w
            if crop:
                light((cx - 0.77, 0.15, z - h / 2 - 0.01), 1.24, 0.07, 43, (0.9, 0.96, 1.0))
            else:
                for sign in (-1, 1):
                    center = (cx, y + sign * d * 0.145, z - h / 2 - 0.01)
                    light(
                        center,
                        0.76 * w / count,
                        0.21,
                        215,
                        (1.0, 0.97, 0.92) if sign > 0 else (0.82, 0.91, 1.0),
                    )


def _berry_focus(scene, target, plates):
    """Frame a large aisle-side berry from the fitted organ anchors when available."""
    candidates = []
    for obj in scene.objects:
        if obj.type != "MESH" or not obj.data.get("organs") or obj.location.y < 0:
            continue
        if abs(obj.location.x - target.x) > 2.5 or abs(obj.location.z - target.z) > 0.3:
            continue
        # Select only red berries by the ripe tile in the 8x8 base-colour atlas.
        uv = np.empty((len(obj.data.loops), 2), np.float32)
        obj.data.uv_layers[0].data.foreach_get("uv", uv.ravel())
        ripe = (np.floor(uv[:, 0] * 8) == 4) & (np.floor((1 - uv[:, 1]) * 8) == 6)
        obj.data.uv_layers[1].data.foreach_get("uv", uv.ravel())
        organs = json.loads(obj.data["organs"])
        for i in np.unique(uv[ripe, 0].astype(int)):
            kind, _root, tip, _normal, area = organs[i]
            position = obj.location + Vector(tip)
            if kind != "fruit" or any(abs(t["center"][0] - position.x) < 0.22 for t in plates):
                continue
            cost = (
                1.5 * max(0, position.y - target.y)
                + 1.8 * abs(position.z - target.z)
                + 0.002 * abs(position.x - target.x)
                - 30 * area
            )
            candidates.append((cost, position))
    return min(candidates, key=lambda item: item[0])[1] if candidates else target


def _observer(scene, world, origin):
    """Provide fixed observer optics independent of the algorithm camera intrinsics."""
    name = os.environ.get("VISUAL_SIM_VIEW", "aisle")
    crop = world.get("crop")
    if "VISUAL_SIM_CAMERA" in os.environ:
        eye, aim, focal = json.loads(os.environ["VISUAL_SIM_CAMERA"])
        eye, aim = Vector(eye), Vector(aim)
    elif name == "aisle":
        eye = origin + Vector((-1.32, -0.105, 0.2) if crop else (-1.33, -0.69, 0.45))
        aim, focal = eye + Vector((4.5, 0.21 if crop else 0.94, -0.25)), 23
    elif name == "aircraft":
        eye, aim, focal = origin + Vector((0.89, 0.32, 0.48)), origin, 33
    elif name == "motor":
        eye = origin + Vector((0.45, 0.065, 0.141))
        aim, focal = origin + Vector((0.136, 0.123, 0.007)), 52
    elif name == "hall":
        eye, aim, focal = Vector((-2.67, -0.52, 2.42)), Vector((0.47, 0.24, 1.52)), 17
    elif crop and name in ("rack", "berries"):
        edge = crop["aisle_width_m"] / 2
        lip = crop["first_lip_m"] + min(2, crop["levels"] - 1) * crop["pitch_m"]
        span = crop["length_m"] / crop["bays"]
        x = crop["start_x_m"] + (min(1, crop["bays"] - 1) + 0.5) * span
        if name == "rack":
            eye = Vector((x, -edge * 0.6, lip - 0.22))
            aim, focal = Vector((x + 0.45 * span, edge, lip - 0.035)), 31
        else:
            berry = _berry_focus(scene, Vector((x, edge - 0.02, lip - 0.015)), world["targets"])
            aim = berry + Vector((-0.01, 0, 0.017))
            eye, focal = berry + Vector((0.15, -0.235, -0.07)), 49
    else:
        raise ValueError(f"Unsupported VISUAL_SIM_VIEW for this scene: {name}")

    camera = bpy.data.objects.new("Observer", bpy.data.cameras.new("Lens"))
    camera.data.lens = focal
    camera.data.clip_start = 0.01
    camera.location = eye
    camera.rotation_euler = (aim - eye).to_track_quat("-Z", "Y").to_euler()
    if name in ("motor", "berries", "aircraft"):
        camera.data.dof.use_dof = True
        camera.data.dof.focus_distance = (eye - aim).length
        camera.data.dof.aperture_fstop = 15 if name != "aircraft" else 5.6
    scene.collection.objects.link(camera)
    scene.camera = camera
    print("Observer", name, json.dumps([list(eye), list(aim), focal]))


def _device(scene):
    """Try RTX then CUDA and allow a CPU reference on distribution builds."""
    import _cycles

    requested = os.environ.get("VISUAL_SIM_DEVICE", "AUTO").upper()
    if requested not in ("CPU", "AUTO", "OPTIX", "CUDA"):
        raise ValueError("VISUAL_SIM_DEVICE must be AUTO, CPU, OPTIX or CUDA")
    prefs = bpy.context.preferences.addons["cycles"].preferences
    scene.cycles.device = "CPU"
    scene.cycles.use_denoising = getattr(_cycles, "with_openimagedenoise", False)
    for backend in ("OPTIX", "CUDA"):
        if requested not in ("AUTO", backend):
            continue
        try:
            prefs.compute_device_type = backend
        except TypeError:
            continue
        devices = prefs.get_devices_for_type(backend)
        if any(dev.type == backend for dev in devices):
            for dev in devices:
                dev.use = dev.type == backend
            print("Cycles", backend, [d.name for d in devices if d.use])
            scene.cycles.device = "GPU"
            if backend == "OPTIX" and not scene.cycles.use_denoising:
                scene.cycles.denoiser = "OPTIX"
                scene.cycles.use_denoising = True
            return
    if requested != "CPU":
        print(f"No usable {requested} GPU backend, falling back to CPU.")
    print("Cycles CPU, denoising:", scene.cycles.use_denoising)


def _mechanics(scene, world, body, pose):
    """Apply recorded shaft phases at mid-exposure with constant speed over the shutter."""
    if "gimbal" in scene.objects:
        head = scene.objects["gimbal"]
        head.parent = body
        gain = world.get("stabilization", 0.9)
        roll, pitch = [gain * max(-pi / 6, min(pi / 6, angle)) for angle in pose[3:5]]
        head.rotation_mode = "QUATERNION"
        head.rotation_quaternion = Euler((roll, pitch, 0), "XYZ").to_quaternion().inverted()
    if "rotor1" not in scene.objects:
        return

    from propeller import MOTORS

    sample = json.loads(os.environ.get("VISUAL_SIM_MOTORS", "{}"))
    phase = sample.get("phase_rad", [0.0] * 4)
    rpm = sample.get("rpm", [0.0] * 4)
    seconds = float(os.environ.get("VISUAL_SIM_SHUTTER_S", str(1 / 240)))
    scene.render.fps = 30
    opening = seconds * scene.render.fps
    scene.render.use_motion_blur = any(rpm) and seconds > 0
    if scene.render.use_motion_blur:
        scene.render.motion_blur_shutter = opening
    for i, (_, _, direction) in enumerate(MOTORS):
        shaft = scene.objects[f"rotor{i + 1}"]
        shaft.parent = body
        shaft.rotation_mode = "XYZ"
        shaft.rotation_euler.z = phase[i]
        if not scene.render.use_motion_blur:
            continue
        shaft.cycles.motion_steps = 4
        speed = direction * rpm[i] * 2 * pi / 60
        # Collinear keys beyond the integration interval keep the shutter away
        # from ease-in/out while preserving rotations longer than half a turn.
        span = ceil(opening / 2) + 1
        for step in range(-span, span + 1):
            shaft.rotation_euler.z = phase[i] + speed * step / scene.render.fps
            shaft.keyframe_insert(data_path="rotation_euler", index=2, frame=1 + step)
    scene.frame_set(1)


def preview(job):
    """Reimport the published assets with the same origin, cameras and print layout."""
    data = json.loads(job.read_text())
    layout = data["scene"]
    world = layout["world"]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    bpy.ops.import_scene.gltf(filepath=world["asset"], merge_vertices=False)
    for obj in scene.objects:
        obj.location += Vector(world.get("origin", [0, 0, 0]))
    if "VISUAL_SIM_STATE" in os.environ:
        _plant_state(scene, os.environ["VISUAL_SIM_STATE"])
    bpy.ops.import_scene.gltf(filepath=str(Path(world["asset"]).with_name("aircraft.glb")))
    first = layout["waypoints"][0]
    pose = [first["x"], first["y"], first["z"], 0, 0, radians(first.get("yaw_deg", 0))]
    if "VISUAL_SIM_POSE" in os.environ:
        pose = json.loads(os.environ["VISUAL_SIM_POSE"])
    body = scene.objects["airframe"]
    _mechanics(scene, world, body, pose)
    body.location = pose[:3]
    body.rotation_mode = "XYZ"
    body.rotation_euler = Euler(pose[3:], "XYZ")
    x0, y0, x1, y1 = layout["background"]["bounds"]
    z = layout["ground_z"]
    sheet("Slab", job.parent / "floor.png", [(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)])
    for i, target in enumerate(world["targets"]):
        x, y, z = target["center"]
        a, b, h = [v / 2 for v in target["size"]]
        sheet(
            "Plate",
            job.parent / f"target{i}.png",
            [(x - a, y - b, z - h), (x + a, y - b, z - h), (x + a, y - b, z + h), (x - a, y - b, z + h)],
        )
    _fixtures(world)
    if world.get("crop"):
        _surfaces(body)
        scene.view_settings.view_transform = "AgX"
        scene.view_settings.look = "AgX - Medium High Contrast"
    else:
        light(body.location + Vector((-0.42, -0.82, 1.8)), 2.0, 1.4, 46, (0.85, 0.91, 1.0))
    _observer(scene, world, body.location)
    _device(scene)
    scene.cycles.samples = int(os.environ.get("VISUAL_SIM_SAMPLES", "48"))
    scene.cycles.max_bounces = 5
    scene.cycles.use_light_tree = True
    scene.view_settings.exposure = float(os.environ.get("VISUAL_SIM_EXPOSURE", "0"))
    size = os.environ.get("VISUAL_SIM_RESOLUTION", "1920x1080").lower().split("x")
    scene.render.resolution_x, scene.render.resolution_y = map(int, size)
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = data["path"]
    bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    preview(Path(sys.argv[sys.argv.index("--") + 1]))
