"""Standalone Blender Cycles preview of the two exported GLBs. Never loaded by Qt."""

import json
import sys
from math import radians
from pathlib import Path

import bpy
from mathutils import Vector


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
    mesh.materials.append(material)
    bpy.context.scene.collection.objects.link(bpy.data.objects.new(name, mesh))


def light(position, length, width, watts, color):
    source = bpy.data.lights.new("Panel", "AREA")
    source.shape = "RECTANGLE"
    source.size, source.size_y, source.energy, source.color = length, width, watts, color
    lamp = bpy.data.objects.new("Panel", source)
    lamp.location = position
    bpy.context.scene.collection.objects.link(lamp)


def preview(job):
    """Reimport the published assets, with area lights at the actual ceiling strips."""
    data = json.loads(job.read_text())
    layout = data["scene"]
    world = layout["world"]
    bpy.ops.wm.read_factory_settings(use_empty=True)
    scene = bpy.context.scene
    bpy.ops.import_scene.gltf(filepath=world["asset"])
    for obj in scene.objects:
        obj.location += Vector(world.get("origin", [0, 0, 0]))
    bpy.ops.import_scene.gltf(filepath=str(Path(world["asset"]).with_name("aircraft.glb")))
    first = layout["waypoints"][0]
    body = scene.objects["airframe"]
    body.location = (first["x"], first["y"], first["z"])
    body.rotation_mode = "XYZ"
    body.rotation_euler.z = radians(first.get("yaw_deg", 0))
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
    grow = world.get("crop")
    for panel in world["boxes"]:
        if grow and panel["kind"] in ("trough", "light"):
            x, y, z = panel["center"]
            w, d, h = panel["size"]
            sign = 1 if y > 0 else -1
            light((x, y - sign * (d / 2 - 0.065), z - h / 2 - 0.006), w, 0.095, 43, (1.0, 0.95, 0.91))
        if panel["kind"] != "ceiling":
            continue
        x, y, z = panel["center"]
        w, d, h = panel["size"]
        n = max(1, round(w / 3))
        for i in range(n):
            for sign in (-1, 1):
                center = (x + ((i + 0.5) / n - 0.5) * w, y + sign * d * 0.145, z - h / 2 - 0.01)
                light(
                    center,
                    0.76 * w / n,
                    0.21,
                    24 if grow else 215,
                    (1.0, 0.97, 0.92) if sign > 0 else (0.82, 0.91, 1.0),
                )
    light(
        body.location + Vector((-0.42, -0.21 if grow else -0.82, 1.8)),
        2.0,
        0.4 if grow else 1.4,
        15 if grow else 46,
        (0.85, 0.91, 1.0),
    )
    camera = bpy.data.objects.new("Observer", bpy.data.cameras.new("Lens"))
    camera.data.lens = 23
    camera.location = body.location + Vector((-1.32, -0.105, 0.20) if grow else (-1.33, -0.69, 0.45))
    camera.rotation_euler = Vector((4.5, 0.21 if grow else 0.94, -0.25)).to_track_quat("-Z", "Y").to_euler()
    scene.collection.objects.link(camera)
    scene.camera = camera
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 48
    scene.cycles.max_bounces = 4
    scene.cycles.use_denoising = False  # Distribution builds can omit OpenImageDenoise.
    scene.render.resolution_x, scene.render.resolution_y = 1280, 720
    scene.render.resolution_percentage = 100
    scene.render.image_settings.file_format = "PNG"
    scene.render.filepath = data["path"]
    bpy.ops.render.render(write_still=True)


if __name__ == "__main__":
    preview(Path(sys.argv[sys.argv.index("--") + 1]))
