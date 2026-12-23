# SPDX-FileCopyrightText: 2026 ASTER Humanoid contributors
# SPDX-License-Identifier: MIT
"""Blender background render of the mechanical GLB. Run with -- model.glb image.jpg [samples]."""

import math
import sys
from pathlib import Path

import bpy
from mathutils import Vector

args = sys.argv[sys.argv.index("--") + 1 :]
if not bpy.app.background:
    raise SystemExit("Use an isolated Blender background process, not your open scene.")
source, target = map(lambda x: Path(x).resolve(), args[:2])
if not source.is_file() or target.exists():
    raise SystemExit("Provide a readable GLB and a new output path")
samples = 24 if len(args) < 3 else int(args[2])
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.render.engine = "CYCLES"
scene.cycles.samples = samples
scene.cycles.use_denoising = True
scene.cycles.max_bounces = 6
scene.cycles.glossy_bounces = 3
scene.cycles.diffuse_bounces = 2
scene.render.resolution_x = 1920
scene.render.resolution_y = 1000
scene.render.resolution_percentage = 100 if samples > 6 else 50
scene.render.image_settings.file_format = "JPEG"
scene.render.image_settings.quality = 94
scene.render.use_stamp = False
scene.view_settings.view_transform = "AgX"
try:
    scene.view_settings.look = "AgX - Medium High Contrast"
except TypeError:
    pass
world = bpy.data.worlds.new("Studio")
scene.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs[0].default_value = (0.37, 0.48, 0.58, 1)
world.node_tree.nodes["Background"].inputs[1].default_value = 0.45
bpy.ops.import_scene.gltf(filepath=str(source))
items = [o for o in scene.objects if o.type == "MESH"]
assert len(items) == 1466
head = {"H01_Cranium", "H02_Cervical"}
for mat in list(bpy.data.materials):
    if not mat or not mat.use_nodes:
        continue
    shader = mat.node_tree.nodes.get("Principled BSDF")
    if not shader:
        continue
    rgb = shader.inputs["Base Color"].default_value[:3]
    if shader.inputs["Metallic"].default_value > 0.2:
        shader.inputs["Metallic"].default_value = 0.74
        shader.inputs["Roughness"].default_value = 0.29
        if max(rgb) > 0.38 and min(rgb) > 0.23:
            shader.inputs["Base Color"].default_value = (0.54, 0.64, 0.68, 1.0)
        elif rgb[0] > 0.3 and rgb[2] < 0.16:
            shader.inputs["Base Color"].default_value = (0.68, 0.32, 0.085, 1.0)
# The photographic plate shows one assembly from two distances.
# Duplicate only the meshes visible in the enlarged upper-body crop.
far = bpy.data.objects.new("Overall", None)
scene.collection.objects.link(far)
back = bpy.data.objects.new("Rear", None)
scene.collection.objects.link(back)
close = bpy.data.objects.new("Detail", None)
scene.collection.objects.link(close)
for obj in items:
    if obj.parent:
        raise RuntimeError("Expected unparented assembly instances")
    obj.parent = far
    rear = obj.copy()
    scene.collection.objects.link(rear)
    rear.parent = back
    if max((obj.matrix_world @ Vector(p)).z for p in obj.bound_box) > 0.8:
        other = obj.copy()
        scene.collection.objects.link(other)
        other.parent = close
far.location = (-1.40, 0, 0)
far.rotation_euler.z = 0.38
back.location = (-0.66, 0, 0)
back.rotation_euler.z = math.pi + 0.56
close.location = (0.746, 0.55, 1.706 - 1.700 * 2.78)
close.rotation_euler.z = -0.59
close.scale = (2.78,) * 3


def aim(obj, xyz, at):
    obj.location = xyz
    obj.rotation_euler = (Vector(at) - Vector(xyz)).to_track_quat("-Z", "Y").to_euler()


cam = bpy.data.objects.new("Camera", bpy.data.cameras.new("Optics"))
scene.collection.objects.link(cam)
scene.camera = cam
cam.data.type = "ORTHO"
cam.data.ortho_scale = 3.65
cam.data.clip_end = 100
aim(cam, (0, -10, 1.12), (0, 0, 0.86))


def light(label, power, size, height, loc, at, rgb):
    li = bpy.data.lights.new(label, "AREA")
    li.shape = "RECTANGLE"
    li.size = size
    li.size_y = height
    li.energy = power
    li.color = rgb
    o = bpy.data.objects.new(label, li)
    scene.collection.objects.link(o)
    aim(o, loc, at)


light("Key", 110, 1.15, 3.0, (-2.3, -2.4, 2.6), (0, 0, 1), (0.88, 0.95, 1.0))
light("Warm edge", 185, 0.45, 2.4, (2.0, 0.8, 2.0), (0.5, 0.45, 1.0), (1.0, 0.75, 0.51))
light("Left edge", 98, 0.29, 2.2, (-1.7, 0.7, 1.6), (-1.0, 0, 0.9), (0.58, 0.83, 1.0))
light("Front silk", 73, 2.0, 1.8, (1.0, -2.1, 1.3), (0.5, 0, 1.0), (1.0, 0.94, 0.88))
light("Top", 135, 2.8, 1.65, (0, 0, 3.4), (0, 0.1, 1.0), (0.79, 0.90, 1.0))
light("Sweep", 65, 2.8, 0.52, (0, -1.2, -0.65), (0, 0.1, 0.5), (0.46, 0.66, 0.88))


def surface(label, loc, rotation, color):
    bpy.ops.mesh.primitive_plane_add(size=8, location=loc, rotation=rotation)
    o = bpy.context.object
    o.name = label
    material = bpy.data.materials.new(label)
    material.use_nodes = True
    o.data.materials.append(material)
    s = material.node_tree.nodes["Principled BSDF"]
    s.inputs["Base Color"].default_value = (*color, 1)
    s.inputs["Roughness"].default_value = 0.84
    return o


wall = surface("Studio wall", (0, 2, 1.0), (math.pi / 2, 0, 0), (0.007, 0.022, 0.035))
wallmat = wall.data.materials[0].node_tree.nodes["Principled BSDF"]
wallmat.inputs["Specular IOR Level"].default_value = 0.04
# A local plinth avoids cutting through the torso enlargement.
plinth = surface("Stand", (-1.03, 0, -0.0001), (0, 0, 0), (0.014, 0.042, 0.057))
plinth.data.materials[0].node_tree.nodes["Principled BSDF"].inputs[
    "Specular IOR Level"
].default_value = 0.12
plinth.scale = (0.091, 0.18, 1)
scene.render.filepath = str(target)
bpy.ops.render.render(write_still=True)
