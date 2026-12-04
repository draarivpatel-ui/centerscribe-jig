import math
import os
import sys

import bpy
from mathutils import Vector

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CAD = os.path.join(ROOT, "cad")
OUT = os.path.join(ROOT, "docs", "render_hero_cad.png")


def clear_scene():
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.object.delete(use_global=False)


def material(name, color, roughness=0.48, metallic=0.0):
    mat = bpy.data.materials.new(name)
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = color
    bsdf.inputs["Roughness"].default_value = roughness
    bsdf.inputs["Metallic"].default_value = metallic
    return mat


def import_stl(filename):
    before = set(bpy.data.objects)
    path = os.path.join(CAD, filename)
    if hasattr(bpy.ops.wm, "stl_import"):
        bpy.ops.wm.stl_import(filepath=path)
    else:
        bpy.ops.import_mesh.stl(filepath=path)
    new = [obj for obj in bpy.data.objects if obj not in before]
    if not new:
        raise RuntimeError("STL import produced no object: " + filename)
    return new[0]


def look_at(obj, target):
    direction = Vector(target) - obj.location
    obj.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()


def cube(name, location, dimensions, mat):
    bpy.ops.mesh.primitive_cube_add(location=location)
    obj = bpy.context.object
    obj.name = name
    obj.dimensions = dimensions
    bpy.ops.object.transform_apply(location=False, rotation=False, scale=True)
    obj.data.materials.append(mat)
    bevel = obj.modifiers.new("small edge radius", "BEVEL")
    bevel.width = min(dimensions) * 0.12
    bevel.segments = 2
    return obj


clear_scene()
scene = bpy.context.scene
scene.render.engine = "BLENDER_EEVEE"
scene.render.resolution_x = 1600
scene.render.resolution_y = 1000
scene.render.resolution_percentage = 100
scene.render.image_settings.file_format = "PNG"
scene.render.filepath = OUT
scene.render.film_transparent = False
scene.render.image_settings.color_mode = "RGBA"
scene.view_settings.look = "AgX - Medium High Contrast"
scene.render.resolution_percentage = 100

mat_body = material("body olive PETG", (0.22, 0.42, 0.19, 1.0), 0.42)
mat_pin = material("guide pin orange PETG", (1.0, 0.25, 0.08, 1.0), 0.36)
mat_collet = material("collet amber PETG", (1.0, 0.58, 0.08, 1.0), 0.4)
mat_plate = material("dark build plate", (0.025, 0.035, 0.04, 1.0), 0.72)
mat_text = material("label ink", (1.0, 0.78, 0.18, 1.0), 0.3)
mat_edge = material("plate edge", (0.05, 0.14, 0.16, 1.0), 0.5)

parts = [
    ("centerscribe_body.stl", mat_body, (75.0, 35.0, 8.0), "body inverted for zero-support print"),
    ("centerscribe_guide_pins.stl", mat_pin, (22.0, 8.0, 11.0), "guide pins inverted for zero-support print"),
    ("centerscribe_pencil_collet.stl", mat_collet, (22.0, 65.5, 18.0), "pinch-clamp collet inverted for zero-support print"),
]
for filename, mat, loc, label in parts:
    obj = import_stl(filename)
    obj.name = label
    obj.rotation_euler = (math.radians(180.0), 0.0, 0.0)
    obj.location = loc
    obj.data.materials.append(mat)
    for poly in obj.data.polygons:
        poly.use_smooth = False

base = cube("build plate", (75.0, 38.0, -1.2), (154.0, 92.0, 2.0), mat_plate)
border = cube("front cyan plate edge", (75.0, -8.3, -0.15), (154.0, 1.2, 1.5), mat_edge)

# Large unambiguous provenance label lying on the same CAD plate.  This is
# geometry in the render, not a postprocessed photo caption.
bpy.ops.object.text_add(location=(75.0, 79.0, 1.0), rotation=(0.0, 0.0, 0.0))
label = bpy.context.object
label.name = "CAD RENDER - NOT A PRINTED PART PHOTO"
label.data.body = "CAD RENDER - NOT A PRINTED PART PHOTO"
label.data.align_x = "CENTER"
label.data.align_y = "CENTER"
label.data.size = 4.0
label.data.extrude = 0.22
label.data.bevel_depth = 0.08
label.data.materials.append(mat_text)

bpy.ops.object.light_add(type="AREA", location=(30.0, -30.0, 115.0))
key = bpy.context.object
key.name = "large softbox"
key.data.energy = 125000.0
key.data.shape = "DISK"
key.data.size = 70.0
look_at(key, (65.0, 35.0, 0.0))

bpy.ops.object.light_add(type="AREA", location=(145.0, 80.0, 70.0))
fill = bpy.context.object
fill.name = "cyan fill"
fill.data.energy = 85000.0
fill.data.size = 55.0
fill.data.color = (0.38, 0.72, 1.0)
look_at(fill, (70.0, 35.0, 4.0))

bpy.ops.object.light_add(type="AREA", location=(5.0, 85.0, 45.0))
rim = bpy.context.object
rim.name = "warm rim"
rim.data.energy = 100000.0
rim.data.size = 40.0
rim.data.color = (1.0, 0.48, 0.18)
look_at(rim, (55.0, 35.0, 5.0))

world = bpy.data.worlds.new("dark studio world") if not bpy.data.worlds else bpy.data.worlds[0]
scene.world = world
world.use_nodes = True
world.node_tree.nodes["Background"].inputs["Color"].default_value = (0.012, 0.018, 0.024, 1.0)
world.node_tree.nodes["Background"].inputs["Strength"].default_value = 0.35

bpy.ops.object.camera_add(location=(88.0, -108.0, 128.0))
camera = bpy.context.object
camera.name = "hero orthographic camera"
camera.data.type = "ORTHO"
camera.data.ortho_scale = 152.0
camera.data.lens = 52.0
look_at(camera, (72.0, 35.0, 3.0))
scene.camera = camera

scene.render.image_settings.file_format = "PNG"
os.makedirs(os.path.dirname(OUT), exist_ok=True)
bpy.ops.render.render(write_still=True)
print("rendered", OUT, os.path.getsize(OUT))
