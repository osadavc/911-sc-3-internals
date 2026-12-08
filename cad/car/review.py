"""Review renders of the car GLB with Blender (Workbench, orthographic).

/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P cad/car/review.py -- \
    --glb cad/car/out/car.glb --out /path/prefix [--views side,front,rear,top,iso,iso2] \
    [--hide prefixA,prefixB] [--only prefixA] [--size 1600]
"""

import argparse
import math
import sys

import bpy
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:]
ap = argparse.ArgumentParser()
ap.add_argument("--glb", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--views", default="side,front,top,iso")
ap.add_argument("--hide", default="")
ap.add_argument("--only", default="")
ap.add_argument("--size", type=int, default=1600)
ap.add_argument("--zoom", default="")           # cx,cy,cz,scale in car units (100 mm)
ap.add_argument("--engine", default="")         # an engine-frame GLB to place in the car
ap.add_argument("--zebra", action="store_true")  # reflection stripes, to judge surface fairness
a = ap.parse_args(argv)

bpy.ops.wm.read_factory_settings(use_empty=True)
for path in a.glb.split(","):
    bpy.ops.import_scene.gltf(filepath=path)
scene = bpy.context.scene
if a.engine:
    import json
    from pathlib import Path
    at = json.loads((Path(__file__).resolve().parents[2] / "src/car/generated/car.json").read_text())["engine"]
    before = set(scene.objects)
    bpy.ops.import_scene.gltf(filepath=a.engine)
    for o in set(scene.objects) - before:
        if o.name.startswith("chain-link"):
            o.hide_render = True
        if o.parent is None:
            o.location += Vector((at[0], -at[2], at[1]))
bpy.context.view_layer.update()
# glTF Y-up was turned into Blender Z-up; undo so Blender coordinates are car coordinates.
undo = Matrix.Rotation(-math.pi / 2, 4, "X")
meshes = [o for o in scene.objects if o.type == "MESH"]
worlds = {o: undo @ o.matrix_world for o in meshes}
hide = [s for s in a.hide.split(",") if s]
only = [s for s in a.only.split(",") if s]
shown = []
for o in meshes:
    o.data = o.data.copy()
    o.data.transform(worlds[o])
    o.parent = None
    o.matrix_world = Matrix.Identity(4)
    name = o.name
    visible = (not only or any(name.startswith(h) for h in only)) and not any(name.startswith(h) for h in hide)
    visible = visible and not name.startswith("chain-link")
    o.hide_render = not visible
    if visible and len(o.data.polygons):
        shown.append(o)

for m in bpy.data.materials:
    bsdf = next((n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None) if m.use_nodes else None
    if bsdf:
        c = bsdf.inputs["Base Color"].default_value
        m.diffuse_color = (c[0], c[1], c[2], 1)
    m.metallic = 0.35
    m.roughness = 0.28

scene.render.engine = "BLENDER_WORKBENCH"
sh = scene.display.shading
sh.light = "STUDIO"
sh.color_type = "MATERIAL"
sh.show_specular_highlight = True
sh.show_cavity = False
sh.show_object_outline = False
scene.display.render_aa = "16"
scene.view_settings.view_transform = "Standard"
world = bpy.data.worlds.new("w")
scene.world = world
world.color = (0.9, 0.89, 0.9)
sh.background_type = "WORLD"

lo = Vector((1e9, 1e9, 1e9))
hi = -lo
for o in shown:
    for v in o.data.vertices:
        for i in range(3):
            lo[i] = min(lo[i], v.co[i])
            hi[i] = max(hi[i], v.co[i])
centre = (lo + hi) / 2
size = hi - lo

cam = bpy.data.cameras.new("c")
cam.type = "ORTHO"
cob = bpy.data.objects.new("c", cam)
scene.collection.objects.link(cob)
scene.camera = cob

# directions FROM the car to the camera, in car axes (x right, y up, z rear)
VIEWS = {
    "side": ((-1, 0, 0), 2.3), "right": ((1, 0, 0), 2.3), "front": ((0, 0, -1), 1.35), "rear": ((0, 0, 1), 1.35),
    "top": ((0, 1, 0.0001), 2.2), "iso": ((-0.72, 0.36, -0.72), 1.6), "iso2": ((0.72, 0.42, 0.72), 1.6),
    "isoh": ((-0.6, 0.65, 0.55), 1.6), "under": ((-0.3, -0.9, 0.3), 1.8),
}


def look(direction, up, target, distance):
    d = Vector(direction).normalized()
    pos = target + d * distance
    z = d
    x = Vector(up).cross(z).normalized()
    y = z.cross(x)
    m = Matrix((x, y, z)).transposed().to_4x4()
    m.translation = pos
    return m


def zebra(view):
    """Reflection stripes worked out per pixel from the smooth normals."""
    mat = bpy.data.materials.new("zebra")
    mat.use_nodes = True
    nt = mat.node_tree
    nt.nodes.clear()
    add = nt.nodes.new
    geo = add("ShaderNodeNewGeometry")
    eye = add("ShaderNodeCombineXYZ")
    for k in range(3):
        eye.inputs[k].default_value = view[k]
    dot = add("ShaderNodeVectorMath")
    dot.operation = "DOT_PRODUCT"
    nt.links.new(geo.outputs["Normal"], dot.inputs[0])
    nt.links.new(eye.outputs[0], dot.inputs[1])
    twice = add("ShaderNodeMath")
    twice.operation = "MULTIPLY"
    twice.inputs[1].default_value = 2.0
    nt.links.new(dot.outputs["Value"], twice.inputs[0])
    scaled = add("ShaderNodeVectorMath")
    scaled.operation = "SCALE"
    nt.links.new(geo.outputs["Normal"], scaled.inputs[0])
    nt.links.new(twice.outputs[0], scaled.inputs["Scale"])
    refl = add("ShaderNodeVectorMath")
    refl.operation = "SUBTRACT"
    nt.links.new(scaled.outputs[0], refl.inputs[0])
    nt.links.new(eye.outputs[0], refl.inputs[1])
    split = add("ShaderNodeSeparateXYZ")
    nt.links.new(refl.outputs[0], split.inputs[0])
    wave = add("ShaderNodeMath")
    wave.operation = "MULTIPLY"
    wave.inputs[1].default_value = 22.0
    nt.links.new(split.outputs["Y"], wave.inputs[0])
    sine = add("ShaderNodeMath")
    sine.operation = "SINE"
    nt.links.new(wave.outputs[0], sine.inputs[0])
    ramp = add("ShaderNodeMapRange")
    ramp.inputs["From Min"].default_value = -0.15
    ramp.inputs["From Max"].default_value = 0.15
    ramp.inputs["To Min"].default_value = 0.04
    ramp.inputs["To Max"].default_value = 0.75
    nt.links.new(sine.outputs[0], ramp.inputs["Value"])
    emit = add("ShaderNodeEmission")
    nt.links.new(ramp.outputs[0], emit.inputs["Color"])
    out = add("ShaderNodeOutputMaterial")
    nt.links.new(emit.outputs[0], out.inputs["Surface"])
    for o in shown:
        o.data.materials.clear()
        o.data.materials.append(mat)
    scene.render.engine = "BLENDER_EEVEE"
    bg = world.node_tree.nodes.get("Background") if world.use_nodes else None
    if bg:
        bg.inputs["Color"].default_value = (0.25, 0.35, 0.5, 1)


for name in a.views.split(","):
    direction, _ = VIEWS[name]
    d = Vector(direction).normalized()
    up = (0, 0, -1) if name == "top" else (0, 1, 0)
    if name == "top":
        up = (-1, 0, 0)       # nose to the left
    cob.matrix_world = look(direction, up, centre, 200)
    inv = cob.matrix_world.inverted()
    xs, ys = [], []
    for o in shown:
        for v in o.data.vertices:
            p = inv @ v.co
            xs.append(p.x)
            ys.append(p.y)
    w, h = max(xs) - min(xs), max(ys) - min(ys)
    mid = Vector(((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2, 0))
    cob.matrix_world = cob.matrix_world @ Matrix.Translation(mid)
    scale = max(w, h) * 1.06
    if a.zoom:
        cx, cy, cz, sc = (float(v) for v in a.zoom.split(","))
        cob.matrix_world = look(direction, up, Vector((cx, cy, cz)), 200)
        scale = sc
        w = h = sc
    if a.zebra:
        zebra(d)
    cam.ortho_scale = scale
    cam.clip_end = 1000
    scene.render.resolution_x = a.size
    scene.render.resolution_y = int(a.size * max(min(h / w, 1.0), 0.35)) if not a.zoom else a.size
    cam.sensor_fit = "HORIZONTAL" if w >= h else "VERTICAL"
    scene.render.filepath = f"{a.out}_{name}.png"
    bpy.ops.render.render(write_still=True)
    print("saved", scene.render.filepath)
