"""Review renders of a GLB with Blender (Workbench: fast, shows form and edges).

/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P tools/render.py -- \
    --glb cad/out/head.glb --out /path/prefix [--views iso,front,side,top,back] \
    [--only nodeA,nodeB] [--hide nodeC] [--section z:0] [--size 1100]

Writes <prefix>_<view>.png for each view. Engine frame: +X outward along the
cylinder, +Y up, +Z along the crankshaft. --section z:0 removes everything with
z > 0 (value in mm) so you can look inside; likewise x:200 or y:0.
"""
import argparse
import math
import sys

import bmesh
import bpy
from mathutils import Vector

argv = sys.argv[sys.argv.index("--") + 1:]
ap = argparse.ArgumentParser()
ap.add_argument("--glb", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--views", default="iso")
ap.add_argument("--only", default="")
ap.add_argument("--hide", default="")
ap.add_argument("--section", default="")
ap.add_argument("--size", type=int, default=1100)
a = ap.parse_args(argv)

bpy.ops.wm.read_factory_settings(use_empty=True)
for path in a.glb.split(","):   # several files can be rendered together
    bpy.ops.import_scene.gltf(filepath=path)
scene = bpy.context.scene
bpy.context.view_layer.update()

# The glTF importer rotates Y-up into Blender's Z-up; undo it so that Blender
# coordinates ARE engine coordinates (units: 1 = 100 mm).
from mathutils import Matrix
undo = Matrix.Rotation(-math.pi / 2, 4, "X")
meshes = [o for o in scene.objects if o.type == "MESH"]
worlds = {o: undo @ o.matrix_world for o in meshes}
only = [s for s in a.only.split(",") if s]
hide = [s for s in a.hide.split(",") if s]


def node_name(o):
    n = o
    while n.parent and n.parent.type != "EMPTY":
        n = n.parent
    return o.name.split(".")[0]


for o in meshes:
    o.data = o.data.copy()
    o.data.transform(worlds[o])
    o.parent = None
    o.matrix_world = Matrix.Identity(4)
    name = o.name.split(".")[0]
    visible = (not only or name in only) and name not in hide
    o.hide_render = not visible
    o.hide_viewport = not visible
shown = [o for o in meshes if not o.hide_render]
if not shown:
    sys.exit(f"nothing to show; nodes are: {sorted(o.name for o in meshes)}")

for m in bpy.data.materials:
    if m.use_nodes:
        bsdf = next((n for n in m.node_tree.nodes if n.type == "BSDF_PRINCIPLED"), None)
        if bsdf:
            m.diffuse_color = bsdf.inputs["Base Color"].default_value
    m.metallic = 0.55
    m.roughness = 0.38

if a.section:
    axis, value = a.section.split(":")
    i = "xyz".index(axis)
    co, no = Vector((0, 0, 0)), Vector((0, 0, 0))
    co[i] = float(value) / 100.0
    no[i] = 1.0
    for o in shown:
        bm = bmesh.new()
        bm.from_mesh(o.data)
        bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=1e-5)
        res = bmesh.ops.bisect_plane(bm, geom=bm.verts[:] + bm.edges[:] + bm.faces[:],
                                     plane_co=co, plane_no=no, clear_outer=True)
        edges = [e for e in res["geom_cut"] if isinstance(e, bmesh.types.BMEdge) and e.is_boundary]
        if edges:
            bmesh.ops.triangle_fill(bm, edges=edges, use_beauty=True)
        bm.to_mesh(o.data)
        bm.free()

pts = [v.co for o in shown for v in o.data.vertices]
lo = Vector([min(p[i] for p in pts) for i in range(3)])
hi = Vector([max(p[i] for p in pts) for i in range(3)])
center, radius = (lo + hi) / 2, (hi - lo).length / 2

scene.render.engine = "BLENDER_WORKBENCH"
scene.render.resolution_x = scene.render.resolution_y = a.size
scene.render.film_transparent = False
sh = scene.display.shading
sh.light = "STUDIO"
sh.color_type = "MATERIAL"
sh.show_cavity = True
sh.cavity_type = "BOTH"
sh.show_shadows = True
sh.show_object_outline = True
sh.show_specular_highlight = True
scene.display.render_aa = "16"
scene.world = bpy.data.worlds.new("w")
scene.world.color = (0.035, 0.038, 0.045)
scene.view_settings.view_transform = "Standard"

cam = bpy.data.cameras.new("cam")
cam.type = "ORTHO"
cam_obj = bpy.data.objects.new("cam", cam)
scene.collection.objects.link(cam_obj)
scene.camera = cam_obj

# view -> (direction from target to camera, up)
VIEWS = {
    "iso": ((0.55, 0.5, 0.67), (0, 1, 0)),
    "back": ((-0.6, 0.45, -0.66), (0, 1, 0)),
    "under": ((0.55, -0.6, 0.58), (0, 1, 0)),
    "front": ((0, 0, 1), (0, 1, 0)),      # looks down the crank axis: X right, Y up
    "side": ((1, 0, 0), (0, 1, 0)),       # looks at the outboard end
    "top": ((0, 1, 0), (0, 0, -1)),       # X right, Z down
}
for view in a.views.split(","):
    d, up = (Vector(v) for v in VIEWS[view])
    d.normalize()
    right = up.cross(d).normalized()
    true_up = d.cross(right).normalized()
    rot = Matrix((right, true_up, d)).transposed().to_4x4()
    cam_obj.matrix_world = Matrix.Translation(center + d * (radius * 4 + 5)) @ rot
    xs = [(p - center).dot(right) for p in pts]
    ys = [(p - center).dot(true_up) for p in pts]
    cam.ortho_scale = 2.08 * max(max(map(abs, xs)), max(map(abs, ys)))
    cam.clip_end = radius * 12 + 20
    scene.render.filepath = f"{a.out}_{view}.png"
    bpy.ops.render.render(write_still=True)
    print("WROTE", scene.render.filepath)
