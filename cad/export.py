"""Tessellate build123d shapes (with exact surface normals) and write a GLB.

Output units: 1 glTF unit = 100 mm. Node name = instance id. Material name =
material key. Identical shape objects are tessellated and stored once.
"""

import json
import struct

import numpy as np
from OCP.BRep import BRep_Tool
from OCP.BRepLib import BRepLib_ToolTriangulatedShape
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopAbs import TopAbs_REVERSED
from OCP.TopLoc import TopLoc_Location

from lib import MATERIALS

SCALE = 0.01
LINEAR_TOL = 0.05    # mm
ANGULAR_TOL = 0.14   # rad


def tessellate(shape):
    BRepMesh_IncrementalMesh(shape.wrapped, LINEAR_TOL, False, ANGULAR_TOL, True)
    positions, normals, indices, offset = [], [], [], 0
    for face in shape.faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face.wrapped, loc)
        if tri is None:
            continue
        BRepLib_ToolTriangulatedShape.ComputeNormals_s(face.wrapped, tri)
        trsf = loc.Transformation()
        flip = face.wrapped.Orientation() == TopAbs_REVERSED
        for i in range(1, tri.NbNodes() + 1):
            p = tri.Node(i).Transformed(trsf)
            n = tri.Normal(i).Transformed(trsf)
            positions.append((p.X(), p.Y(), p.Z()))
            normals.append((-n.X(), -n.Y(), -n.Z()) if flip else (n.X(), n.Y(), n.Z()))
        for t in range(1, tri.NbTriangles() + 1):
            a, b, c = tri.Triangle(t).Get()
            if flip:
                b, c = c, b
            indices.extend((a - 1 + offset, b - 1 + offset, c - 1 + offset))
        offset += tri.NbNodes()
    return (np.asarray(positions, np.float32), np.asarray(normals, np.float32), np.asarray(indices, np.uint32))


def _matrix(location):
    t = location.wrapped.Transformation()
    m = np.eye(4)
    for r in range(3):
        for c in range(4):
            m[r, c] = t.Value(r + 1, c + 1)
    m[:3, 3] *= SCALE
    return [float(v) for v in m.T.flatten()]     # column-major


def write_glb(placed_list, path):
    gltf = {
        "asset": {"version": "2.0", "generator": "flat-six cad/export.py"},
        "scene": 0, "scenes": [{"nodes": []}],
        "nodes": [], "meshes": [], "accessors": [], "bufferViews": [], "materials": [],
    }
    blob = bytearray()
    material_index, prim_cache, mesh_cache, report = {}, {}, {}, {}

    def view(data, target):
        while len(blob) % 4:
            blob.append(0)
        gltf["bufferViews"].append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), "target": target})
        blob.extend(data)
        return len(gltf["bufferViews"]) - 1

    def accessor(arr, ctype, atype, target, bounds=False):
        entry = {"bufferView": view(arr.tobytes(), target), "componentType": ctype,
                 "count": len(arr), "type": atype}
        if bounds:
            entry["min"], entry["max"] = arr.min(axis=0).tolist(), arr.max(axis=0).tolist()
        gltf["accessors"].append(entry)
        return len(gltf["accessors"]) - 1

    def material(key):
        if key not in material_index:
            rgb = MATERIALS[key]
            material_index[key] = len(gltf["materials"])
            gltf["materials"].append({"name": key, "pbrMetallicRoughness": {
                "baseColorFactor": [*rgb, 1.0], "metallicFactor": 0.8, "roughnessFactor": 0.45}})
        return material_index[key]

    for item in placed_list:
        prims, tris, lo, hi = [], 0, None, None
        for body in item.bodies:
            if body.material not in MATERIALS:
                raise ValueError(f"{item.node}: unknown material '{body.material}'")
            key = id(body.shape)
            if key not in prim_cache:
                pos, nrm, idx = tessellate(body.shape)
                if len(idx) == 0:
                    raise ValueError(f"{item.node}: empty mesh")
                prim_cache[key] = (
                    {"POSITION": accessor(pos * SCALE, 5126, "VEC3", 34962, True),
                     "NORMAL": accessor(nrm, 5126, "VEC3", 34962)},
                    accessor(idx, 5125, "SCALAR", 34963), len(idx) // 3, body.shape, pos)
            attrs, idx_acc, ntri, _, pos = prim_cache[key]
            prims.append({"attributes": attrs, "indices": idx_acc, "material": material(body.material)})
            tris += ntri
            pts = pos
            if item.location is not None:
                m = np.array(_matrix(item.location)).reshape(4, 4).T
                pts = pos @ m[:3, :3].T + m[:3, 3] / SCALE
            lo = pts.min(0) if lo is None else np.minimum(lo, pts.min(0))
            hi = pts.max(0) if hi is None else np.maximum(hi, pts.max(0))

        mesh_key = tuple((p["indices"], p["material"]) for p in prims)
        if mesh_key not in mesh_cache:
            mesh_cache[mesh_key] = len(gltf["meshes"])
            gltf["meshes"].append({"name": item.node, "primitives": prims})
        node = {"name": item.node, "mesh": mesh_cache[mesh_key]}
        if item.location is not None:
            node["matrix"] = _matrix(item.location)
        gltf["scenes"][0]["nodes"].append(len(gltf["nodes"]))
        gltf["nodes"].append(node)
        report[item.node] = {"triangles": tris, "min": [round(float(v), 2) for v in lo],
                             "max": [round(float(v), 2) for v in hi]}

    while len(blob) % 4:
        blob.append(0)
    gltf["buffers"] = [{"byteLength": len(blob)}]
    text = json.dumps(gltf, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(text) + 8 + len(blob)))
        f.write(struct.pack("<II", len(text), 0x4E4F534A) + text)
        f.write(struct.pack("<II", len(blob), 0x004E4942) + bytes(blob))
    return report
