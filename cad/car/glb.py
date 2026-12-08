"""A small GLB writer: named nodes, shared meshes, triangle and line primitives.

Input geometry is in millimetres (car frame); the file is in scene units
(1 = 100 mm). Material names are the keys the web page maps to real materials.
"""

import json
import struct

import numpy as np

SCALE = 0.01

# Preview colours only (the page replaces every material by name).
PREVIEW = {
    "paint": (0.55, 0.03, 0.02), "glass": (0.12, 0.16, 0.19), "seal": (0.015, 0.015, 0.017),
    "trim": (0.03, 0.03, 0.033), "chrome": (0.75, 0.76, 0.78), "lens": (0.80, 0.83, 0.85),
    "lens_red": (0.35, 0.01, 0.01), "lens_amber": (0.80, 0.30, 0.01), "reflector": (0.85, 0.86, 0.88),
    "liner": (0.02, 0.02, 0.022), "tyre": (0.018, 0.018, 0.02), "rim": (0.55, 0.56, 0.58),
    "rim_lip": (0.82, 0.83, 0.85), "rim_dark": (0.05, 0.05, 0.055), "disc": (0.30, 0.30, 0.31),
    "caliper": (0.16, 0.14, 0.11), "cast": (0.42, 0.42, 0.40), "cast_dark": (0.22, 0.22, 0.21),
    "steel": (0.45, 0.45, 0.47), "steel_dark": (0.07, 0.07, 0.08), "boot": (0.02, 0.02, 0.022),
    "spring": (0.10, 0.10, 0.11), "damper": (0.55, 0.45, 0.08), "interior": (0.05, 0.048, 0.046),
    "fabric": (0.09, 0.085, 0.08), "tank": (0.18, 0.18, 0.19), "floor": (0.10, 0.10, 0.11),
    "line": (0.01, 0.01, 0.012), "crease": (0.2, 0.22, 0.3),
}


class Writer:
    def __init__(self):
        self.gltf = {"asset": {"version": "2.0", "generator": "cad/car/glb.py"}, "scene": 0,
                     "scenes": [{"nodes": []}], "nodes": [], "meshes": [], "accessors": [],
                     "bufferViews": [], "materials": []}
        self.blob = bytearray()
        self.materials = {}

    def _view(self, data, target):
        while len(self.blob) % 4:
            self.blob.append(0)
        self.gltf["bufferViews"].append({"buffer": 0, "byteOffset": len(self.blob),
                                         "byteLength": len(data), "target": target})
        self.blob.extend(data)
        return len(self.gltf["bufferViews"]) - 1

    def _accessor(self, arr, ctype, atype, target, bounds=False):
        entry = {"bufferView": self._view(arr.tobytes(), target), "componentType": ctype,
                 "count": len(arr), "type": atype}
        if bounds:
            entry["min"], entry["max"] = arr.min(axis=0).tolist(), arr.max(axis=0).tolist()
        self.gltf["accessors"].append(entry)
        return len(self.gltf["accessors"]) - 1

    def _material(self, name):
        if name not in self.materials:
            colour = PREVIEW[name]
            self.materials[name] = len(self.gltf["materials"])
            self.gltf["materials"].append({"name": name, "pbrMetallicRoughness": {
                "baseColorFactor": [*colour, 1], "metallicFactor": 0.2, "roughnessFactor": 0.45}})
        return self.materials[name]

    def mesh(self, name, prims, lines=(), creases=()):
        """prims: [(material, Mesh)]; lines (shut lines and edges) and creases
        (character lines) are [(points, closed)]. Returns the mesh index."""
        out = []
        by_material = {}
        for material, m in prims:
            if len(m.t):
                by_material.setdefault(material, []).append(m)
        for material, meshes in by_material.items():
            p = np.vstack([m.p for m in meshes]).astype(np.float32) * np.float32(SCALE)
            n = np.vstack([m.n for m in meshes]).astype(np.float32)
            n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)
            off = np.cumsum([0] + [len(m.p) for m in meshes[:-1]])
            t = np.vstack([m.t + o for m, o in zip(meshes, off)]).astype(np.uint32).ravel()
            out.append({"attributes": {"POSITION": self._accessor(p, 5126, "VEC3", 34962, True),
                                       "NORMAL": self._accessor(n, 5126, "VEC3", 34962)},
                        "indices": self._accessor(t, 5125, "SCALAR", 34963),
                        "material": self._material(material), "mode": 4})
        for kind, items in (("line", lines), ("crease", creases)):
            pts, idx, base = [], [], 0
            for line, closed in items:
                line = np.asarray(line)
                if len(line) < 2:
                    continue
                pts.append(line)
                k = np.arange(len(line) - 1)
                pairs = np.stack([k, k + 1], 1)
                if closed:
                    pairs = np.vstack([pairs, [len(line) - 1, 0]])
                idx.append(pairs + base)
                base += len(line)
            if pts:
                p = np.vstack(pts).astype(np.float32) * np.float32(SCALE)
                i = np.vstack(idx).astype(np.uint32).ravel()
                out.append({"attributes": {"POSITION": self._accessor(p, 5126, "VEC3", 34962, True)},
                            "indices": self._accessor(i, 5125, "SCALAR", 34963),
                            "material": self._material(kind), "mode": 1})
        self.gltf["meshes"].append({"name": name, "primitives": out})
        return len(self.gltf["meshes"]) - 1

    def node(self, name, mesh, matrix=None, translation=None, extras=None):
        node = {"name": name, "mesh": mesh}
        if matrix is not None:
            m = np.array(matrix, float)
            m[:3, 3] *= SCALE
            node["matrix"] = [float(v) for v in m.T.flatten()]
        if translation is not None:
            node["translation"] = [float(v) * SCALE for v in translation]
        if extras:
            node["extras"] = extras
        self.gltf["scenes"][0]["nodes"].append(len(self.gltf["nodes"]))
        self.gltf["nodes"].append(node)

    def write(self, path):
        while len(self.blob) % 4:
            self.blob.append(0)
        self.gltf["buffers"] = [{"byteLength": len(self.blob)}]
        text = json.dumps(self.gltf, separators=(",", ":")).encode()
        text += b" " * (-len(text) % 4)
        total = 12 + 8 + len(text) + 8 + len(self.blob)
        with open(path, "wb") as f:
            f.write(struct.pack("<III", 0x46546C67, 2, total))
            f.write(struct.pack("<II", len(text), 0x4E4F534A) + text)
            f.write(struct.pack("<II", len(self.blob), 0x004E4942) + bytes(self.blob))
