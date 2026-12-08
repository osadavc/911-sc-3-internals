"""Small, tested building blocks for the part modules (build123d, millimetres).

Every part module exposes `build() -> list[Placed]`.
"""

import math
from dataclasses import dataclass

import build123d as bd

# Material keys understood by the web app. Do not invent others.
MATERIALS = {
    "al_cast": (0.62, 0.62, 0.60),         # sand/die-cast aluminium (case, head, cam housing)
    "al_fin": (0.50, 0.51, 0.52),          # finned barrel
    "al_machined": (0.80, 0.81, 0.82),     # machined faces, bright aluminium
    "al_piston": (0.72, 0.71, 0.68),
    "coating_skirt": (0.16, 0.16, 0.17),   # dark piston skirt coating
    "mg_cover": (0.40, 0.40, 0.38),        # satin cast valve covers
    "steel_forged": (0.34, 0.34, 0.35),    # rod, rocker bodies, crank webs
    "steel_polished": (0.78, 0.78, 0.80),  # journals, wrist pin, cam lobes, stems
    "steel_dark": (0.14, 0.14, 0.15),      # studs, rings, springs, black-oxide hardware
    "steel_zinc": (0.66, 0.60, 0.45),      # yellow-zinc nuts and washers
    "steel_valve": (0.56, 0.55, 0.54),
    "steel_valve_hot": (0.46, 0.36, 0.28), # heat-tinted exhaust valve
    "bronze": (0.72, 0.49, 0.24),          # bushes, valve guides
    "bearing": (0.55, 0.50, 0.46),         # plain bearing shells
    "ceramic": (0.93, 0.91, 0.86),         # spark plug insulator
    "gasket": (0.10, 0.11, 0.10),
    "gasket_metal": (0.74, 0.52, 0.34),    # copper-coloured sealing ring
    "steel_exhaust": (0.50, 0.46, 0.42),   # aluminised/stainless exhaust, heat-stained
    "paint_black": (0.05, 0.05, 0.06),     # satin black painted steel (tin, brackets, housings)
    "fiberglass": (0.07, 0.07, 0.08),      # moulded black air shroud
    "plastic_black": (0.04, 0.04, 0.045),  # air box, caps, connectors
    "plastic_red": (0.35, 0.04, 0.03),     # distributor rotor and similar
    "rubber": (0.025, 0.025, 0.028),       # hoses, belt, boots, plug leads
    "brass": (0.78, 0.62, 0.30),
    "copper": (0.80, 0.46, 0.30),          # windings, copper washers
    "paper_filter": (0.80, 0.70, 0.48),    # air filter element
}


@dataclass
class Body:
    shape: object          # build123d Shape / Part
    material: str          # key of MATERIALS


@dataclass
class Placed:
    node: str                          # instance id, e.g. "valve_in"
    bodies: list                       # list[Body]
    location: object = None            # optional bd.Location applied to the bodies


def placed(node, bodies, location=None):
    """`bodies` is a Body, a list of Body, or a (shape, material) tuple.

    To instance one shape many times, pass the SAME shape objects with
    different locations: the exporter then stores the mesh once.
    """
    if isinstance(bodies, Body):
        bodies = [bodies]
    elif isinstance(bodies, tuple):
        bodies = [Body(*bodies)]
    return Placed(node, list(bodies), location)


def premesh(shape, angular=0.28, linear=0.05):
    """Tessellate now at a coarser angle; the exporter reuses this mesh.

    Use it on anything with many small round features (threads, hex nuts,
    springs, fins) to keep inside the triangle budget.
    """
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    BRepMesh_IncrementalMesh(shape.wrapped, linear, False, angular, True)
    return shape


def vec(p):
    return bd.Vector(*p)


def add(p, d, s=1.0):
    return tuple(a + b * s for a, b in zip(p, d))


def cyl(p0, p1, r, r1=None):
    """Solid cylinder (or cone if r1 given) from point p0 to point p1."""
    a, b = vec(p0), vec(p1)
    axis = b - a
    plane = bd.Plane(origin=a, z_dir=axis.normalized())
    if r1 is None or abs(r1 - r) < 1e-6:
        return bd.Solid.make_cylinder(r, axis.length, plane)
    return bd.Solid.make_cone(r, r1, axis.length, plane)


def tube(p0, p1, r_out, r_in):
    d = vec(p1) - vec(p0)
    n = d.normalized()
    inner = cyl(tuple(vec(p0) - n), tuple(vec(p1) + n), r_in)
    return cyl(p0, p1, r_out) - inner


def sphere(center, r, pole=(1, 0, 0)):
    """Solid sphere. ALWAYS use this, with `pole` along the axis you boolean
    against: OpenCascade silently returns an empty solid when a sphere's seam
    runs awkwardly through the other operand."""
    return bd.Solid.make_sphere(r, bd.Plane(origin=center, z_dir=pole))


def box(x0, x1, y0, y1, z0, z1):
    return bd.Solid.make_box(x1 - x0, y1 - y0, z1 - z0, bd.Plane(origin=(x0, y0, z0)))


def rbox_x(x0, x1, half_y, half_z, corner_r):
    """Rounded rectangle in YZ, extruded along X from x0 to x1."""
    plane = bd.Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0))
    face = bd.make_face(bd.Wire(
        (plane * bd.RectangleRounded(2 * half_y, 2 * half_z, min(corner_r, half_y - 0.01, half_z - 0.01))).wire().edges()
    ))
    return bd.Solid.extrude(face.faces()[0], bd.Vector(x1 - x0, 0, 0))


def extrude_xy(points, z0, z1):
    """Closed polygon given as (x, y) points, extruded along Z from z0 to z1."""
    wire = bd.Wire.make_polygon([bd.Vector(x, y, z0) for x, y in points], close=True)
    return bd.Solid.extrude(bd.Face(wire), bd.Vector(0, 0, z1 - z0))


def revolve_profile(profile, origin, direction):
    """Solid of revolution about the axis (origin, direction).

    `profile` is a list of (s, r): s = distance along the axis, r = radius.
    The polygon is closed automatically; include r = 0 points to make a solid
    reach the axis.
    """
    o = vec(origin)
    n = vec(direction).normalized()
    ref = bd.Vector(0, 0, 1) if abs(n.Z) < 0.9 else bd.Vector(1, 0, 0)
    u = (ref - n * ref.dot(n)).normalized()
    pts = [o + n * s + u * r for s, r in profile]
    face = bd.Face(bd.Wire.make_polygon(pts, close=True))
    return bd.Solid.revolve(face, 360.0, bd.Axis(o, n))


def hex_prism(p0, p1, across_flats):
    a, b = vec(p0), vec(p1)
    axis = b - a
    r = across_flats / math.sqrt(3)
    n = axis.normalized()
    ref = bd.Vector(0, 0, 1) if abs(n.Z) < 0.9 else bd.Vector(1, 0, 0)
    u = (ref - n * ref.dot(n)).normalized()
    v = n.cross(u)
    pts = [a + u * (r * math.cos(math.pi / 3 * i)) + v * (r * math.sin(math.pi / 3 * i)) for i in range(6)]
    return bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(pts, close=True)), axis)


def safe_fillet(shape, edges, radius):
    """Fillet, shrinking the radius on failure; returns the input if all fail.

    OpenCascade fillets are fragile on busy solids: fillet BEFORE cutting many
    holes or fins, and check the result.
    """
    edges = list(edges)
    if not edges:
        return shape
    for r in (radius, radius * 0.6, radius * 0.35):
        try:
            out = shape.fillet(r, edges)
            if out.is_valid and out.volume > 0:
                return out
        except Exception:
            pass
    print(f"  safe_fillet: gave up (r={radius}, {len(edges)} edges)")
    return shape


def safe_chamfer(shape, edges, length):
    edges = list(edges)
    if not edges:
        return shape
    for c in (length, length * 0.5):
        try:
            out = shape.chamfer(c, None, edges)
            if out.is_valid and out.volume > 0:
                return out
        except Exception:
            pass
    print(f"  safe_chamfer: gave up (len={length}, {len(edges)} edges)")
    return shape
