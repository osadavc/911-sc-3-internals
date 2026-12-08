"""Cooling: fan, fan housing and strap, alternator, fan pulley and V-belt, upper
air shroud, engine tin, cylinder deflectors and heater ducts (ENGINE frame).

The fan turns on layout.FAN_AXIS (parallel to the crank) and blows towards -Z,
through the stator vanes of its housing and into the shroud. Alternator, fan,
pulley half, shims and nut all share that axis.

Interfaces other modules may import:
    COIL_BOSS     flat face on the fan housing for the ignition coil clamp
    HOSE_PATHS    centre lines of the two heater ducts
"""

import math

import build123d as bd
from OCP.BRep import BRep_Builder, BRep_Tool
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomConvert import GeomConvert
from OCP.IMeshTools import IMeshTools_Parameters
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.Poly import Poly_TriangulationParameters
from OCP.TopAbs import TopAbs_EDGE, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

import layout as L
import spec as S
from lib import Body, box, cyl, hex_prism, placed, revolve_profile, safe_chamfer, safe_fillet
from parts.crank import PULLEY_GROOVE

V = bd.Vector
AXIS_X, AXIS_Y = L.FAN_AXIS
BELT_Z = L.BELT_Z
GROOVE = PULLEY_GROOVE
GROOVE_TAN = math.tan(math.radians(GROOVE["half_angle_deg"]))
GROOVE_HALF = GROOVE["top_width"] / 2
FAN_PULLEY_R = L.FAN_PULLEY_R
FAN_PULLEY_BOTTOM = FAN_PULLEY_R - (GROOVE["outer_r"] - GROOVE["bottom_r"])

# flat pad on the fan housing: outward normal at this angle, face this far from the axis
COIL_ANGLE = math.degrees(math.atan2(235.0 - AXIS_Y, -165.0 - AXIS_X))
COIL_FACE_R = 139.8
COIL_Z = (189.4, 209.2)
COIL_BOSS = dict(
    centre=(AXIS_X + COIL_FACE_R * math.cos(math.radians(COIL_ANGLE)),
            AXIS_Y + COIL_FACE_R * math.sin(math.radians(COIL_ANGLE)),
            (COIL_Z[0] + COIL_Z[1]) / 2),
    normal=(math.cos(math.radians(COIL_ANGLE)), math.sin(math.radians(COIL_ANGLE)), 0.0),
    hole_spacing=28.0, hole_r=3.0)


# ===================================================================== helpers
def solids(x):
    if x is None:
        return []
    if isinstance(x, (list, tuple)):
        out = []
        for s in x:
            out += solids(s)
        return out
    return list(x.solids())


def one(x, label=""):
    """The largest solid of a boolean result; complains about anything dropped."""
    ss = sorted(solids(x), key=lambda s: -s.volume)
    if not ss:
        raise RuntimeError(f"cooling: {label}: boolean returned nothing")
    junk = [round(s.volume, 1) for s in ss[1:] if s.volume > 2.0]
    if junk:
        print(f"  cooling: {label}: dropped {len(junk)} loose solids {junk[:8]}")
    return ss[0]


def union(shapes, label=""):
    shapes = list(shapes)
    if len(shapes) == 1:
        return one(shapes[0], label)
    return one(shapes[0].fuse(*shapes[1:]), label)


def cut(shape, tools, label=""):
    return one(shape.cut(*tools), label)


def group(shapes):
    return bd.Compound(children=list(shapes))


def mesh(shape, angular=0.3, linear=0.05, follow_surface=True):
    """Tessellate now. The exporter re-meshes anything recorded as coarser than
    0.05 mm, so the recorded deflection is tightened to keep this triangulation.
    follow_surface=False skips OpenCascade's extra refinement of free-form faces,
    which on long extruded splines multiplies triangles for no visible gain."""
    params = IMeshTools_Parameters()
    params.Deflection, params.Angle, params.InParallel = linear, angular, True
    params.ControlSurfaceDeflection = follow_surface
    if not follow_surface:             # doubly curved faces still need it
        fair = IMeshTools_Parameters()
        fair.Deflection, fair.Angle, fair.InParallel = linear * 1.6, angular * 1.2, True
        for face in shape.faces():
            if face.geom_type == bd.GeomType.BSPLINE:
                BRepMesh_IncrementalMesh(face.wrapped, fair)
    BRepMesh_IncrementalMesh(shape.wrapped, params)
    if linear <= 0.05:
        return shape
    for face in shape.faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face.wrapped, loc)
        if tri is None:
            continue
        tri.Deflection(0.001)
        tri.Parameters(Poly_TriangulationParameters(0.001, 0.001, 0.001))
        edges = TopExp_Explorer(face.wrapped, TopAbs_EDGE)
        while edges.More():
            edge = TopoDS.Edge(edges.Current())
            for e in (edge, TopoDS.Edge(edge.Reversed())):
                poly = BRep_Tool.PolygonOnTriangulation_s(e, tri, loc)
                if poly is not None:
                    _tolerate(edge, poly, tri, loc)
                    poly.Deflection(0.001)
            edges.Next()
    return shape


def _tolerate(edge, poly, tri, loc):
    """After booleans a few edges' mesh nodes sit a fraction of a millimetre off
    the exact curve; record that as the edge's tolerance so the solid stays valid."""
    if not poly.HasParameters() or BRep_Tool.Degenerated_s(edge):
        return
    curve = BRep_Tool.Curve_s(edge, 0.0, 1.0)
    if curve is None:
        return
    move = loc.Transformation()
    off = max(curve.Value(poly.Parameter(i)).Distance(tri.Node(poly.Node(i)).Transformed(move))
              for i in range(1, poly.NbNodes() + 1))
    if off > BRep_Tool.Tolerance_s(edge):
        builder = BRep_Builder()
        builder.UpdateEdge(edge, off + 0.003)
        vertices = TopExp_Explorer(edge, TopAbs_VERTEX)
        while vertices.More():
            builder.UpdateVertex(TopoDS.Vertex(vertices.Current()), off + 0.006)
            vertices.Next()


def loft(wires, ruled=False):
    """Loft sections exactly as parametrised (no compatibility pass)."""
    builder = BRepOffsetAPI_ThruSections(True, ruled)
    builder.CheckCompatibility(False)
    for w in wires:
        builder.AddWire(w.wrapped)
    builder.Build()
    out = bd.Solid(builder.Shape())
    return out if out.volume > 0 else bd.Solid(out.wrapped.Reversed())


def polar(r, deg, z=0.0):
    """Point at radius r and angle deg about the fan axis."""
    a = math.radians(deg)
    return (AXIS_X + r * math.cos(a), AXIS_Y + r * math.sin(a), z)


def turn(shape, deg):
    """Copy rotated about the fan axis."""
    return shape.moved(turned(deg))


def turned(deg, z=0.0):
    return (bd.Location((AXIS_X, AXIS_Y, z)) * bd.Location((0, 0, 0), (0, 0, deg))
            * bd.Location((-AXIS_X, -AXIS_Y, 0)))


def rev(profile):
    """Solid of revolution about the fan axis from (z, r) points."""
    return revolve_profile(profile, (AXIS_X, AXIS_Y, 0.0), (0, 0, 1))


def ring(z0, z1, r_out, r_in):
    return rev([(z0, r_in), (z0, r_out), (z1, r_out), (z1, r_in)])


def zcyl(x, y, z0, z1, r, r1=None):
    return cyl((x, y, z0), (x, y, z1), r, r1)


def ycyl(x, z, y0, y1, r, r1=None):
    return cyl((x, y0, z), (x, y1, z), r, r1)


def prism(points, z0, z1):
    """Closed (x, y) polygon extruded along Z."""
    wire = bd.Wire.make_polygon([V(x, y, z0) for x, y in points], close=True)
    return bd.Solid.extrude(bd.Face(wire), V(0, 0, z1 - z0))


def slab(points, y0, y1):
    """Closed (x, z) polygon extruded along Y."""
    wire = bd.Wire.make_polygon([V(x, y0, z) for x, z in points], close=True)
    return bd.Solid.extrude(bd.Face(wire), V(0, y1 - y0, 0))


def bent_path(pts, radius):
    """Polyline whose corners are rounded with circular bends."""
    pts = [V(*p) for p in pts]
    edges, cur = [], pts[0]
    for i in range(1, len(pts) - 1):
        p = pts[i]
        d1, d2 = (p - pts[i - 1]).normalized(), (pts[i + 1] - p).normalized()
        theta = math.acos(max(-1.0, min(1.0, d1.dot(d2))))
        if theta < 1e-3:
            continue
        want = radius[i - 1] if isinstance(radius, (list, tuple)) else radius
        room_in = (p - cur).length
        room_out = (pts[i + 1] - p).length * (1.0 if i + 2 == len(pts) else 0.52)
        t = min(want * math.tan(theta / 2), room_in - 0.02, room_out - 0.02)
        r = t / math.tan(theta / 2)
        a, b = p - d1 * t, p + d2 * t
        mid = p + (d2 - d1).normalized() * (r / math.cos(theta / 2) - r)
        if (a - cur).length > 0.03:
            edges.append(bd.Edge.make_line(cur, a))
        else:
            a = cur
        edges.append(bd.Edge.make_three_point_arc(a, mid, b))
        cur = b
    edges.append(bd.Edge.make_line(cur, pts[-1]))
    return edges


def hex_nut(p, d, af, h, bore, chamfer=True):
    """Hex nut from point p along unit direction d."""
    q = tuple(a + b * h for a, b in zip(p, d))
    nut = hex_prism(p, q, af)
    if chamfer:
        r = af / math.sqrt(3)
        cone = revolve_profile([(0, 0), (0, af / 2 + 0.2), (r - af / 2, r + 0.2), (h - (r - af / 2), r + 0.2),
                                (h, af / 2 + 0.2), (h, 0)], p, d)
        nut = one(nut & cone, "nut chamfer")
    if bore:
        nut = one(nut - cyl(tuple(a - b for a, b in zip(p, d)), tuple(a + b for a, b in zip(q, d)), bore), "nut bore")
    return nut


# ======================================================================== fan
BLADE_Z = 247.6          # mid-chord plane of the blades
# radius, chord, angle from the plane of rotation, max thickness, camber / chord
BLADE_SECTIONS = [
    (62.0, 38.0, 49.0, 4.6, 0.085),
    (76.0, 43.0, 43.0, 3.9, 0.085),
    (92.0, 49.0, 38.0, 3.2, 0.078),
    (108.0, 55.0, 33.5, 2.8, 0.070),
    (126.0, 60.0, 30.0, 2.4, 0.062),
]


def blade_wire(r, chord, beta, thick, camber):
    """Cambered aerofoil in the plane x = r (u tangential, w axial).

    The fan turns towards -u and moves air towards -w, so the leading edge sits
    at -u, upstream (+w), and the camber bulges upstream."""
    b = math.radians(beta)
    cb, sb = math.cos(b), math.sin(b)
    le = (-chord / 2 * cb, chord / 2 * sb)
    d = (cb, -sb)
    n = (sb, cb)

    def point(s, side):
        yt = 5 * thick * (0.2969 * math.sqrt(s) - 0.1260 * s - 0.3516 * s * s + 0.2843 * s ** 3 - 0.1015 * s ** 4)
        yt += 0.45 * s * s                       # blunt cast trailing edge
        yc = camber * chord * 4 * s * (1 - s)
        h = yc + side * yt
        u = le[0] + d[0] * s * chord + n[0] * h
        w = le[1] + d[1] * s * chord + n[1] * h
        return V(r, AXIS_Y + u, BLADE_Z + w)

    ss = [0.5 * (1 - math.cos(math.pi * i / 14)) for i in range(15)]
    pts = [point(s, 1) for s in reversed(ss)] + [point(s, -1) for s in ss[1:]]
    spline = bd.Edge.make_spline(pts)
    return bd.Wire([spline, bd.Edge.make_line(pts[-1], pts[0])])


def fan():
    blade = loft([blade_wire(*s) for s in BLADE_SECTIONS], ruled=False)
    blade = one(blade & ring(220.0, 280.0, L.FAN_R, 60.0), "blade trim")
    # hub: a deep rim over the alternator nose, a recessed web with a ring of
    # holes, and the inner half of the belt pulley on the centre boss
    z_flank = BELT_Z - GROOVE_HALF
    z_root = z_flank + (FAN_PULLEY_R - FAN_PULLEY_BOTTOM) * GROOVE_TAN
    hub = rev([
        (240.0, 8.7), (240.0, 20.0), (248.0, 23.0), (249.6, 56.0), (237.0, 58.6), (233.2, 60.4),
        (233.2, 66.4), (235.0, 68.2), (259.4, 68.2), (261.8, 66.0), (261.8, 60.0), (260.2, 58.4),
        (255.4, 56.4), (255.4, 45.0), (261.0, 41.6), (265.6, 37.4), (268.2, 38.6), (z_flank, FAN_PULLEY_R),
        (z_root, FAN_PULLEY_BOTTOM), (275.0, FAN_PULLEY_BOTTOM - 1.4), (275.0, 15.0), (274.2, 14.0),
        (274.2, 8.7)])
    holes = []
    for k in range(L.FAN_BLADES):
        a = 360.0 / L.FAN_BLADES * (k + 0.5) + 8.0
        x, y, _ = polar(50.4, a)
        holes.append(zcyl(x, y, 240.0, 270.0, 4.6))
        holes.append(zcyl(x, y, 253.6, 256.0, 4.6, 6.4))      # countersunk mouth
    # D-shaped bore so the fan is located on the shaft
    bore = one(ring(225.0, 300.0, 8.7, 0.0) & box(AXIS_X - 12, AXIS_X + 12, AXIS_Y - 12, AXIS_Y + 6.6, 220, 305),
               "fan bore")
    recess = ring(238.0, 241.5, 13.0, 0.0)                    # spacer seat
    hub = cut(hub, holes + [bore, recess], "fan hub")
    body = union([hub] + [turn(blade, 360.0 / L.FAN_BLADES * k + 4.0) for k in range(L.FAN_BLADES)], "fan")
    return [Body(mesh(body, 0.3, 0.09, follow_surface=False), "al_cast")]


# ============================================================ pulley hardware
def shim_stack(z0, count, t=0.55, gap=0.08, r_out=23.0):
    out = []
    z = z0
    for k in range(count):
        washer = ring(z, z + t, r_out - 0.35 * (k % 2), 9.0)
        washer = washer - box(AXIS_X - 3, AXIS_X + 3, AXIS_Y + 6.4, AXIS_Y + 12, z - 1, z + t + 1)
        out.append(one(washer, "shim"))
        z += t + gap
    return group(out)


def pulley_half():
    """Outer half of the fan pulley: it closes the V-groove."""
    z_flank = BELT_Z + GROOVE_HALF
    z_root = z_flank - (FAN_PULLEY_R - FAN_PULLEY_BOTTOM) * GROOVE_TAN
    body = rev([
        (276.35, 8.8), (276.35, FAN_PULLEY_BOTTOM - 1.4), (z_root, FAN_PULLEY_BOTTOM), (z_flank, FAN_PULLEY_R),
        (z_flank + 1.4, FAN_PULLEY_R + 0.4), (z_flank + 2.6, FAN_PULLEY_R - 1.0), (z_flank + 2.6, 35.4),
        (z_flank + 0.9, 33.6), (281.4, 23.8), (283.8, 22.0), (285.0, 20.4), (285.0, 8.8)])
    holes = []
    for k in range(8):
        x, y, _ = polar(28.6, 45.0 * k + 22.5)
        holes.append(zcyl(x, y, 270.0, 292.0, 3.7))
    bore_flat = box(AXIS_X - 9, AXIS_X + 9, AXIS_Y + 6.6, AXIS_Y + 8.8, 276.35, 285.0)
    body = union([body, one(bore_flat & ring(276.35, 285.0, 9.0, 0.0), "flat")], "pulley half")
    body = cut(body, holes, "pulley half")
    return [Body(mesh(body, 0.17), "steel_zinc")]


def pulley_washer():
    body = rev([(286.95, 8.8), (286.95, 19.6), (287.9, 20.4), (289.0, 19.6), (289.4, 15.6), (290.6, 13.6),
                (290.6, 8.8)])
    return [Body(mesh(body, 0.2), "steel_zinc")]


def pulley_nut():
    nut = hex_nut((AXIS_X, AXIS_Y, 290.7), (0, 0, 1), 24.0, 9.0, 8.1)
    collar = ring(299.5, 301.0, 10.6, 8.1)              # self-locking insert
    nut = union([nut, collar], "fan nut")
    return [Body(mesh(turn(nut, 8.0), 0.25), "steel_zinc")]


# ====================================================================== belt
BELT_H = 8.6
BELT_TOP_GAP = 1.0                      # belt top below the rim of each pulley


def belt():
    def half_width(depth):              # groove half width this far below the rim
        return GROOVE_HALF - depth * GROOVE_TAN - 0.16

    wt = half_width(BELT_TOP_GAP)
    wb = half_width(BELT_TOP_GAP + BELT_H)
    r1 = GROOVE["outer_r"] - BELT_TOP_GAP - BELT_H / 2
    r2 = FAN_PULLEY_R - BELT_TOP_GAP - BELT_H / 2
    c1 = V(0, 0, 0)
    c2 = V(AXIS_X, AXIS_Y, 0)
    dist = (c2 - c1).length
    u = (c2 - c1) / dist
    p = V(-u.Y, u.X, 0)
    cos_a = (r1 - r2) / dist
    sin_a = math.sqrt(1 - cos_a * cos_a)
    normals = [u * cos_a - p * sin_a, u * cos_a + p * sin_a]     # right-hand run, left-hand run

    def section(centre, radius, nrm):
        """Trapezoid at a tangent point, in the plane across the belt."""
        base = centre + nrm * radius
        pts = [base + nrm * (BELT_H / 2) + V(0, 0, BELT_Z - wt),
               base + nrm * (BELT_H / 2 + 0.55) + V(0, 0, BELT_Z - wt * 0.6),
               base + nrm * (BELT_H / 2 + 0.55) + V(0, 0, BELT_Z + wt * 0.6),
               base + nrm * (BELT_H / 2) + V(0, 0, BELT_Z + wt),
               base - nrm * (BELT_H / 2) + V(0, 0, BELT_Z + wb),
               base - nrm * (BELT_H / 2) + V(0, 0, BELT_Z - wb)]
        return bd.Face(bd.Wire.make_polygon(pts, close=True))

    parts = []
    for nrm in normals:
        face = section(c1, r1, nrm)
        parts.append(bd.Solid.extrude(face, (c2 + nrm * r2) - (c1 + nrm * r1)))
    wrap = math.degrees(math.acos(cos_a))                 # half angle between the two normals
    # crank pulley: from the left normal round the bottom to the right normal
    face = section(c1, r1, normals[1])
    parts.append(bd.Solid.revolve(face, 360.0 - 2 * wrap, bd.Axis(c1, V(0, 0, 1))))
    face = section(c2, r2, normals[0])
    parts.append(bd.Solid.revolve(face, 2 * wrap, bd.Axis(c2, V(0, 0, 1))))
    body = union(parts, "belt")
    return [Body(mesh(body, 0.12), "rubber")]


# ================================================================ alternator
ALT_STUD_R = 68.0
ALT_STUD_DEG = [20.0 + 60.0 * i for i in range(6)]


def _slots(r0, r1, z0, z1, width, count, offset=0.0):
    out = []
    for k in range(count):
        b = box(AXIS_X + r0, AXIS_X + r1, AXIS_Y - width / 2, AXIS_Y + width / 2, z0, z1)
        edges = [e for e in b.edges() if abs((e.vertices()[0].center() - e.vertices()[1].center()).Z) > 0.1]
        b = safe_fillet(b, edges, width * 0.42)
        out.append(turn(b, 360.0 / count * k + offset))
    return out


def alternator():
    # --- drive-end shield (towards the fan)
    front = rev([
        (188.0, 55.6), (188.0, 59.8), (190.0, 60.6), (222.0, 60.6), (227.0, 58.2), (230.4, 53.0),
        (232.0, 46.0), (232.0, 26.0), (233.0, 21.6), (237.6, 20.6), (238.4, 19.0), (238.4, 12.75),
        (229.0, 12.75), (229.0, 24.0), (226.0, 46.0), (221.0, 54.6), (214.0, 55.6)])
    flange = ring(212.0, 217.0, 63.0, 57.0)
    ears = []
    for a in ALT_STUD_DEG:
        x, y, _ = polar(ALT_STUD_R, a)
        arm = box(AXIS_X + 57.0, AXIS_X + ALT_STUD_R, AXIS_Y - 5.6, AXIS_Y + 5.6, 212.0, 217.0)
        ears += [turn(arm, a), zcyl(x, y, 212.0, 217.0, 5.6)]
    ribs = []
    for k in range(30):
        a = 12.0 * k + 6.0
        r = box(AXIS_X + 59.5, AXIS_X + 62.4, AXIS_Y - 0.9, AXIS_Y + 0.9, 191.0, 208.5)
        ribs.append(turn(safe_chamfer(r, [e for e in r.edges() if e.center().X > AXIS_X + 62.0
                                          and abs(e.center().Y - AXIS_Y) < 0.01], 1.8), a))
    lugs = []
    for k in range(4):
        x, y, _ = polar(57.0, 50.0 + 90.0 * k)
        lugs.append(zcyl(x, y, 188.0, 212.0, 4.6))
    bearing_screws = []
    for k in range(3):
        x, y, _ = polar(15.8, 90.0 + 120.0 * k)
        bearing_screws.append(zcyl(x, y, 236.0, 239.8, 2.6))
    front = union([front, flange] + ears + ribs + lugs, "alternator front shield")
    windows = _slots(27.0, 49.0, 222.0, 245.0, 8.4, 11, 4.0)
    side = []
    for k in range(10):
        b = box(AXIS_X + 40.0, AXIS_X + 70.0, AXIS_Y - 6.0, AXIS_Y + 6.0, 218.6, 225.4)
        side.append(turn(b, 36.0 * k + 2.0))
    holes = []
    for a in ALT_STUD_DEG:
        x, y, _ = polar(ALT_STUD_R, a)
        holes.append(zcyl(x, y, 205.0, 222.0, 3.0))
    front = cut(front, windows + side + holes, "alternator front shield")

    # --- slip-ring shield with its ring of cooling fins
    rear = rev([
        (160.0, 54.0), (160.0, 59.8), (157.0, 59.8), (154.5, 55.6), (130.0, 55.6), (125.0, 53.0),
        (121.8, 47.0), (121.8, 24.0), (118.0, 22.0), (118.0, 12.0), (126.0, 12.0), (126.0, 45.0),
        (130.0, 51.0), (152.0, 51.6), (155.0, 54.0)])
    fins = []
    for k in range(36):
        f = box(AXIS_X + 54.0, AXIS_X + 61.6, AXIS_Y - 0.85, AXIS_Y + 0.85, 125.5, 155.5)
        f = safe_fillet(f, [e for e in f.edges() if e.center().X > AXIS_X + 61.0
                            and abs(e.center().Z - 125.5) < 0.01 and abs(e.center().Y - AXIS_Y) < 0.01], 5.0)
        fins.append(turn(f, 10.0 * k))
    lugs = []
    for k in range(4):
        x, y, _ = polar(57.0, 50.0 + 90.0 * k)
        lugs.append(zcyl(x, y, 124.0, 159.4, 4.8))
    rear = union([rear] + lugs, "alternator rear lugs")
    rear = union([rear] + fins, "alternator rear shield")
    windows = _slots(28.0, 47.0, 112.0, 130.0, 7.6, 10, 18.0)
    side = []
    for k in range(9):
        b = box(AXIS_X + 40.0, AXIS_X + 70.0, AXIS_Y - 6.4, AXIS_Y + 6.4, 148.0, 154.0)
        side.append(turn(b, 40.0 * k + 25.0))
    rear = cut(rear, windows + side, "alternator rear shield")

    # --- stator core: a stack of laminations
    prof = [(160.0, 42.0), (160.0, 61.4)]
    z = 160.0
    while z < 187.5:
        prof += [(z + 1.9, 61.4), (z + 2.15, 60.5), (z + 2.55, 60.5), (z + 2.8, 61.4)]
        z += 2.8
    prof += [(188.0, 61.4), (188.0, 42.0)]
    stator = rev(prof)
    notches = []
    for k in range(4):
        x, y, _ = polar(61.6, 50.0 + 90.0 * k)
        notches.append(zcyl(x, y, 150.0, 195.0, 4.9))
    stator = cut(stator, notches, "stator")

    # --- end turns of the stator winding, visible through the vents
    coils = []
    for z0, z1 in ((150.5, 159.9), (188.1, 199.0)):
        zm = (z0 + z1) / 2
        torus = rev([(z0, 44.0), (z0 + 2.2, 42.2), (zm, 41.8), (z1 - 2.2, 42.4), (z1, 45.0), (z1, 49.0),
                     (z1 - 2.4, 51.0), (z0 + 2.4, 51.0), (z0, 49.0)])
        gaps = []
        for k in range(36):
            b = box(AXIS_X + 38.0, AXIS_X + 56.0, AXIS_Y - 0.7, AXIS_Y + 0.7, z0 - 1, z1 + 1)
            gaps.append(turn(b, 10.0 * k))
        coils += solids(torus.cut(*gaps))
    coils = group(coils)

    # --- long through-screws holding the two shields together
    screws = []
    for k in range(4):
        x, y, _ = polar(57.0, 50.0 + 90.0 * k)
        screws.append(hex_nut((x, y, 120.4), (0, 0, 1), 7.0, 3.7, 0))
        screws.append(zcyl(x, y, 119.0, 120.5, 2.2))
    for k in range(3):
        x, y, _ = polar(15.8, 90.0 + 120.0 * k)
        screws.append(zcyl(x, y, 238.3, 239.6, 2.7))
    studs = []
    for a in ALT_STUD_DEG:
        x, y, _ = polar(ALT_STUD_R, a)
        studs.append(zcyl(x, y, 188.7, 217.0, 2.95))
        studs.append(zcyl(x, y, 217.0, 219.4, 4.8))

    # --- brush cover and terminals at the back
    cap = rev([(106.4, 0.0), (106.4, 27.0), (107.6, 31.5), (110.6, 34.0), (118.0, 35.0), (122.0, 36.5),
               (122.0, 0.0)])
    cap = one(cap & box(AXIS_X - 40, AXIS_X + 40, AXIS_Y - 40, AXIS_Y + 21, 100, 130), "brush cover")
    cap = safe_fillet(cap, [e for e in cap.edges() if abs(e.center().Y - (AXIS_Y + 21)) < 0.01], 2.0)
    ribs = [box(AXIS_X + x - 1.0, AXIS_X + x + 1.0, AXIS_Y - 24, AXIS_Y + 14, 105.6, 107.0)
            for x in (-12, -4, 4, 12)]
    cap = union([cap] + ribs, "brush cover")
    cap = cut(cap, [zcyl(AXIS_X, AXIS_Y, 111.0, 130.0, 11.6)], "slip-ring chamber")
    insulators, terminals = [], []
    for a, r_ins, r_nut in ((62.0, 8.0, 10.0), (112.0, 6.0, 8.0)):
        x, y, _ = polar(40.0, a)
        insulators.append(zcyl(x, y, 116.0, 123.0, r_ins))
        terminals.append(zcyl(x, y, 106.4, 116.2, r_nut * 0.26))
        terminals.append(zcyl(x, y, 114.4, 116.0, r_nut * 0.72))
        terminals.append(hex_nut((x, y, 110.2), (0, 0, 1), r_nut, 4.2, 0))
    shields = group([front, rear])
    return [
        Body(mesh(shields, 0.3, 0.07), "al_cast"),
        Body(mesh(stator, 0.2, 0.08), "steel_forged"),
        Body(mesh(coils, 0.4, 0.12), "copper"),
        Body(mesh(group(screws + studs), 0.45, 0.08), "steel_zinc"),
        Body(mesh(group([cap] + insulators), 0.3, 0.07), "plastic_black"),
        Body(mesh(group(terminals), 0.45, 0.08), "brass"),
    ]


def alternator_rotor():
    shaft = rev([
        (112.0, 0.0), (112.0, 6.0), (126.0, 6.0), (126.0, 8.5), (155.0, 8.5), (155.0, 11.0), (232.2, 11.0),
        (232.2, 12.6), (240.0, 12.6), (240.0, 8.45), (291.0, 8.45), (291.6, 7.9), (302.0, 7.9),
        (303.4, 6.4), (303.4, 0.0)])
    flat = box(AXIS_X - 10, AXIS_X + 10, AXIS_Y + 6.45, AXIS_Y + 12, 240.0, 305.0)
    shaft = cut(shaft, [flat], "alternator shaft")
    threads = [ring(z, z + 0.45, 8.05, 7.1) for z in [292.4 + 1.25 * i for i in range(7)]]
    shaft = cut(shaft, threads, "shaft thread")
    # claw-pole core
    core = rev([(161.0, 10.0), (161.0, 39.0), (163.0, 40.8), (185.0, 40.8), (187.0, 39.0), (187.0, 10.0)])
    gaps = []
    for k in range(12):
        tilt = 13.0 if k % 2 == 0 else -13.0
        b = box(AXIS_X + 27.0, AXIS_X + 46.0, AXIS_Y - 3.6, AXIS_Y + 3.6, 155.0, 193.0)
        b = b.rotate(bd.Axis((AXIS_X, AXIS_Y, 174.0), (1, 0, 0)), tilt)
        gaps.append(turn(b, 30.0 * k))
    core = cut(core, gaps, "claw poles")
    winding = ring(165.0, 183.0, 33.0, 24.0)
    core = cut(core, [ring(164.9, 183.1, 33.2, 23.8)], "claw pole bobbin")
    slip = group([ring(112.6, 115.2, 11.0, 5.9), ring(116.4, 119.0, 11.0, 5.9)])
    return [
        Body(mesh(shaft, 0.25), "steel_polished"),
        Body(mesh(core, 0.25, 0.07), "steel_dark"),
        Body(mesh(group([winding, slip]), 0.3), "copper"),
    ]


def alternator_nut():
    """Curved washer and nut on one mounting stud (built at the first stud)."""
    x, y, _ = polar(ALT_STUD_R, ALT_STUD_DEG[0])
    washer = rev_at((x, y, 196.0), [(0.0, 3.1), (0.0, 6.6), (-0.9, 6.9), (-1.5, 6.4), (-1.0, 3.1)])
    nut = hex_nut((x, y, 194.5), (0, 0, -1), 10.0, 5.0, 2.95)
    return [Body(mesh(group([washer, nut]), 0.35, 0.06), "steel_zinc")]


def rev_at(origin, profile):
    return revolve_profile(profile, origin, (0, 0, 1))


# ================================================================ fan housing
CARRIER_Z = (196.0, 212.0)


def vane(k):
    """One stationary guide vane, taking the swirl out of the fan's air."""
    def section(r, lean):
        a = []
        b = []
        for i in range(9):
            t = i / 8.0
            w = 196.8 + 31.0 * t
            u = 9.5 * t * t
            half = 1.7 * (1 - 0.55 * t * t)
            a.append(V(r, AXIS_Y + u + half, w))
            b.append(V(r, AXIS_Y + u - half, w))
        e1 = bd.Edge.make_spline(a)
        e2 = bd.Edge.make_spline(b)
        w = bd.Wire([e1, bd.Edge.make_line(a[-1], b[-1]), e2, bd.Edge.make_line(b[0], a[0])])
        return turn(w, lean)

    v = loft([section(74.0, 0.0), section(98.0, 7.0), section(122.4, 15.0)], ruled=False)
    return turn(v, 360.0 / 9 * k + 12.0)


def dist_envelope(spread):
    """The distributor and its drive boss, grown by `spread` mm."""
    o, d = V(*L.DIST_ORIGIN), V(*L.DIST_DIR)

    def seg(s0, s1, r):
        return cyl(tuple(o + d * s0), tuple(o + d * s1), r)

    return [seg(20.0, 98.0, 24.0 + spread), seg(95.0 - spread, 150.0 + spread, 14.0 + spread),
            seg(150.0 - spread, 200.0 + spread, 32.0 + spread), seg(200.0 - spread, 245.0 + spread, 44.0 + spread)]


def fan_housing():
    shell = rev([
        (188.4, 121.6), (188.4, 132.4), (189.8, 134.0), (192.6, 134.0), (194.2, 132.4), (195.0, 126.0),
        (197.0, 123.9), (208.2, 123.9), (208.7, 125.5), (210.2, 125.5), (210.3, 123.9), (228.2, 123.9),
        (228.3, 125.5), (230.4, 125.5), (231.0, 126.6), (233.0, 127.8), (249.0, 127.8), (252.4, 131.0),
        (255.2, 136.2), (258.4, 138.0), (261.0, 136.8), (262.0, 134.4), (262.0, 131.4), (260.4, 130.0),
        (255.0, 126.0), (248.0, 124.2), (233.5, 124.2), (231.0, 121.6)])
    carrier = rev([(CARRIER_Z[0], 63.6), (CARRIER_Z[0], 74.6), (197.6, 76.4), (210.4, 76.4),
                   (CARRIER_Z[1], 74.6), (CARRIER_Z[1], 63.6)])
    parts = [shell, carrier] + [vane(k) for k in range(9)]
    # bosses round the carrier for the alternator studs
    for a in ALT_STUD_DEG:
        x, y, _ = polar(ALT_STUD_R, a)
        parts.append(zcyl(x, y, CARRIER_Z[0], CARRIER_Z[1], 8.4))
    # stiffening flange on the inner ring
    parts.append(ring(206.0, 212.0, 78.6, 75.0))
    # coil pad
    z0, z1 = COIL_Z
    pad = box(AXIS_X + 121.9, AXIS_X + COIL_FACE_R, AXIS_Y - 22.0, AXIS_Y + 22.0, z0, z1)
    pad = safe_fillet(pad, [e for e in pad.edges() if e.center().X > AXIS_X + COIL_FACE_R - 0.1
                            and abs(e.center().Y - AXIS_Y) > 21.0], 4.0)
    parts.append(turn(pad, COIL_ANGLE))
    # cast ribs on the blade ring
    for k in range(18):
        a = 20.0 * k + 3.0
        if 225.0 < a % 360 < 310.0:
            continue
        rib = box(AXIS_X + 126.5, AXIS_X + 130.4, AXIS_Y - 1.4, AXIS_Y + 1.4, 231.6, 253.0)
        parts.append(turn(rib, a))
    # saddle that rests on top of the crankcase
    saddle = box(AXIS_X - 5.0, AXIS_X + 23.0, 55.6, 73.6, 192.2, 201.0)
    saddle = safe_fillet(saddle, [e for e in saddle.edges() if abs(e.center().Y - 55.6) > 0.1
                                  and abs(e.center().X - AXIS_X + 5.0) < 0.1], 3.0)
    parts.append(one(saddle - ring(180.0, 240.0, 121.6, 0.0), "saddle"))
    # timing notch: the marks on the crank pulley are read against this
    stem = box(AXIS_X - 3.4, AXIS_X + 3.4, 61.0, 69.6, 258.2, 262.0)
    nose = prism([(AXIS_X - 3.4, 69.6), (AXIS_X - 3.4, 68.6), (AXIS_X, 66.2), (AXIS_X + 3.4, 68.6),
                  (AXIS_X + 3.4, 69.6)], 261.5, 268.0)
    parts.append(stem.fuse(nose))
    body = union(parts, "fan housing")

    tools = []
    for a in ALT_STUD_DEG:
        x, y, _ = polar(ALT_STUD_R, a)
        tools.append(zcyl(x, y, 180.0, 240.0, 3.15))
    for off in (-14.0, 14.0):
        h = cyl((AXIS_X + COIL_FACE_R - 12.0, AXIS_Y + off, (z0 + z1) / 2),
                (AXIS_X + COIL_FACE_R + 1.0, AXIS_Y + off, (z0 + z1) / 2), 3.0)
        tools.append(turn(h, COIL_ANGLE))
    tools += dist_envelope(3.2)
    tools.append(ring(180.0, CARRIER_Z[1] + 0.1, 62.9, 0.0))      # seat of the alternator body
    body = cut(body, tools, "fan housing")
    return [Body(mesh(body, 0.2, 0.09, follow_surface=False), "mg_cover")]


# ====================================================================== strap
STRAP_Z = (210.6, 227.9)
STRAP_R = (124.05, 125.45)
STRAP_GAP_DEG = 330.0


def strap():
    z0, z1 = STRAP_Z
    band = ring(z0, z1, STRAP_R[1], STRAP_R[0])
    gap = prism([(AXIS_X, AXIS_Y), polar(160, STRAP_GAP_DEG - 4.6)[:2], polar(160, STRAP_GAP_DEG + 4.6)[:2]],
                z0 - 1, z1 + 1)
    band = cut(band, [gap], "strap band")
    parts = [band]
    zm = (z0 + z1) / 2
    for side in (-1.0, 1.0):
        a = STRAP_GAP_DEG + side * 4.6
        # ear bent outwards at each end of the band
        y0, y1 = sorted((0.0, side * 3.0))
        ear = box(AXIS_X + STRAP_R[0], AXIS_X + 141.0, AXIS_Y + y0, AXIS_Y + y1, z0, z1)
        ear = safe_fillet(ear, [e for e in ear.edges() if e.center().X > AXIS_X + 140.9
                                and abs(e.center().Z - zm) > 5], 6.0)
        hole = cyl((AXIS_X + 133.6, AXIS_Y - 10, zm), (AXIS_X + 133.6, AXIS_Y + 10, zm), 4.2)
        parts.append(turn(one(ear - hole, "strap ear"), a))
    body = union(parts, "strap")
    # welded nut behind the far ear
    nut = hex_nut((AXIS_X + 133.6, AXIS_Y - 3.0, zm), (0, -1, 0), 12.0, 6.0, 4.55)
    return [Body(mesh(body, 0.12), "paint_black"), Body(mesh(turn(nut, STRAP_GAP_DEG - 4.6), 0.35), "steel_zinc")]


def strap_bolt():
    """Socket-head screw drawing the two ears of the strap together."""
    zm = (STRAP_Z[0] + STRAP_Z[1]) / 2
    x = AXIS_X + 133.6
    a_hi = math.radians(4.6)
    # outer faces of the ears, measured along the tangent at the middle of the gap
    half = 133.6 * math.sin(a_hi) + 3.0 / math.cos(a_hi) + 0.65
    head = revolve_profile([(0, 0), (0, 6.4), (7.2, 6.4), (8.0, 5.6), (8.0, 0)], (x, AXIS_Y + half + 1.2, zm), (0, 1, 0))
    head = cut(head, [hex_prism((x, AXIS_Y + half + 4.2, zm), (x, AXIS_Y + half + 12.0, zm), 6.0)], "socket")
    washer = revolve_profile([(0, 4.1), (0, 7.2), (1.2, 7.2), (1.2, 4.1)], (x, AXIS_Y + half, zm), (0, 1, 0))
    shank = revolve_profile([(0, 0), (0, 3.0), (0.8, 3.7), (half * 2 + 9.0, 3.7), (half * 2 + 9.0, 0)],
                            (x, AXIS_Y - half - 7.8, zm), (0, 1, 0))
    body = union([head, shank, washer], "strap bolt")
    return [Body(mesh(turn(body, STRAP_GAP_DEG), 0.3), "steel_dark")]


# ================================================================= air shroud
# top surface of the shroud, right half: (x, y)
ROOF = [(0.0, 193.4), (30.0, 193.4), (62.0, 193.0), (100.0, 190.6), (132.0, 181.0), (160.0, 161.0),
        (183.0, 134.0), (199.0, 117.0), (214.0, 108.4)]
ROOF_IN = [(0.0, 190.4), (30.0, 190.4), (62.0, 190.0), (99.4, 187.6), (130.2, 178.4), (157.2, 158.8),
           (180.0, 132.2), (197.2, 114.4), (213.6, 105.4)]
WING_Y = (105.3, 108.4)
ROOF_Z = (-196.0, 188.0)
WING_X = 262.0
SHROUD_FLOOR = 86.0
WING_LEFT_Z1 = 150.0
WING_RIGHT_Z0 = -152.0
RUNNER_X = 232.0
RUNNER_HOLE_R = 24.6
RUNNER_Z = {n: L.to_engine(n, (232.0, 0.0, -9.0))[2] for n in L.CYLINDERS}
BREATHER = (-50.0, 50.0, -38.0, 58.0)           # x0, x1, z0, z1
COOLER = (48.0, 167.0, -240.0, -149.8)
SLEEVE_R = (66.4, 69.4)
# Fan end: the roof swells into a bell that takes the whole back of the fan
# housing. Stations: (z, height of its flattened top, half width).
BELL_BASE = 170.0
BELL_FULL = 329.0
BELL = [(108.0, 0.0, 138.0), (116.0, 186.0, 112.0), (124.0, 205.0, 118.0), (134.0, 223.0, 124.0),
        (148.0, 241.0, 129.0), (162.0, 255.0, 133.0), (173.0, 267.0, 136.0), (179.0, 287.0, 137.2),
        (184.0, 322.0, 138.0), (188.0, 352.0, 138.0)]
SECTION_STEPS = 26
SPIGOT = {"R": ((188.0, 180.0, 170.0), (0.9, 0.436, 0.0)), "L": ((-188.0, 180.0, 145.0), (-0.9, 0.436, 0.0))}
SPIGOT_R = 30.0


def pchip(table, x):
    """Smooth, overshoot-free interpolation of (x, y) points; flat at both ends."""
    xs, ys = [a for a, _ in table], [b for _, b in table]
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    d = [(ys[i + 1] - ys[i]) / (xs[i + 1] - xs[i]) for i in range(len(xs) - 1)]
    m = [0.0] + [0.0 if d[i - 1] * d[i] <= 0 else 2 / (1 / d[i - 1] + 1 / d[i]) for i in range(1, len(d))] + [0.0]
    i = max(k for k in range(len(xs) - 1) if xs[k] <= x)
    h = xs[i + 1] - xs[i]
    t = (x - xs[i]) / h
    return ((2 * t ** 3 - 3 * t ** 2 + 1) * ys[i] + (t ** 3 - 2 * t ** 2 + t) * h * m[i]
            + (-2 * t ** 3 + 3 * t ** 2) * ys[i + 1] + (t ** 3 - t ** 2) * h * m[i + 1])


def roof_y(x):
    """Height of the shroud's top surface at x, away from the fan end."""
    return pchip(ROOF, abs(x))


def profile(station, inner, z):
    """Top edge of the shroud's cross-section at one station: the roof, with the
    fan bell rising out of it, sampled evenly by length so the loft stays fair."""
    _, top, width = station
    table = ROOF_IN if inner else ROOF
    if inner:
        top, width = max(0.0, top - 3.0), width - 3.2
    base = BELL_BASE - (3.0 if inner else 0.0)
    full = BELL_FULL - (3.0 if inner else 0.0)
    xe = table[-1][0]

    def height(x):
        y = pchip(table, x)
        if top <= 0:
            return y
        e = base + (full - base) * math.sqrt(max(0.0, 1 - (x / width) ** 2)) - 4.0 * max(0.0, x - width)
        b = -6.0 * math.log(math.exp(-e / 6.0) + math.exp(-top / 6.0))
        k = 4.5
        hi, lo = max(y, b), min(y, b)
        return hi + k * math.log(1 + math.exp((lo - hi) / k))

    # dense trace (finer where the bell wall drops), then equal steps along it
    xs = [xe * i / 1600 for i in range(1601)]
    trace = [(x, height(x)) for x in xs]
    run = [0.0]
    for (x0, y0), (x1, y1) in zip(trace, trace[1:]):
        run.append(run[-1] + math.hypot(x1 - x0, y1 - y0))
    pts, j = [], 0
    for i in range(SECTION_STEPS + 1):
        want = run[-1] * i / SECTION_STEPS
        while j < len(run) - 2 and run[j + 1] < want:
            j += 1
        t = (want - run[j]) / max(run[j + 1] - run[j], 1e-9)
        (x0, y0), (x1, y1) = trace[j], trace[j + 1]
        pts.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
    return [V(-x, y, z) for x, y in reversed(pts[1:])] + [V(x, y, z) for x, y in pts]


def section_spline(pts):
    """Spline through a section with parameters that match from one station to the
    next, so the lofted skin does not twist."""
    step = sum((b - a).length for a, b in zip(pts, pts[1:])) / (len(pts) - 1)
    return bd.Edge.make_spline(pts, parameters=[float(i) for i in range(len(pts))],
                               tangents=[(step, 0, 0), (step, 0, 0)], scale=False)


def section_wire(station, inner, z):
    pts = profile(station, inner, z)
    half_w = WING_X + 6.0 if inner else WING_X
    wing_y = WING_Y[0] if inner else WING_Y[1]
    floor = 30.0 if inner else 40.0
    top = section_spline(pts)
    a, b = pts[0], pts[-1]
    corners = [b, V(half_w, wing_y, z), V(half_w, floor, z), V(-half_w, floor, z), V(-half_w, wing_y, z), a]
    return bd.Wire([top] + [bd.Edge.make_line(p, q) for p, q in zip(corners, corners[1:])])


def roof_rib(z0, z1, dy0, dy1):
    """Strip following the shroud's roof, dy0..dy1 above its skin."""
    def edge(dy):
        pts = [p + V(0, dy, 0) for p in profile(BELL[0], False, z0)]
        return section_spline(pts), pts[0], pts[-1]

    (lo, a0, b0), (hi, a1, b1) = edge(dy0), edge(dy1)
    wire = bd.Wire([hi, bd.Edge.make_line(b1, b0), lo, bd.Edge.make_line(a0, a1)])
    return bd.Solid.extrude(bd.Face(wire), V(0, 0, z1 - z0))


def shroud_body(inner):
    """Solid bounded by the shroud's outer (or inner) skin."""
    z0, z1 = (ROOF_Z[0] + 3.0, ROOF_Z[1] + 4.0) if inner else ROOF_Z
    flat = bd.Solid.extrude(bd.Face(section_wire(BELL[0], inner, z0)), V(0, 0, BELL[0][0] - z0))
    parts = [flat, loft([section_wire(st, inner, st[0]) for st in BELL], ruled=False)]
    if inner:                                   # carry the cavity out through the mouth
        parts.append(bd.Solid.extrude(bd.Face(section_wire(BELL[-1], inner, BELL[-1][0])), V(0, 0, z1 - BELL[-1][0])))
    return union(parts, "shroud body")


def plug_axis_cut(n, r=17.0):
    """Clearance for the plug lead (and the plug on its way out) of cylinder n."""
    tip = S.PLUG_TIP
    d = S.PLUG_DIR
    a = L.to_engine(n, tuple(t + 88.0 * c for t, c in zip(tip, d)))
    b = L.to_engine(n, tuple(t + 175.0 * c for t, c in zip(tip, d)))
    return cyl(a, b, r)


def spigot_parts(side):
    mouth, d = SPIGOT[side]
    m, d = V(*mouth), V(*d).normalized()
    tube_ = revolve_profile([(-48.0, 27.8), (-48.0, SPIGOT_R), (-19.0, SPIGOT_R), (-18.6, SPIGOT_R + 2.2),
                             (-15.2, SPIGOT_R + 2.2), (-14.8, SPIGOT_R - 0.1), (-0.8, SPIGOT_R - 0.1),
                             (0.0, SPIGOT_R - 1.0), (0.0, 27.8)], tuple(m), tuple(d))
    bore = cyl(tuple(m - d * 62.0), tuple(m + d * 2.0), 27.75)
    return tube_, bore


def keep_out_boxes():
    """What the shroud must not reach into: cylinders, case top, other bank."""
    return [box(-300, 300, -50, SHROUD_FLOOR, -300, 300),
            box(-114, 114, SHROUD_FLOOR - 1, 113.5, -300, 300),
            box(-300, -205, 0, 300, WING_LEFT_Z1, 300),
            box(205, 300, 0, 300, -300, WING_RIGHT_Z0)]


def air_shroud():
    outer = shroud_body(False)
    inner = shroud_body(True)
    shell = cut(outer, [inner], "shroud shell")

    extras = []
    # cradle round the back of the alternator, closed behind it
    extras.append(ring(103.4, 188.0, SLEEVE_R[1], SLEEVE_R[0]) & outer)
    extras.append(ring(103.4, 105.4, SLEEVE_R[0] + 0.4, 0.0) & outer)
    # walls of the well the oil cooler stands in
    well = box(COOLER[0] - 3.0, COOLER[1] + 3.0, 60.0, 260.0, ROOF_Z[0], COOLER[3] + 3.0)
    extras.append((well - box(COOLER[0], COOLER[1], 0.0, 300.0, -260.0, COOLER[3])) & outer)
    # end wall at the pulley end, outboard of the bell
    for sx in (-1, 1):
        extras.append(box(*sorted((sx * 143.0, sx * 300.0)), 40.0, 200.0, ROOF_Z[1] - 3.0, ROOF_Z[1]) & outer)
    # raised rim round the breather opening
    x0, x1, z0, z1 = BREATHER
    rim = rounded_slab(x0 - 3.5, x1 + 3.5, z0 - 3.5, z1 + 3.5, 14.0, 182.0, 196.2)
    extras.append(rim - rounded_slab(x0, x1, z0, z1, 11.0, 150.0, 205.0) - inner)
    # moulded ribs across the top
    for z in (-143.0, -74.0, 84.0):
        extras.append(roof_rib(z - 3.4, z + 3.4, -0.9, 2.2))
    # stiffening beads along both outer edges and down the shoulders
    for sx in (-1, 1):
        a, b = (-193.0, 147.0) if sx < 0 else (-149.0, 185.0)
        extras.append(zcyl(sx * 259.4, WING_Y[1] - 0.8, a, b, 2.6))
        extras.append(zcyl(sx * 204.0, roof_y(204.0) - 0.9, a if sx < 0 else -149.0, b - 3, 3.0))
    # spigots for the heater ducts
    bores = []
    for side in ("L", "R"):
        tube_, bore = spigot_parts(side)
        extras.append(tube_ - inner)
        bores.append(bore)
        mouth, d = SPIGOT[side]
        m, d = V(*mouth), V(*d).normalized()
        flange = revolve_profile([(-34.0, 29.0), (-34.0, 37.0), (-29.0, 33.0), (-26.0, 29.9), (-26.0, 29.0)],
                                 tuple(m), tuple(d))
        extras.append(flange - inner)

    for i, extra in enumerate(extras):
        shell = fuse_each(shell, solids(extra), f"shroud feature {i}")

    tools = [ring(105.3, 240.0, SLEEVE_R[0], 0.0),
             box(COOLER[0], COOLER[1], 40.0, 320.0, COOLER[2], COOLER[3]),
             rounded_slab(x0, x1, z0, z1, 11.0, 150.0, 205.0)]
    tools += bores
    for n in L.CYLINDERS:
        x = RUNNER_X if L.CYLINDERS[n]["bank"] == "R" else -RUNNER_X
        tools.append(ycyl(x, RUNNER_Z[n], 60.0, 150.0, RUNNER_HOLE_R))
        tools.append(plug_axis_cut(n))
    for x, z in TIN_SCREWS_SHROUD:
        tools.append(ycyl(x, z, 90.0, 130.0, 3.3))
        tools.append(ycyl(x, z, WING_Y[1], 130.0, 7.0))           # flat seat for the screw
    tools += keep_out_boxes()
    tools += dist_envelope(3.6)[1:]          # room for the distributor
    tools += [box(254.8, 300.0, TIN_Y[0] - 0.1, TIN_Y[1] + 0.1, -300.0, 300.0),      # side tins slot under
              box(-300.0, -254.8, TIN_Y[0] - 0.1, TIN_Y[1] + 0.1, -300.0, 300.0)]    # the shroud's edges
    shell = cut_each(shell, tools, "shroud openings")

    # raised collars round the six runner holes, moulded onto the skin (kept as
    # solids of their own: they only overlap it)
    collars = []
    for n in L.CYLINDERS:
        x = RUNNER_X if L.CYLINDERS[n]["bank"] == "R" else -RUNNER_X
        c = revolve_profile([(0, RUNNER_HOLE_R), (0, 29.4), (1.6, 29.0), (3.4, 26.6), (3.4, RUNNER_HOLE_R)],
                            (x, WING_Y[1] - 0.45, RUNNER_Z[n]), (0, 1, 0))
        c = c - plug_axis_cut(n)
        for xs, zs in TIN_SCREWS_SHROUD:
            c = c - ycyl(xs, zs, 90.0, 130.0, 7.4)
        collars += solids(c)
    return [Body(mesh(group([shell] + collars), 0.3, 0.25, follow_surface=False), "fiberglass")]


def cut_each(shape, tools, label):
    """Cut openings one at a time, which OpenCascade manages far more reliably on this skin."""
    for i, tool in enumerate(tools):
        res = shape.cut(tool)
        ss = sorted(solids(res), key=lambda a: -a.volume)
        if ss and ss[0].is_valid and ss[0].volume > 0.6 * shape.volume:
            if len(ss) > 1 and sum(a.volume for a in ss[1:]) > 60.0:
                print(f"  cooling: {label} {i}: dropped {[round(a.volume) for a in ss[1:]]}")
            shape = ss[0]
        else:
            print(f"  cooling: {label} {i}: skipped (result unusable)")
    return shape


def fuse_each(shape, extras, label):
    """Add features one at a time: one bad one cannot then spoil the rest."""
    for extra in extras:
        res = shape.fuse(extra)
        ss = solids(res)
        if len(ss) == 1 and ss[0].is_valid:
            shape = ss[0]
        else:
            b = extra.bounding_box()
            print(f"  cooling: {label}: not added ({len(ss)} solids) at "
                  f"{[round(v) for v in (b.min.X, b.max.X, b.min.Y, b.max.Y, b.min.Z, b.max.Z)]}")
    return shape


def rounded_slab(x0, x1, z0, z1, r, y0, y1):
    b = box(x0, x1, y0, y1, z0, z1)
    edges = [e for e in b.edges() if abs((e.vertices()[0].center() - e.vertices()[1].center()).Y) > 0.1]
    return safe_fillet(b, edges, r)


# ================================================================ engine tin
TIN_Y = (103.4, 104.9)
TIN_LOW = (101.7, 103.3)          # tongues that tuck under a neighbouring sheet
TIN_X0, TIN_X1 = 255.0, 352.0
SIDE_Z = {"L": (-214.0, 196.0), "R": (-214.0, 190.0)}
FRONT_Z = (-250.0, -214.0)
REAR_Z1 = 266.0
TIN_SCREWS_SHROUD = [(258.6, 168.0), (258.6, 60.0), (258.6, -52.0),
                     (-258.6, 132.0), (-258.6, 52.0), (-258.6, -66.0), (-258.6, -178.0)]
TIN_SCREWS_JOINT = [(298.0, -210.5), (334.0, -210.5), (-298.0, -210.5), (-334.0, -210.5),
                    (298.0, 186.5), (334.0, 186.5), (-298.0, 192.5), (-334.0, 192.5)]


def y_bead(p0, p1, r=2.6):
    """Pressed stiffening bead on a flat sheet: a half-round rib."""
    a, b = V(*p0), V(*p1)
    d = (b - a).normalized()
    rod = cyl(tuple(a), tuple(b), r)
    ends = [bd.Solid.make_sphere(r, bd.Plane(origin=a, z_dir=d)), bd.Solid.make_sphere(r, bd.Plane(origin=b, z_dir=d))]
    return one(rod.fuse(*ends), "bead")


def seal_run(points, r=3.6, bend=24.0):
    """Rubber sealing strip along the outer edge of the tin."""
    parts = []
    for edge in bent_path(points, bend):
        start, tan = edge.position_at(0), edge.tangent_at(0)
        face = bd.Face(bd.Wire([bd.Edge.make_circle(r, bd.Plane(origin=start, z_dir=tan))]))
        if edge.geom_type == bd.GeomType.LINE:
            parts.append(bd.Solid.extrude(face, edge.position_at(1) - start))
        else:
            centre = edge.arc_center
            axis = (start - centre).cross(tan).normalized()
            parts.append(bd.Solid.revolve(face, math.degrees(edge.length / edge.radius), bd.Axis(centre, axis)))
    return union(parts, "seal")


def screw_holes():
    return [ycyl(x, z, 80.0, 130.0, 3.3) for x, z in TIN_SCREWS_SHROUD + TIN_SCREWS_JOINT]


def side_tin(side, crossing):
    """Long sheet over one cam box, from the shroud's edge to the body seal."""
    sx = 1.0 if side == "R" else -1.0
    z0, z1 = SIDE_Z[side]
    y0, y1 = TIN_Y

    def xs(a, b):
        return sorted((sx * a, sx * b))

    sheet = box(*xs(TIN_X0, TIN_X1), y0, y1, z0, z1)
    lip = box(*xs(TIN_X1 - 1.5, TIN_X1), y0 - 9.0, y0 + 0.1, z0, z1)
    parts = [sheet, lip]
    for x, a, b in ((281.0, z0 + 16, z1 - 16), (338.0, z0 + 12, z1 - 12)):
        parts.append(y_bead((sx * x, y1 - 1.1, a), (sx * x, y1 - 1.1, b)))
    # diagonal swages between the two long beads
    span = (z1 - z0 - 40) / 3.0
    for i in range(3):
        a = z0 + 22 + i * span
        parts.append(y_bead((sx * 291.0, y1 - 1.2, a), (sx * 328.0, y1 - 1.2, a + span - 16), 2.2))
    # collar the heater duct passes through
    hx, hz = crossing
    ear = ycyl(hx, hz, y0, y1, 45.0)
    neck = box(*xs(TIN_X1 - 6.0, abs(hx)), y0, y1, hz - 45.0, hz + 45.0)
    collar = ycyl(hx, hz, y0 - 3.0, y1 + 4.0, 40.0)
    parts += [ear, neck, collar]
    body = union(parts, f"side tin {side}")
    tools = [ycyl(hx, hz, y0 - 20, y1 + 20, 37.6)] + screw_holes()
    for n in L.CYLINDERS:
        if L.CYLINDERS[n]["bank"] == side:
            tools.append(plug_axis_cut(n))
    body = cut(body, tools, f"side tin {side}")
    # rubber: seal along the outer edge, interrupted by the duct collar, and a grommet in it
    seals = []
    for a, b in ((z0, hz - 45.5), (hz + 45.5, z1)):
        if b - a > 8:
            seals.append(zcyl(sx * (TIN_X1 - 0.6), y1 + 2.4, a, b, 3.4))
    grommet = revolve_profile([(-3.8, 35.9), (-3.8, 37.55), (5.8, 37.55), (6.6, 38.8), (7.8, 38.4), (7.8, 36.2),
                               (6.8, 35.9)], (hx, y0, hz), (0, 1, 0))
    return [Body(mesh(body, 0.3, 0.08), "paint_black"), Body(mesh(group(seals + [grommet]), 0.35, 0.12, follow_surface=False), "rubber")]


# front tin: arch over the flywheel, (x, y of the underside)
ARCH = [(0.0, 141.4), (45.0, 140.4), (82.0, 134.6), (112.0, 121.0), (140.0, 109.0), (170.0, 103.6)]


def curve_points(table, dy):
    left = [(-x, y + dy) for x, y in reversed(table[1:])]
    return left + [(x, y + dy) for x, y in table]


def curve_band(table, x_end, dy0, dy1, z0, z1):
    """Strip between two copies of a mirrored (x, y) curve, dy0..dy1 above it,
    carried on flat to x = +/- x_end."""
    def spline(dy):
        return bd.Edge.make_spline([V(x, y, z0) for x, y in curve_points(table, dy)], tangents=[(1, 0, 0), (1, 0, 0)], scale=False)

    lo, hi = spline(dy0), spline(dy1)
    ex, ey = table[-1]

    def P(x, y):
        return V(x, y, z0)

    wire = bd.Wire([
        hi, bd.Edge.make_line(P(ex, ey + dy1), P(x_end, ey + dy1)),
        bd.Edge.make_line(P(x_end, ey + dy1), P(x_end, ey + dy0)),
        bd.Edge.make_line(P(x_end, ey + dy0), P(ex, ey + dy0)),
        lo, bd.Edge.make_line(P(-ex, ey + dy0), P(-x_end, ey + dy0)),
        bd.Edge.make_line(P(-x_end, ey + dy0), P(-x_end, ey + dy1)),
        bd.Edge.make_line(P(-x_end, ey + dy1), P(-ex, ey + dy1))])
    return bd.Solid.extrude(bd.Face(wire), V(0, 0, z1 - z0))


def tin_front():
    z0, z1 = FRONT_Z
    sheet = curve_band(ARCH, TIN_X1, -0.2, 1.3, z0, z1)
    lip = curve_band(ARCH, TIN_X1, -6.5, 0.0, z0, z0 + 1.5)
    stiff = [curve_band(ARCH, TIN_X1 - 8, 0.8, 3.2, z, z + 4.0) for z in (-238.0, -227.0)]
    parts = [sheet, lip] + stiff
    for sx in (-1, 1):
        tongue = box(*sorted((sx * 270.0, sx * (TIN_X1 - 1.7))), TIN_LOW[0], TIN_LOW[1], z1 - 2.0, z1 + 7.0)
        riser = box(*sorted((sx * 270.0, sx * (TIN_X1 - 1.7))), TIN_LOW[0], TIN_Y[1], z1 - 2.0, z1 - 0.2)
        parts += [tongue, riser]
    body = union(parts, "front tin")
    tools = screw_holes() + [plug_axis_cut(3)]
    # two access holes through the flanks
    for sx in (-1, 1):
        tools.append(rounded_slab(*sorted((sx * 196.0, sx * 238.0)), -243.0, -222.0, 10.0, 90.0, 130.0))
    body = cut(body, tools, "front tin")
    y_seal = curve_points(ARCH, 3.4)
    run = bd.Edge.make_spline([V(x, y, z0 + 1.0) for x, y in y_seal], tangents=[(1, 0, 0), (1, 0, 0)], scale=False)
    section = bd.Face(bd.Wire([bd.Edge.make_circle(3.4, bd.Plane(origin=run.position_at(0), z_dir=run.tangent_at(0)))]))
    middle = bd.Solid.sweep(section, run, is_frenet=False)
    ends = [cyl((sx * 169.9, ARCH[-1][1] + 3.4, z0 + 1.0), (sx * (TIN_X1 - 0.6), ARCH[-1][1] + 3.4, z0 + 1.0), 3.4)
            for sx in (-1, 1)]
    return [Body(mesh(body, 0.2, 0.1), "paint_black"), Body(mesh(group([middle] + ends), 0.35, 0.12, follow_surface=False), "rubber")]


def tin_rear(side):
    """Pulley-end corner sheets, either side of the fan housing."""
    y0, y1 = TIN_Y
    if side == "R":
        outline = [(112.0, 190.0), (TIN_X1, 190.0), (TIN_X1, REAR_Z1), (112.0, REAR_Z1)]
        sx = 1.0
    else:
        outline = [(-TIN_X1, 196.0), (-256.0, 196.0), (-250.0, 200.0), (-250.0, REAR_Z1), (-TIN_X1, REAR_Z1)]
        sx = -1.0
    sheet = slab(outline, y0, y1)
    xin = 150.0 if side == "R" else 252.0
    lip = box(*sorted((sx * xin, sx * TIN_X1)), 79.0, y0 + 0.1, REAR_Z1 - 1.5, REAR_Z1)
    edge = box(*sorted((sx * (TIN_X1 - 1.5), sx * TIN_X1)), y0 - 9.0, y0 + 0.1,
               outline[0][1] if side == "R" else 196.0, REAR_Z1)
    z_end = SIDE_Z[side][1]
    tongue = box(*sorted((sx * 272.0, sx * (TIN_X1 - 1.7))), TIN_LOW[0], TIN_LOW[1], z_end - 7.0, z_end + 2.0)
    riser = box(*sorted((sx * 272.0, sx * (TIN_X1 - 1.7))), TIN_LOW[0], y1, z_end + 0.15, z_end + 2.0)
    parts = [sheet, lip, edge, tongue, riser]
    for x in (178.0, 220.0, 262.0, 304.0):
        if side == "R" or x > 255:
            parts.append(y_bead((sx * x, y0 - 5.0 - 13.0, REAR_Z1 - 0.8), (sx * x, y0 - 5.0, REAR_Z1 - 0.8), 2.2))
    if side == "R":
        parts.append(y_bead((126.0, y1 - 1.1, 200.0), (340.0, y1 - 1.1, 200.0)))
        parts.append(y_bead((276.0, y1 - 1.1, 214.0), (338.0, y1 - 1.1, 254.0), 2.2))
        parts.append(y_bead((338.0, y1 - 1.1, 214.0), (276.0, y1 - 1.1, 254.0), 2.2))
        # raised rim of the hand hole
        parts.append(rounded_slab(160.0, 244.0, 212.0, 248.0, 17.0, y1 - 0.5, y1 + 2.6))
    else:
        parts.append(y_bead((-266.0, y1 - 1.1, 208.0), (-338.0, y1 - 1.1, 254.0), 2.2))
        parts.append(y_bead((-338.0, y1 - 1.1, 208.0), (-266.0, y1 - 1.1, 254.0), 2.2))
    body = union(parts, f"rear tin {side}")
    tools = screw_holes() + [plug_axis_cut(n) for n in L.CYLINDERS if L.CYLINDERS[n]["bank"] == side]
    if side == "R":
        tools.append(rounded_slab(165.0, 239.0, 217.0, 243.0, 12.5, 90.0, 130.0))
    tools += dist_envelope(4.0)
    body = cut(body, tools, f"rear tin {side}")
    xs = 118.0 if side == "R" else 253.0
    seal = seal_run([(sx * xs, y1 + 2.4, REAR_Z1 - 1.0), (sx * (TIN_X1 - 0.6), y1 + 2.4, REAR_Z1 - 1.0),
                     (sx * (TIN_X1 - 0.6), y1 + 2.4, z_end + 0.2)], r=3.4, bend=8.0)
    return [Body(mesh(body, 0.25, 0.08), "paint_black"), Body(mesh(seal, 0.35, 0.12, follow_surface=False), "rubber")]


def tin_screw():
    """Flanged screw, head up, seated at y = 0."""
    head = hex_nut((0, 1.2, 0), (0, 1, 0), 10.0, 4.4, 0)
    flange = revolve_profile([(0, 0), (0, 6.6), (0.7, 6.6), (1.3, 5.6), (1.3, 0)], (0, 0, 0), (0, 1, 0))
    shank = revolve_profile([(-5.6, 0), (-5.6, 2.2), (-4.6, 2.95), (0.1, 2.95), (0.1, 0)], (0, 0, 0), (0, 1, 0))
    body = union([flange, head, shank], "tin screw")
    return [Body(mesh(body, 0.4, 0.06), "steel_zinc")]


# ========================================================= cylinder deflectors
def thick_line(pts, t):
    """Polygon of a sheet of thickness t along a polyline of (u, v) points."""
    def normal(a, b):
        du, dv = b[0] - a[0], b[1] - a[1]
        n = math.hypot(du, dv)
        return (-dv / n, du / n)

    left, right = [], []
    for i, p in enumerate(pts):
        ns = []
        if i > 0:
            ns.append(normal(pts[i - 1], p))
        if i < len(pts) - 1:
            ns.append(normal(p, pts[i + 1]))
        nu, nv = sum(n[0] for n in ns), sum(n[1] for n in ns)
        ln = math.hypot(nu, nv)
        nu, nv = nu / ln, nv / ln
        k = t / 2 / max(0.5, nu * ns[0][0] + nv * ns[0][1])
        left.append((p[0] + nu * k, p[1] + nv * k))
        right.append((p[0] - nu * k, p[1] - nv * k))
    return left + right[::-1]


# (distance from the plane between two barrels, height)
WING = [(0.0, -52.0), (3.2, -57.2), (8.6, -63.0), (14.5, -68.2), (22.0, -71.4), (31.0, -73.6), (37.0, -73.2),
        (40.4, -70.8)]
DEFLECT_X = (121.0, 196.0)


def deflector(kind):
    """Sheet that sits under the join between two barrels (right-bank side,
    built at z = 0). kind: 'mid', or 'end-'/'end+' for the single-sided ones
    whose wing lies towards -z / +z."""
    x0, x1 = DEFLECT_X
    t = 1.0
    wings = {"mid": (-1, 1), "end-": (-1,), "end+": (1,)}[kind]
    zc = {"mid": 0.0, "end-": -0.55, "end+": 0.55}[kind]

    def yz(points, xa, xb):
        wire = bd.Wire.make_polygon([V(xa, y, z) for z, y in points], close=True)
        return bd.Solid.extrude(bd.Face(wire), V(xb - xa, 0, 0))

    parts = []
    # the upright web in the 2 mm slot between the fins, with its tab
    web = [(zc - 0.45, -52.6), (zc + 0.45, -52.6), (zc + 0.45, -8.0), (zc - 0.45, -8.0)]
    parts.append(yz(web, x0 + 6.0, x1 - 12.0))
    parts.append(yz([(zc - 0.45, -9.0), (zc + 0.45, -9.0), (zc + 0.45, 4.0), (zc - 0.45, 4.0)], x0 + 26.0, x0 + 40.0))
    for s in wings:
        line = [(s * d + zc, y) for d, y in WING]
        parts.append(yz(thick_line(line, t), x0, x1))
        # swaged channel along the trough
        for d, y in ((19.0, -70.6), (31.0, -73.6)):
            parts.append(cyl((x0 + 5.0, y - 0.1, s * d + zc), (x1 - 5.0, y - 0.1, s * d + zc), 1.15))
    if kind != "mid":
        s = wings[0]
        end = [(zc, -52.0), (zc + s * 8.6, -62.8), (zc + s * 4.0, -62.8), (zc, -58.0)]
        parts.append(yz(end, x0, x0 + 1.2))
        parts.append(yz(end, x1 - 1.2, x1))
    body = union(parts, f"deflector {kind}")
    tools = [cyl((x0 + 33.0, -2.0, zc - 5), (x0 + 33.0, -2.0, zc + 5), 2.6)]
    for xc in (x0 + 22.0, x1 - 24.0):
        for s in wings:
            tools.append(ycyl(xc, s * 25.0 + zc, -90.0, -60.0, 3.2))
    body = cut(body, tools, f"deflector {kind}")
    return [Body(mesh(body, 0.35, 0.08), "paint_black")]


# =============================================================== heater ducts
STUB_DIR = (0.766, 0.643, 0.0)
STUB_MOUTH = (285.0, -150.0, 120.0)
HOSE_CUFF = (30.35, 33.0)          # inner, outer
HOSE_CREST = (35.2, 32.9)
HOSE_BORE = 31.4


def hose_polyline(side):
    sx = 1.0 if side == "R" else -1.0
    m = V(sx * STUB_MOUTH[0], STUB_MOUTH[1], STUB_MOUTH[2])
    n = V(sx * STUB_DIR[0], STUB_DIR[1], 0).normalized()
    mouth, d = SPIGOT[side]
    e, d = V(*mouth), V(*d).normalized()
    knee = m + n * (14.0 / n.Y)
    mid = {"R": [(384.0, -136.0, 124.0), (395.0, 130.0, 140.0), (392.0, 190.0, 178.0), (264.0, 203.0, 186.0)],
           "L": [(-384.0, -136.0, 120.0), (-395.0, 40.0, 130.0), (-392.0, 190.0, 142.0), (-264.0, 202.0, 146.0)]}[side]
    pts = [m - n * 4.0, knee] + [V(*p) for p in mid] + [e + d * 36.0, e - d * 14.0]
    return [tuple(p) for p in pts]


HOSE_BENDS = [44.0, 45.0, 90.0, 56.0, 60.0, 36.0]
HOSE_PATHS = {side: hose_polyline(side) for side in ("L", "R")}


class Path:
    def __init__(self, side):
        self.edges = bent_path(HOSE_PATHS[side], HOSE_BENDS)
        self.lengths = [e.length for e in self.edges]
        self.length = sum(self.lengths)

    def at(self, s):
        s = max(0.0, min(self.length, s))
        for e, ln in zip(self.edges, self.lengths):
            if s <= ln + 1e-9:
                t = min(1.0, s / ln)
                return e.position_at(t), e.tangent_at(t).normalized()
            s -= ln
        e = self.edges[-1]
        return e.position_at(1.0), e.tangent_at(1.0).normalized()


def circles(path, stations):
    """Circles along the path with a rotation-minimising frame, so lofts do not twist."""
    wires = []
    prev_x = None
    for s, r in stations:
        p, t = path.at(s)
        if prev_x is None:
            ref = V(0, 0, 1)
            x = (ref - t * ref.dot(t)).normalized()
        else:
            x = (prev_x - t * prev_x.dot(t)).normalized()
        prev_x = x
        circle = bd.Edge.make_circle(r, bd.Plane(origin=p, x_dir=x, z_dir=t))
        # as splines the lofted bands are not re-tessellated finer on export
        spline = GeomConvert.CurveToBSplineCurve_s(BRep_Tool.Curve_s(circle.wrapped, 0.0, 1.0))
        wires.append(bd.Wire([bd.Edge(BRepBuilderAPI_MakeEdge(spline).Edge())]))
    return wires


def heater_duct(side):
    path = Path(side)
    cuff_a, cuff_b = 12.0, 22.0
    stations = [(0.0, HOSE_CUFF[1]), (cuff_a - 0.5, HOSE_CUFF[1])]
    s = cuff_a
    pitch = 9.6
    span = path.length - cuff_a - cuff_b
    count = int(span / (pitch / 2))
    for i in range(count + 1):
        stations.append((cuff_a + span * i / count, HOSE_CREST[i % 2]))
    stations += [(path.length - cuff_b + 0.5, HOSE_CUFF[1]), (path.length, HOSE_CUFF[1])]
    outer = loft(circles(path, stations), ruled=True)
    n_in = 36
    inner = [(-1.0 + (path.length + 2.0) * i / n_in, HOSE_BORE) for i in range(n_in + 1)]
    inner = loft(circles(path, [(max(0.0, min(path.length, s)), r) for s, r in inner]), ruled=True)
    body = cut(outer, [inner], f"heater duct {side}")
    ends = []
    for s0, s1 in ((-1.0, 14.0), (path.length - 24.0, path.length + 1.0)):
        p0, t0 = path.at(max(0.0, s0))
        p1, t1 = path.at(min(path.length, s1))
        a = p0 - t0 * 1.0 if s0 < 0 else p0
        b = p1 + t1 * 1.0 if s1 > path.length else p1
        ends.append(cyl(tuple(a), tuple(b), HOSE_CUFF[0]))
    body = cut(body, ends, f"heater duct {side} cuffs")
    return [Body(mesh(body, 0.45, 0.3), "rubber")]


def hose_clamp():
    """Worm-drive clamp around the z axis, its screw on +x."""
    r0, r1 = HOSE_CUFF[1] + 0.05, HOSE_CUFF[1] + 1.1
    band = revolve_profile([(-4.5, r0), (-4.5, r1), (4.5, r1), (4.5, r0)], (0, 0, 0), (0, 0, 1))
    housing = box(r1 - 0.8, r1 + 5.4, -8.0, 8.0, -5.2, 5.2)
    housing = safe_fillet(housing, [e for e in housing.edges() if e.center().X > r1 + 5.0], 1.8)
    screw = hex_nut((r1 + 2.4, 8.0, 0), (0, 1, 0), 7.0, 4.4, 0)
    slot = box(r1 + 0.6, r1 + 4.2, 11.0, 13.0, -0.6, 0.6)
    screw = one(screw - slot, "clamp screw")
    body = union([band, housing], "hose clamp")
    return [Body(mesh(group([body, screw]), 0.2, 0.08), "steel_zinc")]


def clamp_place(point, tangent, outward):
    t = V(*tangent).normalized()
    x = V(*outward)
    x = (x - t * x.dot(t)).normalized()
    plane = bd.Plane(origin=V(*point), x_dir=x, z_dir=t)
    return plane.location


# ==================================================================== build
def crossing_of_tin(side):
    """(x, z) where a heater duct passes through the level of the engine tin."""
    path = Path(side)
    s, step = 40.0, 1.0
    while s < path.length:
        p, _ = path.at(s)
        if p.Y >= TIN_Y[0]:
            return (p.X, p.Z)
        s += step
    raise RuntimeError("duct never reaches the tin")


def build():
    out = []
    # --- belt drive
    out.append(placed("fan-belt", belt()))
    out.append(placed("fan", fan()))
    inner_shims = [Body(mesh(shim_stack(275.02, 2), 0.2), "steel_zinc")]
    out.append(placed("belt-shim_1", inner_shims))
    out.append(placed("fan-pulley-half", pulley_half()))
    spare = [Body(mesh(shim_stack(285.02, 3), 0.2), "steel_zinc")]
    out.append(placed("belt-shim_2", spare))
    out.append(placed("fan-pulley-washer", pulley_washer()))
    out.append(placed("fan-pulley-nut", pulley_nut()))

    # --- alternator
    out.append(placed("alternator", alternator()))
    out.append(placed("alternator-rotor", alternator_rotor()))
    nut = alternator_nut()
    for i, a in enumerate(ALT_STUD_DEG):
        out.append(placed(f"alternator-nut_{i + 1}", nut, turned(a - ALT_STUD_DEG[0])))

    # --- housing
    out.append(placed("fan-housing", fan_housing()))
    out.append(placed("fan-strap", strap()))
    out.append(placed("fan-strap-bolt", strap_bolt()))

    # --- shroud and tin
    out.append(placed("air-shroud", air_shroud()))
    for side in ("L", "R"):
        out.append(placed(f"tin-side_{side}", side_tin(side, crossing_of_tin(side))))
        out.append(placed(f"tin-rear_{side}", tin_rear(side)))
    out.append(placed("tin-front", tin_front()))
    screw = tin_screw()
    for i, (x, z) in enumerate(TIN_SCREWS_SHROUD):
        out.append(placed(f"tin-screw_{i + 1}", screw, bd.Location((x, WING_Y[1], z))))
    for i, (x, z) in enumerate(TIN_SCREWS_JOINT):
        out.append(placed(f"tin-screw_{len(TIN_SCREWS_SHROUD) + i + 1}", screw, bd.Location((x, TIN_Y[1], z))))

    # --- under-cylinder deflectors: two end sheets and two middle sheets a bank.
    # The left bank is the right one turned 180 degrees about Y.
    shapes = {k: deflector(k) for k in ("mid", "end-", "end+")}
    for side in ("L", "R"):
        zs = sorted((L.CYLINDERS[n]["z"] for n in L.CYLINDERS if L.CYLINDERS[n]["bank"] == side), reverse=True)
        joins = [zs[0] + L.PITCH / 2, zs[0] - L.PITCH / 2, zs[1] - L.PITCH / 2, zs[2] - L.PITCH / 2]
        for i, z in enumerate(joins):
            kind = "end-" if i == 0 else "end+" if i == 3 else "mid"
            if side == "R":
                loc = bd.Location((0, 0, z))
            else:
                kind = {"end-": "end+", "end+": "end-", "mid": "mid"}[kind]
                loc = bd.Location((0, 0, z), (0, 180, 0))
            out.append(placed(f"cylinder-deflector_{side}{i + 1}", shapes[kind], loc))

    # --- heater ducts
    clamp = hose_clamp()
    for side in ("L", "R"):
        out.append(placed(f"heater-duct_{side}", heater_duct(side)))
        path = Path(side)
        for k, s in ((1, 5.2), (2, path.length - 7.0)):
            p, t = path.at(s)
            out.append(placed(f"heater-clamp_{side}{k}", clamp, clamp_place(tuple(p), tuple(t), (0, 0, 1))))
    return out
