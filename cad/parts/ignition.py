"""Ignition: distributor with its drive pinion, coil, plug leads and connectors
(ENGINE frame, authored at crank angle 0).

The distributor stands on layout.DIST_ORIGIN / DIST_DIR in the left half of the
case. It is modelled in its own frame (local +Z = DIST_DIR and s = height along
it, local +X = engine +Z, local +Y away from the crank) and placed with
DIST_LOC. Shaft, pinion and rotor turn about that axis at DIST_RATIO; the cap
towers are laid out so that the rotor tip meets cylinder n's tower at its
`fire` angle (TOWER_DEG, checked by `check_firing_order`).

The plug connectors are authored once in the cylinder frame (two elbow
directions) and placed with layout.cyl_location(). Cables are straight runs
joined by true arcs.

Positions follow the factory parts drawing (illustration 901-00); they are not
factory dimensions.
"""

import math

import build123d as bd
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.Poly import Poly_TriangulationParameters
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS

import layout as L
import spec as S
from lib import Body, box, cyl, hex_prism, placed, revolve_profile, safe_fillet
from parts.cooling import COIL_BOSS
from parts.crank import DIST_DRIVE

V = bd.Vector
ZAXIS = (0, 0, 1)


# ===================================================================== helpers
def solids(x):
    if x is None:
        return []
    if isinstance(x, (list, tuple)):
        return [s for item in x for s in solids(item)]
    return list(x.solids())


def one(x, label=""):
    """The largest solid of a boolean result; complains about anything dropped."""
    ss = sorted(solids(x), key=lambda s: -s.volume)
    if not ss:
        raise RuntimeError(f"ignition: {label}: boolean returned nothing")
    junk = [round(s.volume, 1) for s in ss[1:] if s.volume > 2.0]
    if junk:
        print(f"  ignition: {label}: dropped {len(junk)} loose solids {junk[:6]}")
    return ss[0]


def union(shapes, label=""):
    shapes = list(shapes)
    return one(shapes[0] if len(shapes) == 1 else shapes[0].fuse(*shapes[1:]), label)


def cut(shape, tools, label=""):
    return one(shape.cut(*tools), label)


def group(shapes):
    return bd.Compound(children=solids(list(shapes)))


def mesh(shape, angular=0.3, linear=0.05):
    """Tessellate now. The exporter re-meshes anything recorded as coarser than
    0.05 mm, so the recorded deflection is tightened to keep this triangulation."""
    BRepMesh_IncrementalMesh(shape.wrapped, linear, False, angular, True)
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
                    poly.Deflection(0.001)
            edges.Next()
    return shape


def lathe(profile, origin=(0, 0, 0), direction=ZAXIS):
    """Solid of revolution from (s, r) points, s measured along the axis."""
    return revolve_profile(profile, origin, direction)


def ring(s0, s1, r_out, r_in, origin=(0, 0, 0), direction=ZAXIS):
    return lathe([(s0, r_in), (s0, r_out), (s1, r_out), (s1, r_in)], origin, direction)


def spun(shape, deg):
    """Copy turned about the local Z axis."""
    return shape.moved(bd.Location((0, 0, 0), (0, 0, deg)))


def pol(r, deg, s=0.0):
    a = math.radians(deg)
    return (r * math.cos(a), r * math.sin(a), s)


def radial(deg, s, t0, t1, r, r1=None):
    """Cylinder pointing out from the local Z axis at angle `deg`, height s."""
    return cyl(pol(t0, deg, s), pol(t1, deg, s), r, r1)


def gear_face(points_for_tooth, teeth, z):
    edges = []
    for k in range(teeth):
        edges += points_for_tooth(k, z)
    return bd.Face(bd.Wire(edges))


def hex_nut(p, d, af, h, bore):
    """Chamfered nut sitting on point p, running along d."""
    p, d = V(*p), V(*d).normalized()
    body = hex_prism(tuple(p), tuple(p + d * h), af)
    r = af / math.sqrt(3)
    env = lathe([(0, 0), (0, af / 2), (0.9, r), (h - 0.9, r), (h, af / 2), (h, 0)], tuple(p), tuple(d))
    body = one(body & env, "nut chamfer")
    return one(body - cyl(tuple(p - d), tuple(p + d * (h + 1)), bore), "nut")


def spring_washer(p, d, r_out, r_in, h):
    p, d = V(*p), V(*d).normalized()
    w = ring(0.0, h, r_out, r_in, tuple(p), tuple(d))
    ref = V(0, 0, 1) if abs(d.Z) < 0.9 else V(1, 0, 0)
    u = (ref - d * ref.dot(d)).normalized()
    gap = bd.Solid.make_box(r_out, 1.3, h + 2, bd.Plane(origin=tuple(p - d), x_dir=tuple(u), z_dir=tuple(d)))
    return one(w - gap, "spring washer")


def bent_edges(points, radius, label="path"):
    """Straight runs through `points`, corners rounded with tangent arcs."""
    pts = [V(*p) for p in points]
    edges, cur = [], pts[0]
    for i in range(1, len(pts) - 1):
        p, nxt = pts[i], pts[i + 1]
        d1, d2 = (p - cur).normalized(), (nxt - p).normalized()
        theta = math.acos(max(-1.0, min(1.0, d1.dot(d2))))
        if theta < 0.03:
            continue
        t = radius * math.tan(theta / 2)
        room = min((p - cur).length, (nxt - p).length * (0.5 if i < len(pts) - 2 else 1.0))
        r = radius
        if t > room:
            t, r = room, room / math.tan(theta / 2)
            if r < 8.0:
                print(f"  ignition: {label}: bend {i} is tight (r={r:.1f})")
        a, b = p - d1 * t, p + d2 * t
        mid = p + (d2 - d1).normalized() * (r / math.cos(theta / 2) - r)
        if (a - cur).length > 0.05:
            edges.append(bd.Edge.make_line(cur, a))
        else:
            a = cur
        edges.append(bd.Edge.make_three_point_arc(a, mid, b))
        cur = b
    if (pts[-1] - cur).length > 0.05:
        edges.append(bd.Edge.make_line(cur, pts[-1]))
    return edges


def rod_along(edges, r):
    """Round section run along lines and arcs, as exact cylinder and torus pieces."""
    out = []
    for edge in edges:
        start, tan = edge.position_at(0), edge.tangent_at(0)
        face = bd.Face(bd.Wire([bd.Edge.make_circle(r, bd.Plane(origin=start, z_dir=tan))]))
        if edge.geom_type == bd.GeomType.LINE:
            out.append(bd.Solid.extrude(face, edge.position_at(1) - start))
        else:
            centre = edge.arc_center
            axis = (start - centre).cross(tan).normalized()
            out.append(bd.Solid.revolve(face, math.degrees(edge.length / edge.radius),
                                        bd.Axis(centre, axis)))
    return out


def thick_line(pts, thickness, width):
    """Strip of spring steel: (r, s) polyline in the local XZ plane."""
    P = [V(r, -width / 2, s) for r, s in pts]
    normals = []
    for a, b in zip(P, P[1:]):
        d = (b - a).normalized()
        normals.append(V(-d.Z, 0, d.X))
    left, right = [], []
    for i, p in enumerate(P):
        if i in (0, len(P) - 1):
            n, k = normals[0 if i == 0 else -1], 1.0
        else:
            n = (normals[i - 1] + normals[i]).normalized()
            k = 1.0 / max(0.35, n.dot(normals[i]))
        left.append(p + n * (thickness / 2 * k))
        right.append(p - n * (thickness / 2 * k))
    face = bd.Face(bd.Wire.make_polygon(left + right[::-1], close=True))
    return bd.Solid.extrude(face, V(0, width, 0))


# ============================================================ distributor frame
O = V(*L.DIST_ORIGIN)
D = V(*L.DIST_DIR).normalized()
E1 = V(0, 0, 1)
E2 = D.cross(E1)
DIST_LOC = bd.Plane(origin=tuple(O), x_dir=tuple(E1), z_dir=tuple(D)).location


def to_engine(p):
    """A point of the distributor frame, in the engine frame."""
    x, y, s = p
    return O + E1 * x + E2 * y + D * s


CRANK_SIDE_DEG = -90.0        # local direction from the shaft to the crank axis
ROTOR_DEG = 0.0               # rotor tip at crank angle 0
TOWER_DEG = {n: (ROTOR_DEG + c["fire"] * L.DIST_RATIO) % 360.0 for n, c in L.CYLINDERS.items()}
TOWER_R = 27.0
VAC_DEG = -35.0
CLIP_DEG = (30.0, 210.0)
SIGNAL_DEG = 239.0


def check_firing_order():
    """The rotor tip points at each cylinder's tower when that cylinder fires."""
    for n, c in L.CYLINDERS.items():
        rotor = (ROTOR_DEG + L.DIST_RATIO * c["fire"]) % 360.0
        assert abs((rotor - TOWER_DEG[n] + 180.0) % 360.0 - 180.0) < 1e-6, n
    order = [n for _, n in sorted((TOWER_DEG[n], n) for n in L.CYLINDERS)]
    assert order == [1, 6, 2, 4, 3, 5], order
    return order


# ================================================================ drive pinion
PIN_S = -12.0


def pinion():
    g = DIST_DRIVE
    teeth, rp = g["pinion_teeth"], g["pinion_pitch_r"]
    tip, root = g["pinion_outer_r"], g["pinion_root_r"]
    beta = math.radians(g["pinion_helix_deg"])
    pa = math.atan(math.tan(math.radians(g["pressure_deg"])) / math.cos(beta))
    rb = rp * math.cos(pa)
    half = 1.30 / rp                                  # half tooth thickness on the pitch circle
    inv = lambda a: math.tan(a) - a
    psi = lambda r: half + inv(pa) - inv(math.acos(min(1.0, rb / r)))
    twist = math.degrees(math.tan(beta) / rp)         # degrees per mm, right hand
    s0, s1 = -9.0, 8.0
    first = math.radians(CRANK_SIDE_DEG + twist * s0)  # a tooth towards the crank at s = 0
    start = max(rb, root + 0.2)
    radii = [start + (tip - start) * i / 5 for i in range(6)]
    pitch = 2 * math.pi / teeth

    def tooth(k, z):
        c = first + pitch * k
        pt = lambda r, a: V(r * math.cos(a), r * math.sin(a), z)
        return [
            bd.Edge.make_line(pt(root, c - psi(start)), pt(start, c - psi(start))),
            bd.Edge.make_spline([pt(r, c - psi(r)) for r in radii]),
            bd.Edge.make_three_point_arc(pt(tip, c - psi(tip)), pt(tip, c), pt(tip, c + psi(tip))),
            bd.Edge.make_spline([pt(r, c + psi(r)) for r in reversed(radii)]),
            bd.Edge.make_line(pt(start, c + psi(start)), pt(root, c + psi(start))),
            bd.Edge.make_three_point_arc(pt(root, c + psi(start)), pt(root, c + pitch / 2),
                                         pt(root, c + pitch - psi(start))),
        ]

    gear = bd.Solid.extrude_linear_with_rotation(gear_face(tooth, teeth, s0), (0, 0, s0), (0, 0, s1 - s0),
                                                 twist * (s1 - s0))
    env = lathe([(s0, 0), (s0, tip - 1.4), (s0 + 1.2, tip + 0.1), (s1 - 1.2, tip + 0.1), (s1, tip - 1.4), (s1, 0)])
    gear = one(gear & env, "pinion teeth")
    hub = lathe([(-15.2, 0), (-15.2, 7.8), (-14.5, 8.6), (s0 + 0.2, 8.6), (s0 + 0.2, 0)])
    gear = union([gear, hub], "pinion hub")
    gear = cut(gear, [cyl((0, 0, -17), (0, 0, 10), 6.0), cyl((-12, 0, PIN_S), (12, 0, PIN_S), 1.75),
                      cyl((0, 0, 7.2), (0, 0, 8.1), 6.0, 7.0)], "pinion bore")
    return [Body(mesh(gear, 0.5, 0.1), "steel_forged")]


def pinion_pin():
    pin = lathe([(-8.5, 0), (-8.5, 1.2), (-8.0, 1.72), (8.0, 1.72), (8.5, 1.2), (8.5, 0)],
                (0, 0, PIN_S), (1, 0, 0))
    return [Body(mesh(pin, 0.4), "steel_polished")]


# ==================================================================== shaft
def shaft():
    body = lathe([
        (-15.6, 0), (-15.6, 5.2), (-14.8, 5.95), (8.1, 5.95), (8.1, 9.0), (8.5, 9.4), (9.8, 9.4), (9.8, 6.55),
        (186.3, 6.55), (186.3, 8.2), (193.2, 8.2), (193.2, 6.0), (209.4, 6.0), (210.0, 5.4), (210.0, 0)])
    body = cut(body, [cyl((-12, 0, PIN_S), (12, 0, PIN_S), 1.75),
                      spun(box(5.0, 9.0, -6.0, 6.0, 195.0, 212.0), ROTOR_DEG + 180.0)], "shaft")
    # trigger wheel: one point per cylinder
    pts = []
    for k in range(6):
        a = ROTOR_DEG + 60.0 * k
        pts += [pol(8.4, a - 24.0, 187.0), pol(12.7, a - 4.0, 187.0), pol(12.7, a + 4.0, 187.0),
                pol(8.4, a + 24.0, 187.0)]
    face = bd.Face(bd.Wire.make_polygon([V(*p) for p in pts], close=True))
    star = bd.Solid.extrude(face, V(0, 0, 5.6))
    star = one(star - cyl((0, 0, 180), (0, 0, 200), 8.1), "trigger wheel")
    return [Body(mesh(body, 0.45, 0.1), "steel_polished"), Body(mesh(star, 0.4, 0.1), "steel_forged")]


# ============================================================ housing and pickup
def housing():
    shell = lathe([
        (10.0, 6.6), (10.0, 10.2), (10.8, 11.0), (12.0, 11.0), (13.4, 12.6),
        (30.0, 12.6), (31.5, 11.3), (77.5, 11.3), (79.0, 12.7),
        (88.4, 12.7), (88.4, 10.65), (91.0, 10.65), (91.0, 12.7),
        (94.2, 12.7), (95.0, 12.6), (99.7, 12.6), (99.7, 13.9), (103.2, 13.9), (105.4, 12.2),
        (137.5, 12.2), (139.0, 13.8), (143.5, 13.8), (146.0, 13.0), (150.0, 14.0),
        (153.5, 18.0), (157.5, 25.5), (161.0, 29.4), (164.5, 30.4),
        (170.4, 30.4), (171.0, 31.2), (173.6, 31.2), (174.2, 30.4),
        (195.0, 30.4), (196.4, 31.8), (199.8, 31.8), (199.8, 28.2),
        (172.0, 28.2), (172.0, 12.0), (186.0, 10.0), (186.0, 6.6)])
    parts = [shell]
    # strengthening webs from the neck into the bowl
    for a in (0.0, 90.0, 180.0, 270.0):
        web = thick_line([(12.6, 142.0), (24.5, 158.0), (29.8, 164.0)], 3.4, 3.2)
        parts.append(spun(web, a + 15.0))
    # flat for the vacuum unit
    pad = box(24.0, 32.0, -13.5, 13.5, 163.0, 187.0)
    pad = safe_fillet(pad, [e for e in pad.edges().filter_by(bd.Axis.X)], 4.0)
    parts.append(spun(one(pad - cyl((0, 0, 150), (0, 0, 200), 28.0), "vacuum pad"), VAC_DEG))
    # lugs the cap clips hinge on
    for a in CLIP_DEG:
        lug = box(28.5, 32.0, -5.2, 5.2, 175.0, 182.0)
        parts.append(spun(one(lug - cyl((0, 0, 150), (0, 0, 200), 29.6), "clip lug"), a))
    parts.append(radial(SIGNAL_DEG, 178.0, 28.8, 33.0, 6.6))
    body = union(parts, "distributor housing")
    tools = [spun(box(29.0, 36.0, -3.8, 3.8, 176.4, 180.6), a) for a in CLIP_DEG]
    tools += [spun(cyl((31.4, -5.0, 178.5), (31.4, 5.0, 178.5), 1.55), a) for a in CLIP_DEG]   # clip hinge pins
    tools.append(radial(SIGNAL_DEG, 178.0, 24.0, 40.0, 3.05))
    # the drive end clears the crank's timing gear, which reaches into this corner
    tools.append(cyl((0, 0, 180.0), (0, 0, 207.4), 39.8).moved(DIST_LOC.inverse()))
    tools.append(radial(VAC_DEG, 175.0, 20.0, 40.0, 3.4))
    # locating notch for the cap
    tools.append(spun(box(29.4, 33.0, -2.6, 2.6, 194.0, 201.0), 120.0))
    body = cut(body, tools, "distributor housing machining")
    bush = ring(9.82, 10.02, 8.8, 6.65)
    bush = one(bush - cyl((0, 0, 180.0), (0, 0, 207.4), 39.8).moved(DIST_LOC.inverse()), "bush")
    return [Body(mesh(body, 0.37, 0.1), "al_cast"), Body(mesh(bush, 0.5, 0.12), "bronze")]


def pickup():
    """Inductive pickup: carrier plate, winding and six-point stator."""
    plate = ring(179.6, 182.0, 27.6, 12.6)
    plate = cut(plate, [cyl(pol(20.0, a, 175), pol(20.0, a, 190), 3.2) for a in (60.0, 180.0, 300.0)], "plate")
    winding = lathe([(182.0, 14.6), (182.0, 22.4), (183.0, 23.4), (185.2, 23.4), (186.3, 22.4), (186.3, 14.6)])
    stator = ring(186.4, 189.0, 25.8, 18.0)
    fingers = []
    for k in range(6):
        a = ROTOR_DEG + 60.0 * k
        finger = box(13.1, 18.6, -1.9, 1.9, 186.4, 192.6)
        fingers.append(spun(finger, a))
    stator = union([stator] + fingers, "stator")
    screws = []
    for a in (30.0, 150.0, 270.0):
        screws.append(cyl(pol(24.6, a, 189.0), pol(24.6, a, 190.8), 2.4))
        screws[-1] = one(screws[-1] - box(-3, 3, -0.45, 0.45, 189.8, 192.0).moved(
            bd.Location(pol(24.6, a, 0), (0, 0, a))), "screw slot")
    return [Body(mesh(plate, 0.3), "al_machined"), Body(mesh(winding, 0.3), "copper"),
            Body(mesh(stator, 0.3), "steel_dark"), Body(mesh(group(screws), 0.4), "steel_zinc")]


def seal_ring():
    torus = bd.Solid.make_torus(11.85, 1.15, bd.Plane(origin=(0, 0, 89.7), z_dir=ZAXIS))
    return [Body(mesh(torus, 0.65, 0.16), "rubber")]


# =================================================================== clamp
STUD_LOCAL = (23.0, 0.0)          # the 6 mm stud in the case boss (+Z of the shaft)


def clamp():
    s0, s1 = 95.05, 99.65
    collar = cyl((0, 0, s0), (0, 0, s1), 17.0)
    ear = cyl((STUD_LOCAL[0], 0, s0), (STUD_LOCAL[0], 0, s1), 8.2)
    web = bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(
        [V(8, -14.5, s0), V(25.5, -7.8, s0), V(25.5, 7.8, s0), V(8, 14.5, s0)], close=True)), V(0, 0, s1 - s0))
    lugs = [box(-20.5, -13.0, y0, y0 + 4.4, s0, s1) for y0 in (-5.6, 1.2)]
    body = union([collar, ear, web] + lugs, "clamp")
    # slot concentric with the shaft, so the body can be turned to set the timing
    slot = []
    for a in range(-8, 9, 4):
        slot.append(cyl(pol(23.0, a, s0 - 2), pol(23.0, a, s1 + 2), 3.2))
    body = cut(body, [cyl((0, 0, 90), (0, 0, 105), 12.65), box(-25, -11, -1.2, 1.2, 90, 105),
                      cyl((-17.4, -9, (s0 + s1) / 2), (-17.4, 9, (s0 + s1) / 2), 1.7)] + slot, "clamp cut")
    zm = (s0 + s1) / 2
    head = cyl((-17.4, -8.4, zm), (-17.4, -5.6, zm), 2.3)
    head = one(head - hex_prism((-17.4, -9.4, zm), (-17.4, -7.0, zm), 2.6), "clamp screw")
    screw = [head, hex_nut((-17.4, 5.6, zm), (0, 1, 0), 5.6, 2.6, 1.2), cyl((-17.4, -5.6, zm), (-17.4, 5.6, zm), 1.6)]
    return [Body(mesh(body, 0.34, 0.09), "steel_zinc"), Body(mesh(group(screw), 0.6, 0.12), "steel_dark")]


def clamp_nut():
    p = (STUD_LOCAL[0], STUD_LOCAL[1], 99.65)
    flat = ring(99.65, 101.0, 6.3, 3.1, (p[0], p[1], 0))
    spring = spring_washer((p[0], p[1], 101.02), ZAXIS, 5.0, 3.1, 1.4)
    nut = hex_nut((p[0], p[1], 102.45), ZAXIS, 10.0, 5.0, 3.02)
    return [Body(mesh(flat, 0.35), "steel_zinc"), Body(mesh(spring, 0.4), "steel_dark"),
            Body(mesh(nut, 0.4), "steel_zinc")]


# =============================================================== vacuum unit
def vacuum_unit():
    s = 175.0
    plate = box(32.0, 34.6, -13.0, 13.0, s - 9.5, s + 9.5)
    plate = safe_fillet(plate, list(plate.edges().filter_by(bd.Axis.X)), 5.0)
    neck = lathe([(34.4, 0), (34.4, 9.5), (39.0, 8.0), (40.5, 10.5), (40.5, 0)], (0, 0, s), (1, 0, 0))
    plate = union([plate, neck], "vacuum bracket")
    can = lathe([(40.4, 0), (40.4, 14.0), (41.2, 17.5), (43.0, 20.4), (46.0, 20.8), (46.4, 22.4), (47.8, 22.8),
                 (49.4, 22.4), (49.8, 20.8), (53.6, 20.0), (55.8, 17.2), (57.2, 12.0), (57.6, 7.0),
                 (59.4, 6.2), (59.4, 0)], (0, 0, s), (1, 0, 0))
    nipple = lathe([(59.2, 0), (59.2, 5.0), (62.0, 5.0), (62.0, 3.0), (67.4, 3.0), (68.0, 3.6), (69.2, 3.4),
                    (70.0, 2.4), (70.0, 1.4), (63.0, 1.4), (63.0, 0)], (0, 0, s), (1, 0, 0))
    rod = cyl((24.0, 0, s), (35.0, 0, s), 2.0)
    screws = []
    for y in (-9.4, 9.4):
        head = lathe([(34.6, 0), (34.6, 3.3), (35.8, 3.3), (36.8, 2.4), (36.8, 0)], (0, y, s), (1, 0, 0))
        screws.append(one(head - box(36.0, 38.0, y - 0.5, y + 0.5, s - 4, s + 4), "vacuum screw"))
    turn = lambda shape: spun(shape, VAC_DEG)
    return [Body(mesh(turn(plate), 0.3), "steel_zinc"), Body(mesh(turn(can), 0.42, 0.12), "steel_zinc"),
            Body(mesh(turn(nipple), 0.4), "brass"), Body(mesh(turn(rod), 0.4), "steel_polished"),
            Body(mesh(turn(group(screws)), 0.4), "steel_dark")]


# ========================================================== dust shield, rotor
def dust_shield():
    body = lathe([(197.4, 8.0), (197.4, 27.9), (199.0, 28.0), (199.7, 27.2), (199.0, 26.2), (198.8, 24.4),
                  (198.8, 17.0), (199.5, 16.2), (199.5, 14.6), (198.8, 13.8), (198.8, 11.0), (201.8, 10.4),
                  (201.8, 8.0)])
    return [Body(mesh(body, 0.42, 0.12), "plastic_black")]


def rotor():
    hub = lathe([(202.2, 6.05), (202.2, 10.4), (203.0, 11.2), (212.4, 10.2), (213.0, 9.4), (213.0, 0),
                 (210.1, 0), (210.1, 6.05)])
    skirt = ring(203.2, 205.2, 20.5, 10.0)

    def slab(points, s0, s1):
        wire = bd.Wire.make_polygon([V(x, y, s0) for x, y in points], close=True)
        return bd.Solid.extrude(bd.Face(wire), V(0, 0, s1 - s0))

    arm = slab([(4, -8.0), (24.0, -4.6), (25.4, -3.4), (25.4, 3.4), (24.0, 4.6), (4, 8.0)], 208.4, 213.0)
    # housing of the centrifugal rev limiter, opposite the arm
    limiter = slab([(-4, 9.0), (-18.5, 7.5), (-20.5, 5.0), (-20.5, -5.0), (-18.5, -7.5), (-4, -9.0)], 204.0, 212.6)
    limiter = safe_fillet(limiter, list(limiter.edges().filter_by(bd.Axis.Z)), 1.6)
    body = union([hub, skirt, arm, limiter], "rotor")
    body = cut(body, [cyl((-14.5, 0, 210.0), (-14.5, 0, 216.0), 4.2),
                      cyl((0, 0, 196.0), (0, 0, 210.1), 6.05)], "rotor pocket")
    flat = box(5.0, 7.0, -4.0, 4.0, 202.0, 210.0)
    flat = one(spun(flat, 180.0) & cyl((0, 0, 200), (0, 0, 211), 6.1), "rotor key")
    body = union([body, flat], "rotor key")
    strip = slab([(0.0, -3.0), (23.0, -3.0), (25.9, -1.9), (25.9, 1.9), (23.0, 3.0), (0.0, 3.0)], 212.95, 213.9)
    button = cyl((0, 0, 212.9), (0, 0, 214.2), 3.4)
    contact = union([strip, button], "rotor contact")
    weight = lathe([(209.8, 0), (209.8, 3.6), (212.0, 3.6), (212.8, 2.6), (212.8, 0)], (-14.5, 0, 0))
    return [Body(mesh(spun(body, ROTOR_DEG), 0.4, 0.1), "plastic_red"),
            Body(mesh(spun(contact, ROTOR_DEG), 0.35), "brass"),
            Body(mesh(spun(weight, ROTOR_DEG), 0.35), "brass")]


# ======================================================================= cap
CENTRE_TOP = 242.0
TOWER_TOP = 240.0


def tower(top):
    return lathe([(217.0, 0), (217.0, 10.4), (219.8, 10.2), (222.0, 8.9), (226.0, 8.2), (top - 0.8, 8.2),
                  (top, 7.4), (top, 0)])


def cap():
    shell = lathe([
        (199.9, 37.6), (199.9, 41.6), (201.2, 42.2), (202.6, 42.0), (203.4, 40.9), (212.0, 40.4), (214.8, 39.4),
        (217.2, 37.6), (219.2, 36.2), (220.0, 34.6), (220.0, 0), (216.0, 0), (216.0, 35.4), (214.0, 37.6)])
    angles = [TOWER_DEG[n] for n in sorted(TOWER_DEG)]
    parts = [shell, tower(CENTRE_TOP)]
    parts += [tower(TOWER_TOP).moved(bd.Location(pol(TOWER_R, a))) for a in angles]
    for a in angles:
        parts.append(spun(box(7.0, 20.0, -1.3, 1.3, 219.4, 225.4), a))     # webs to the centre tower
    for a in CLIP_DEG:                                                      # ledges for the clips
        ledge = box(38.0, 42.6, -6.5, 6.5, 208.6, 213.8)
        ledge = one(ledge - cyl((0, 0, 190), (0, 0, 230), 39.6), "ledge")
        parts.append(spun(ledge, a))
    body = union(parts, "cap")
    tools = [cyl((0, 0, CENTRE_TOP - 15), (0, 0, CENTRE_TOP + 1), 4.4)]
    tools += [cyl(pol(TOWER_R, a, TOWER_TOP - 15), pol(TOWER_R, a, TOWER_TOP + 1), 4.4) for a in angles]
    body = cut(body, tools, "cap sockets")
    # tongue that drops into the notch in the distributor rim
    key = union([box(30.0, 37.8, -2.3, 2.3, 199.9, 206.0), box(30.0, 32.4, -2.3, 2.3, 196.0, 200.5)], "cap key")
    body = union([body, spun(key, 120.0)], "cap with key")
    inserts = [cyl((0, 0, CENTRE_TOP - 15), (0, 0, CENTRE_TOP - 12), 4.4)]
    inserts += [cyl(pol(TOWER_R, a, TOWER_TOP - 15), pol(TOWER_R, a, TOWER_TOP - 12), 4.4) for a in angles]
    posts = []
    for a in angles:
        posts.append(spun(box(26.4, 29.4, -2.4, 2.4, 209.8, 216.1), a))
    brush = cyl((0, 0, 214.2), (0, 0, 216.1), 3.2)
    return [Body(mesh(body, 0.34, 0.09), "plastic_black"), Body(mesh(group(inserts), 0.7, 0.14), "brass"),
            Body(mesh(group(posts), 0.4), "al_machined"), Body(mesh(brush, 0.35), "steel_dark")]


def cap_clip():
    """Authored at angle 0 in the distributor frame."""
    strap = thick_line([(31.7, 178.4), (34.0, 178.4), (36.8, 182.6), (42.6, 196.0), (43.3, 200.0),
                        (43.3, 214.4), (42.4, 215.3), (39.8, 215.3)], 1.0, 7.0)
    pivot = cyl((31.4, -4.9, 178.5), (31.4, 4.9, 178.5), 1.5)
    boss = cyl((43.3, -2.2, 206.0), (43.3, 2.2, 206.0), 0.7)
    return [Body(mesh(group([strap, pivot, boss]), 0.4), "steel_zinc")]


# ============================================================ cap-end connector
SUPPRESSOR_BASE = 231.0
CABLE_START_S = SUPPRESSOR_BASE + 31.4


def suppressor():
    """Shielded connector that plugs onto a cap tower; authored along local Z
    from the base of its socket."""
    sleeve = lathe([(0, 8.25), (0, 9.2), (0.8, 9.8), (4.0, 9.8), (4.6, 9.2), (7.0, 9.2), (7.6, 9.8), (18.6, 9.8),
                    (18.6, 0), (9.3, 0), (9.3, 8.25)])
    band = lathe([(18.5, 0), (18.5, 10.0), (21.6, 10.0), (22.2, 9.2), (22.2, 0)])
    boot = lathe([(22.1, 0), (22.1, 8.8), (24.0, 8.0), (29.0, 5.8), (31.4, 5.0), (31.4, 0)])
    return [Body(mesh(sleeve, 0.3), "plastic_black"), Body(mesh(band, 0.35), "steel_zinc"),
            Body(mesh(boot, 0.35), "rubber")]


# ============================================================== plug connector
PT, PD = V(*S.PLUG_TIP), V(*S.PLUG_DIR).normalized()
CORNER_S = 148.0
ELBOW_RUN = 20.0
GLAND = 8.0
# elbow exit directions, cylinder frame: "a" towards cylinder -Z, "b" towards +Z
ELBOW = {"a": V(0.45, 0.15, -0.88).normalized(), "b": V(0.45, 0.18, 0.875).normalized()}
VARIANT = {1: "a", 2: "a", 3: "a", 4: "a", 5: "a", 6: "b"}


def on_plug(s):
    return PT + PD * s


def connector_exit(n):
    """(point, direction) where cylinder n's cable leaves its connector, engine frame."""
    e = ELBOW[VARIANT[n]]
    p = on_plug(CORNER_S) + e * (ELBOW_RUN + GLAND)
    return V(*L.to_engine(n, tuple(p))), V(*L.dir_to_engine(n, tuple(e)))


def plug_connector_body():
    """Everything below the elbow: the same for all six."""
    axis = (tuple(PT), tuple(PD))
    nose = lathe([(52.0, 4.25), (52.0, 4.9), (52.8, 5.35), (58.3, 5.35), (58.3, 4.25)], *axis)
    boot = lathe([(58.0, 0), (58.0, 8.0), (61.6, 11.0), (66.0, 11.0), (66.9, 10.0), (68.3, 10.0), (69.2, 11.0),
                  (72.0, 11.0), (72.9, 10.0), (74.3, 10.0), (75.2, 11.0), (85.5, 11.0), (89.6, 9.8),
                  (93.0, 8.6), (93.0, 0)], *axis)
    boot = one(boot - cyl(tuple(on_plug(55.0)), tuple(on_plug(58.4)), 4.25), "boot socket")
    screen = lathe([(92.6, 0), (92.6, 9.3), (97.0, 9.3), (97.6, 8.4), (123.6, 8.4), (124.2, 9.3), (130.0, 9.3),
                    (130.6, 8.4), (130.6, 0)], *axis)
    # rubber seal filling the opening in the air shroud / engine tin (flat sheets)
    slab = box(150, 320, 103.7, 108.45, -20, 200)
    lip = box(150, 320, 108.4, 110.7, -20, 200)
    seal = (cyl(tuple(on_plug(100)), tuple(on_plug(160)), 16.8) & slab)
    brim = (cyl(tuple(on_plug(100)), tuple(on_plug(160)), 18.3) & lip)
    seal = union([one(seal, "seal"), one(brim, "seal brim")], "seal")
    seal = one(seal - cyl(tuple(on_plug(90)), tuple(on_plug(170)), 8.35), "seal bore")
    # notched round what stands on the sheet nearby: the next runner's collar,
    # the bead along the shroud edge and the front tin's body seal
    seal = one(seal.cut(cyl((232.0, 107.9, 109.0), (232.0, 120.0, 109.0), 29.7),
                        cyl((259.4, 107.6, -40.0), (259.4, 107.6, 220.0), 2.7),
                        cyl((150.0, 107.0, 103.6), (330.0, 107.0, 103.6), 3.5)), "seal notches")

    return [Body(mesh(nose, 0.4, 0.08), "steel_dark"), Body(mesh(boot, 0.38, 0.09), "rubber"),
            Body(mesh(screen, 0.38, 0.09), "steel_forged"), Body(mesh(seal, 0.34, 0.09), "rubber")]


def plug_connector_elbow(variant):
    e = ELBOW[variant]
    corner = on_plug(CORNER_S)
    edges = bent_edges([tuple(on_plug(130.0)), tuple(corner), tuple(corner + e * ELBOW_RUN)], 11.0, "elbow")
    elbow = rod_along(edges, 8.4)
    end = corner + e * ELBOW_RUN
    collar = lathe([(-5.0, 0), (-5.0, 8.6), (-4.4, 9.2), (-0.4, 9.2), (0.2, 8.6), (0.2, 0)], tuple(end), tuple(e))
    gland = lathe([(0, 0), (0, 7.4), (2.4, 7.0), (6.4, 5.2), (GLAND, 4.9), (GLAND, 0)], tuple(end), tuple(e))
    return [Body(mesh(group(elbow + [collar]), 0.4, 0.1), "plastic_black"),
            Body(mesh(gland, 0.45, 0.1), "rubber")]


# ===================================================================== cables
LEAD_R = 4.1
FERRULE_R = 4.9
BEND = 30.0


def tower_point(deg, s):
    if deg is None:
        return to_engine((0.0, 0.0, s))
    return to_engine(pol(TOWER_R, deg, s))


def cable_path(n):
    """Centre line of cylinder n's lead: from its plug connector to the cap."""
    exit_p, e = connector_exit(n)
    cap_start = tower_point(TOWER_DEG[n], CABLE_START_S)
    out = [exit_p, exit_p + e * 17.0]
    out += [V(*p) for p in ROUTE[n]]
    out += [cap_start + D * CAP_RUN.get(n, 17.0), cap_start]
    return [tuple(p) for p in out]


def _out(n, s):
    return tuple(tower_point(TOWER_DEG[n], s))


# Waypoints between the connector and the cap, engine frame.
# Left bank: along the outer side of the engine, one beside the other.
# Right bank: up beside the coil, over the fan end of the shroud, down outside
# the right-hand runners.
ROUTE = {
    1: [(-291.0, 131.0, 60.0), (-291.0, 132.0, 195.0), (-272.0, 133.0, 240.0)],
    2: [(-301.0, 134.0, -62.0), (-301.0, 136.0, 160.0), (-280.0, 156.0, 203.0)],
    3: [(-311.0, 132.0, -180.0), (-311.0, 121.0, 150.0), (-256.0, 119.0, 202.0)],
    4: [(292.0, 134.0, 188.0), (293.0, 136.0, 112.0), (293.0, 200.0, 102.0), (293.0, 265.0, 102.0),
        (200.0, 265.0, 124.0), (-246.0, 265.0, 124.0), (-246.0, 265.0, 192.0), (-266.0, 160.0, 192.0)],
    5: [(298.0, 134.0, 58.0), (303.0, 190.0, 66.0), (303.0, 265.0, 112.0),
        (210.0, 265.0, 133.0), (-236.0, 265.0, 133.0), (-236.0, 265.0, 205.0), (-256.0, 126.0, 231.0)],
    6: [(310.0, 136.0, 68.0), (314.0, 142.0, 110.0), (312.0, 265.0, 122.0),
        (220.0, 265.0, 142.0), (-226.0, 265.0, 142.0), (-226.0, 265.0, 214.0), (-258.0, 186.0, 241.0)],
}
CAP_RUN = {3: 5.0, 5: 5.0}        # straight run out of the lower cap connectors


def cable(points, label):
    edges = bent_edges(points, BEND, label)
    core = rod_along(edges, LEAD_R)
    ends = []
    for a, b in ((points[0], points[1]), (points[-1], points[-2])):
        a, d = V(*a), V(*b) - V(*a)
        long = min(10.4, d.length + 1.0)              # no longer than the straight run
        d = d.normalized()
        ends.append(cyl(tuple(a + d * 0.4), tuple(a + d * long), FERRULE_R))
    return [Body(mesh(group(core), 0.64, 0.34), "steel_dark"), Body(mesh(group(ends), 0.55, 0.14), "steel_zinc")]


def point_on(n, axis, value, pick=0):
    """Where lead n crosses the plane axis = value (the pick-th crossing)."""
    hits = []
    for edge in bent_edges(cable_path(n), BEND):
        a, b = edge.position_at(0), edge.position_at(1)
        va, vb = getattr(a, axis), getattr(b, axis)
        if edge.geom_type == bd.GeomType.LINE and (va - value) * (vb - value) < 0:
            hits.append((a + (b - a) * ((value - va) / (vb - va)), (b - a).normalized()))
    if not hits:
        raise RuntimeError(f"ignition: lead {n} has no straight run through {axis}={value}")
    return hits[pick]


HOLDERS = {1: ((1, 2, 3), "Z", 105.0), 2: ((2, 3), "Z", -10.0), 3: ((4, 5, 6), "X", -90.0),
           4: ((4, 5, 6), "X", 95.0)}


def lead_holder(number):
    """Moulded comb snapped round neighbouring leads."""
    leads, axis, value = HOLDERS[number]
    hits = [point_on(n, axis, value) for n in leads]
    pts = [p for p, _ in hits]
    run = V(0, 0, 1) if axis == "Z" else V(1, 0, 0)
    pts.sort(key=lambda p: p.X if axis == "Z" else p.Z)
    across = (pts[-1] - pts[0])
    across = (across - run * across.dot(run)).normalized()
    up = run.cross(across).normalized()
    centre = (pts[0] + pts[-1]) * 0.5
    plane = bd.Plane(origin=tuple(centre), x_dir=tuple(across), z_dir=tuple(run))
    us = [((p - centre).dot(across), (p - centre).dot(plane.y_dir)) for p in pts]
    web = []
    for (u0, w0), (u1, w1) in zip(us, us[1:]):
        d = V(u1 - u0, w1 - w0, 0)
        side = V(-d.Y, d.X, 0).normalized() * 2.4
        quad = [V(u0, w0, -4) + side, V(u1, w1, -4) + side, V(u1, w1, -4) - side, V(u0, w0, -4) - side]
        web.append(bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(quad, close=True)), V(0, 0, 8)))
    eyes = [cyl((u, w, -4), (u, w, 4), 6.6) for u, w in us]
    body = union(eyes + web, "lead holder")
    tools = [cyl((u, w, -6), (u, w, 6), LEAD_R + 0.05) for u, w in us]
    tools += [box(u - 1.6, u + 1.6, w, w + 9.0, -6, 6) for u, w in us]       # snap-in slots
    body = one(body.cut(*tools), "lead holder slots")
    return [Body(mesh(body.moved(plane.location), 0.4), "plastic_black")]


# ======================================================================= coil
NB = V(*COIL_BOSS["normal"]).normalized()
TB = V(-NB.Y, NB.X, 0)
FACE = V(*COIL_BOSS["centre"])
COIL_LOC = bd.Plane(origin=tuple(FACE), x_dir=tuple(NB), z_dir=ZAXIS).location
COIL_OFF = 36.0                      # coil axis, out from the boss face
COIL_R = 25.0
HOLE_Y = COIL_BOSS["hole_spacing"] / 2
CAN_Z = (172.0, 258.0)               # engine z
TOWER_END_Z = 288.0
BOOT_END_Z = 299.0


def _cz(z):
    return z - FACE.Z


def coil_axis_point(z):
    return FACE + NB * COIL_OFF + V(0, 0, _cz(z))


def coil():
    ax = (COIL_OFF, 0, 0)
    z0, z1 = CAN_Z
    can = lathe([(_cz(z0), 0), (_cz(z0), 17.0), (_cz(z0 + 2.6), 22.6), (_cz(z0 + 5.0), COIL_R),
                 (_cz(z0 + 8.0), COIL_R), (_cz(z0 + 9.0), 24.2), (_cz(z0 + 11.0), 24.2), (_cz(z0 + 12.0), COIL_R),
                 (_cz(z1 - 6.0), COIL_R), (_cz(z1 - 5.0), 25.9), (_cz(z1 - 0.8), 25.9), (_cz(z1), 24.8),
                 (_cz(z1), 22.2), (_cz(z1 - 2.0), 22.2), (_cz(z1 - 2.0), 0)], ax)
    top = lathe([(_cz(z1 - 2.0), 0), (_cz(z1 - 2.0), 22.15), (_cz(z1 + 2.5), 21.8), (_cz(z1 + 5.0), 19.0),
                 (_cz(z1 + 7.0), 15.0), (_cz(z1 + 11.0), 11.4), (_cz(z1 + 13.0), 10.4), (_cz(z1 + 15.5), 10.4),
                 (_cz(z1 + 16.5), 9.0), (_cz(z1 + 19.0), 9.0), (_cz(z1 + 20.0), 10.2), (_cz(z1 + 22.0), 10.2),
                 (_cz(z1 + 23.0), 9.0), (_cz(TOWER_END_Z - 1.0), 8.8), (_cz(TOWER_END_Z), 8.0),
                 (_cz(TOWER_END_Z), 0)], ax)
    bosses, studs, nuts = [], [], []
    for y in (-14.5, 14.5):
        bosses.append(cyl((COIL_OFF, y, _cz(z1 - 2.0)), (COIL_OFF, y, _cz(z1 + 6.0)), 5.6))
        studs.append(cyl((COIL_OFF, y, _cz(z1 + 5.5)), (COIL_OFF, y, _cz(z1 + 14.0)), 2.2))
        nuts.append(ring(_cz(z1 + 6.0), _cz(z1 + 6.9), 4.8, 2.25, (COIL_OFF, y, 0)))
        nuts.append(hex_nut((COIL_OFF, y, _cz(z1 + 6.9)), ZAXIS, 7.4, 3.4, 2.2))
    top = union([top] + bosses, "coil insulator")
    top = cut(top, [cyl((COIL_OFF, 0, _cz(TOWER_END_Z - 12)), (COIL_OFF, 0, _cz(TOWER_END_Z + 1)), 4.4)],
              "coil socket")
    return [Body(mesh(can, 0.38, 0.12), "al_machined"), Body(mesh(top, 0.46, 0.13), "plastic_black"),
            Body(mesh(group(studs + nuts), 0.6, 0.12), "brass")]


def coil_clamp():
    z0, z1 = _cz(189.6), _cz(209.0)
    band = ring(z0, z1, COIL_R + 1.7, COIL_R + 0.05, (COIL_OFF, 0, 0))
    plate = box(0.02, 2.5, -21.0, 21.0, z0, z1)
    plate = safe_fillet(plate, list(plate.edges().filter_by(bd.Axis.X)), 5.0)
    web = box(2.2, COIL_OFF - COIL_R + 4.0, -6.4, 6.4, z0, z1)
    web = one(web - cyl((COIL_OFF, 0, z0 - 5), (COIL_OFF, 0, z1 + 5), COIL_R + 0.06), "clamp web")
    ears = [box(COIL_OFF + COIL_R + 0.5, COIL_OFF + COIL_R + 9.0, y0, y0 + 2.2, z0 + 2.0, z1 - 2.0)
            for y0 in (-3.6, 1.4)]
    body = union([band, plate, web] + ears, "coil clamp")
    zm = (z0 + z1) / 2
    xs = COIL_OFF + COIL_R + 5.6
    tools = [box(COIL_OFF + COIL_R - 3.0, COIL_OFF + COIL_R + 12.0, -1.4, 1.4, z0 - 2, z1 + 2),
             cyl((xs, -8, zm), (xs, 8, zm), 2.6)]
    tools += [cyl((-2, y, zm), (5, y, zm), 3.2) for y in (-HOLE_Y, HOLE_Y)]
    body = one(body.cut(*tools), "coil clamp cut")
    head = cyl((xs, -7.2, zm), (xs, -3.6, zm), 4.2)
    head = one(head - hex_prism((xs, -8.2, zm), (xs, -5.4, zm), 4.2), "pinch screw")
    screw = [head, cyl((xs, -3.6, zm), (xs, 3.6, zm), 2.5), hex_nut((xs, 3.6, zm), (0, 1, 0), 8.0, 3.8, 2.4)]
    return [Body(mesh(body, 0.34, 0.08), "paint_black"), Body(mesh(group(screw), 0.45, 0.08), "steel_zinc")]


def coil_stud():
    """M6 stud, authored on the boss face along local +X."""
    stud = lathe([(-11.0, 0), (-11.0, 2.4), (-10.4, 2.95), (9.9, 2.95), (10.5, 2.3), (10.5, 0)],
                 (0, 0, 0), (1, 0, 0))
    return [Body(mesh(stud, 0.45), "steel_dark")]


def coil_nut():
    flat = ring(2.52, 3.5, 5.9, 3.1, (0, 0, 0), (1, 0, 0))
    spring = spring_washer((3.52, 0, 0), (1, 0, 0), 5.0, 3.05, 1.2)
    nut = hex_nut((4.74, 0, 0), (1, 0, 0), 10.0, 4.2, 3.02)
    return [Body(mesh(flat, 0.35), "steel_zinc"), Body(mesh(spring, 0.4), "steel_dark"),
            Body(mesh(nut, 0.4), "steel_zinc")]


def coil_lead():
    ax = coil_axis_point(0.0)
    cx, cy = ax.X, ax.Y
    # rubber protection cap over the coil tower
    boot = lathe([(272.0, 10.45), (272.0, 13.4), (275.0, 14.6), (280.0, 13.6), (286.0, 13.0), (290.0, 10.0),
                  (294.0, 6.8), (BOOT_END_Z, 5.4), (BOOT_END_Z, 4.0), (TOWER_END_Z + 0.2, 4.0),
                  (TOWER_END_Z + 0.2, 9.0), (278.0, 10.45)], (cx, cy, 0))
    start = tower_point(None, CABLE_START_S + CENTRE_TOP - TOWER_TOP)
    path = [(cx, cy, BOOT_END_Z - 1.0), (cx, cy, 316.0), (-240.0, 220.0, 304.0), (-290.0, 172.0, 238.0),
            tuple(start + D * 24.0), tuple(start)]
    return [Body(mesh(boot, 0.45, 0.12), "rubber")] + cable(path, "coil lead")


# ================================================================= signal lead
def signal_lead():
    """Screened lead from the pickup to the plug of the ignition unit's harness."""
    p = lambda t: to_engine(pol(t, SIGNAL_DEG, 178.0))
    out_dir = (p(40.0) - p(30.0)).normalized()
    grommet = lathe([(33.02, 0), (33.02, 6.4), (35.0, 6.4), (36.4, 4.4), (41.0, 3.7), (41.0, 0)],
                    tuple(p(0.0)), tuple(out_dir))
    path = [tuple(p(37.0)), tuple(p(49.0)), (-192.0, 69.0, 197.0), (-214.0, 70.0, 202.0), (-232.0, 70.0, 202.0)]
    wire = rod_along(bent_edges(path, 12.0, "signal lead"), 3.0)
    end = V(-231.0, 70.0, 202.0)
    d = V(-1, 0, 0)
    shell = lathe([(0, 0), (0, 4.2), (6.0, 5.2), (8.0, 7.6), (24.0, 7.6), (25.0, 6.8), (27.0, 6.8), (27.0, 4.6),
                   (21.0, 4.6), (21.0, 0)], tuple(end), tuple(d))
    pins = [cyl(tuple(end + d * 20.0 + V(0, y, z)), tuple(end + d * 25.0 + V(0, y, z)), 0.9)
            for y, z in ((2.0, 0), (-1.0, 1.9), (-1.0, -1.9))]
    return [Body(mesh(group(wire), 0.64, 0.25), "rubber"), Body(mesh(grommet, 0.35), "rubber"),
            Body(mesh(shell, 0.35), "plastic_black"), Body(mesh(group(pins), 0.5), "brass")]


# ====================================================================== build
def build():
    check_firing_order()
    d = lambda node, bodies, loc=None: placed(node, bodies, DIST_LOC if loc is None else DIST_LOC * loc)
    out = [
        d("distributor", housing()),
        d("distributor-pickup", pickup()),
        d("distributor-shaft", shaft()),
        d("distributor-pinion", pinion()),
        d("distributor-pinion-pin", pinion_pin()),
        d("distributor-seal", seal_ring()),
        d("distributor-clamp", clamp()),
        d("distributor-clamp-nut", clamp_nut()),
        d("vacuum-unit", vacuum_unit()),
        d("dust-shield", dust_shield()),
        d("distributor-rotor", rotor()),
        d("distributor-cap", cap()),
    ]
    clip = cap_clip()
    for i, a in enumerate(CLIP_DEG):
        out.append(d(f"cap-clip_{i + 1}", clip, bd.Location((0, 0, 0), (0, 0, a))))
    out.append(placed("distributor-signal-lead", signal_lead()))

    sup = suppressor()
    for n in L.CYLINDERS:
        out.append(d(f"suppressor_c{n}", sup, bd.Location(pol(TOWER_R, TOWER_DEG[n], SUPPRESSOR_BASE))))
    out.append(d("suppressor_coil", sup, bd.Location((0, 0, SUPPRESSOR_BASE + CENTRE_TOP - TOWER_TOP))))

    common = plug_connector_body()
    shapes = {k: common + plug_connector_elbow(k) for k in ELBOW}
    for n in L.CYLINDERS:
        out.append(placed(f"plug-connector_c{n}", shapes[VARIANT[n]], L.cyl_location(n)))
        out.append(placed(f"plug-lead_c{n}", cable(cable_path(n), f"lead {n}")))
    for k in HOLDERS:
        out.append(placed(f"lead-holder_{k}", lead_holder(k)))

    out.append(placed("ignition-coil", coil(), COIL_LOC))
    out.append(placed("coil-clamp", coil_clamp(), COIL_LOC))
    stud, nut = coil_stud(), coil_nut()
    for i, y in enumerate((-HOLE_Y, HOLE_Y)):
        loc = COIL_LOC * bd.Location((0, y, 0))
        out.append(placed(f"coil-stud_{i + 1}", stud, loc))
        out.append(placed(f"coil-nut_{i + 1}", nut, loc))
    out.append(placed("coil-lead", coil_lead()))
    return out
