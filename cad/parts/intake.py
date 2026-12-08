"""US K-Jetronic induction and fuel system (module `intake`), engine frame.

Air path: lid snorkel -> panel filter (left) -> under the air-flow sensor
(right of centre) -> up past the sensor plate -> ribbed rubber boot ->
throttle body (flywheel end) -> plenum in the moulded air box -> six runners
-> intake ports. The fuel distributor rides on the sensor casting and feeds one
injector per runner.

Runners, gaskets, nuts, couplers and injectors are authored once in the
cylinder frame of the RIGHT bank and placed with layout.cyl_location(), which
turns them half a turn for the left bank: cylinders 4/3, 5/2 and 6/1 share a
runner, so each mesh is stored once.

Positions are modelling choices that follow the factory parts drawings
(illustrations 106-00 and 107-xx); they are not factory dimensions.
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

import layout
from lib import Body, box, cyl, hex_prism, placed, revolve_profile, safe_chamfer, safe_fillet
from parts.head import flange_outline

V = bd.Vector
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)

# ------------------------------------------------------------------ layout
PORT_X = 232.0
PORT_Z = -9.0                    # cylinder frame
STUD_Z = (19.0, -37.0)           # cylinder frame
GASKET_Y = (84.0, 84.8)
FLANGE_Y = 93.8                  # top of the runner flange
RUN_Y = 224.0                    # runner / air box stub centre line
RUN_R, RUN_RI = 22.2, 19.0
# air box stub, z relative to the cylinder (right-bank cylinder frame)
STUB_DZ = {4: -55.4, 5: -9.4, 6: 36.6}
PAIR = {4: 4, 3: 4, 5: 5, 2: 5, 6: 6, 1: 6}      # cylinder -> shared shape
COUPLER_X = (100.0, 138.0)
COUPLER_R = 26.2

INJ_ANGLE = math.degrees(math.atan2(0.47, 0.883))
INJ_D = (math.sin(math.radians(INJ_ANGLE)), math.cos(math.radians(INJ_ANGLE)), 0.0)

AFM = (48.0, 18.0)               # (x, z) of the sensor plate axis
FD = (143.0, 18.0)               # (x, z) of the fuel distributor
TB = (8.0, -92.0)                # (x, z) of the throttle bore
MOUTH_Y = 286.0                  # top of the sensor funnel and of the throttle neck
LINE_R = 3.0

# fuel distributor outlets on top (x, z), one per cylinder
FD_OUT = {1: (146.0, 43.0), 2: (132.0, 40.0), 3: (121.0, 28.0),
          4: (160.0, 36.0), 5: (170.0, 14.0), 6: (158.0, -4.0)}
# side ports facing the flywheel end (x, y); all end at z = PORT_END_Z
FD_PORT = {"cold": (124.0, 276.0), "control": (137.0, 276.0), "wur": (150.0, 276.0),
           "freq": (164.0, 276.0), "supply": (158.0, 295.0), "return": (140.0, 295.0)}
PORT_END_Z = -26.0


# ------------------------------------------------------------------ helpers
def add(p, d, s=1.0):
    return tuple(a + b * s for a, b in zip(p, d))


def one(x, label=""):
    """The single solid of a boolean result (warns if it fell apart)."""
    solids = x.solids() if hasattr(x, "solids") else [s for item in x for s in item.solids()]
    solids = sorted(solids, key=lambda s: -s.volume)
    if not solids:
        raise ValueError(f"{label}: boolean produced nothing")
    if len(solids) > 1 and solids[1].volume > 5.0:
        print(f"  note: {label}: {len(solids)} solids, extras {[round(s.volume) for s in solids[1:5]]}")
    return solids[0]


def union(shapes, label=""):
    shapes = list(shapes)
    return one(shapes[0].fuse(*shapes[1:]), label) if len(shapes) > 1 else shapes[0]


def cut(shape, tools, label=""):
    for t in tools:
        shape = one(shape - t, label)
    return shape


def group(shapes):
    return bd.Compound(children=list(shapes))


def mesh(shape, angular=0.3, linear=0.05):
    """lib.premesh with a looser sag. The exporter re-meshes anything recorded
    as coarser than 0.05 mm, which makes torus bends enormous, so the recorded
    deflection is tightened to keep this triangulation."""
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
            # a seam edge keeps a second polygon, reached by reversing it
            for e in (edge, TopoDS.Edge(edge.Reversed())):
                poly = BRep_Tool.PolygonOnTriangulation_s(e, tri, loc)
                if poly is not None:
                    poly.Deflection(0.001)
            edges.Next()
    return shape


def bent_wire(pts, radius):
    """Polyline whose corners are rounded with circular bends, like bent tube."""
    pts = [V(*p) for p in pts]
    edges, cur, used = [], pts[0], 0.0
    for i in range(1, len(pts) - 1):
        p = pts[i]
        d1, d2 = (p - pts[i - 1]).normalized(), (pts[i + 1] - p).normalized()
        theta = math.acos(max(-1.0, min(1.0, d1.dot(d2))))
        if theta < 1e-3:
            used = 0.0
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
        cur, used = b, t
    edges.append(bd.Edge.make_line(cur, pts[-1]))
    return bd.Wire(edges)


def pipe(pts, r, bend, ri=None):
    """Round bar (or tube if ri) along a bent path, built from true cylinder
    and torus segments: a free sweep turns skew bends into heavy B-splines."""
    segments = []
    for edge in bent_wire(pts, bend).edges():
        start, tan = edge.position_at(0), edge.tangent_at(0)
        plane = bd.Plane(origin=start, z_dir=tan)
        outer = bd.Wire([bd.Edge.make_circle(r, plane)])
        face = bd.Face(outer, [bd.Wire([bd.Edge.make_circle(ri, plane)])]) if ri else bd.Face(outer)
        if edge.geom_type == bd.GeomType.LINE:
            segments.append(bd.Solid.extrude(face, edge.position_at(1) - start))
        else:
            centre = edge.arc_center
            axis = (start - centre).cross(tan).normalized()
            angle = math.degrees(edge.length / edge.radius)
            segments.append(bd.Solid.revolve(face, angle, bd.Axis(centre, axis)))
    return union(segments, "pipe")


def loft_in_order(wires, ruled=True):
    """Loft sections exactly as parametrised. The default compatibility pass
    fails once the sections turn through more than a right angle."""
    from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
    builder = BRepOffsetAPI_ThruSections(True, ruled)
    builder.CheckCompatibility(False)
    for w in wires:
        builder.AddWire(w.wrapped)
    builder.Build()
    return bd.Solid(builder.Shape())


def rr_wire(y, x0, x1, z0, z1, r):
    """Rounded rectangle in a horizontal plane."""
    r = min(r, (x1 - x0) / 2 - 0.01, (z1 - z0) / 2 - 0.01)
    c = r * (1 - math.cos(math.pi / 4))
    P = lambda x, z: V(x, y, z)
    L, A = bd.Edge.make_line, bd.Edge.make_three_point_arc
    return bd.Wire([
        L(P(x0 + r, z0), P(x1 - r, z0)), A(P(x1 - r, z0), P(x1 - c, z0 + c), P(x1, z0 + r)),
        L(P(x1, z0 + r), P(x1, z1 - r)), A(P(x1, z1 - r), P(x1 - c, z1 - c), P(x1 - r, z1)),
        L(P(x1 - r, z1), P(x0 + r, z1)), A(P(x0 + r, z1), P(x0 + c, z1 - c), P(x0, z1 - r)),
        L(P(x0, z1 - r), P(x0, z0 + r)), A(P(x0, z0 + r), P(x0 + c, z0 + c), P(x0 + r, z0)),
    ])


def rr(x0, x1, y0, y1, z0, z1, r, draft=0.0):
    """Rounded-corner slab, y0..y1; `draft` shrinks the top face on every side."""
    a = rr_wire(y0, x0, x1, z0, z1, r)
    if not draft:
        return bd.Solid.extrude(bd.Face(a), V(0, y1 - y0, 0))
    b = rr_wire(y1, x0 + draft, x1 - draft, z0 + draft, z1 - draft, max(1.0, r - draft * 0.5))
    return bd.Solid.loft([a, b], True)


def vcyl(x, z, y0, y1, r, r1=None):
    return cyl((x, y0, z), (x, y1, z), r, r1)


def rev(profile, origin, direction):
    return revolve_profile(profile, origin, direction)


def ring(p, d, r_out, r_in, h):
    return rev([(0, r_in), (0, r_out), (h, r_out), (h, r_in)], p, d)


def hexnut(p, d, af, h, bore=0.0):
    """Chamfered hexagon from p along d."""
    n = V(*d).normalized()
    p = V(*p)
    r = af / 2
    body = hex_prism(tuple(p), tuple(p + n * h), af)
    cone = rev([(0, 0), (0, r * 1.02), (h * 0.2, r * 1.22), (h * 0.8, r * 1.22), (h, r * 1.02), (h, 0)], tuple(p), tuple(n))
    body = one(body & cone, "hex")
    if bore:
        body = one(body - cyl(tuple(p - n), tuple(p + n * (h + 1)), bore), "hex bore")
    return body


def bolt(p, d=Y, af=8.0, h=4.0, washer=5.6):
    """Washer and hex head sitting on a face at p, pointing along d."""
    w = rev([(0, 0), (0, washer), (1.1, washer), (1.1, 0)], p, d)
    return union([w, hexnut(add(p, d, 1.0), d, af, h)], "bolt")


def capscrew(p, d=Y, r=4.6, h=5.0):
    """Socket-head screw."""
    head = rev([(0, 0), (0, r), (h - 0.7, r), (h, r - 0.7), (h, 0)], p, d)
    return one(head - hex_prism(add(p, d, h - 3.0), add(p, d, h + 1), r * 0.95), "capscrew")


# ---- hose clamps (one shape per radius, shared between all instances) ----
_CLAMPS = {}


def clamp_shapes(r, width=9.0):
    """Worm-drive clamp around the local X axis, screw housing towards +Y."""
    key = (round(r, 2), width)
    if key not in _CLAMPS:
        t = 0.9
        band = ring((-width / 2, 0, 0), X, r + t, r, width)
        # the free end of the band lies over the band beside the housing
        tail = ring((-width / 2 + 0.6, 0, 0), X, r + 2 * t, r + t - 0.02, width - 1.2)
        keep = box(-width, width, 0.0, r + 6, -min(r * 0.9, 20.0), 0.0)
        tail = one(tail & keep, "clamp tail")
        hw = min(7.0, r * 0.75)
        house = box(-width / 2 - 0.4, width / 2 + 0.4, r + 0.2, r + 5.4, -hw, hw * 0.8)
        house = safe_chamfer(house, [e for e in house.edges() if e.center().Y > r + 5.0], 1.2)
        house = one(house - cyl((-width, 0, 0), (width, 0, 0), r + 0.02), "clamp house")
        band = union([band, tail, house], "clamp band")
        screw = union([
            cyl((0, r + 2.9, hw * 0.8 - 0.02), (0, r + 2.9, hw * 0.8 + 1.4), 3.4),
            hexnut((0, r + 2.9, hw * 0.8 + 1.38), Z, 5.6, 3.4),
        ], "clamp screw")
        slot = box(-0.55, 0.55, r - 1, r + 7, hw * 0.8 + 3.2, hw * 0.8 + 6)
        screw = one(screw - slot, "clamp screw slot")
        _CLAMPS[key] = [Body(mesh(band, 0.26), "steel_polished"), Body(mesh(screw, 0.4), "steel_zinc")]
    return _CLAMPS[key]


def clamp_location(centre, axis, radial):
    a, r = V(*axis).normalized(), V(*radial)
    r = (r - a * r.dot(a)).normalized()
    return bd.Plane(origin=centre, x_dir=a, z_dir=a.cross(r)).location


def clamp_copy(r, centre, axis, radial, width=8.0):
    """Clamp bodies moved into place, for clamps that belong to a hose node."""
    loc = clamp_location(centre, axis, radial)
    return [Body(b.shape.moved(loc), b.material) for b in clamp_shapes(r, width)]


def merge_materials(bodies):
    by = {}
    for b in bodies:
        by.setdefault(b.material, []).append(b.shape)
    return [Body(s[0] if len(s) == 1 else group(s), m) for m, s in by.items()]


# ------------------------------------------------------------------ runners
def runner_points(dz, y0=FLANGE_Y, x_end=118.0):
    return [(PORT_X, y0, PORT_Z), (PORT_X, 115.0, PORT_Z), (PORT_X, RUN_Y, dz), (x_end, RUN_Y, dz)]


RUNNER_BENDS = [60.0, 56.0]


def injector_seat(n):
    """Injector tip in the cylinder frame of the shared (right-bank) runner."""
    dz = STUB_DZ[PAIR[n]]
    return (PORT_X + 4.0, 125.0, PORT_Z + (125.0 - 115.0) / (RUN_Y - 115.0) * (dz - PORT_Z))


def flange_slab(y0, y1):
    face = bd.Face(flange_outline("in")).moved(bd.Location((0, y0, 0)))
    return bd.Solid.extrude(face, V(0, y1 - y0, 0))


def runner(key):
    dz = STUB_DZ[key]
    outer = pipe(runner_points(dz), RUN_R, RUNNER_BENDS)
    flange = flange_slab(GASKET_Y[1], FLANGE_Y)
    flange = safe_chamfer(flange, [e for e in flange.edges() if abs(e.center().Y - FLANGE_Y) < 0.01], 1.2)
    # cast blend where the tube stands on the flange
    collar = rev([(0, 0), (0, 26.0), (2.2, 25.2), (4.6, 23.4), (9.0, RUN_R - 0.05), (9.0, 0)],
                 (PORT_X, FLANGE_Y - 0.6, PORT_Z), Y)
    bead = rev([(0, 20.6), (0, RUN_R), (0.9, 23.6), (3.1, 23.6), (4.0, RUN_R), (4.0, 20.6)], (122.0, RUN_Y, dz), X)
    tip = injector_seat(key)
    boss = rev([(20.0, 0), (20.0, 12.6), (36.0, 12.2), (44.0, 11.6), (44.0, 13.0), (47.2, 13.0), (48.0, 12.2), (48.0, 0)],
               tip, INJ_D)
    # raised pad for the line bracket on the flat run
    pad = vcyl(158.0, dz, RUN_Y + RUN_R - 5.0, RUN_Y + RUN_R + 2.4, 7.0, 6.0)
    # parting-line rib along the top of the flat run
    rib = box(140.0, 176.0, RUN_Y + RUN_R - 1.2, RUN_Y + RUN_R + 0.9, dz - 1.3, dz + 1.3)
    body = union([outer, flange, collar, bead, boss, pad, rib], f"runner {key}")
    bore = pipe(runner_points(dz, y0=GASKET_Y[0] - 8.0, x_end=108.0), RUN_RI, RUNNER_BENDS)
    tools = [
        bore,
        cyl(add(tip, INJ_D, 8.0), add(tip, INJ_D, 39.0), 7.1),
        cyl(add(tip, INJ_D, 37.9), add(tip, INJ_D, 54.0), 9.8),
        vcyl(158.0, dz, RUN_Y + RUN_R - 3.0, RUN_Y + RUN_R + 4.0, 2.6),
    ]
    # nut clearances may thin the tube but never reach the bore
    wall = pipe(runner_points(dz, y0=GASKET_Y[0] - 8.0, x_end=108.0), RUN_RI + 1.5, RUNNER_BENDS)
    for sz in STUD_Z:
        tools.append(vcyl(PORT_X, sz, GASKET_Y[0], FLANGE_Y + 0.1, 4.4))
        tools.append(one(vcyl(PORT_X, sz, FLANGE_Y, 111.0, 8.7) - wall, "spot face"))
    body = cut(body, tools, f"runner {key}")
    return mesh(body, 0.22, 0.06)


def intake_gasket():
    g = flange_slab(*GASKET_Y)
    g = cut(g, [vcyl(PORT_X, PORT_Z, 80, 90, 19.4)] + [vcyl(PORT_X, z, 80, 90, 4.5) for z in STUD_Z], "gasket")
    return mesh(g, 0.2)


def runner_nut():
    """Washer + M8 nut, origin on the flange face, stud along +Y."""
    washer = ring((0, 0, 0), Y, 7.4, 4.2, 1.5)
    nut = hexnut((0, 1.5, 0), Y, 12.8, 6.4, 4.05)
    return mesh(union([washer, nut], "runner nut"), 0.3)


def coupler():
    s0 = COUPLER_X[0]
    prof = [(0, 22.35), (0, 25.4), (1.0, COUPLER_R), (37.0, COUPLER_R), (38.0, 25.4), (38.0, 22.35),
            (26.4, 22.35), (26.0, 23.75), (22.0, 23.75), (21.6, 22.35),
            (12.4, 22.35), (12.0, 23.75), (8.0, 23.75), (7.6, 22.35)]
    return mesh(rev(prof, (s0, RUN_Y, 0.0), X), 0.2, 0.06)


def injector():
    """Origin at the spray tip, axis +Y. Insulating sleeve sits in the boss."""
    brass = union([
        rev([(0, 0), (0, 2.4), (3.0, 3.4), (7.0, 3.4), (8.2, 5.2), (14.0, 6.0), (29.4, 6.0), (29.4, 5.0),
             (33.8, 5.0), (33.8, 6.0), (38.0, 6.0), (38.0, 0)], (0, 0, 0), Y),
        rev([(37.9, 0), (37.9, 5.9), (50.2, 5.9), (50.2, 7.6), (56.0, 7.6), (57.0, 6.6), (58.0, 0)], (0, 0, 0), Y),
    ], "injector body")
    oring = rev([(29.5, 5.0), (29.5, 6.4), (30.4, 7.0), (32.8, 7.0), (33.7, 6.4), (33.7, 5.0)], (0, 0, 0), Y)
    sleeve = rev([(38.1, 6.0), (38.1, 9.6), (48.6, 9.6), (49.2, 10.8), (51.4, 10.8), (52.0, 10.0), (52.0, 7.7),
                  (50.1, 7.7), (50.1, 6.0)], (0, 0, 0), Y)
    zinc = union([hexnut((0, 57.0, 0), Y, 13.0, 8.0), vcyl(0, 0, 64.8, 74.0, 4.4)], "injector hex")
    zinc = one(zinc - sleeve, "injector hex")
    brass = one(brass - sleeve - zinc, "injector body")
    return [Body(mesh(brass, 0.3), "brass"), Body(mesh(oring, 0.3), "rubber"),
            Body(mesh(sleeve, 0.3), "plastic_black"), Body(mesh(zinc, 0.3), "steel_zinc")]


# ------------------------------------------------------------------ air box
STUB_Z = {s: [layout.to_engine(n, (PORT_X, RUN_Y, STUB_DZ[PAIR[n]]))[2] for n in cyls]
          for s, cyls in ((-1, (1, 2, 3)), (1, (4, 5, 6)))}
TRAY = (-198.0, -44.0, -118.0, 102.0)      # x0, x1, z0, z1 of the filter tray
TRAY_Y = (264.0, 278.0)


def stub(s, z):
    """One runner connection, s = -1 left, +1 right."""
    return rev([(0, 0), (0, RUN_R), (28.0, RUN_R), (28.9, 23.6), (31.1, 23.6), (32.0, RUN_R), (33.4, RUN_R),
                (34.0, 21.6), (34.0, 0)], (s * 80.0, RUN_Y, z), (s, 0, 0))


def airbox():
    plenum = rr(-90, 90, 199, 250, -126, 96, 20)
    plenum = safe_fillet(plenum, [e for e in plenum.edges() if e.center().Y < 199.1], 9.0)
    parts = [plenum]
    ear = rr(64, 90, 201, 249, 70, 116, 10)
    ear = safe_fillet(ear, [e for e in ear.edges() if e.center().Y < 201.1], 6.0)
    parts.append(ear)
    # seam flange where the two mouldings are welded
    parts.append(rr(-93.5, 93.5, 242.5, 247.0, -129.5, 99.5, 23))
    parts.append(rr(-91.6, 91.6, 247.5, 249.4, -127.6, 97.6, 21))
    for s in (-1, 1):
        for z in STUB_Z[s]:
            parts.append(stub(s, z))
            parts.append(rev([(0, 0), (0, 26.4), (3.4, 26.4), (5.4, 24.4), (5.4, 0)], (s * 88.0, RUN_Y, z), (s, 0, 0)))
    # stiffening ribs: both ends, the sides between the stubs
    for x in (-66, -42, -18, 6, 30, 52):
        parts.append(rr(x - 1.6, x + 1.6, 205, 244, 94.0, 99.4, 1.2))
    parts.append(box(-72, 58, 221.0, 224.2, 94.0, 98.6))
    for x in (-84, -36, 56):
        parts.append(rr(x - 1.6, x + 1.6, 205, 244, -129.4, -124.0, 1.2))
    for s in (-1, 1):
        zs = sorted(STUB_Z[s])
        for z in [(zs[0] + zs[1]) / 2, (zs[1] + zs[2]) / 2]:
            parts.append(box(*sorted((s * 87.0, s * 93.2)), 204, 243, z - 1.6, z + 1.6))
    # pads for the sensor casting and the throttle body
    pad = vcyl(*AFM, 248.0, 253.0, 56.0) & box(-94, 94, 240, 260, -130, 100)
    parts.append(one(pad, "afm pad"))
    parts.append(vcyl(*TB, 248.0, 253.0, 47.0))
    # clean-air duct from the filter tray to the underside of the sensor
    parts.append(rr(-52, -10.0, 247, 264, -20, 52, 8, draft=1.5))
    # filter tray on its pedestal
    x0, x1, z0, z1 = TRAY
    pedestal = rr(-88, -45, 248, 265.5, -100, 70, 12)
    tray = rr(x0, x1, TRAY_Y[0], TRAY_Y[1], z0, z1, 17)
    tray = safe_fillet(tray, [e for e in tray.edges() if e.center().Y < TRAY_Y[0] + 0.1], 3.5)
    lip = rr(x0 - 1.6, x1 + 1.6, TRAY_Y[1] - 3.2, TRAY_Y[1], z0 - 1.6, z1 + 1.6, 18.5)
    parts += [pedestal, tray, lip]
    # gussets carrying the overhanging part of the tray
    for z in (18.0, -54.0):
        pts = [(-89.0, 238.0), (-89.0, 264.6), (-178.0, 264.6), (-100.0, 251.0)]
        w = bd.Wire.make_polygon([V(x, y, z - 1.8) for x, y in pts], close=True)
        parts.append(bd.Solid.extrude(bd.Face(w), V(0, 0, 3.6)))
    # moulded ribs round the tray walls
    for z in (-96, -30, 6, 42, 80):
        parts.append(box(x0 - 2.2, x0 + 1.0, 266.0, 276.0, z - 1.4, z + 1.4))
    for x in (-174, -146, -118, -90, -66):
        parts.append(box(x - 1.4, x + 1.4, 266.0, 276.0, z1 - 1.0, z1 + 2.2))
        parts.append(box(x - 1.4, x + 1.4, 266.0, 276.0, z0 - 2.2, z0 + 1.0))
    # lugs for the lid strap
    parts.append(box(x0 - 2.4, x0 + 1.0, 266.0, 272.0, -69.0, -51.0))
    parts.append(box(x1 - 1.0, x1 + 2.4, 266.0, 272.0, -69.0, -51.0))
    # screw bosses on the weld flange
    bosses = [(-88, 70), (-87, -123), (-38, -129), (50, -129)]
    parts += [vcyl(x, z, 240.0, 249.0, 6.2, 5.6) for x, z in bosses]
    # hose and valve fittings on the flywheel face
    for x, y, r in ((-62, 232, 15.0), (-6, 236, 13.0), (70, 240, 12.0)):
        parts.append(cyl((x, y, -124.0), (x, y, -128.0), r))
    parts.append(cyl((-62, 232, -127.0), (-62, 232, -146.0), 9.5))      # auxiliary air spigot
    parts.append(cyl((-62, 232, -143.4), (-62, 232, -141.0), 10.4, 9.5))
    cs_pad = rr(14, 54, 215, 241, -129, -122, 6)
    parts.append(cs_pad)
    body = union(parts, "airbox")

    tools = []
    for s in (-1, 1):
        for z in STUB_Z[s]:
            tools.append(cyl((s * 62.0, RUN_Y, z), (s * 116.0, RUN_Y, z), RUN_RI - 0.4))
    tools.append(vcyl(*AFM, 236.0, 256.0, 39.8))                # opening under the sensor plate
    tools.append(vcyl(*TB, 222.0, 256.0, 31.5))                 # throttle inlet
    tools.append(cyl((34, 228, -130), (34, 228, -112), 7.0))    # cold-start nozzle
    tools.append(cyl((-62, 232, -148), (-62, 232, -116), 7.5))
    # filter tray cavity
    cav = rr(x0 + 6.0, x1 - 6.0, TRAY_Y[0] + 4.0, TRAY_Y[1] + 4.0, z0 + 6.0, z1 - 6.0, 11)
    tools.append(cav)
    body = cut(body, tools, "airbox")

    # ribs on the tray floor and the cone the long lid screw seats in
    inner = [box(x - 1.0, x + 1.0, 267.5, 269.4, z0 + 6.5, z1 - 6.5) for x in (-168, -76)]
    inner.append(box(x0 + 6.5, x1 - 6.5, 267.5, 269.4, -9.0, -7.0))
    body = union([body] + inner, "airbox floor ribs")

    screws = [bolt((x, 249.0, z), Y, 7.0, 3.6, 4.8) for x, z in bosses]
    brass = [
        union([hexnut((-6, 236, -128.0), (0, 0, -1), 20.0, 8.0),
               cyl((-6, 236, -135.9), (-6, 236, -144.0), 8.55)], "booster fitting"),
        union([hexnut((70, 240, -128.0), (0, 0, -1), 15.0, 6.0),
               cyl((70, 240, -133.9), (70, 240, -144.0), 5.4)], "decel fitting"),
        hexnut((-89.5, 236, -122.0), (-1, 0, 0), 12.0, 5.0),
    ]
    return [Body(mesh(body, 0.4, 0.13), "plastic_black"), Body(mesh(group(screws), 0.45, 0.1), "steel_zinc"),
            Body(mesh(group(brass), 0.3), "brass")]


# ------------------------------------------------------------------ filter and lid
def air_filter():
    x0, x1, z0, z1 = TRAY
    seal = rr(x0 + 3.5, x1 - 3.5, 278.05, 283.0, z0 + 4.5, z1 - 4.5, 14)
    opening = rr(x0 + 14.0, x1 - 14.0, 272.0, 292.0, z0 + 15.0, z1 - 15.0, 4)
    seal = cut(seal, [opening], "filter seal")
    px0, px1 = x0 + 14.0, x1 - 14.0
    pz0, pz1 = z0 + 15.0, z1 - 15.0
    # end walls that close the pleats
    ends = [box(px0, px1, 270.0, 305.0, pz0 - 2.2, pz0 + 0.2), box(px0, px1, 270.0, 305.0, pz1 - 0.2, pz1 + 2.2)]
    frame = union([seal] + ends, "filter frame")
    pitch = (px1 - px0) / 21
    lo, hi, t = 270.0, 304.4, 1.5
    bottom = []
    for i in range(21):
        bottom += [(px0 + i * pitch, lo), (px0 + (i + 0.5) * pitch, hi)]
    bottom.append((px1, lo))
    top = [(x, y + t * 1.6) for x, y in reversed(bottom)]
    w = bd.Wire.make_polygon([V(x, y, pz0) for x, y in bottom + top], close=True)
    paper = bd.Solid.extrude(bd.Face(w), V(0, 0, pz1 - pz0))
    # glued cords that keep the pleats apart
    cords = [box(px0 + 1, px1 - 1, 302.5, 305.2, z - 1.0, z + 1.0) for z in (pz0 + 60, pz1 - 60)]
    paper = union([paper] + cords, "filter paper")
    paper = one(paper - frame, "filter paper")
    return [Body(mesh(frame, 0.2), "rubber"), Body(paper, "paper_filter")]


def oval_z(cx, cy, z, hw, hh, power=2.0):
    """Superellipse section in a plane across Z (power 2 = ellipse)."""
    pts = []
    for k in range(32):
        a = 2 * math.pi * k / 32
        c, s = math.cos(a), math.sin(a)
        pts.append(V(cx + hw * math.copysign(abs(c) ** (2 / power), c), cy + hh * math.copysign(abs(s) ** (2 / power), s), z))
    return bd.Wire([bd.Edge.make_spline(pts, periodic=True)])


SNORKEL = (-121.0, 310.0)


def lid():
    x0, x1, z0, z1 = TRAY
    base = rr(x0 - 1.0, x1 + 1.0, 283.05, 288.5, z0 - 1.0, z1 + 1.0, 18)
    wall = bd.Solid.loft([
        rr_wire(288.0, x0 + 3, x1 - 3, z0 + 3, z1 - 3, 17),
        rr_wire(316.0, x0 + 5, x1 - 5, z0 + 6, z1 - 6, 23),
        rr_wire(327.0, x0 + 9, x1 - 9, z0 + 11, z1 - 11, 26),
        rr_wire(331.5, x0 + 18, x1 - 18, z0 + 21, z1 - 21, 26),
    ], False)
    parts = [union([base, wall], "lid shell")]
    # raised field and long stiffening ribs on the roof
    parts.append(rr(-143.0, -99.0, 329.0, 334.8, -90, 38, 16, draft=3.0))
    for x in (-172.0, -156.0, -86.0, -70.0):
        parts.append(rr(x - 3.0, x + 3.0, 328.0, 335.0, -91, 70, 2.9, draft=1.6))
    # the intake horn: a broad flattened root necking down to the round mouth
    cx, cy = SNORKEL
    horn = bd.Solid.loft([
        oval_z(cx, 308.0, 40.0, 56.0, 26.0, 3.4),
        oval_z(cx, 310.5, 72.0, 55.0, 29.0, 3.2),
        oval_z(cx, 312.0, 102.0, 43.0, 28.0, 2.5),
        oval_z(cx, cy, 128.0, 33.0, 33.0, 2.0),
        oval_z(cx, cy, 160.0, 30.5, 30.5, 2.0),
    ], False)
    parts.append(horn)
    parts.append(rev([(0, 0), (0, 31.0), (3.0, 34.0), (6.0, 34.0), (7.0, 31.6), (9.0, 31.6), (10.0, 34.0),
                      (13.5, 34.0), (15.0, 32.6), (15.0, 0)], (cx, cy, 159.0), Z))
    # spring-clip ears on the long sides
    for x in (x0 - 3.0, x1 - 1.0):
        for z in (-30.0, 52.0):
            parts.append(box(x, x + 4.0, 283.05, 298.0, z - 7.0, z + 7.0))
    body = union(parts, "lid")
    cavity = rr(x0 + 8.0, x1 - 8.0, 272.0, 313.0, z0 + 8.0, z1 - 8.0, 10)
    body = cut(body, [cavity, cyl((cx, cy - 1.0, 62.0), (cx, cy - 1.0, 190.0), 27.0)], "lid")
    # steel spring clips holding the lid to the tray
    clips = []
    for x in (x0 - 4.2, x1 + 3.0):
        for z in (-30.0, 52.0):
            clips.append(box(x, x + 1.2, 274.5, 299.0, z - 5.0, z + 5.0))
    return [Body(mesh(body, 0.29, 0.09), "plastic_black"), Body(group(clips), "steel_zinc")]


def lid_strap():
    pts = [(-201.4, 269.0, -60.0), (-201.4, 318.0, -60.0), (-186.0, 336.4, -60.0), (-56.0, 336.4, -60.0),
           (-40.6, 318.0, -60.0), (-40.6, 269.0, -60.0)]
    w = bent_wire(pts, 12.0)
    start = w.position_at(0)
    face = bd.Face(bd.Wire.make_polygon([start + V(dx, 0, dz) for dx, dz in
                                         ((-0.8, -8), (0.8, -8), (0.8, 8), (-0.8, 8))], close=True))
    band = bd.Solid.sweep(face, w)
    buckle = union([box(-40.0, -36.4, 286.0, 306.0, -70.0, -50.0), box(-40.0, -35.0, 293.0, 299.0, -72.0, -48.0)], "buckle")
    buckle = one(buckle - band, "buckle")
    return [Body(band, "paint_black"), Body(buckle, "steel_zinc")]


# ------------------------------------------------------------------ air-flow sensor
def sensor_casting():
    ax, az = AFM
    plate = union([
        vcyl(ax, az, 253.05, 260.0, 55.0),
        rr(90, 186, 253.05, 260.0, -28, 64, 10),
    ], "afm flange")
    ears = []
    screws = []
    for a in (45.0, 135.0, 225.0, 315.0):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        ears.append(vcyl(ax + 55.0 * c, az + 55.0 * s, 253.05, 260.0, 8.0))
        screws.append((ax + 57.0 * c, 260.0, az + 57.0 * s))
    screws += [(179.0, 260.0, -21.0), (179.0, 260.0, 57.0)]
    funnel = rev([(253.05, 40.0), (253.05, 53.0), (260.0, 53.0), (263.5, 49.4), (274.0, 48.8), (275.5, 52.0),
                  (278.6, 52.0), (279.4, 50.4), (281.0, 50.4), (281.8, 52.0), (285.2, 52.0), (MOUTH_Y, 51.2),
                  (MOUTH_Y, 47.4), (278.0, 45.4), (263.0, 40.8), (253.05, 39.8)], (ax, 0, az), Y)
    gussets = []
    for a in (70.0, 112.0, 158.0, 202.0, 248.0, 292.0):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        P = lambda r, y: V(ax + r * c, y, az + r * s)
        w = bd.Wire.make_polygon([P(47.0, 259.0), P(56.0, 259.0), P(50.0, 273.0), P(47.0, 273.0)], close=True)
        n = V(-s, 0, c)
        gussets.append(bd.Solid.extrude(bd.Face(w).moved(bd.Location(tuple(n * -1.4))), n * 2.8))
    table = rr(103, 184, 259.0, 266.0, -23, 59, 14)
    table = safe_chamfer(table, [e for e in table.edges() if e.center().Y > 265.9], 1.5)
    bridge = rr(92, 116, 253.05, 267.0, 1, 35, 6, draft=1.2)
    seat = vcyl(*FD, 262.0, 267.0, 33.0)
    co_boss = vcyl(110.0, -9.0, 258.0, 268.0, 7.5, 6.5)
    lug = rr(146, 166, 253.05, 260.0, -38, -20, 5)
    body = union([plate, funnel, table, bridge, seat, co_boss, lug] + ears + gussets, "afm casting")
    tools = [
        rev([(250.0, 0), (250.0, 39.8), (253.2, 39.8), (263.0, 40.8), (278.0, 45.4), (286.1, 47.4), (290.0, 47.4), (290.0, 0)],
            (ax, 0, az), Y),
        box(ax + 20.0, 114.0, 250.0, 262.6, az - 9.0, az + 9.0),       # lever tunnel
        vcyl(110.0, -9.0, 259.0, 270.0, 2.6),
        vcyl(*FD, 258.0, 270.0, 11.0),                                  # control plunger bore
    ]
    body = cut(body, tools, "afm casting")
    heads = [capscrew(p, Y, 4.6, 5.2) for p in screws]
    connector = union([
        rr(140, 162, 253.2, 266.0, 63.0, 76.0, 3),
        rr(144, 158, 255.0, 264.0, 74.0, 82.0, 2),
    ], "safety switch connector")
    connector = one(connector - body, "safety switch connector")
    return [Body(mesh(body, 0.22, 0.07), "al_cast"), Body(mesh(group(heads), 0.35), "steel_zinc"),
            Body(connector, "plastic_black")]


def sensor_plate():
    ax, az = AFM
    disc = rev([(262.8, 0), (262.8, 37.4), (263.4, 38.1), (264.8, 38.1), (265.2, 37.0), (265.2, 14.0), (266.4, 11.0), (266.4, 0)],
               (ax, 0, az), Y)
    arm = union([
        vcyl(ax, az, 255.0, 262.8, 9.0),
        box(ax, 108.0, 254.6, 261.0, az - 6.0, az + 6.0),
        cyl((106.0, 257.8, az - 8.0), (106.0, 257.8, az + 8.0), 5.0),
    ], "sensor arm")
    arm = one(arm - disc, "sensor arm")
    nut = bolt((ax, 266.4, az), Y, 10.0, 4.5, 7.0)
    return [Body(disc, "al_machined"), Body(mesh(arm, 0.3), "steel_forged"), Body(mesh(nut, 0.35), "steel_zinc")]


# ------------------------------------------------------------------ fuel distributor
def octagon(x, z, y0, y1, af):
    r = af / 2 / math.cos(math.pi / 8)
    pts = [V(x + r * math.cos(math.pi / 8 + i * math.pi / 4), y0, z + r * math.sin(math.pi / 8 + i * math.pi / 4))
           for i in range(8)]
    return bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(pts, close=True)), V(0, y1 - y0, 0))


def fuel_distributor():
    fx, fz = FD
    lower = octagon(fx, fz, 267.05, 283.0, 73.0)
    lower = safe_fillet(lower, [e for e in lower.edges() if abs(e.tangent_at(0).Y) > 0.9], 8.0)
    foot = rev([(267.05, 0), (267.05, 33.0), (270.0, 36.0), (270.0, 0)], (fx, 0, fz), Y)
    upper = octagon(fx, fz, 285.0, 302.0, 73.0)
    upper = safe_fillet(upper, [e for e in upper.edges() if abs(e.tangent_at(0).Y) > 0.9], 8.0)
    upper = safe_chamfer(upper, [e for e in upper.edges() if e.center().Y > 301.9], 2.4)
    bosses = [vcyl(x, z, 296.0, 304.6, 8.2, 7.4) for x, z in FD_OUT.values()]
    crown = rev([(301.0, 0), (301.0, 13.0), (306.0, 12.0), (309.0, 8.0), (309.5, 0)], (fx, 0, fz), Y)
    ears = []
    screw_at = []
    for a in (-110.0, 197.0, 22.0):
        c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
        p = (fx + 33.0 * c, fz + 33.0 * s)
        ears.append(vcyl(p[0], p[1], 285.0, 303.0, 6.4))
        screw_at.append((p[0], 303.0, p[1]))
    port_boss = [cyl((x, y, fz - 22.0), (x, y, -21.0), 7.0) for x, y in FD_PORT.values()]
    body_hi = union([upper, crown] + bosses + ears + port_boss[4:], "fd upper")
    body_lo = union([lower, foot] + port_boss[:4], "fd lower")
    # plunger boss on the underside drops into the casting
    stem = vcyl(fx, fz, 258.6, 267.1, 10.6)
    body_lo = union([body_lo, stem], "fd lower")
    diaphragm = octagon(fx, fz, 283.0, 285.0, 74.6)
    brass = []
    for x, z in FD_OUT.values():
        brass.append(union([hexnut((x, 304.6, z), Y, 12.4, 5.4), vcyl(x, z, 309.9, 314.0, 4.4)], "fd outlet"))
    for x, y in FD_PORT.values():
        brass.append(hexnut((x, y, -21.0), (0, 0, -1), 12.0, -21.0 - PORT_END_Z))
    plug = hexnut((fx + 36.4, 276.0, fz), X, 17.0, 7.0)
    zinc = [capscrew(p, Y, 4.8, 5.6) for p in screw_at] + [plug]
    return [Body(mesh(body_hi, 0.3, 0.09), "steel_forged"), Body(mesh(body_lo, 0.3, 0.09), "al_cast"),
            Body(mesh(diaphragm, 0.3), "steel_polished"), Body(mesh(group(brass), 0.4), "brass"),
            Body(mesh(group(zinc), 0.35), "steel_zinc")]


# ------------------------------------------------------------------ intake boot
BOOT_U = V(TB[0] - AFM[0], 0, TB[1] - AFM[1]).normalized()
BOOT_W = V(-BOOT_U.Z, 0, BOOT_U.X)                       # points towards +X
BOOT_L = math.hypot(TB[0] - AFM[0], TB[1] - AFM[1])
AFM_BOOT_R, TB_BOOT_R = 56.0, 43.0


def boot_point(u, v):
    return V(AFM[0], v, AFM[1]) + BOOT_U * u


def intake_boot():
    L, R = BOOT_L, TB_BOOT_R
    # (inner u, v), (outer u, v), half width
    A = AFM_BOOT_R
    st = [
        ((A, 276.0), (-A, 276.0), A),
        ((A, 291.0), (-A, 291.0), A),
        ((56.6, 296.0), (-53.0, 311.0), 54.0),
        ((58.5, 300.0), (-40.0, 328.0), 48.0),
        ((61.5, 302.5), (-12.0, 339.0), 43.0),
        ((65.0, 303.5), (44.0, 340.0), 39.0),
        ((68.5, 302.5), (104.0, 339.0), 39.0),
        ((71.5, 300.0), (L + 29.0, 331.0), 41.0),
        ((73.4, 296.0), (L + 41.0, 312.0), 43.0),
        ((L - R, 291.0), (L + R, 291.0), R),
        ((L - R, 276.0), (L + R, 276.0), R),
    ]

    def cr(a, b, c, d, t):
        return 0.5 * (2 * b + (-a + c) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (-a + 3 * b - 3 * c + d) * t ** 3)

    flat = [[s[0][0], s[0][1], s[1][0], s[1][1], s[2]] for s in st]

    def at(i, t):
        a, b, c, d = flat[max(i - 1, 0)], flat[i], flat[i + 1], flat[min(i + 2, len(flat) - 1)]
        return [cr(a[k], b[k], c[k], d[k], t) for k in range(5)]

    def section(s, grow=0.0):
        iu, iv, ou, ov, hw = s
        p_in, p_out = boot_point(iu, iv), boot_point(ou, ov)
        c = (p_in + p_out) * 0.5
        a1 = (p_out - p_in) * 0.5
        a1 = a1.normalized() * (a1.length + grow * 0.5)
        c = c + a1.normalized() * (grow * 0.5)
        a2 = BOOT_W * (hw + grow)
        pts = [c + a1 * math.cos(2 * math.pi * k / 28) + a2 * math.sin(2 * math.pi * k / 28) for k in range(28)]
        return bd.Wire([bd.Edge.make_spline(pts, periodic=True)])

    wires = [section(flat[0]), section(flat[1])]
    # corrugated middle: one crest and one root per rib
    for i in range(1, 9):
        n = {1: 2, 2: 2, 3: 4, 4: 4, 5: 4, 6: 4, 7: 2, 8: 2}[i]
        for k in range(1, n + 1):
            if i == 8 and k == n:
                break
            grow = 0.0
            if 2 <= i <= 7:
                grow = 2.4 if k % 2 else -0.4
            wires.append(section(at(i, k / n), grow))
    wires += [section(flat[9]), section(flat[10])]
    body = loft_in_order(wires)
    # breather / auxiliary-air spigots
    def spigot(p, d, r):
        d = V(*d).normalized()
        return union([cyl(tuple(p), tuple(p + d * 22.5), r), cyl(tuple(p + d * 22.4), tuple(p + d * 24.0), r, r - 1.0),
                      cyl(tuple(p + d * 2.0), tuple(p + d * 9.0), r + 3.0)], "spigot")

    rear = spigot(boot_point(L + 32.0, 307.0), BOOT_U, 9.5)
    c = boot_point(L + 2.0, 307.0)
    side = spigot(c + BOOT_W * 30.0, BOOT_W, 6.65)
    body = union([body, rear, side], "intake boot")
    tools = [
        vcyl(*AFM, 270.0, 286.05, 52.1),
        vcyl(*AFM, 285.0, 295.0, 46.0),
        vcyl(*TB, 270.0, 286.05, 38.2),
        vcyl(*TB, 285.0, 296.0, 31.0),
    ]
    body = cut(body, tools, "intake boot")
    return [Body(mesh(body, 0.24, 0.07), "rubber")]


def boot_nipples():
    """Outer ends of the two spigots on the boot."""
    rear = boot_point(BOOT_L + 32.0, 307.0) + BOOT_U * 24.0
    side = boot_point(BOOT_L + 2.0, 307.0) + BOOT_W * 54.0
    return rear, side


# ------------------------------------------------------------------ throttle body
def throttle_body():
    tx, tz = TB
    flange = rr(tx - 33, tx + 33, 253.05, 260.5, tz - 42, tz + 42, 14)
    barrel = rev([(259.0, 31.0), (259.0, 40.0), (264.0, 38.4), (273.0, 37.4), (275.0, 39.4), (275.9, 38.1), (279.0, 38.1),
                  (279.8, 36.8), (281.4, 36.8), (282.2, 38.1), (285.4, 38.1), (MOUTH_Y, 37.2), (MOUTH_Y, 31.0)],
                 (tx, 0, tz), Y)
    bosses = [cyl((tx - 40.0, 268.0, tz), (tx - 30.0, 268.0, tz), 7.8),
              cyl((tx + 30.0, 268.0, tz), (tx + 41.0, 268.0, tz), 7.8)]
    nip = V(-0.75, 0, -0.66).normalized()
    p0 = V(tx, 270.0, tz)
    vac_boss = cyl(tuple(p0 + nip * 30), tuple(p0 + nip * 40.5), 6.0)
    body = union([flange, barrel, vac_boss] + bosses, "throttle body")
    body = cut(body, [vcyl(tx, tz, 240.0, 300.0, 31.0), cyl((tx - 50, 268.0, tz), (tx + 50, 268.0, tz), 4.2)], "throttle body")
    plate = rev([(-1.1, 0), (-1.1, 30.6), (1.1, 30.9), (1.1, 0)], (0, 0, 0), Y)
    plate = plate.moved(bd.Location((tx, 268.0, tz), (9.0, 0, 0)))
    shaft = cyl((tx - 41.5, 268.0, tz), (tx + 51.0, 268.0, tz), 4.1)
    nipple = union([cyl(tuple(p0 + nip * 40.4), tuple(p0 + nip * 52.0), 2.5),
                    cyl(tuple(p0 + nip * 40.4), tuple(p0 + nip * 43.0), 4.6)], "vacuum nipple")
    studs = [(tx - 24, tz - 34), (tx + 24, tz - 34), (tx - 24, tz + 34), (tx + 24, tz + 34)]
    nuts = [union([ring((x, 260.5, z), Y, 6.2, 2.8, 1.2), hexnut((x, 261.6, z), Y, 9.6, 5.0), vcyl(x, z, 266.0, 269.4, 2.8)],
                  "tb nut") for x, z in studs]
    switch = rr(tx - 48.0, tx - 39.4, 255.0, 275.0, tz - 14, tz + 18, 3.5)
    switch = union([switch, box(tx - 47.0, tx - 40.4, 258.0, 270.0, tz + 17, tz + 27)], "throttle switch")
    switch = one(switch - shaft, "throttle switch")
    # lever on the right-hand end of the shaft, with its ball pin
    px = tx + 45.4
    lev = bd.Wire.make_polygon([V(px, 262.0, tz - 7), V(px, 261.0, tz + 6), V(px, 272.0, tz + 9),
                                V(px, 289.0, tz - 5), V(px, 288.0, tz - 13), V(px, 280.0, tz - 13)], close=True)
    lever = bd.Solid.extrude(bd.Face(lev), V(3.2, 0, 0))
    lever = one(lever - shaft, "lever")
    pin = union([cyl((px + 3.1, 285.0, tz - 8.5), (px + 8.4, 285.0, tz - 8.5), 2.4),
                 ball((px + 9.8, 285.0, tz - 8.5), 3.8)], "ball pin")
    shaft_nut = hexnut((px + 3.15, 268.0, tz), X, 9.0, 3.6)
    return [Body(mesh(body, 0.3, 0.09), "al_cast"), Body(mesh(plate, 0.2), "brass"),
            Body(mesh(group([shaft, lever, pin, shaft_nut]), 0.45, 0.1), "steel_polished"),
            Body(mesh(group(nuts + [nipple]), 0.4), "steel_zinc"), Body(mesh(switch, 0.4), "plastic_black")]


def ball(p, r):
    return bd.Solid.make_sphere(r, bd.Plane(origin=p, z_dir=(1, 0, 0)))


def rod_end(a, b, r_rod=3.0):
    """Linkage rod with a ball socket at each end and lock nuts."""
    a, b = V(*a), V(*b)
    d = (b - a).normalized()
    rod = cyl(tuple(a + d * 4.0), tuple(b - d * 4.0), r_rod)
    ends = []
    for p, s in ((a, 1), (b, -1)):
        stem = min(12.0, (b - a).length * 0.4)
        ends.append(union([ball(tuple(p), 6.0), cyl(tuple(p + d * 3.0 * s), tuple(p + d * stem * s), 4.2)], "socket"))
    if (b - a).length < 40.0:
        return rod, ends, []
    nuts = [hexnut(tuple(a + d * 13.0), tuple(d), 9.0, 4.0, r_rod), hexnut(tuple(b - d * 17.0), tuple(d), 9.0, 4.0, r_rod)]
    return rod, ends, nuts


def throttle_linkage():
    """Bell crank on a bearing bracket, short link to the throttle lever and the
    rod that comes up from the gearbox side."""
    tx, tz = TB
    bx, by, bz = 72.0, 268.0, -119.0
    base = rr(60, 88, 253.1, 257.0, bz - 14, bz + 14, 5)
    cheeks = [box(bx - 9.0, bx - 5.5, 256.0, 276.0, bz - 8, bz + 8), box(bx + 5.5, bx + 9.0, 256.0, 276.0, bz - 8, bz + 8)]
    bracket = union([base] + cheeks, "linkage bracket")
    pivot = cyl((bx - 12.0, by, bz), (bx + 12.0, by, bz), 3.6)
    bracket = one(bracket - pivot, "linkage bracket")
    crank = bd.Wire.make_polygon([V(bx - 2, 263.0, bz - 5), V(bx - 2, 263.0, bz + 6), V(bx - 2, 289.0, bz + 3),
                                  V(bx - 2, 289.0, bz - 3), V(bx - 2, 272.0, bz - 6), V(bx - 2, 262.0, bz - 16),
                                  V(bx - 2, 257.5, bz - 13)], close=True)
    crank = one(bd.Solid.extrude(bd.Face(crank), V(4, 0, 0)) - bracket - pivot, "bell crank")
    screws = [bolt((x, 257.0, z), Y, 7.0, 3.6, 4.6) for x, z in ((83.0, bz - 9), (83.0, bz + 9))]
    heads = [hexnut((bx - 12.0, by, bz), (-1, 0, 0), 9.0, 3.4), hexnut((bx + 12.0, by, bz), X, 9.0, 3.4)]
    link_a = (tx + 55.2, 285.0, tz - 8.5)          # the lever ball pin
    link_b = (bx - 7.0, 284.0, bz)
    r1, e1, n1 = rod_end(link_a, link_b, 2.6)
    # the socket snaps over the ball on the throttle lever
    pin = union([ball(link_a, 3.9), cyl((link_a[0] - 12.0, link_a[1], link_a[2]), link_a, 2.5)], "pin hollow")
    e1[0] = one(e1[0] - pin, "ball socket")
    r2, e2, n2 = rod_end((bx + 5.0, 259.5, bz - 13.0), (46.0, 246.0, -190.0), 3.2)
    return [Body(mesh(bracket, 0.3), "paint_black"),
            Body(mesh(group([pivot, crank, r1, r2]), 0.35), "steel_zinc"),
            Body(mesh(group(e1 + e2), 0.5, 0.14), "steel_polished"),
            Body(mesh(group(n1 + n2 + screws + heads), 0.45), "steel_dark")]


# ------------------------------------------------------------------ cold-running valves
def cold_start_valve():
    x, y = 34.0, 228.0
    flange = union([cyl((x, y, -129.05), (x, y, -134.0), 12.5), box(x - 19, x + 19, y - 6.5, y + 6.5, -134.0, -129.05),
                    cyl((x - 19, y, -129.05), (x - 19, y, -134.0), 6.5), cyl((x + 19, y, -129.05), (x + 19, y, -134.0), 6.5)],
                   "csv flange")
    body = rev([(0, 0), (0, 12.0), (3.0, 13.5), (18.0, 13.5), (20.0, 11.0), (28.0, 11.0), (30.0, 8.0), (34.0, 8.0), (34.0, 0)],
               (x, y, -133.9), (0, 0, -1))
    nozzle = cyl((x, y, -113.0), (x, y, -129.1), 6.6)
    metal = union([flange, body], "csv body")
    union_hex = hexnut((x, y, -167.8), (0, 0, -1), 11.0, 4.2)
    conn = union([box(x - 8, x + 8, 205.0, y - 9.0, -157.0, -141.0), box(x - 10, x + 10, 205.0, 212.0, -159.0, -139.0)],
                 "csv connector")
    conn = one(conn - metal, "csv connector")
    screws = [capscrew((x + s * 19.0, y, -134.0), (0, 0, -1), 4.2, 4.6) for s in (-1, 1)]
    return [Body(mesh(metal, 0.25), "al_machined"), Body(mesh(group([nozzle, union_hex]), 0.35), "brass"),
            Body(conn, "plastic_black"), Body(mesh(group(screws), 0.4), "steel_zinc")]


def warmup_regulator():
    body = rr(-156, -108, 204, 249, -182, -146, 9)
    body = safe_fillet(body, [e for e in body.edges() if e.center().Y > 248.9 or e.center().Y < 204.1], 3.5)
    cover = rr(-153, -111, 249.0, 252.5, -179, -149, 8)
    dome = rev([(197.5, 0), (197.5, 12.0), (200.0, 16.5), (204.2, 17.5), (204.2, 0)], (-132.0, 0, -164.0), Y)
    lug_a = cyl((-108.5, 216.0, -158.0), (-108.5, 216.0, -150.0), 7.0)
    ribs = [box(x - 1.4, x + 1.4, 209.0, 244.0, -184.0, -181.0) for x in (-150.0, -114.0)]
    seam = rr(-157.4, -106.6, 226.0, 229.0, -183.4, -144.6, 10)
    metal = union([body, cover, lug_a, seam] + ribs, "wur body")
    # fuel banjos on the cover
    banjos, heads = [], []
    for x in (-146.0, -124.0):
        banjos.append(ring((x, 253.6, -164.0), Y, 7.4, 3.8, 12.4))
        heads.append(union([ring((x, 252.5, -164.0), Y, 7.0, 3.0, 1.1), hexnut((x, 266.0, -164.0), Y, 12.0, 5.0),
                            vcyl(x, -164.0, 252.6, 266.1, 3.7)], "banjo bolt"))
    vac = union([vcyl(-135.0, -177.0, 252.4, 262.0, 2.6), vcyl(-135.0, -177.0, 252.4, 255.0, 4.2)], "vac nipple")
    conn = union([rr(-144, -120, 213, 235, -192.0, -181.8, 4), rr(-141, -123, 216, 232, -197.0, -191.0, 3)], "wur connector")
    screws = [bolt((x, 252.5, z), Y, 7.0, 3.4, 4.4) for x, z in ((-111.0 - 5.0, -152.0), (-148.0, -176.0))]
    # bracket to the flywheel face of the air box
    plate_a = box(-108.2, -105.0, 218.0, 244.0, -162.0, -146.0)
    plate_b = box(-97.0, -78.0, 218.0, 244.0, -134.0, -129.5)
    web = bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(
        [V(-106.0, 231, -148), V(-106.0, 231, -155), V(-88.0, 231, -133), V(-94.0, 231, -130)], close=True)), V(0, 3, 0))
    bracket = union([plate_a, plate_b, web], "wur bracket")
    bracket = one(bracket - metal, "wur bracket")
    bscrews = [bolt((-84.0, 237.0, -134.0), (0, 0, -1), 7.0, 3.6, 4.8)]
    return [Body(mesh(metal, 0.32, 0.1), "al_cast"), Body(mesh(dome, 0.25), "al_machined"),
            Body(mesh(group(banjos + [vac]), 0.35), "brass"),
            Body(mesh(group(heads + screws + bscrews), 0.4), "steel_zinc"),
            Body(conn, "plastic_black"), Body(bracket, "paint_black")]


def aux_air_valve():
    body = rr(-82, -42, 212, 246, -189, -160, 10)
    body = safe_fillet(body, [e for e in body.edges() if e.center().Y > 245.9 or e.center().Y < 212.1], 6.0)
    can = rev([(0, 0), (0, 14.0), (2.0, 16.0), (6.0, 16.0), (8.0, 13.0), (8.0, 0)], (-62.0, 230.0, -189.0), (0, 0, -1))
    stub_top = union([vcyl(-62.0, -174.0, 244.0, 263.0, 9.5), vcyl(-62.0, -174.0, 244.0, 249.0, 12.5)], "aav stub")
    stub_front = union([cyl((-62, 232, -160.5), (-62, 232, -151.0), 10.4), cyl((-62, 232, -160.5), (-62, 232, -156.5), 12.8)],
                       "aav stub")
    metal = union([body, can, stub_top, stub_front], "aux air body")
    metal = cut(metal, [vcyl(-62.0, -174.0, 236.0, 270.0, 7.0), cyl((-62, 232, -170), (-62, 232, -145), 7.0)], "aux air body")
    conn = box(-72, -52, 201.0, 211.95, -184.0, -168.0)
    screws = [bolt((x, 246.0, -167.0), Y, 6.0, 3.0, 3.8) for x in (-75.0, -49.0)]
    return [Body(mesh(metal, 0.34, 0.1), "steel_zinc"), Body(conn, "plastic_black"),
            Body(mesh(group(screws), 0.4), "steel_dark")]


def decel_valve():
    x, y, z = 108.0, 228.0, -112.0
    can = rev([(0, 0), (0, 13.0), (3.0, 23.0), (6.0, 27.0), (12.0, 28.0), (12.4, 30.5), (16.0, 30.5), (16.4, 28.0),
               (22.0, 26.0), (25.0, 18.0), (28.0, 10.0), (28.0, 0)], (x, y, z), X)
    nip_top = union([vcyl(125.5, z, 250.0, 269.0, 6.6), vcyl(125.5, z, 250.0, 260.0, 9.0)], "decel nipple")
    nip_in = union([cyl((118.0, 240.0, -133.0), (118.0, 240.0, -150.0), 5.4),
                    cyl((118.0, 240.0, -133.0), (118.0, 240.0, -143.0), 8.0)], "decel nipple")
    boss = cyl((135.8, y, z), (142.0, y, z), 4.0)
    metal = union([can, nip_top, nip_in, boss], "decel valve")
    crimp = ring((x + 12.2, y, z), X, 31.4, 30.4, 3.6)
    # bracket down to the air box
    brk = union([box(110.0, 130.0, 196.5, 202.0, -118.0, -108.0),
                 box(92.0, 114.0, 196.5, 200.0, -122.0, -108.0),
                 box(90.05, 93.0, 196.5, 216.0, -124.0, -106.0)], "decel bracket")
    brk = one(brk - metal, "decel bracket")
    return [Body(mesh(metal, 0.32, 0.1), "al_machined"), Body(mesh(crimp, 0.32), "steel_zinc"), Body(brk, "paint_black")]


def frequency_valve():
    x, y = 156.0, 266.0
    body = rev([(0, 0), (0, 9.0), (2.0, 11.0), (8.0, 11.0), (10.0, 15.0), (44.0, 15.0), (46.0, 11.0), (54.0, 11.0),
                (56.0, 9.0), (56.0, 0)], (x, y, -128.0), Z)
    crimps = [ring((x, y, z), Z, 15.8, 14.8, 2.4) for z in (-117.0, -89.0)]
    unions = [union([hexnut((x, y, -134.0), Z, 12.0, 6.05)], "fv union"), hexnut((x, y, -72.05), Z, 12.0, 6.05)]
    conn = union([box(x - 8, x + 8, y + 13.0, y + 27.0, -108.0, -90.0), box(x - 6, x + 6, y + 25.0, y + 31.0, -105.0, -93.0)],
                 "fv connector")
    conn = one(conn - body, "fv connector")
    band = ring((x, y, -104.0), Z, 17.6, 15.05, 10.0)
    band = one(band - conn, "fv band")
    strap = union([
        box(x - 6, x + 6, y - 19.0, y - 15.6, -102.0, -92.0),
        box(x - 6, x + 6, 249.8, 253.0, -102.0, -44.0),
        box(x - 6, x + 6, 249.8, 263.2, -47.2, -44.0),
        box(x - 6, x + 6, 260.0, 263.2, -47.2, -30.0),
    ], "fv strap")
    return [Body(mesh(body, 0.25), "steel_dark"), Body(mesh(group(crimps + [band]), 0.3), "steel_zinc"),
            Body(mesh(group(unions), 0.4), "brass"), Body(conn, "plastic_black"), Body(strap, "paint_black")]


# ------------------------------------------------------------------ fuel lines
def line_nut(p, d, af=11.0, h=8.0, bore=0.0):
    """Union nut starting at p running along d, around the line."""
    n = hexnut(p, d, af, h)
    if bore:
        n = one(n - cyl(add(p, d, -1), add(p, d, bore), 4.5), "union nut bore")
    return one(n - cyl(add(p, d, bore - 0.01), add(p, d, h + 1), LINE_R - 0.0), "union nut")


def steel_line(pts, bend=12.0, nuts=()):
    line = pipe(pts, LINE_R, bend)
    bodies = [Body(mesh(line, 0.52, 0.11), "steel_polished")]
    if nuts:
        bodies.append(Body(mesh(group(nuts), 0.45), "steel_zinc"))
    return bodies


def injector_top(n):
    """Where the injector line ends (engine frame) and the injector axis there."""
    p = add(injector_seat(n), INJ_D, 74.0)
    return layout.to_engine(n, p), layout.dir_to_engine(n, INJ_D)


def injector_line(n):
    tip, d = injector_top(n)
    ux, uz = FD_OUT[n]
    z = tip[2]
    bend_up = add(tip, d, 40.0)
    s = -1.0 if layout.CYLINDERS[n]["bank"] == "L" else 1.0
    head = [(ux, 314.0, uz)]
    if n == 1:
        mid = [(ux, 334.0, uz), (136.0, 334.0, 99.0), (136.0, 256.0, 99.0), (-238.0, 256.0, 99.0), (-264.0, 253.0, z)]
    elif n == 2:
        mid = [(ux, 330.0, uz), (123.0, 330.0, 91.0), (123.0, 256.0, 91.0), (-214.0, 256.0, 91.0),
               (-214.0, 256.0, z), (-262.0, 253.0, z)]
    elif n == 3:
        mid = [(ux, 326.0, uz), (110.0, 326.0, 83.0), (110.0, 256.0, 83.0), (-204.0, 256.0, 83.0),
               (-204.0, 256.0, z), (-262.0, 252.0, z)]
    elif n == 4:
        mid = [(ux, 333.0, uz), (200.0, 333.0, 74.0), (200.0, 256.0, 74.0), (200.0, 256.0, z), (264.0, 253.0, z)]
    elif n == 5:
        mid = [(ux, 328.0, uz), (222.0, 328.0, z), (262.0, 275.0, z)]
    else:
        mid = [(ux, 332.0, uz), (206.0, 332.0, -34.0), (206.0, 256.0, -34.0), (206.0, 256.0, z), (264.0, 253.0, z)]
    pts = head + mid + [bend_up, tip]
    nuts = [
        # at the distributor: over the outlet stub
        line_nut((ux, 310.0, uz), Y, 11.4, 9.0, 4.0),
        # at the injector: over its threaded stub
        line_nut(add(tip, d, -6.0), d, 11.4, 10.0, 6.0),
    ]
    return steel_line(pts, 13.0, nuts)


def port_nut(name):
    x, y = FD_PORT[name]
    return line_nut((x, y, PORT_END_Z), (0, 0, -1), 10.6, 8.0, 0.0)


def fuel_lines():
    out = {}
    sx, sy = FD_PORT["supply"]
    rx, ry = FD_PORT["return"]
    end_z = -156.0
    for key, pts in (
        ("supply", [(sx, sy, PORT_END_Z), (sx, sy, -44.0), (194.0, 280.0, -66.0), (194.0, 280.0, -126.0),
                    (194.0, 232.0, -138.0), (194.0, 232.0, end_z)]),
        ("return", [(rx, ry, PORT_END_Z), (rx, ry, -44.0), (178.0, 291.0, -72.0), (178.0, 291.0, -126.0),
                    (178.0, 232.0, -140.0), (178.0, 232.0, end_z)]),
    ):
        x = pts[-1][0]
        chassis = union([hexnut((x, 232.0, end_z), (0, 0, -1), 13.0, 11.0),
                         cyl((x, 232.0, end_z - 10.9), (x, 232.0, end_z - 17.0), 4.2)], "chassis union")
        nuts = [port_nut(key), chassis]
        if key == "return":
            nuts.append(one(box(171.0, 181.9, 255.6, 268.4, -143.0, -128.0) - pipe(pts, LINE_R - 0.02, 14.0), "return tee"))
        out[f"fuel-line_{key}"] = steel_line(pts, 14.0, nuts)
    cx, cy = FD_PORT["cold"]
    out["fuel-line_cold-start"] = steel_line(
        [(cx, cy, PORT_END_Z), (cx, cy, -32.0), (94.0, 258.0, -54.0), (94.0, 258.0, -170.0), (34.0, 258.0, -184.0),
         (34.0, 228.0, -184.0), (34.0, 228.0, -172.0)], 11.0,
        [port_nut("cold"), line_nut((34.0, 228.0, -172.0), (0, 0, -1), 10.6, 7.0)])
    cx, cy = FD_PORT["control"]
    out["fuel-line_control"] = steel_line(
        [(cx, cy, PORT_END_Z), (cx, cy, -34.0), (102.0, 266.0, -58.0), (102.0, 266.0, -140.0), (-118.0, 266.0, -140.0),
         (-146.0, 262.0, -140.0), (-146.0, 262.0, -156.4)], 12.0, [port_nut("control")])
    cx, cy = FD_PORT["wur"]
    out["fuel-line_wur-return"] = steel_line(
        [(cx, cy, PORT_END_Z), (cx, cy, -34.0), (108.4, 268.0, -62.0), (108.4, 268.0, -149.0), (-98.0, 268.0, -149.0),
         (-124.0, 262.0, -149.0), (-124.0, 262.0, -156.4)], 12.0, [port_nut("wur")])
    cx, cy = FD_PORT["freq"]
    out["fuel-line_freq-a"] = steel_line(
        [(156.0, 266.0, -66.0), (156.0, 266.0, -54.0), (cx, cy, -38.0), (cx, cy, PORT_END_Z)], 9.0,
        [port_nut("freq"), line_nut((156.0, 266.0, -66.0), (0, 0, 1), 10.6, 7.0)])
    out["fuel-line_freq-b"] = steel_line(
        [(156.0, 266.0, -134.0), (156.0, 266.0, -143.0), (166.0, 262.0, -136.0), (171.0, 262.0, -136.0)], 5.0,
        [line_nut((156.0, 266.0, -134.0), (0, 0, -1), 10.6, 5.0)])
    return out


def line_clip(kind):
    """Moulded comb that keeps neighbouring lines apart."""
    if kind == "L":
        block = rr(-68, -56, 251.0, 261.0, 77.5, 104.5, 2.5)
        tools = [cyl((-80, 256.0, z), (-40, 256.0, z), LINE_R + 0.1) for z in (83.0, 91.0, 99.0)]
    else:
        block = rr(22, 34, 262.0, 272.0, -154.0, -135.0, 2.5)
        tools = [cyl((0, 266.0, -140.0), (60, 266.0, -140.0), LINE_R + 0.1),
                 cyl((0, 268.0, -149.0), (60, 268.0, -149.0), LINE_R + 0.1)]
    return [Body(mesh(cut(block, tools, "line clip"), 0.4), "plastic_black")]


# ------------------------------------------------------------------ rubber hoses
def hose(pts, r_out, r_in, bend, clamps=(), radial=Y):
    body = pipe(pts, r_out, bend, ri=r_in)
    bodies = [Body(mesh(body, 0.36, 0.12), "rubber")]
    w = bent_wire(pts, bend)
    extra = []
    for s in clamps:           # distance from the start (negative: from the end), in mm
        t = (s if s >= 0 else w.length + s) / w.length
        extra += clamp_copy(r_out + 0.05, tuple(w.position_at(t)), tuple(w.tangent_at(t)), radial)
    return bodies + merge_materials(extra)


def hoses():
    rear, side = boot_nipples()
    out = {}
    a = rear - BOOT_U * 11.0
    out["aux-air-hose_a"] = hose(
        [tuple(a), tuple(rear + BOOT_U * 16.0), (-62.0, 304.0, -174.0), (-62.0, 250.0, -174.0)],
        12.8, 9.6, 22.0, clamps=(6.5, -7.0), radial=(1, 0, 1))
    out["aux-air-hose_b"] = hose([(-62.0, 232.0, -133.5), (-62.0, 232.0, -156.4)], 13.2, 10.5, 4.0, clamps=(5.0, -5.0))
    a = side - BOOT_W * 10.0
    out["decel-hose_a"] = hose(
        [tuple(a), tuple(side + BOOT_W * 15.0), (125.5, 307.0, -112.0), (125.5, 260.2, -112.0)],
        9.6, 6.7, 18.0, clamps=(5.0, -5.5), radial=(-1, 0, -1))
    out["decel-hose_b"] = hose(
        [(118.0, 240.0, -143.2), (118.0, 240.0, -156.0), (118.0, 243.0, -175.0), (70.0, 243.0, -175.0),
         (70.0, 240.0, -152.0), (70.0, 240.0, -134.5)], 8.4, 5.5, 13.0)
    nip = V(-0.75, 0, -0.66).normalized()
    p0 = V(TB[0], 270.0, TB[1])
    out["vacuum-hose"] = hose(
        [tuple(p0 + nip * 43.2), tuple(p0 + nip * 58.0), (-56.0, 279.0, -135.0), (-135.0, 279.0, -160.0),
         (-135.0, 279.0, -177.0), (-135.0, 255.2, -177.0)],
        4.6, 2.65, 9.0)
    out["booster-hose"] = hose(
        [(-6.0, 236.0, -136.5), (-6.0, 236.0, -158.0), (-6.0, 272.0, -174.0), (-6.0, 272.0, -200.0)],
        11.8, 8.6, 17.0, clamps=(6.0,), radial=X)
    return out


# ------------------------------------------------------------------ assembly
def build():
    out = []
    runners = {k: [Body(runner(k), "al_cast")] for k in (4, 5, 6)}
    gasket = [Body(intake_gasket(), "gasket")]
    nut = [Body(runner_nut(), "steel_zinc")]
    sleeve = [Body(coupler(), "rubber")]
    inj = injector()
    clamp = clamp_shapes(COUPLER_R + 0.05, 9.0)
    for n in range(1, 7):
        base = layout.cyl_location(n)
        dz = STUB_DZ[PAIR[n]]
        out.append(placed(f"runner_c{n}", runners[PAIR[n]], base))
        out.append(placed(f"intake-gasket_c{n}", gasket, base))
        for k, sz in zip("ab", STUD_Z):
            out.append(placed(f"runner-nut_c{n}-{k}", nut, base * bd.Location((PORT_X, FLANGE_Y, sz))))
        out.append(placed(f"runner-coupler_c{n}", sleeve, base * bd.Location((0, 0, dz))))
        for k, x in (("a", 131.5), ("b", 104.8)):          # a: runner end, b: air box end
            # screw heads turned clear of the sensor casting (4, 5) and the filter tray
            tilt = {4: (0, 0.55, -1.0), 5: (0, 0.5, 1.0)}.get(n, (0, 1.0, 0.55 if n > 3 else -0.55))
            loc = base * clamp_location((x, RUN_Y, dz), X, tilt)
            out.append(placed(f"coupler-clamp_c{n}-{k}", clamp, loc))
        out.append(placed(f"injector_c{n}", inj, base * bd.Location(injector_seat(n)) * bd.Location((0, 0, 0), (0, 0, -INJ_ANGLE))))
        out.append(placed(f"injector-line_c{n}", injector_line(n)))

    out.append(placed("airbox", airbox()))
    out.append(placed("air-filter", air_filter()))
    out.append(placed("air-filter-lid", lid()))
    out.append(placed("lid-strap", lid_strap()))
    out.append(placed("airflow-sensor", sensor_casting()))
    out.append(placed("sensor-plate", sensor_plate()))
    out.append(placed("fuel-distributor", fuel_distributor()))
    out.append(placed("intake-boot", intake_boot()))
    out.append(placed("boot-clamp_sensor", clamp_shapes(AFM_BOOT_R + 0.05, 10.0),
                      clamp_location((AFM[0], 281.5, AFM[1]), Y, (0, 0, 1))))
    out.append(placed("boot-clamp_throttle", clamp_shapes(TB_BOOT_R + 0.05, 10.0),
                      clamp_location((TB[0], 281.5, TB[1]), Y, tuple(BOOT_U))))
    out.append(placed("throttle-body", throttle_body()))
    out.append(placed("throttle-linkage", throttle_linkage()))
    out.append(placed("cold-start-valve", cold_start_valve()))
    out.append(placed("warmup-regulator", warmup_regulator()))
    out.append(placed("aux-air-valve", aux_air_valve()))
    out.append(placed("decel-valve", decel_valve()))
    out.append(placed("frequency-valve", frequency_valve()))
    for node, bodies in fuel_lines().items():
        out.append(placed(node, bodies))
    for k in ("L", "R"):
        out.append(placed(f"line-clip_{k}", line_clip(k)))
    for node, bodies in hoses().items():
        out.append(placed(node, bodies))
    return out
