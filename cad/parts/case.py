"""Crankcase of the complete engine, and the oil parts that hang on it.

Engine frame (cad/layout.py): +X car's right, +Y up, +Z to the pulley end.
The two halves split on x = 0. Each is built in a "+X" frame (x measured
outwards from the split) and the left one is then mirrored, so the two share
their section; cylinders, bosses and ancillaries differ per side.

Interfaces ENGINE.md leaves open (agreed with the coordinator):
    main webs          MAIN_Z +/- 9 inside r 62, shell outer r 32.8
    IS bearings        shell outer r 20, 18 wide at z = -118 and +118
    oil pump           |x| <= 55, y -140..-62, z -168..-127 left empty
    nose bearing bore  r 28 (z 232..250); seal bores r 25 and r 55
    chain housings     flat faces at |x| = 84 with four M8 studs
    timing chest       gear cavity about the IS, bottom at y = -169
    distributor        boss ending at the s = 95 clamp face, bore r 13
"""
import math

import build123d as bd

import layout as L
import spec as S
from lib import Body, box, cyl, hex_prism, placed, premesh, revolve_profile, safe_chamfer, tube

G = 0.06                      # half the gap at the split face
SKIN = 0.45                   # machined skins
DECK = S.CASE_DECK_X - 0.03
HW = S.MAIN_BEARING_W / 2     # half width of a main web
SADDLE = S.MAIN_BEARING_OUTER_R
LINER = SADDLE + 0.9
IS_Y = L.IS_AXIS[1]
IS_BORE = 20.02
TB_Y = 70.0                   # through-bolt height
TB_SEAT = 87.0                # through-bolt seat faces
CHAIN_X = 84.0
Z_REAR = L.CASE_REAR_Z
Z_CHEST = 186.0
CAVITY_END = 240.0
Z_END = 246.4
STRAINER_Z = -40.0
CZ = {b: [c["z"] for c in L.CYLINDERS.values() if c["bank"] == b] for b in "LR"}
ALL_CZ = [c["z"] for c in L.CYLINDERS.values()]
CHAIN_FACE = {"L": (149.6, 191.6), "R": (204.4, 246.4)}
CHAIN_WINDOW = {"L": (155.6, 185.6), "R": (210.4, 240.4)}

THROUGH = ([(TB_Y, z) for z in (*L.MAIN_Z[:6], 174.0)]
           + [(-TB_Y, z) for z in L.MAIN_Z[:6]])            # 13 through-bolts
# perimeter nuts along the seam: (y, z)
SEAM = ([(100.6, z) for z in (-192, -148, -100, -66, 74, 112, 148)]
        + [(-157.1, z) for z in (-184, -136, -112, 42, 78, 112, 146, 232)]
        + [(-120.0, 251.5), (-60.0, 251.5)])
BREATHER_STUDS = [(x, z) for x in (38.5, -38.5) for z in (-24.5, 44.5)]
STRAINER_STUDS = [(56 * math.cos(math.radians(22.5 + 45 * k)),
                   STRAINER_Z + 56 * math.sin(math.radians(22.5 + 45 * k))) for k in range(8)]
IS_COVER_STUDS = [(24 * math.cos(math.radians(a)), IS_Y + 24 * math.sin(math.radians(a))) for a in (0, 120, 240)]
COOLER_STUDS = [(57.5, -167.0), (57.5, -197.0), (97.0, -182.0)]
COOLER_PORTS = [(71.0, -191.0), (71.0, -171.0)]
THERMO = (40.0, -118.0)       # (x, z)
GALLERY_PLUGS = [(-70.0, 224.0), (-12.0, 224.0)]            # (y, z), left side of the chest
SENDER = (-40.0, 163.0)
SWITCH = (30.0, 150.0)
RELIEF = [(-45.0, 88.0), (45.0, -100.0)]                    # (x, z), left then right


# ===========================================================================
# 2D helpers
# ===========================================================================
def _unit(x, y):
    n = math.hypot(x, y)
    return x / n, y / n


class Path:
    def __init__(self, u, v):
        self.start = self.cur = (u, v)
        self.segs = []

    def line(self, u, v):
        if math.dist(self.cur, (u, v)) > 1e-6:
            self.segs.append(("L", self.cur, (u, v)))
            self.cur = (u, v)
        return self

    def face(self, to3d):
        self.line(*self.start)
        edges = []
        for seg in self.segs:
            if seg[0] == "L":
                edges.append(bd.Edge.make_line(to3d(*seg[1]), to3d(*seg[2])))
            else:
                edges.append(bd.Edge.make_three_point_arc(to3d(*seg[1]), to3d(*seg[2]), to3d(*seg[3])))
        return bd.Face(bd.Wire(edges))


def poly(points):
    p = Path(*points[0])
    for q in points[1:]:
        p.line(*q)
    return p


def rounded(vertices):
    """Closed path through (u, v, r) vertices, each corner rounded by r."""
    n = len(vertices)
    corners = []
    for i, (px, py, r) in enumerate(vertices):
        ax, ay, _ = vertices[i - 1]
        cx, cy, _ = vertices[(i + 1) % n]
        u = _unit(ax - px, ay - py)
        v = _unit(cx - px, cy - py)
        ang = math.acos(max(-1.0, min(1.0, u[0] * v[0] + u[1] * v[1])))
        if r <= 0 or ang > math.pi - 1e-3:
            corners.append(((px, py), None, (px, py)))
            continue
        t = r / math.tan(ang / 2)
        limit = 0.499 * min(math.dist((ax, ay), (px, py)), math.dist((cx, cy), (px, py)))
        if t > limit:
            t = limit
            r = t * math.tan(ang / 2)
        t1 = (px + u[0] * t, py + u[1] * t)
        t2 = (px + v[0] * t, py + v[1] * t)
        bis = _unit(u[0] + v[0], u[1] + v[1])
        d = r / math.sin(ang / 2)
        centre = (px + bis[0] * d, py + bis[1] * d)
        corners.append((t1, (centre[0] - bis[0] * r, centre[1] - bis[1] * r), t2))
    path = Path(*corners[0][2])
    for t1, mid, t2 in corners[1:] + corners[:1]:
        path.line(*t1)
        if mid is not None:
            path.segs.append(("A", t1, mid, t2))
            path.cur = t2
    return path


def rect(u0, u1, v0, v1, r):
    return rounded([(u0, v0, r), (u1, v0, r), (u1, v1, r), (u0, v1, r)])


def prism_x(path, x0, x1):
    """Path in (y, z)."""
    face = path.face(lambda u, v: bd.Vector(x0, u, v))
    return bd.Solid.extrude(face, bd.Vector(x1 - x0, 0, 0))


def prism_y(path, y0, y1):
    """Path in (x, z)."""
    face = path.face(lambda u, v: bd.Vector(u, y0, v))
    return bd.Solid.extrude(face, bd.Vector(0, y1 - y0, 0))


def prism_z(path, z0, z1):
    """Path in (x, y)."""
    face = path.face(lambda u, v: bd.Vector(u, v, z0))
    return bd.Solid.extrude(face, bd.Vector(0, 0, z1 - z0))


def lathe_x(points, y=0.0, z=0.0):
    """Profile of (x, r) points revolved about the X-parallel axis at (y, z)."""
    face = poly(points).face(lambda a, r: bd.Vector(a, y + r, z))
    return bd.Solid.revolve(face, 360.0, bd.Axis((0, y, z), (1, 0, 0)))


def lathe_y(points, x=0.0, z=0.0):
    """Profile of (y, r) points revolved about the Y-parallel axis at (x, z)."""
    face = poly(points).face(lambda a, r: bd.Vector(x + r, a, z))
    return bd.Solid.revolve(face, 360.0, bd.Axis((x, 0, z), (0, 1, 0)))


def lathe_z(points, x=0.0, y=0.0):
    """Profile of (z, r) points revolved about the Z-parallel axis at (x, y)."""
    face = poly(points).face(lambda a, r: bd.Vector(x + r, y, a))
    return bd.Solid.revolve(face, 360.0, bd.Axis((x, y, 0), (0, 0, 1)))


def _solid(shape, what):
    sols = sorted(shape.solids(), key=lambda s: -s.volume) if shape is not None else []
    if not sols:
        raise ValueError(f"{what}: boolean produced nothing")
    for extra in sols[1:]:
        if extra.volume > 20.0:
            c = extra.center()
            print(f"  {what}: dropped a loose piece of {extra.volume:.0f} mm^3 at "
                  f"({c.X:.0f}, {c.Y:.0f}, {c.Z:.0f})")
    return sols[0]


def _boolean(base, tools, op, what):
    """One fuse or cut with many tools; one at a time if that fails."""
    try:
        out = getattr(base, op)(*tools)
        if out is not None and out.solids() and out.is_valid:
            return _solid(out, what)
    except Exception as exc:
        print(f"  {what}: {op} raised {exc}")
    print(f"  {what}: multi-{op} failed, applying tools one at a time")
    for i, t in enumerate(tools):
        try:
            out = getattr(base, op)(t)
            if out is not None and out.solids() and out.is_valid:
                base = _solid(out, what)
                continue
        except Exception:
            pass
        print(f"  {what}: {op} tool {i} failed, skipped")
    return base


def fuse(base, tools, what):
    return _boolean(base, tools, "fuse", what)


def cut(base, tools, what):
    return _boolean(base, tools, "cut", what)


def common(a, b):
    out = a & b
    if isinstance(out, (list, tuple)):
        out = bd.Compound(list(out))
    return out


def split_skin(casting, tool, what):
    """Peel the part of `casting` inside `tool` off as a machined surface."""
    skin = common(casting, tool)
    rest = casting - tool
    if skin is None or not skin.solids() or not rest.solids():
        print(f"  split_skin({what}): failed")
        return casting, None
    return _solid(rest, what), skin


def stud(p0, p1, r):
    """Stud with chamfered ends."""
    a, b = bd.Vector(*p0), bd.Vector(*p1)
    d = b - a
    c = min(0.9, r * 0.3)
    return revolve_profile([(0, 0), (0, r - c), (c, r), (d.length - c, r), (d.length, r - c), (d.length, 0)],
                           tuple(a), tuple(d))


def oring(x, mean_r, section_r):
    """O-ring of hexagonal section around the X axis (cheap to mesh)."""
    pts = [(x + section_r * math.cos(math.radians(60 * k)), mean_r + section_r * math.sin(math.radians(60 * k)))
           for k in range(6)]
    return lathe_x(pts)


# ===========================================================================
# Case halves
# ===========================================================================
MAIN = [(G, -150, 0), (52, -150, 10), (68, -138, 14), (84, -84, 20), (84, 74, 10), (68, 93, 10), (G, 93, 0)]
CAVITY = [(-2, -142, 0), (47, -142, 8), (61, -131, 12), (74, -80, 18), (74, 70, 8), (62, 85, 8), (-2, 85, 0)]
RIB = [(G, -154, 0), (54, -154, 10), (71.5, -141, 14), (88, -85, 20), (88, 76, 10), (70, 97, 10), (G, 97, 0)]
CHEST = [(G, -150, 0), (78, -150, 6), (84, -144, 4), (84, 42, 8), (76, 50, 6), (G, 50, 0)]
CHEST_CAVITY = [(-2, -142, 0), (71, -142, 6), (75, -136, 4), (75, 35, 6), (68, 43, 4), (-2, 43, 0)]
REAR = [(G, -135, 0), (40, -135, 12), (70, -122, 15), (111, -82, 20), (111, 50, 20), (96, 86, 15), (70, 94, 12), (G, 94, 0)]
LIP = [(-150, -205, 6), (105, -205, 8), (105, 180, 5), (55, 190, 4), (55, 252, 5), (-150, 252, 8),
       (-163, 239, 3), (-163, -196, 5)]           # (y, z)
# breathing windows and cast pockets in the main webs, (x, y)
WINDOWS = [
    [(14, 46, 5), (34, 37, 5), (60, 16, 8), (64, 56, 8), (16, 58, 5)],
    [(44, -14, 6), (66, -10, 6), (66, -56, 8), (28, -57, 6), (30, -44, 6)],
    [(33, -85, 6), (58, -85, 8), (54, -112, 6), (44, -132, 6), (33, -132, 6)],
]
POCKETS = [
    [(7, -47, 3), (20, -52, 3), (26, -76, 4), (7, -76, 4)],
    [(33, -63, 3), (60, -63, 4), (60, -79, 4), (36, -79, 3)],
    [(7, -126, 3), (24, -132, 4), (7, -137, 3)],
]


def _pad(z):
    """Barrel deck pad: a rounded square, scalloped top and bottom."""
    pad = prism_x(rect(-60, 60, z - 58, z + 58, 22), 76.0, DECK)
    pad = safe_chamfer(pad, [e for e in pad.edges() if abs(e.center().X - DECK) < 1e-3], 1.4)
    for s in (1, -1):
        pad = pad - cyl((70, s * 126.0, z), (130, s * 126.0, z), 70.0)
    return _solid(pad, "pad")


def _through_boss(y, z):
    return lathe_x([(66, 0), (66, 13.0), (83.5, 13.0), (85.0, 11.2), (TB_SEAT - 0.7, 11.2),
                    (TB_SEAT, 10.5), (TB_SEAT, 0)], y, z)


def _return_boss(z):
    return lathe_x([(62, 0), (62, 15.5), (84, 15.5), (88, 13.6), (108, 13.6), (109.5, 15.4),
                    (111.9, 15.4), (111.9, 0)], L.RETURN_TUBE_Y, z)


def _additions(side):
    """Everything that is solid before the machining, in the +X frame."""
    chest = prism_z(rounded(CHEST), Z_CHEST, Z_END)
    rear = prism_z(rounded(REAR), Z_REAR, -188.0)
    rear = safe_chamfer(rear, [e for e in rear.edges() if abs(e.center().Z + 188.0) < 1e-3
                               and e.center().X > 2], 2.0)
    lip = prism_x(rounded(LIP), G, 7.0)
    out = [chest, rear, lip]

    for y, z in SEAM:
        out.append(cyl((G, y, z), (7.0, y, z), 9.2 if y > 0 else 7.6))
    for z in L.MAIN_Z:
        out.append(prism_z(rounded(RIB), z - 2.8, z + 2.8))
    out.append(box(23, 29, 90, 96.4, -184, 178))                       # roof rib
    n = (0.959, -0.284)                                                # sump rib
    p0, p1 = (72.3, -123.5), (74.6, -115.5)
    out.append(prism_z(poly([(p0[0] - 2 * n[0], p0[1] - 2 * n[1]), (p0[0] + 3.5 * n[0], p0[1] + 3.5 * n[1]),
                             (p1[0] + 3.5 * n[0], p1[1] + 3.5 * n[1]), (p1[0] - 2 * n[0], p1[1] - 2 * n[1])]),
                       -188.0, 150.0))

    for z in CZ[side]:
        out.append(_pad(z))
        out.append(prism_x(rect(-63.5, 63.5, z - 55, z + 55, 20), 80.0, 87.0))
    for y, z in THROUGH:
        out.append(_through_boss(y, z))
    for z in L.RETURN_TUBE_Z[side]:
        out.append(_return_boss(z))

    # chain-housing face, gear belly, nose boss, strainer seat, relief column
    z0, z1 = CHAIN_FACE[side]
    pad = prism_x(rect(-146, -8, z0, z1, 7), 62.0, CHAIN_X)
    out.append(pad)
    belly = common(cyl((0, IS_Y, Z_CHEST), (0, IS_Y, 210.0), 71.0), box(G, 90, -169.0, -60, Z_CHEST, 210))
    out.append(_solid(belly, "belly"))
    out.append(_solid(common(cyl((0, 0, 232), (0, 0, 260), 40.0), box(G, 50, -50, 50, 230, 261)), "nose"))
    seat = common(cyl((0, -152.0, STRAINER_Z), (0, -144.0, STRAINER_Z), 66.0), box(G, 70, -160, -140, -110, 30))
    out.append(_solid(seat, "strainer seat"))
    x, z = RELIEF[0 if side == "L" else 1]
    out.append(lathe_y([(-152, 0), (-152, 14.0), (-108, 14.0), (-106, 12.0), (-106, 0)], abs(x), z))

    breather = prism_y(rounded([(G, -34, 0), (48, -34, 12), (48, 54, 12), (G, 54, 0)]), 83.0, 95.0)
    out.append(breather)

    if side == "R":
        block = box(46, 80, 72, 95, -202, -156)
        out.append(safe_chamfer(block, [e for e in block.edges() if abs(e.center().Y - 95) < 1e-3], 2.0))
        out.append(box(76, 105, 82, 95, -191, -173))
        out.append(lathe_y([(76, 0), (76, 26.0), (93, 26.5), (96, 25.0), (96, 0)], THERMO[0], THERMO[1]))
        out.append(lathe_y([(84, 0), (84, 12.5), (95.5, 12.5), (97, 11.0), (97, 0)], SWITCH[0], SWITCH[1]))
    else:
        out.append(lathe_y([(76, 0), (76, 21.0), (78, 22.5), (93.5, 22.5), (95, 21.0), (95, 0)],
                           abs(SENDER[0]), SENDER[1]))

    # bulges that clear the big ends of the opposite bank
    other = "L" if side == "R" else "R"
    for z in CZ[other]:
        z0, z1 = z - 17.0, z + 17.0
        if side == "L":
            z1 = min(z1, CHAIN_FACE["L"][0] - 0.6)
        bulge = common(cyl((0, 0, z0), (0, 0, z1), 89.0), box(70, 95, -48, 48, z0, z1))
        bulge = _solid(bulge, "bulge")
        out.append(safe_chamfer(bulge, [e for e in bulge.edges() if e.center().X > 80
                                        and (abs(e.center().Z - z0) < 1e-3 or abs(e.center().Z - z1) < 1e-3)], 2.0))

    # pulley end: ribs and bosses on the timing chest
    for ang, r1 in ((24.0, 80.0), (-24.0, 80.0), (-60.0, 74.0)):
        rib = box(37.0, r1, -2.4, 2.4, Z_END - 0.5, Z_END + 4.0).rotate(bd.Axis.Z, ang)
        out.append(rib)
    for ang, r1 in ((22.0, 70.0), (-36.0, 58.0)):
        rib = box(24.0, r1, -2.4, 2.4, Z_END - 0.5, Z_END + 3.5).rotate(bd.Axis.Z, ang)
        out.append(rib.moved(bd.Pos(0, IS_Y, 0)))
    boss = lathe_z([(Z_END - 1.0, 0), (Z_END - 1.0, 29.0), (Z_END + 3.0, 28.0), (Z_END + 5.0, 24.0),
                    (Z_END + 5.0, 0)], 0.0, IS_Y)
    out.append(_solid(common(boss, box(G, 40, IS_Y - 40, IS_Y + 40, 230, 260)), "is boss"))
    for x in (30.0, 56.0):
        out.append(box(x - 2.4, x + 2.4, 46, 53.6, 189.0, Z_END))
    for z in (214.0, 238.0):
        out.append(box(G, 70, 46, 53.2, z - 2.4, z + 2.4))
    if side == "L":
        for y in (-100.0, -40.0, 18.0):
            out.append(box(80, 87.4, y - 2.4, y + 2.4, 202.0, Z_END))
        for z in (204.5, 243.8):
            out.append(box(80, 87.0, -141.0, 39.0, z - 2.4, z + 2.4))
        for y, z in GALLERY_PLUGS:
            out.append(lathe_x([(80, 0), (80, 12.0), (87.5, 11.0), (87.5, 0)], y, z))

    # oil-jet lugs
    for z in CZ[side]:
        out.append(cyl((79, -60.5, z + 20), (68, -56.0, z + 20), 6.0))
    return out


def _machining(side):
    """Cutting tools, in the +X frame."""
    out = []
    # the bays between the main webs
    cup_x, cup_z, cup_r = (abs(SENDER[0]), SENDER[1], 22.5) if side == "L" else (THERMO[0], THERMO[1], 23.5)
    for i in range(6):
        z0, z1 = L.MAIN_Z[i] + HW, L.MAIN_Z[i + 1] - HW
        bay = prism_z(rounded(CAVITY), z0, z1)
        if z0 < cup_z + cup_r and z1 > cup_z - cup_r:
            bay = _solid(bay - cyl((cup_x, 76.0, cup_z), (cup_x, 99.0, cup_z), cup_r), "bay")
        out.append(bay)
    # timing chest, keeping the nose-bearing boss and its two stays
    chest = prism_z(rounded(CHEST_CAVITY), Z_CHEST, CAVITY_END)
    chest = chest - cyl((0, 0, 232), (0, 0, 242), 40.0) - box(-3, 80, -4, 4, 234, 242) \
        - box(-3, 4, -46, -30, 234, 242)
    out.append(chest)
    out.append(cyl((0, 0, Z_CHEST - 0.02), (0, 0, 232.0), 42.0))
    out.append(_solid(common(cyl((0, IS_Y, 188), (0, IS_Y, 208), 69.0), box(-3, 75, -167.0, -20, 188, 208)),
                      "gear cavity"))
    out.append(cyl((0, IS_Y, 154), (0, IS_Y, 192), 46.0))          # IS sprocket
    out.append(cyl((0, IS_Y, 236), (0, IS_Y, 243), 22.0))          # IS pulley-end journal
    z0, z1 = CHAIN_WINDOW[side]
    out.append(prism_x(rect(-136, -20, z0, z1, 9), -2.0 if side == "L" else 60.0, 100.0))
    z0, z1 = CHAIN_FACE[side]
    out.append(box(CHAIN_X, 120, -147, -8, z0, z1))

    # crank, seals, intermediate shaft
    out.append(cyl((0, 0, -188), (0, 0, Z_CHEST + 0.02), LINER))
    out.append(cyl((0, 0, Z_REAR - 1), (0, 0, -193.0), 55.0))
    out.append(cyl((0, 0, -193.02), (0, 0, -186.0), 61.0))
    out.append(cyl((0, 0, 231.9), (0, 0, 250.0), 28.0))
    out.append(cyl((0, 0, 249.9), (0, 0, 262.0), 25.05))
    for a, b in ((-196.0, -127.0), (-109.0, 109.0), (127.0, 192.0)):
        out.append(cyl((0, IS_Y, a), (0, IS_Y, b), 24.0))
    for z in (-118.0, 118.0):
        out.append(cyl((0, IS_Y, z - 9.02), (0, IS_Y, z + 9.02), IS_BORE))
    out.append(cyl((0, IS_Y, Z_REAR - 1), (0, IS_Y, -195.0), 34.0))  # end cover recess

    # webs: windows, pockets, oil feeds, shell tab notches
    for i, z in enumerate(L.MAIN_Z[1:6], start=1):
        for w in WINDOWS:
            out.append(prism_z(rounded(w), z - 12, z + 12))
        for p in POCKETS:
            out.append(prism_z(rounded(p), z - HW - 1, z - HW + 3.2))
            out.append(prism_z(rounded(p), z + HW - 3.2, z + HW + 1))
    for p in POCKETS:
        out.append(prism_z(rounded(p), -168.0 - 3.2, -167.0))
    ang = math.radians(38.0 if side == "R" else -38.0)
    for z in L.MAIN_Z:
        out.append(cyl((0, 0, z), (39 * math.cos(ang), 39 * math.sin(ang), z), 3.0))
        for t in (1, -1):
            out.append(box(-3.1, 3.1, min(t * (SADDLE - 0.5), t * (SADDLE + 1.15)),
                           max(t * (SADDLE - 0.5), t * (SADDLE + 1.15)), z + 2.0, z + 7.1))
    for z in ALL_CZ:                                       # big ends sweep to r 83
        out.append(cyl((0, 0, z - 14.8), (0, 0, z + 14.8), 83.8))

    # barrels: spigot bores, head studs, drain holes
    for z in CZ[side]:
        out.append(cyl((58, 0, z), (125, 0, z), S.CASE_BORE_R))
        out.append(cyl((DECK - 1.3, 0, z), (DECK + 0.3, 0, z), S.CASE_BORE_R, S.CASE_BORE_R + 1.6))
        for sy, sz in S.STUD_YZ:
            out.append(cyl((79.9, sy, z + sz), (125, sy, z + sz), 5.05))
            out.append(cyl((DECK - 0.8, sy, z + sz), (DECK + 0.2, sy, z + sz), 5.05, 6.1))
        for dz in (-50.0, 50.0):
            out.append(cyl((98, -24.0, z + dz), (125, -24.0, z + dz), 2.7))

    # through-bolts and the seam
    for y, z in THROUGH:
        out.append(cyl((-2, y, z), (96, y, z), 5.2))
        out.append(cyl((TB_SEAT, y, z), (106, y, z), 10.8))
    for y, z in SEAM:
        out.append(cyl((-2, y, z), (7.2, y, z), 4.15))
        out.append(cyl((7.06, y, z), (22, y, z), 8.4))

    # oil return tubes
    for z in L.RETURN_TUBE_Z[side]:
        out.append(cyl((104.6, L.RETURN_TUBE_Y, z), (125, L.RETURN_TUBE_Y, z), 9.4))
        out.append(cyl((50, L.RETURN_TUBE_Y, z), (105, L.RETURN_TUBE_Y, z), 6.5))

    # breather, sump strainer, relief valve
    out.append(prism_y(rounded([(-2, -18, 0), (32, -18, 10), (32, 38, 10), (-2, 38, 0)]), 75.0, 101.0))
    out.append(box(-2, 50, 95, 125, -36, 56))
    out.append(cyl((0, -172, STRAINER_Z), (0, -128, STRAINER_Z), 47.0))
    out.append(cyl((0, -182, STRAINER_Z), (0, -152, STRAINER_Z), 66.5))
    x, z = RELIEF[0 if side == "L" else 1]
    out.append(cyl((abs(x), -165, z), (abs(x), -111.0, z), 9.2))
    out.append(cyl((abs(x), -118, z), (abs(x) - 20, -118, z), 5.0))

    if side == "R":
        for x, z in COOLER_PORTS:
            out.append(cyl((x, 55, z), (x, 101, z), 7.5))
        out.append(box(44, 112, 95, 125, -208, -156))
        out.append(cyl((THERMO[0], 80, THERMO[1]), (THERMO[0], 125, THERMO[1]), 20.0))
        out.append(cyl((THERMO[0], 96, THERMO[1]), (THERMO[0], 125, THERMO[1]), 33.5))
        out.append(cyl((SWITCH[0], 88, SWITCH[1]), (SWITCH[0], 99, SWITCH[1]), 5.0))
        out.append(cyl((SWITCH[0], 97, SWITCH[1]), (SWITCH[0], 125, SWITCH[1]), 13.0))
    else:
        x, z = abs(SENDER[0]), SENDER[1]
        out.append(cyl((x, 84, z), (x, 125, z), 19.0))
        out.append(cyl((x, 75.5, z), (x, 85, z), 6.0))

    # gearbox face: bolt holes and cast pockets
    for x, y in ((92, 72), (101, -66), (44, -122)):
        out.append(cyl((x, y, Z_REAR - 1), (x, y, -184), 5.2))
        out.append(cyl((x, y, Z_REAR - 0.1), (x, y, Z_REAR + 1.2), 6.8, 5.2))
    for p in ([(56, 38, 7), (92, 40, 8), (84, 72, 8), (48, 74, 6)],
              [(66, 16, 6), (100, 22, 7), (100, -44, 7), (66, -14, 6)],
              [(52, -52, 6), (88, -52, 7), (72, -98, 8), (44, -86, 6)],
              [(12, 68, 5), (36, 66, 5), (30, 84, 5), (12, 86, 5)]):
        out.append(prism_z(rounded(p), Z_REAR - 1, Z_REAR + 8.0))
    return out


def _distributor(side, casting):
    """Distributor boss (left half) and the pinion cavity both halves share."""
    o = bd.Vector(*L.DIST_ORIGIN)
    d = bd.Vector(*L.DIST_DIR).normalized()

    def at(s):
        return tuple(o + d * s)

    s_face = L.DIST_BODY_S[0]
    tools = [cyl(at(-16), at(17), 15.0), cyl(at(0), at(s_face + 4), 13.0),
             cyl(at(s_face - 1.2), at(s_face + 0.2), 13.0, 14.4),
             cyl((0, 0, Z_CHEST), (0, 0, 208.5), 41.6)]            # keeps the boss off the timing gear
    if side == "L":
        boss = cyl(at(22), at(s_face - 9), 15.5) + cyl(at(s_face - 9), at(s_face - 6), 15.5, 18.5) \
            + cyl(at(s_face - 6), at(s_face), 18.5) + cyl(at(50), at(53), 15.5, 18.0) \
            + cyl(at(53), at(57), 18.0) + cyl(at(57), at(60), 18.0, 15.5)
        lug_at = bd.Vector(0, 0, 23.0)
        lug = cyl(tuple(o + d * (s_face - 12) + lug_at), tuple(o + d * s_face + lug_at), 6.5)
        web = box(-4, 4, -4.5, 4.5, 0, 23)
        plane = bd.Plane(origin=tuple(o + d * (s_face - 5)), x_dir=tuple(d), z_dir=(0, 0, 1))
        web = web.moved(plane.location)
        casting = fuse(casting, [boss, lug, web], "distributor boss")
    return cut(casting, tools, f"distributor bore {side}")


def _liners(side):
    """Line-bored saddle surfaces, +X frame."""
    out = []
    ang = math.radians(38.0 if side == "R" else -38.0)
    t = 1 if side == "R" else -1
    for z in L.MAIN_Z:
        ring = tube((0, 0, z - HW), (0, 0, z + HW), LINER, SADDLE)
        ring = _solid(common(ring, box(G, 40, -40, 40, z - 12, z + 12)), "liner")
        ring = ring - cyl((0, 0, z), (45 * math.cos(ang), 45 * math.sin(ang), z), 3.0)
        ring = ring - box(-3.1, 3.1, min(t * (SADDLE - 0.5), t * (SADDLE + 1.15)),
                          max(t * (SADDLE - 0.5), t * (SADDLE + 1.15)), z + 2.0, z + 7.1)
        out.append(_solid(ring, "liner"))
    return out


def _half_studs(side):
    """Studs screwed into one half, engine frame."""
    sx = 1 if side == "R" else -1
    out = []
    if side == "L":
        for y, z in SEAM:
            out.append(stud((-6, y, z), (16.6, y, z), 4.0))
    for x, z in BREATHER_STUDS:
        if x * sx > 0:
            out.append(stud((x, 84, z), (x, 108.6, z), 3.0))
    for x, z in STRAINER_STUDS:
        if x * sx > 0:
            out.append(stud((x, -143, z), (x, -164.9, z), 3.0))
    for x, y in IS_COVER_STUDS:
        if x * sx > 0:
            out.append(stud((x, y, -186), (x, y, -204.6), 3.0))
    zc = L.CHAIN_Z[side]
    for y in (-141.0, -14.0):
        for z in (zc - 16.0, zc + 16.0):
            out.append(stud((sx * 70, y, z), (sx * (CHAIN_X + 12), y, z), 4.0))
    if side == "R":
        for x, z in COOLER_STUDS:
            out.append(stud((x, 84, z), (x, 110, z), 4.0))
        for dz in (-25.0, 25.0):
            out.append(stud((THERMO[0], 86, THERMO[1] + dz), (THERMO[0], 109.4, THERMO[1] + dz), 3.0))
    else:
        o, d = bd.Vector(*L.DIST_ORIGIN), bd.Vector(*L.DIST_DIR).normalized()
        a = o + d * (L.DIST_BODY_S[0] - 8) + bd.Vector(0, 0, 23.0)
        out.append(stud(tuple(a), tuple(a + d * 22.0), 3.0))
    return out


def _jets(side):
    sx = 1 if side == "R" else -1
    bodies = []
    d = bd.Vector(0.52 * sx, 0.70, -0.49).normalized()
    for z in CZ[side]:
        a = bd.Vector(68.0 * sx, -56.0, z + 20)
        bodies.append(Body(premesh(hex_prism(tuple(a - d * 1.5), tuple(a + d * 2.5), 8.0), 0.35), "steel_zinc"))
        jet = cyl(tuple(a + d * 2.4), tuple(a + d * 8.5), 2.2) + cyl(tuple(a + d * 8.5), tuple(a + d * 10.5), 2.2, 1.3)
        jet = jet - cyl(tuple(a + d * 6.0), tuple(a + d * 12.0), 0.7)
        bodies.append(Body(premesh(_solid(jet, "jet"), 0.4), "bronze"))
    return bodies


def case_half(side):
    base = prism_z(rounded(MAIN), -190.0, Z_CHEST)
    ramp = prism_x(poly([(93.4, 181.0), (50.0, 188.0), (50.0, 262.0), (140.0, 262.0), (140.0, 181.0)]), -2.0, 130.0)
    base = _solid(base - ramp, "ramp")
    casting = fuse(base, _additions(side), f"case_{side} union")
    casting = cut(casting, _machining(side), f"case_{side} machining")

    # machined surfaces
    skins = []
    z0, z1 = CHAIN_FACE[side]
    for tool, what in ((box(-1, G + 0.4, -180, 120, -215, 270), "split face"),
                       (box(DECK - SKIN, 130, -64, 64, -212, 270), "deck"),
                       (box(CHAIN_X - SKIN, CHAIN_X + 2, -146, -8, z0, z1), "chain face"),
                       (box(-1, 130, -180, 120, Z_REAR - 1, Z_REAR + SKIN), "gearbox face")):
        casting, skin = split_skin(casting, tool, what)
        if skin is not None:
            skins.append(skin)
    liners = _liners(side)
    if side == "L":
        casting = casting.mirror(bd.Plane.YZ)
        skins = [s.mirror(bd.Plane.YZ) for s in skins]
        liners = [s.mirror(bd.Plane.YZ) for s in liners]
    casting = _distributor(side, casting)
    for i, s in enumerate(skins):
        # the pinion cavity passes through the split face
        if i == 0:
            o, d = bd.Vector(*L.DIST_ORIGIN), bd.Vector(*L.DIST_DIR).normalized()
            skins[i] = s - cyl(tuple(o + d * -16), tuple(o + d * 17), 15.0) \
                - cyl(tuple(o), tuple(o + d * (L.DIST_BODY_S[0] + 4)), 13.0)

    bodies = [Body(premesh(casting, 0.3), "al_cast")]
    bodies += [Body(premesh(s, 0.38), "al_machined") for s in skins]
    bodies += [Body(premesh(s, 0.2), "al_machined") for s in liners]
    bodies += [Body(premesh(s, 0.5), "steel_dark") for s in _half_studs(side)]
    bodies += _jets(side)
    if side == "L":
        washer = lathe_x([(-88.4, 5.0), (-88.4, 10.2), (-87.55, 10.2), (-87.55, 5.0)])
        head = hex_prism((-94.0, 0, 0), (-88.4, 0, 0), 15.0)
        head = head & lathe_x([(-94.0, 0), (-94.0, 7.4), (-93.0, 8.8), (-88.4, 8.8), (-88.4, 0)])
        head = premesh(_solid(head, "gallery plug"), 0.3)
        washer = premesh(washer, 0.3)
        for y, z in GALLERY_PLUGS:
            bodies.append(Body(head.moved(bd.Pos(0, y, z)), "steel_zinc"))
            bodies.append(Body(washer.moved(bd.Pos(0, y, z)), "copper"))
    return placed(f"case_{side}", bodies)


# ===========================================================================
# Fasteners
# ===========================================================================
def _nut_bodies(af, height, bore, washer_r, washer_t):
    """Washer and chamfered hex nut along +X from the seat at x = 0."""
    washer = lathe_x([(0.03, bore + 0.15), (0.03, washer_r - 0.3), (0.35, washer_r), (washer_t, washer_r),
                      (washer_t, bore + 0.15)])
    r = af / 2
    nut = hex_prism((washer_t + 0.03, 0, 0), (washer_t + height, 0, 0), af)
    x0, x1 = washer_t + 0.03, washer_t + height
    nut = nut & lathe_x([(x0, 0), (x0, r), (x0 + 0.8, r * 1.18), (x1 - 0.8, r * 1.18), (x1, r * 0.94), (x1, 0)])
    nut = _solid(nut - cyl((x0 - 1, 0, 0), (x1 + 1, 0, 0), bore + 0.05), "nut")
    return [Body(premesh(washer, 0.32), "steel_zinc"), Body(premesh(nut, 0.32), "steel_zinc")]


_FACING = {"+x": (0, 0, 0), "-x": (0, 180, 0), "+y": (0, 0, 90), "-y": (0, 0, -90),
           "+z": (0, -90, 0), "-z": (0, 90, 0)}


def _at(pos, facing="+x"):
    return bd.Location(pos, _FACING[facing])


def through_bolts():
    """13 through-bolts: head on the right half, domed nut on the left."""
    washer = lathe_x([(0.03, 5.2), (0.03, 9.6), (0.4, 10.0), (1.7, 10.0), (1.7, 5.2)])
    seal = oring(2.7, 6.2, 1.1)
    length = 2 * TB_SEAT + 9.0
    head = hex_prism((3.85, 0, 0), (11.8, 0, 0), 15.0)
    head = head & lathe_x([(3.85, 0), (3.85, 7.5), (4.7, 8.8), (11.0, 8.8), (11.8, 7.2), (11.8, 0)])
    shank = lathe_x([(-length, 0), (-length, 3.9), (-length + 1.2, 5.0), (4.2, 5.0), (4.2, 0)])
    bolt = _solid(head + shank, "through bolt")
    bolt_bodies = [Body(premesh(bolt, 0.28), "steel_dark"), Body(premesh(washer, 0.3), "steel_zinc"),
                   Body(premesh(seal, 0.3), "rubber")]

    nut = hex_prism((3.85, 0, 0), (10.0, 0, 0), 15.0)
    nut = nut & lathe_x([(3.85, 0), (3.85, 7.5), (4.7, 8.8), (9.2, 8.8), (10.0, 7.6), (10.0, 0)])
    dome = lathe_x([(10.0, 0), (10.0, 7.0), (12.2, 6.8), (13.8, 5.8), (14.8, 3.9), (15.2, 0)])
    cap = _solid(nut + dome, "cap nut")
    cap = _solid(cap - cyl((2, 0, 0), (10.4, 0, 0), 5.05), "cap nut bore")
    nut_bodies = [Body(premesh(cap, 0.3), "steel_zinc"), Body(bolt_bodies[1].shape, "steel_zinc"),
                  Body(bolt_bodies[2].shape, "rubber")]

    out = []
    for i, (y, z) in enumerate(THROUGH, start=1):
        out.append(placed(f"through-bolt_{i}", bolt_bodies, _at((TB_SEAT, y, z), "+x")))
        out.append(placed(f"through-nut_{i}", nut_bodies, _at((-TB_SEAT, y, z), "-x")))
    return out


def small_hardware():
    m8 = _nut_bodies(13.0, 6.5, 4.0, 7.8, 1.5)
    m6 = _nut_bodies(10.0, 4.45, 3.0, 6.0, 1.0)
    out = []
    for i, (y, z) in enumerate(SEAM, start=1):
        out.append(placed(f"case-nut_{i}", m8, _at((7.06, y, z), "+x")))
    for i, (x, z) in enumerate(COOLER_STUDS, start=1):
        out.append(placed(f"oil-cooler-nut_{i}", m8, _at((x, 101.5, z), "+y")))
    for i, (x, z) in enumerate(BREATHER_STUDS, start=1):
        out.append(placed(f"breather-nut_{i}", m6, _at((x, 101.5, z), "+y")))
    for i, (x, z) in enumerate(STRAINER_STUDS, start=1):
        out.append(placed(f"strainer-nut_{i}", m6, _at((x, -159.5, z), "-y")))
    for i, dz in enumerate((-25.0, 25.0), start=1):
        out.append(placed(f"thermostat-nut_{i}", m6, _at((THERMO[0], 101.0, THERMO[1] + dz), "+y")))
    for i, (x, y) in enumerate(IS_COVER_STUDS, start=1):
        out.append(placed(f"is-cover-nut_{i}", m6, _at((x, y, -199.3), "-z")))
    return out


# ===========================================================================
# Oil parts
# ===========================================================================
def return_tubes():
    x0, x1 = L.RETURN_TUBE_X
    r = L.RETURN_TUBE_R
    outer = [(x0, 7.3), (x0 + 0.8, r), (x0 + 2.2, r), (x0 + 2.2, 6.9), (x0 + 5.0, 6.9), (x0 + 5.0, r),
             (x0 + 7.6, r), (x0 + 9.0, 10.4), (x0 + 11.4, 10.4), (x0 + 12.8, r - 0.6),
             (x1 - 12.8, r - 0.6), (x1 - 11.4, 10.4), (x1 - 9.0, 10.4), (x1 - 7.6, r),
             (x1 - 5.0, r), (x1 - 5.0, 6.9), (x1 - 2.2, 6.9), (x1 - 2.2, r), (x1 - 0.8, r), (x1, 7.3)]
    body = lathe_x(outer + [(x1, 6.4), (x0, 6.4)])
    bodies = [Body(premesh(body, 0.2), "al_machined"),
              Body(premesh(oring(x0 + 3.6, 8.0, 1.3), 0.3), "rubber"),
              Body(premesh(oring(x1 - 3.6, 8.0, 1.3), 0.3), "rubber")]
    bodies[2] = Body(bodies[2].shape, "rubber")
    out = []
    for side in "LR":
        for k, z in enumerate(L.RETURN_TUBE_Z[side], start=1):
            loc = bd.Location((0, L.RETURN_TUBE_Y, z), (0, 180 if side == "L" else 0, 0))
            out.append(placed(f"return-tube_{side}{k}", bodies, loc))
    return out


def _ring_y(y0, y1, r_out, r_in, holes=(), hole_r=3.1):
    ring = lathe_y([(y0, r_in), (y0, r_out), (y1, r_out), (y1, r_in)], 0.0, STRAINER_Z)
    if holes:
        ring = cut(ring, [cyl((x, y0 - 2, z), (x, y1 + 2, z), hole_r) for x, z in holes], "ring")
    return ring


def sump():
    out = []
    out.append(placed("strainer-gasket_1", Body(premesh(
        _ring_y(-152.82, -152.03, 62.0, 49.0, STRAINER_STUDS), 0.24), "gasket")))
    out.append(placed("strainer-gasket_2", Body(premesh(
        _ring_y(-155.27, -154.48, 62.0, 49.0, STRAINER_STUDS), 0.24), "gasket")))

    # strainer: flange, drawn cup and a woven screen
    flange = _ring_y(-154.45, -152.85, 62.0, 44.6, STRAINER_STUDS)
    cup = lathe_y([(-153.5, 44.6), (-153.5, 46.0), (-141.0, 46.0), (-136.0, 43.0), (-135.0, 41.0),
                   (-136.0, 40.6), (-137.2, 42.2), (-141.6, 44.6)], 0.0, STRAINER_Z)
    slots = [box(-3.2, 3.2, -151.0, -143.0, 40, 50).rotate(bd.Axis.Y, a).moved(bd.Pos(0, 0, STRAINER_Z))
             for a in range(0, 360, 30)]
    cup = cut(cup, slots, "strainer cup")
    shell = _solid(flange + cup, "strainer shell")
    wires = []
    for i in range(-6, 7):
        u = i * 6.2
        half = math.sqrt(max(0.0, 41.2 ** 2 - u * u))
        wires.append(box(u - 0.55, u + 0.55, -136.3, -135.6, STRAINER_Z - half, STRAINER_Z + half))
        wires.append(box(-half, half, -136.95, -136.3, STRAINER_Z + u - 0.55, STRAINER_Z + u + 0.55))
    out.append(placed("oil-strainer", [Body(premesh(shell, 0.24), "steel_zinc"),
                                       Body(bd.Compound(wires), "steel_valve")]))

    # plate with the drain boss
    plate = lathe_y([(-155.3, 9.15), (-155.3, 61.0), (-156.2, 62.0), (-158.4, 62.0), (-159.5, 60.8),
                     (-159.5, 49.0), (-158.0, 47.0), (-158.0, 40.0), (-159.5, 38.0), (-159.5, 30.0),
                     (-158.0, 28.0), (-158.0, 19.0), (-161.0, 17.0), (-161.5, 15.5), (-161.5, 9.15)],
                    0.0, STRAINER_Z)
    plate = cut(plate, [cyl((x, -170, z), (x, -150, z), 3.15) for x, z in STRAINER_STUDS], "plate")
    out.append(placed("strainer-plate", Body(premesh(plate, 0.2), "paint_black")))

    washer = lathe_y([(-162.4, 9.2), (-162.4, 13.0), (-161.55, 13.0), (-161.55, 9.2)], 0.0, STRAINER_Z)
    head = hex_prism((0, -164.95, STRAINER_Z), (0, -162.45, STRAINER_Z), 19.0)
    stem = lathe_y([(-162.5, 0), (-162.5, 9.0), (-156.5, 9.0), (-155.8, 8.0), (-152.5, 4.5), (-152.5, 0)],
                   0.0, STRAINER_Z)
    plug = _solid(head + stem, "drain plug")
    plug = _solid(plug - cyl((0, -170, STRAINER_Z), (0, -161.0, STRAINER_Z), 5.0), "drain socket")
    out.append(placed("drain-plug", [Body(premesh(plug, 0.25), "steel_dark"), Body(premesh(washer, 0.3), "copper")]))
    return out


def breather():
    outline = rect(-46, 46, -32, 52, 14)
    holes = [cyl((x, 80, z), (x, 130, z), 3.15) for x, z in BREATHER_STUDS]
    gasket = prism_y(outline, 95.03, 95.87)
    gasket = cut(gasket, holes + [prism_y(rect(-32, 32, -18, 38, 10), 90, 100)], "breather gasket")

    flange = prism_y(outline, 95.9, 101.5)
    flange = safe_chamfer(flange, [e for e in flange.edges() if abs(e.center().Y - 101.5) < 1e-3], 1.2)
    face = rect(-34, 34, -18, 38, 16).face(lambda u, v: bd.Vector(u, 101.0, v))
    dome = bd.Solid.extrude_taper(face, bd.Vector(0, 17.0, 0), 20.0)
    dome = safe_chamfer(dome, [e for e in dome.edges() if abs(e.center().Y - 118.0) < 1e-3], 3.0)
    n = bd.Vector(0, 0.78, 0.626).normalized()
    a = bd.Vector(0, 108.0, 16.0)
    stub = cyl(tuple(a), tuple(a + n * 10), 19.0, 16.0) + cyl(tuple(a + n * 10), tuple(a + n * 32), 14.5) \
        + cyl(tuple(a + n * 32), tuple(a + n * 34.5), 14.5, 16.2) + cyl(tuple(a + n * 34.5), tuple(a + n * 37), 16.2, 14.5) \
        + cyl(tuple(a + n * 37), tuple(a + n * 40), 14.5)
    boss = lathe_y([(110, 0), (110, 12.5), (119.5, 12.0), (121.0, 10.5), (121.0, 0)], -18.0, -4.0)
    ribs = [box(-1.8, 1.8, 116.0, 120.0, -12, 14), box(12, 26, 116.0, 119.6, -6, -2.4)]
    cover = fuse(_solid(flange, "flange"), [dome, stub, boss, *ribs], "breather cover")
    cover = cut(cover, holes + [cyl(tuple(a - n * 6), tuple(a + n * 45), 11.5),
                                prism_y(rect(-28, 28, -13, 33, 10), 90, 108.0)], "breather cover")
    cover_bodies = [Body(premesh(cover, 0.24), "al_cast")]
    hexa = hex_prism((-18, 121.02, -4), (-18, 128.0, -4), 17.0)
    sensor = lathe_y([(127.9, 0), (127.9, 7.0), (136.0, 7.0), (137.5, 5.5), (137.5, 0)], -18.0, -4.0)
    cover_bodies.append(Body(premesh(_solid(hexa, "sensor hex"), 0.3), "brass"))
    cover_bodies.append(Body(premesh(sensor, 0.3), "steel_zinc"))
    cover_bodies.append(Body(box(-21.2, -14.8, 137.5, 146.5, -4.5, -3.5), "brass"))
    return [placed("breather-gasket", Body(premesh(gasket, 0.24), "gasket")),
            placed("breather-cover", cover_bodies)]


def thermostat():
    x, z = THERMO
    body = lathe_y([(82.0, 0), (82.0, 17.5), (83.2, 19.7), (93.4, 19.7), (93.4, 17.8), (96.0, 17.8),
                    (96.0, 0)], x, z)
    body = cut(body, [box(x - 25, x + 25, 83.5, 90.0, z - 6, z + 6)], "thermostat slots")
    core = lathe_y([(83.5, 0), (83.5, 13.0), (92.0, 13.0), (92.0, 0)], x, z)
    outline = lathe_y([(96.0, 0), (96.0, 22.0), (101.0, 22.0), (101.0, 0)], x, z)
    ears = [cyl((x, 96, z + dz), (x, 101, z + dz), 8.5) for dz in (-25.0, 25.0)]
    ears += [box(x - 8.5, x + 8.5, 96, 101, z - 25, z + 25)]
    top = lathe_y([(101.0, 0), (101.0, 17.0), (104.5, 16.5), (107.0, 12.0), (107.8, 6.0), (107.8, 0)], x, z)
    cap = fuse(outline, ears + [top, body], "thermostat")
    cap = cut(cap, [cyl((x, 90, z + dz), (x, 110, z + dz), 3.15) for dz in (-25.0, 25.0)], "thermostat holes")
    pin = lathe_y([(107.7, 0), (107.7, 4.0), (109.2, 4.0), (110.0, 3.0), (110.0, 0)], x, z)
    seal = lathe_y([(93.6, 17.85), (93.6, 19.3), (94.7, 19.9), (95.8, 19.3), (95.8, 17.85)], x, z)
    return [placed("oil-thermostat", [Body(premesh(cap, 0.24), "al_machined"), Body(premesh(pin, 0.3), "brass"),
                                      Body(premesh(seal, 0.24), "rubber"), Body(premesh(core, 0.3), "copper")])]


def senders():
    x, z = SENDER
    base = hex_prism((x, 84.03, z), (x, 89.5, z), 22.0)
    can = lathe_y([(89.4, 0), (89.4, 12.0), (91.4, 15.5), (99.4, 15.5), (100.0, 16.4), (102.2, 16.4),
                   (102.8, 14.0), (102.8, 0)], x, z)
    thread = lathe_y([(76.0, 0), (76.0, 4.6), (77.0, 5.8), (84.1, 5.8), (84.1, 0)], x, z)
    insulator = lathe_y([(102.8, 0), (102.8, 11.0), (104.2, 10.0), (105.8, 6.0), (106.6, 6.0), (106.6, 0)], x, z)
    post = lathe_y([(106.6, 0), (106.6, 3.0), (109.4, 3.0), (110.0, 2.2), (110.0, 0)], x, z)
    nut = hex_prism((x, 106.6, z), (x, 108.4, z), 8.0)
    sender = [Body(premesh(_solid(base + thread, "sender base"), 0.3), "brass"),
              Body(premesh(can, 0.24), "steel_zinc"), Body(premesh(insulator, 0.3), "plastic_black"),
              Body(premesh(post, 0.35), "brass"), Body(premesh(nut, 0.35), "brass")]

    x, z = SWITCH
    hexa = hex_prism((x, 97.03, z), (x, 102.0, z), 17.0)
    neck = lathe_y([(90.0, 0), (90.0, 3.8), (91.0, 4.8), (97.1, 4.8), (97.1, 0)], x, z)
    shell = lathe_y([(101.9, 0), (101.9, 8.5), (105.6, 8.5), (106.4, 7.4), (106.4, 0)], x, z)
    cap = lathe_y([(106.4, 0), (106.4, 5.0), (108.0, 4.4), (108.0, 0)], x, z)
    blade = box(x - 2.6, x + 2.6, 108.0, 110.0, z - 0.45, z + 0.45)
    switch = [Body(premesh(_solid(hexa + neck, "switch base"), 0.3), "steel_zinc"),
              Body(premesh(shell, 0.3), "steel_zinc"), Body(premesh(cap, 0.35), "plastic_black"),
              Body(blade, "brass")]
    return [placed("oil-pressure-sender", sender), placed("oil-pressure-switch", switch)]


def relief_valves():
    out = []
    helix = bd.Helix(pitch=3.6, height=25.2, radius=5.8)
    # an eight-sided wire meshes far more cheaply than a round one
    profile = bd.Plane(origin=helix @ 0, z_dir=helix % 0) * bd.RegularPolygon(radius=1.1, side_count=8)
    spring = bd.sweep(profile, path=helix, is_frenet=True)
    spring = _solid(spring, "relief spring").rotate(bd.Axis.X, -90)
    spring = premesh(spring, 0.55)
    washer = lathe_y([(-153.0, 9.3), (-153.0, 13.2), (-152.03, 13.2), (-152.03, 9.3)])
    head = hex_prism((0, -162.4, 0), (0, -153.03, 0), 22.0)
    head = head & lathe_y([(-162.4, 0), (-162.4, 11.0), (-161.0, 12.9), (-153.0, 12.9), (-153.0, 0)])
    thread = lathe_y([(-153.1, 0), (-153.1, 9.0), (-143.4, 9.0), (-142.8, 8.3), (-142.8, 0)])
    plug = _solid(head + thread, "relief plug")
    plug = _solid(plug - cyl((0, -149.2, 0), (0, -140, 0), 7.4), "spring seat")
    piston = lathe_y([(-123.0, 6.9), (-123.0, 8.2), (-122.0, 9.05), (-116.0, 9.05), (-116.0, 8.2),
                      (-114.8, 8.2), (-114.8, 9.05), (-112.4, 9.05), (-111.6, 8.2), (-111.6, 0),
                      (-114.0, 0), (-114.0, 6.9)])
    plug_bodies = [Body(premesh(plug, 0.28), "steel_zinc"), Body(premesh(washer, 0.3), "copper")]
    spring_bodies = [Body(spring, "steel_dark")]
    piston_bodies = [Body(premesh(piston, 0.28), "steel_polished")]
    for i, (x, z) in enumerate(RELIEF, start=1):
        loc = bd.Location((x, 0, z))
        out.append(placed(f"relief-plug_{i}", plug_bodies, loc))
        out.append(placed(f"relief-spring_{i}", spring_bodies, bd.Location((x, -149.0, z))))
        out.append(placed(f"relief-piston_{i}", piston_bodies, loc))
    return out


def is_cover():
    """Cover over the flywheel end of the intermediate shaft."""
    z0, z1 = -199.3, -195.35
    plate = cyl((0, IS_Y, z0), (0, IS_Y, z1), 23.0)
    extra = [cyl((x, y, z0), (x, y, z1), 7.6) for x, y in IS_COVER_STUDS]
    extra.append(lathe_z([(-202.6, 0), (-202.6, 9.0), (-201.0, 11.5), (-199.2, 12.0), (-199.2, 0)], 0.0, IS_Y))
    for x, y in IS_COVER_STUDS:
        dx, dy = x / 24.0, (y - IS_Y) / 24.0
        rib = box(0, 20, -1.6, 1.6, -201.4, -199.2)
        rib = rib.rotate(bd.Axis.Z, math.degrees(math.atan2(dy, dx))).moved(bd.Pos(0, IS_Y, 0))
        extra.append(rib)
    cover = fuse(plate, extra, "is cover")
    cover = cut(cover, [cyl((x, y, -210), (x, y, -190), 3.15) for x, y in IS_COVER_STUDS]
                + [cyl((x, y, -215), (x, y, z0), 6.3) for x, y in IS_COVER_STUDS], "is cover holes")
    gasket = cyl((0, IS_Y, -195.32), (0, IS_Y, -195.03), 28.0)
    gasket = cut(gasket, [cyl((x, y, -200), (x, y, -190), 3.15) for x, y in IS_COVER_STUDS]
                 + [cyl((0, IS_Y, -200), (0, IS_Y, -190), 17.0)], "is gasket")
    return [placed("is-cover", [Body(premesh(cover, 0.24), "al_machined"), Body(premesh(gasket, 0.3), "gasket")])]


def oil_cooler():
    """Engine-mounted cooler: cast foot, two side tanks, flat tubes and fins."""
    foot = prism_y(rounded([(50.6, -205, 5), (66, -206, 4), (96, -196, 6), (105, -190, 6), (105, -174, 6),
                            (96, -166, 6), (66, -158, 4), (50.6, -159, 5)]), 95.9, 101.5)
    foot = safe_chamfer(foot, [e for e in foot.edges() if abs(e.center().Y - 101.5) < 1e-3], 1.0)
    neck = prism_y(rounded([(66, -204, 6), (88, -199, 8), (88, -166, 8), (66, -160, 6)]), 101.0, 116.0)
    manifold = prism_y(rect(66, 150, -202, -166, 9), 114.0, 122.0)
    tanks = []
    for x0, x1 in ((56.0, 70.0), (149.0, 163.0)):
        t = prism_y(rect(x0, x1, -211, -157, 6), 114.0, 228.0)
        t = safe_chamfer(t, [e for e in t.edges() if abs(e.center().Y - 228.0) < 1e-3], 2.0)
        tanks.append(t)
    cap = box(69, 150, 224.5, 228.0, -209.0, -159.0)
    for x0, x1 in ((56.0, 70.0), (149.0, 163.0)):
        for y in (132.0, 170.0, 208.0):
            tanks.append(prism_y(rect(x0 - 1.0, x1 + 1.0, -212, -156, 7), y - 1.6, y + 1.6))
    for z in (-200.0, -184.0, -168.0):
        tanks.append(box(66, 153, 227.5, 229.6, z - 1.8, z + 1.8))
    body = fuse(foot, [neck, manifold, *tanks, cap], "oil cooler")
    holes = [cyl((x, 80, z), (x, 112.5, z), 4.2) for x, z in COOLER_STUDS]
    holes += [cyl((x, 90, z), (x, 108, z), 6.0) for x, z in COOLER_PORTS]
    body = cut(body, holes, "oil cooler holes")

    core, fins = [], []
    pitch, first = 11.2, 122.5
    for k in range(10):
        y = first + k * pitch
        core.append(box(69.5, 149.5, y, y + 3.0, -210.0, -158.0))
        if k < 9:
            for i in range(24):
                x = 71.6 + i * 3.3
                fins.append(box(x, x + 0.5, y + 3.0, y + pitch, -208.6 + (i % 2) * 0.7, -159.4 - (i % 2) * 0.7))
    strap = [box(60, 66.5, 115, 228, -156.9, -154.6), box(60, 66.5, 226, 229.6, -170, -154.6),
             box(152.5, 159, 150, 228, -156.9, -154.6)]
    bolts = [premesh(hex_prism((x, y, -154.6), (x, y, -152.2), 9.0), 0.35)
             for x, y in ((63.2, 120.0), (63.2, 214.0), (155.8, 214.0))]
    out = [placed("oil-cooler", [Body(premesh(body, 0.26), "al_cast"), Body(bd.Compound(core), "al_machined"),
                                 Body(bd.Compound(fins), "al_fin"), Body(bd.Compound(strap), "paint_black"),
                                 Body(bd.Compound(bolts), "steel_zinc")])]
    for i, (x, z) in enumerate(COOLER_PORTS, start=1):
        seal = lathe_y([(95.03, 6.3), (95.03, 9.2), (95.87, 9.2), (95.87, 6.3)], x, z)
        out.append(placed(f"oil-cooler-seal_{i}", Body(premesh(seal, 0.3), "rubber")))
    return out


def build():
    out = [case_half("L"), case_half("R")]
    out += through_bolts()
    out += small_hardware()
    out += return_tubes()
    out += sump()
    out += breather()
    out += thermostat()
    out += senders()
    out += relief_valves()
    out += is_cover()
    out += oil_cooler()
    return out
