"""Bottom end: one crank throw, the connecting rod and its hardware, the plain
bearings, and a skeleton section of the die-cast crankcase.

Rest pose: crankpin at (+CRANK_R, 0), wrist pin at (PIN_X_TDC, 0).
"""
import math

import build123d as bd

from lib import Body, box, cyl, hex_prism, placed, rbox_x, safe_chamfer, safe_fillet, tube
import spec as S

B = (S.CRANK_R, 0.0)          # big-end / crankpin centre
P = (S.PIN_X_TDC, 0.0)        # small-end / wrist-pin centre
SPLIT = S.ROD_SPLIT_X
BY = S.ROD_BOLT_Y


# ===========================================================================
# 2D construction helpers
# ===========================================================================
def _unit(x, y):
    n = math.hypot(x, y)
    return x / n, y / n


class Path:
    """A chain of lines and circular arcs in a 2D (u, v) plane."""

    def __init__(self, u, v):
        self.start = self.cur = (u, v)
        self.segs = []

    def line(self, u, v):
        if math.dist(self.cur, (u, v)) > 1e-6:
            self.segs.append(("L", self.cur, (u, v)))
            self.cur = (u, v)
        return self

    def arc(self, centre, end, ccw=True):
        cx, cy = centre
        r = math.dist(centre, self.cur)
        a0 = math.atan2(self.cur[1] - cy, self.cur[0] - cx)
        a1 = math.atan2(end[1] - cy, end[0] - cx)
        if ccw and a1 <= a0:
            a1 += 2 * math.pi
        if not ccw and a1 >= a0:
            a1 -= 2 * math.pi
        if math.dist(self.cur, end) > 1e-5:
            am = (a0 + a1) / 2
            mid = (cx + r * math.cos(am), cy + r * math.sin(am))
            self.segs.append(("A", self.cur, mid, tuple(end)))
            self.cur = tuple(end)
        return self

    def mirrored(self):
        """Close a path that runs from v=0 back to v=0 with its mirror image."""
        def m(p):
            return (p[0], -p[1])

        for seg in reversed(list(self.segs)):
            if seg[0] == "L":
                self.segs.append(("L", m(seg[2]), m(seg[1])))
            else:
                self.segs.append(("A", m(seg[3]), m(seg[2]), m(seg[1])))
        self.cur = self.start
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


def prism_z(path, z0, z1):
    face = path.face(lambda u, v: bd.Vector(u, v, z0))
    return bd.Solid.extrude(face, bd.Vector(0, 0, z1 - z0))


def lathe_z(path, cx=0.0, cy=0.0, mirror=False):
    """Path in (z, r), revolved about the axis parallel to Z through (cx, cy)."""
    s = -1 if mirror else 1
    face = path.face(lambda z, r: bd.Vector(cx + r, cy, s * z))
    return bd.Solid.revolve(face, 360.0, bd.Axis((cx, cy, 0), (0, 0, 1)))


def lathe_x(path, y=0.0, z=0.0):
    """Path in (x, r), revolved about the axis parallel to X through (y, z)."""
    face = path.face(lambda x, r: bd.Vector(x, y + r, z))
    return bd.Solid.revolve(face, 360.0, bd.Axis((0, y, z), (1, 0, 0)))


def poly(points):
    """Path from a list of (u, v) vertices."""
    p = Path(*points[0])
    for q in points[1:]:
        p.line(*q)
    return p


def rounded(vertices):
    """Closed Path through (u, v, r) vertices, each corner rounded with radius r."""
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
        mid = (centre[0] - bis[0] * r, centre[1] - bis[1] * r)
        corners.append((t1, mid, t2))
    path = Path(*corners[0][2])
    for t1, mid, t2 in corners[1:] + corners[:1]:
        path.line(*t1)
        if mid is not None:
            path.segs.append(("A", t1, mid, t2))
            path.cur = t2
    return path


def line_circle(p0, d, centre, radius, pick):
    """Parameter t where p0 + d*t lies at `radius` from `centre`."""
    wx, wy = p0[0] - centre[0], p0[1] - centre[1]
    b = wx * d[0] + wy * d[1]
    disc = b * b - (wx * wx + wy * wy - radius * radius)
    return -b + pick * math.sqrt(disc)


def one(shape, node=""):
    """The single solid of a boolean result (warns if something broke off)."""
    sols = sorted(shape.solids(), key=lambda s: -s.volume)
    if not sols:
        raise ValueError(f"{node}: boolean produced nothing")
    for extra in sols[1:]:
        if extra.volume > 1.0:
            print(f"  one({node}): dropped a loose piece of {extra.volume:.1f} mm^3")
    return sols[0]


def cut(shape, tools, node=""):
    """Subtract tools one at a time, keeping the previous shape if one fails."""
    for i, t in enumerate(tools):
        out = shape - t
        if out is None or not out.solids() or not out.is_valid:
            print(f"  cut({node}): tool {i} failed, skipped")
            continue
        shape = out
    return shape


def edges_where(shape, test):
    out = []
    for e in shape.edges():
        if test(e.position_at(0.5), e):
            out.append(e)
    return out


def drill(start, direction, r, depth, countersink=0.0):
    """Cutting tool for a hole entering at `start` and heading along `direction`."""
    d = bd.Vector(*direction).normalized()
    p = bd.Vector(*start)
    tool = cyl(tuple(p - d * 3.0), tuple(p + d * depth), r)
    if countersink:
        tool += cyl(tuple(p - d * 1.0), tuple(p + d * countersink), r + countersink + 1.0, r)
    return tool


# ===========================================================================
# Crankshaft
# ===========================================================================
WEB_R_PIN = 32.0
WEB_R_HUB = 40.5
CW_R = 59.4


def _web_outline():
    fil, conc = 7.0, 23.0
    theta = math.radians(113.0)
    c1 = ((CW_R - fil) * math.cos(theta), (CW_R - fil) * math.sin(theta))
    # centre of the concave flank: tangent to the hub and to the corner circle
    d = math.hypot(*c1)
    r0, r1 = WEB_R_HUB + conc, conc + fil
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(r0 * r0 - a * a)
    u = (c1[0] / d, c1[1] / d)
    cc = (u[0] * a + u[1] * h, u[1] * a - u[0] * h)
    t3 = tuple(WEB_R_HUB * v for v in _unit(*cc))
    v2 = _unit(cc[0] - c1[0], cc[1] - c1[1])
    t2 = (c1[0] + fil * v2[0], c1[1] + fil * v2[1])
    t1 = (CW_R * math.cos(theta), CW_R * math.sin(theta))
    alpha = math.acos((WEB_R_HUB - WEB_R_PIN) / S.CRANK_R)
    ta = (S.CRANK_R + WEB_R_PIN * math.cos(alpha), WEB_R_PIN * math.sin(alpha))
    tm = (WEB_R_HUB * math.cos(alpha), WEB_R_HUB * math.sin(alpha))
    p = Path(S.CRANK_R + WEB_R_PIN, 0)
    p.arc(B, ta).line(*tm).arc((0, 0), t3).arc(cc, t2, ccw=False)
    p.arc(c1, t1).arc((0, 0), (-CW_R, 0))
    return p.mirrored()


def _web():
    z0, z1 = S.WEB_Z
    web = prism_z(_web_outline(), z0, z1)
    web = safe_fillet(web, edges_where(web, lambda p, e: abs(p.Z - z0) < 1e-3 or abs(p.Z - z1) < 1e-3), 2.4)
    # heavy rim chamfer round the counterweight
    env = lathe_z(poly([(z0 - 1, 0), (z0 - 1, 52.8), (z0 + 6.2, 60.0), (z1 - 6.2, 60.0), (z1 + 1, 52.8), (z1 + 1, 0)]))
    keep = env + box(-2, 90, -90, 90, z0 - 2, z1 + 2)
    web = one(web & keep, "crank web")
    # forged reliefs on both faces of the counterweight
    half = box(-80, -1, -80, 80, 0, 45)
    outer = lathe_z(poly([(z1 - 3.4, 49.0), (z1, 45.4), (z1 + 3, 45.4), (z1 + 3, 75), (z1 - 3.4, 75)])) & half
    inner = lathe_z(poly([(z0 + 1.6, 49.0), (z0, 47.2), (z0 - 3, 47.2), (z0 - 3, 75), (z0 + 1.6, 75)])) & half
    web = cut(web, [outer, inner], "crank web")
    # balancing drillings in the rim
    holes = []
    for ang, depth in ((168, 7.5), (188, 6.0), (208, 4.0)):
        a = math.radians(ang)
        d = (-math.cos(a), -math.sin(a), 0)
        start = (CW_R * math.cos(a), CW_R * math.sin(a), (z0 + z1) / 2)
        holes.append(drill(start, d, 4.2, depth, 0.7) + cyl(
            (start[0] + d[0] * depth, start[1] + d[1] * depth, start[2]),
            (start[0] + d[0] * (depth + 2.2), start[1] + d[1] * (depth + 2.2), start[2]), 4.2, 0.2))
    web = cut(web, holes, "crank web")
    return one(web, "crank web")


def _main_journal(sign):
    z0, z1 = S.MAIN_Z
    r = S.MAIN_JOURNAL_R
    p = Path(z0, 0).line(z0, r + 5.0).line(z0 + 0.5, r + 5.0).line(z0 + 0.9, r + 4.6)
    p.line(z0 + 0.9, r + 1.9).arc((z0 + 2.9, r + 1.9), (z0 + 2.9, r - 0.1))
    p.line(z0 + 3.2, r).line(z1 - 1.8, r).line(z1, r - 1.8)
    # end face with the oil-gallery counterbore
    p.line(z1, 14.0).line(z1 - 1.0, 13.0).line(z1 - 5.0, 13.0).line(z1 - 5.0, 9.0)
    p.line(z1 - 3.2, 8.2).line(z1 - 3.2, 3.0).line(z1 - 8.0, 0)
    j = lathe_z(p, mirror=sign < 0)
    holes = []
    for ang in (62, 242):
        a = math.radians(ang)
        d = (-math.cos(a), -math.sin(a), 0)
        holes.append(drill((r * math.cos(a), r * math.sin(a), sign * S.MAIN_BEARING_Z), d, 3.2, 20, 1.1))
    return one(cut(j, holes, "main journal"), "main journal")


def _crankpin():
    h, r = S.CRANKPIN_HALF_Z, S.CRANKPIN_R
    fr = 2.2
    p = Path(-h, 0).line(-h, 30.4).line(-h + 0.45, 30.4).line(-h + 0.45, r + fr)
    p.arc((-h + 0.45 + fr, r + fr), (-h + 0.45 + fr, r))
    p.line(h - 0.45 - fr, r).arc((h - 0.45 - fr, r + fr), (h - 0.45, r + fr))
    p.line(h - 0.45, 30.4).line(h, 30.4).line(h, 0)
    pin = lathe_z(p, *B)
    holes = []
    for ang in (72, 232):
        a = math.radians(ang)
        d = (-math.cos(a), -math.sin(a), 0)
        holes.append(drill((B[0] + r * math.cos(a), r * math.sin(a), 0), d, 3.0, r + 1.5, 1.2))
    return one(cut(pin, holes, "crankpin"), "crankpin")


def crankshaft():
    web = _web()
    return placed("crankshaft", [
        Body(web, "steel_forged"),
        Body(web.mirror(bd.Plane.XY), "steel_forged"),
        Body(_main_journal(1), "steel_polished"),
        Body(_main_journal(-1), "steel_polished"),
        Body(_crankpin(), "steel_polished"),
    ])


# ===========================================================================
# Connecting rod and cap
# ===========================================================================
FLANK_A, FLANK_B = (88.0, 15.6), (140.0, 12.0)
SHANK_HZ = 9.4
BOSS_R = 8.2
SEAT_ROD = SPLIT + 17.0       # nut seat
SEAT_CAP = SPLIT - 17.0       # bolt-head seat
SPOT_R = 8.3
GAP = 0.04                    # half the split-line gap


def _flank():
    d = _unit(FLANK_B[0] - FLANK_A[0], FLANK_B[1] - FLANK_A[1])
    return d, (-d[1], d[0])


def _shank_outline():
    """Beam outline: blends tangentially out of both eyes."""
    d, n = _flank()
    r_big, r_small = 17.0, 17.0
    ro, rp = S.ROD_BIG_OUTER_R, S.ROD_SMALL_OUTER_R

    def tangent(centre, radius, fil, pick):
        q = (FLANK_A[0] + n[0] * fil, FLANK_A[1] + n[1] * fil)
        t = line_circle(q, d, centre, radius + fil, pick)
        c = (q[0] + d[0] * t, q[1] + d[1] * t)
        v = _unit(c[0] - centre[0], c[1] - centre[1])
        return c, (FLANK_A[0] + d[0] * t, FLANK_A[1] + d[1] * t), (centre[0] + v[0] * (radius - 0.02), centre[1] + v[1] * (radius - 0.02))

    c_big, t_big, on_ring = tangent(B, ro, r_big, 1)
    c_small, t_small, on_eye = tangent(P, rp, r_small, -1)
    p = Path(40.0, 0).line(40.0, on_ring[1]).line(*on_ring).arc(c_big, t_big).line(*t_small)
    p.arc(c_small, on_eye).line(P[0], on_eye[1] * 0.7).line(P[0], 0)
    return p.mirrored()


def _pocket_outline(inset, r_big, r_small, fil):
    d, n = _flank()
    a = (FLANK_A[0] - n[0] * inset, FLANK_A[1] - n[1] * inset)
    q = (a[0] - n[0] * fil, a[1] - n[1] * fil)

    def corner(centre, radius, pick):
        t = line_circle(q, d, centre, radius + fil, pick)
        c = (q[0] + d[0] * t, q[1] + d[1] * t)
        on_line = (a[0] + d[0] * t, a[1] + d[1] * t)
        v = _unit(c[0] - centre[0], c[1] - centre[1])
        on_circle = (centre[0] + v[0] * radius, centre[1] + v[1] * radius)
        return c, on_line, on_circle

    c1, l1, k1 = corner(B, r_big, 1)
    c2, l2, k2 = corner(P, r_small, -1)
    p = Path(B[0] + r_big, 0).arc(B, k1).arc(c1, l1, ccw=False).line(*l2)
    p.arc(c2, k2, ccw=False).arc(P, (P[0] - r_small, 0))
    return p.mirrored()


def _thickness_envelope():
    """Half-thickness of the beam against x: flares smoothly into both eyes."""
    big, small = S.ROD_BIG_HALF_Z - 1.05, 12.4
    r1 = ((92.0 - 65.0) ** 2 + (big - SHANK_HZ) ** 2) / (2 * (big - SHANK_HZ))
    r2 = ((150.0 - 128.0) ** 2 + (small - SHANK_HZ) ** 2) / (2 * (small - SHANK_HZ))
    p = Path(30.0, 0).line(30.0, big).line(65.0, big).arc((92.0, SHANK_HZ + r1), (92.0, SHANK_HZ))
    p.line(128.0, SHANK_HZ).arc((128.0, SHANK_HZ + r2), (150.0, small)).line(185.0, small).line(185.0, 0)
    p.mirrored()
    face = p.face(lambda u, v: bd.Vector(u, -60.0, v))
    return bd.Solid.extrude(face, bd.Vector(0, 120.0, 0))


def _bolt_boss(x0, x1, side):
    y = side * BY
    boss = cyl((x0, y, 0), (x1, y, 0), BOSS_R)
    inner = box(x0, x1, min(side * 27.0, y), max(side * 27.0, y), -BOSS_R, BOSS_R)
    return boss + inner


def _spot_face(x0, x1, side):
    return cyl((x0, side * BY, 0), (x1, side * BY, 0), SPOT_R)


def connecting_rod():
    z = S.ROD_SMALL_HALF_Z
    ring = cyl((B[0], 0, -S.ROD_BIG_HALF_Z), (B[0], 0, S.ROD_BIG_HALF_Z), S.ROD_BIG_OUTER_R)
    ring = one(ring & box(SPLIT + GAP, 90, -45, 45, -20, 20), "rod ring")
    ring = safe_chamfer(ring, edges_where(ring, lambda p, e: abs(abs(p.Z) - S.ROD_BIG_HALF_Z) < 1e-3
                                          and e.geom_type == bd.GeomType.CIRCLE), 1.0)
    eye = cyl((P[0], 0, -z), (P[0], 0, z), S.ROD_SMALL_OUTER_R)
    eye = safe_chamfer(eye, eye.edges(), 1.4)
    shank = prism_z(_shank_outline(), -14.0, 14.0) & _thickness_envelope()
    shank = one(shank & box(SPLIT + GAP, 200, -45, 45, -20, 20), "shank")
    # soften the rails
    shank = safe_fillet(shank, edges_where(shank, lambda p, e: abs(p.Z) > 8.9 and abs(p.Y) > 8.0 and 52 < p.X < 158), 2.2)

    body = ring + shank + eye
    for side in (1, -1):
        body += _bolt_boss(SPLIT + GAP, SEAT_ROD, side)
    body = one(body, "rod")
    for side in (1, -1):
        body = one(body - _spot_face(SEAT_ROD, 90, side), "rod spot")

    # I-beam pockets
    outline = _pocket_outline(3.9, 39.2, 20.2, 4.0)
    pocket = prism_z(outline, 3.0, 20.0)
    pocket = safe_fillet(pocket, edges_where(pocket, lambda p, e: abs(p.Z - 3.0) < 1e-3), 3.4)
    body = cut(body, [pocket, pocket.mirror(bd.Plane.XY)], "rod pocket")

    tools = [
        cyl((B[0], 0, -20), (B[0], 0, 20), S.ROD_BIG_BORE_R),
        cyl((P[0], 0, -20), (P[0], 0, 20), S.SMALL_BUSH_OUTER_R + 0.02),
        # lead-in chamfers
        cyl((B[0], 0, S.ROD_BIG_HALF_Z - 0.8), (B[0], 0, S.ROD_BIG_HALF_Z + 0.2), S.ROD_BIG_BORE_R, S.ROD_BIG_BORE_R + 1.0),
        cyl((B[0], 0, -S.ROD_BIG_HALF_Z + 0.8), (B[0], 0, -S.ROD_BIG_HALF_Z - 0.2), S.ROD_BIG_BORE_R, S.ROD_BIG_BORE_R + 1.0),
        cyl((P[0], 0, z - 0.7), (P[0], 0, z + 0.2), 13.02, 13.92),
        cyl((P[0], 0, -z + 0.7), (P[0], 0, -z - 0.2), 13.02, 13.92),
    ]
    for side in (1, -1):
        tools.append(cyl((SPLIT - 2, side * BY, 0), (SEAT_ROD + 2, side * BY, 0), S.ROD_BOLT_R + 0.06))
    # bearing-tab notch
    tools.append(box(SPLIT - 1, SPLIT + 3.1, 26.0, 29.4, 2.9, 8.1))
    # oil hole through the top of the small end
    tools.append(drill((P[0] + S.ROD_SMALL_OUTER_R, 0, 0), (-1, 0, 0), 2.1, 6.0, 1.2))
    body = cut(body, tools, "rod")
    # split-face edge break, so the joint reads as a line
    body = safe_chamfer(body, edges_where(body, lambda p, e: abs(p.X - SPLIT - GAP) < 1e-3 and (
        abs(p.Y) > 33.0 or abs(abs(p.Z) - S.ROD_BIG_HALF_Z) < 1e-3)), 0.45)
    return placed("connecting-rod", (one(body, "rod"), "steel_forged"))


def rod_cap():
    hz = S.ROD_BIG_HALF_Z
    ring = cyl((B[0], 0, -hz), (B[0], 0, hz), S.ROD_BIG_OUTER_R)
    ring = one(ring & box(-20, SPLIT - GAP, -45, 45, -20, 20), "cap ring")
    ring = safe_chamfer(ring, edges_where(ring, lambda p, e: abs(abs(p.Z) - hz) < 1e-3
                                          and e.geom_type == bd.GeomType.CIRCLE), 1.0)
    rib = cyl((B[0] - 5.0, 0, -4.2), (B[0] - 5.0, 0, 4.2), 34.6)
    rib = one(rib & box(-20, B[0] - 6.0, -45, 45, -20, 20), "cap rib")
    rib = safe_chamfer(rib, edges_where(rib, lambda p, e: e.geom_type == bd.GeomType.CIRCLE), 1.9)
    body = ring + rib
    for side in (1, -1):
        body += _bolt_boss(SEAT_CAP, SPLIT - GAP, side)
    body = one(body, "cap")
    for side in (1, -1):
        body = one(body - _spot_face(-30, SEAT_CAP, side), "cap spot")

    tools = [
        cyl((B[0], 0, -20), (B[0], 0, 20), S.ROD_BIG_BORE_R),
        cyl((B[0], 0, hz - 0.8), (B[0], 0, hz + 0.2), S.ROD_BIG_BORE_R, S.ROD_BIG_BORE_R + 1.0),
        cyl((B[0], 0, -hz + 0.8), (B[0], 0, -hz - 0.2), S.ROD_BIG_BORE_R, S.ROD_BIG_BORE_R + 1.0),
        box(SPLIT - 3.1, SPLIT + 1, 26.0, 29.4, -8.1, -2.9),
    ]
    for side in (1, -1):
        tools.append(cyl((SEAT_CAP - 2, side * BY, 0), (SPLIT + 2, side * BY, 0), S.ROD_BOLT_R + 0.06))
        tools.append(cyl((SEAT_CAP - 0.1, side * BY, 0), (SEAT_CAP + 1.1, side * BY, 0), S.ROD_BOLT_R + 1.2, S.ROD_BOLT_R))
    body = cut(body, tools, "cap")
    body = safe_chamfer(body, edges_where(body, lambda p, e: abs(p.X - SPLIT + GAP) < 1e-3 and (
        abs(p.Y) > 33.0 or abs(abs(p.Z) - hz) < 1e-3)), 0.45)
    return placed("rod-cap", (one(body, "cap"), "steel_forged"))


# ---------------------------------------------------------------------------
# rod bolts and 12-point nuts
# ---------------------------------------------------------------------------
HEAD_H = 5.8
THREAD_END = SEAT_ROD + 11.4


def _bolt_shape():
    """Rod bolt along +X on the X axis: head underside at SEAT_CAP, flat to -Y."""
    r = S.ROD_BOLT_R
    x = SEAT_CAP
    h0 = x - HEAD_H
    p = Path(h0 + 1.2, 0).line(h0 + 1.2, 2.6).line(h0, 3.4).line(h0, 6.4).line(h0 + 1.0, 7.4)
    p.line(x - 0.5, 7.4).line(x, 6.9).line(x, r + 0.9)
    p.line(x + 0.3, r + 0.3).line(x + 1.0, r - 0.05)
    p.line(x + 6.0, r - 0.05).line(x + 8.0, r - 0.65)
    p.line(SPLIT - 6.0, r - 0.65).line(SPLIT - 4.2, r)          # locating land across the split
    p.line(SPLIT + 4.2, r).line(SPLIT + 6.0, r - 0.65)
    p.line(SEAT_ROD - 8.0, r - 0.65).line(SEAT_ROD - 6.4, r)
    t = SEAT_ROD - 2.4
    pitch = 1.35
    while t + pitch < THREAD_END - 1.0:
        p.line(t, r).line(t + 0.5 * pitch, r - 0.6).line(t + pitch, r)
        t += pitch
    p.line(THREAD_END - 0.9, r).line(THREAD_END, r - 1.0).line(THREAD_END, 1.6).line(THREAD_END - 0.8, 0)
    bolt = lathe_x(p)
    bolt = one(bolt - box(h0 - 1, x - 0.001, -20, -5.7, -20, 20), "bolt flat")
    return bolt


def _nut_shape():
    """12-point nut with washer face, along +X, seat at SEAT_ROD."""
    x = SEAT_ROD
    wf, top = x + 1.4, x + 8.8
    washer = lathe_x(poly([(x, 0), (x, 6.9), (x + 0.35, 7.35), (wf - 0.35, 7.35), (wf, 6.9), (wf, 0)]))
    hexa = hex_prism((wf - 0.1, 0, 0), (top, 0, 0), 11.5)
    star = hexa + (bd.Rot(30, 0, 0) * hexa)
    cham = lathe_x(poly([(wf - 0.2, 0), (wf - 0.2, 7.0), (top - 1.5, 7.0), (top, 5.7), (top, 0)]))
    body = one(star & cham, "nut") + washer
    body = one(body, "nut")
    body -= cyl((x - 2, 0, 0), (top + 2, 0, 0), S.ROD_BOLT_R + 0.03)
    body -= cyl((top - 0.8, 0, 0), (top + 0.1, 0, 0), S.ROD_BOLT_R + 0.03, S.ROD_BOLT_R + 0.9)
    body -= cyl((x + 0.7, 0, 0), (x - 0.1, 0, 0), S.ROD_BOLT_R + 0.03, S.ROD_BOLT_R + 0.8)
    return one(body, "nut")


def rod_hardware():
    bolt, nut = _bolt_shape(), _nut_shape()
    out = []
    for k, side in (("a", 1), ("b", -1)):
        loc = bd.Location((0, side * BY, 0), (0 if side > 0 else 180, 0, 0))
        out.append(placed(f"rod-bolt_{k}", Body(bolt, "steel_dark"), loc))
        out.append(placed(f"rod-nut_{k}", Body(nut, "steel_dark"), loc))
    return out


# ===========================================================================
# Plain bearings and small-end bush
# ===========================================================================
def _half_shell(cx, cz, r_in, r_out, width, plus_x, groove, hole_ang, tab_z, gap):
    """Half-shell about the Z axis through (cx, 0), as (lining, steel back)."""
    hw = width / 2
    c = 0.45
    r_mid = r_out - 0.75
    sx = 1 if plus_x else -1
    half = box(cx + gap if plus_x else cx - 50, cx + 50 if plus_x else cx - gap, -50, 50, cz - 30, cz + 30)

    def ring(profile):
        return lathe_z(poly(profile), cx, 0)

    lining = ring([(cz - hw + c, r_in), (cz + hw - c, r_in), (cz + hw, r_in + c), (cz + hw, r_mid), (cz - hw, r_mid), (cz - hw, r_in + c)])
    back = ring([(cz - hw, r_mid), (cz + hw, r_mid), (cz + hw, r_out - c), (cz + hw - c, r_out), (cz - hw + c, r_out), (cz - hw, r_out - c)])
    lining = one(lining & half, "shell")
    back = one(back & half, "shell back")

    tools = []
    gw, gd = groove
    tools.append(tube((cx, 0, cz - gw / 2), (cx, 0, cz + gw / 2), r_in + gd, r_in - 1.0))
    if hole_ang is not None:
        a = math.radians(hole_ang)
        tools.append(cyl((cx, 0, cz), (cx + 45 * math.cos(a), 45 * math.sin(a), cz), 2.4 if r_out < 30 else 3.2))
    lining = cut(lining, tools, "shell")
    back = cut(back, tools[1:], "shell back")

    # locating tab pressed out of the steel back at one parting face
    ty = sx  # +X halves carry it at +Y, -X halves at -Y
    y_in, y_out = r_out - 0.7, r_out + 1.0
    x0, x1 = sorted((cx + sx * gap, cx + sx * 2.9))
    tab = box(x0, x1, min(ty * y_in, ty * y_out), max(ty * y_in, ty * y_out), tab_z - 2.4, tab_z + 2.4)
    tab = safe_chamfer(tab, edges_where(tab, lambda p, e: abs(abs(p.Y) - y_out) < 1e-3), 0.45)
    back = one(back + tab, "shell tab")
    return lining, back


def rod_bearings():
    nodes = []
    for name, plus, tz in (("rod", True, 5.5), ("cap", False, 5.5)):
        lining, back = _half_shell(B[0], 0.0, S.CRANKPIN_R + 0.05, S.ROD_BIG_BORE_R - 0.02, S.ROD_BEARING_W,
                                   plus, (3.0, 0.45), 24 if plus else None, tz, 0.03)
        if not plus:
            # both tabs sit on the +Y parting face, offset along Z from each other
            lining, back = lining.mirror(bd.Plane.XZ), back.mirror(bd.Plane.XZ)
            lining, back = lining.mirror(bd.Plane.XY), back.mirror(bd.Plane.XY)
        nodes.append(placed(f"rod-bearing_{name}", [Body(lining, "bearing"), Body(back, "steel_valve")]))
    return nodes


def main_bearings():
    out = []
    i = 1
    for cz in (S.MAIN_BEARING_Z, -S.MAIN_BEARING_Z):
        for plus in (True, False):
            lining, back = _half_shell(0.0, cz, S.MAIN_JOURNAL_R + 0.05, S.MAIN_BEARING_OUTER_R - 0.02,
                                       S.MAIN_BEARING_W - 0.2, plus, (4.6, 0.9),
                                       38 if plus else 218, cz + 4.5, 0.03)
            out.append(placed(f"main-bearing_{i}", [Body(lining, "bearing"), Body(back, "steel_valve")]))
            i += 1
    return out


def small_end_bush():
    ri, ro = S.WRIST_PIN_R + 0.04, S.SMALL_BUSH_OUTER_R - 0.01
    hz = S.ROD_SMALL_HALF_Z - 0.06
    bush = lathe_z(poly([
        (-hz + 0.7, ri), (hz - 0.7, ri), (hz, ri + 0.7),
        (hz, ro - 0.4), (hz - 0.4, ro), (-hz + 0.4, ro), (-hz, ro - 0.4), (-hz, ri + 0.7)]), *P)
    bush -= cyl((P[0], 0, 0), (P[0] + 20, 0, 0), 2.1)
    return placed("small-end-bush", (one(bush, "bush"), "bronze"))


# ===========================================================================
# Crankcase section
# ===========================================================================
WEB_IN, WEB_OUT = 33.0, 51.0
RIB_OUT = 53.0                # raised collar and ribs on the outer web faces
RING_R = 46.0
SADDLE_R = S.MAIN_BEARING_OUTER_R
LINER_R = SADDLE_R + 0.9
TB_Y, TB_R = 47.0, 9.0        # through-bolt axis height and boss radius
TB_X = 24.0                   # through-bolt seat faces at x = +/- this
DECK_BACK = 100.0
DECK_SKIN = 0.45
DECK_FACE = S.CASE_DECK_X - 0.03
DECK_HY, DECK_HZ, DECK_CR = 66.0, 56.5, 20.0
FOOT_Y = (-85.0, -77.0)
FOOT_X = (-65.0, 89.0)
FOOT_HOLES = ((82.0, 45.0), (-58.0, 45.0))
SPLIT_GAP = 0.06
OIL_DOWELS = [(s * 57.0, z) for s in (1, -1) for z in (-14.0, 14.0)]


def _deck_solid(x0, x1):
    """Deck flange: rounded rectangle with scalloped top and bottom."""
    deck = rbox_x(x0, x1, DECK_HY, DECK_HZ, DECK_CR)
    for side in (1, -1):
        deck = deck - cyl((x0 - 1, side * 141.5, 0), (x1 + 1, side * 141.5, 0), 80.0)
    deck = one(deck, "deck outline")
    return safe_fillet(deck, [e for e in deck.edges().filter_by(bd.Axis.X)
                              if abs(e.center().Z) < 36 and abs(e.center().Y) > 55], 9.0)


def _drafted(vertices, depth, face_z, into, floor_break=1.1, draft=16.0):
    """Cast pocket cutter on a web face, with draft; `into` is -1 or +1."""
    grow = depth * math.tan(math.radians(draft))
    path = rounded([(x, y, r + grow) for x, y, r in vertices])
    face = path.face(lambda u, v: bd.Vector(u, v, face_z))
    try:
        tool = bd.Solid.extrude_taper(face, bd.Vector(0, 0, into * depth), draft)
        if not tool.is_valid or tool.volume <= 0:
            raise ValueError("bad taper")
    except Exception:
        print("  _drafted: taper failed, using a straight pocket")
        tool = bd.Solid.extrude(face, bd.Vector(0, 0, into * depth))
    floor = face_z + into * depth
    tool = safe_chamfer(tool, edges_where(tool, lambda p, e: abs(p.Z - floor) < 1e-3), floor_break)
    lid = bd.Solid.extrude(face, bd.Vector(0, 0, -into * 5.0))
    return tool + lid


def _through(vertices):
    return prism_z(rounded(vertices), WEB_IN - 6, RIB_OUT + 3)


def _flip(vertices):
    return [(x, -y, r) for x, y, r in vertices]


# through-windows that clear the through-bolt nuts and lighten the arms
WIN_P = [(TB_X - 0.05, 38.4, 1.5), (TB_X - 0.05, 55.6, 4.0), (41.0, 57.0, 9.0), (53.0, 46.5, 6.0), (43.0, 38.4, 6.0)]
WIN_M = [(-TB_X + 0.05, 38.4, 1.5), (-TB_X + 0.05, 55.6, 3.0), (-38.0, 58.0, 5.0), (-40.0, 45.0, 5.0), (-30.0, 38.4, 4.0)]


def _web_face(plus):
    """Side outline of one web half, in the plane z = WEB_IN."""
    g = SPLIT_GAP
    if plus:
        verts = [(g, -80.0, 0), (66.0, -80.0, 8), (101.0, -63.0, 5), (101.0, -36.0, 0), (60.0, -36.0, 9),
                 (28.0, -10.0, 0), (28.0, 10.0, 0), (60.0, 36.0, 9), (101.0, 36.0, 0), (101.0, 65.5, 3),
                 (60.0, 63.5, 40), (32.0, 61.5, 20), (g, 58.0, 0)]
    else:
        verts = [(-g, 58.0, 0), (-18.0, 58.0, 5), (-TB_X, 54.0, 3), (-TB_X, 37.0, 3), (-34.0, 32.0, 5),
                 (-47.0, 16.0, 14), (-47.5, -34.0, 16), (-52.0, -80.0, 0), (-g, -80.0, 0)]
    # outline = polygon + saddle ring, fused in 2D so that the edges stay clean
    face = rounded(verts).face(lambda u, v: bd.Vector(u, v, WEB_IN))
    x0, x1 = (g, 60.0) if plus else (-60.0, -g)
    disc = bd.Face(bd.Wire(bd.Edge.make_circle(RING_R, bd.Plane.XY.offset(WEB_IN))))
    disc = disc & poly([(x0, -60.0), (x1, -60.0), (x1, 60.0), (x0, 60.0)]).face(lambda u, v: bd.Vector(u, v, WEB_IN))
    face = (face + disc).clean().faces()[0]
    face = face.fillet_2d(5.0, [v for v in face.vertices()
                                if abs(math.hypot(v.X, v.Y) - RING_R) < 0.01 and abs(v.X) > 1]).faces()[0]
    return face


def _web_half(plus):
    """One web half (z in WEB_IN..WEB_OUT), on one side of the case split."""
    g = SPLIT_GAP
    face = _web_face(plus)
    body = bd.Solid.extrude(face, bd.Vector(0, 0, WEB_OUT - WEB_IN))
    body = safe_chamfer(body, edges_where(body, lambda p, e: (abs(p.Z - WEB_IN) < 1e-3 or abs(p.Z - WEB_OUT) < 1e-3)
                                          and abs(p.X) > 1.0 and p.X < 99 and p.Y > -76), 1.3)
    # through-bolt bosses
    for s in (1, -1):
        x0, x1 = (g, TB_X) if plus else (-TB_X, -g)
        body += cyl((x0, s * TB_Y, S.MAIN_BEARING_Z), (x1, s * TB_Y, S.MAIN_BEARING_Z), TB_R)
    return one(body, "web bosses")


def _web_details(body, plus):
    z_out, z_in = WEB_OUT, WEB_IN
    tools = []
    win = WIN_P if plus else WIN_M
    tools += [_through(win)]
    if plus:
        tools.append(_through(_flip(win)))
    else:
        tools.append(_through([(-TB_X + 0.05, -38.4, 1.5), (-TB_X + 0.05, -55.6, 4.0), (-38.0, -57.5, 7.0),
                               (-43.0, -48.0, 6.0), (-33.0, -38.4, 6.0)]))
    if plus:
        arm_a = [(51.0, 58.0, 3.5), (73.0, 59.5, 3.0), (73.0, 44.5, 3.0), (62.5, 44.5, 4.0)]
        bot_b = [(59.0, -62.5, 4.0), (74.0, -56.5, 3.0), (96.5, -56.5, 3.0), (96.5, -61.0, 3.0), (66.0, -75.0, 5.0)]
        ped = [
            [(6.0, -58.5, 2.5), (6.0, -73.0, 2.5), (22.0, -73.0, 2.5)],
            [(14.0, -58.5, 3.0), (31.0, -73.0, 3.0), (54.0, -73.0, 3.0), (60.0, -68.0, 3.0), (38.0, -58.5, 4.0)],
        ]
        for verts, d in ((arm_a, 6.5), (_flip(arm_a), 6.5), (bot_b, 5.5), (ped[0], 5.5), (ped[1], 5.5)):
            tools.append(_drafted(verts, d, z_out, -1))
        for verts in (arm_a, _flip(arm_a), ped[0], ped[1]):
            tools.append(_drafted(verts, 3.0, z_in, 1, 1.0))
    else:
        ped = [
            [(-6.0, -58.5, 2.5), (-22.0, -73.0, 2.5), (-6.0, -73.0, 2.5)],
            [(-14.0, -58.5, 3.0), (-44.0, -60.5, 4.0), (-45.5, -73.0, 3.0), (-31.0, -73.0, 3.0)],
        ]
        for verts in ped:
            tools.append(_drafted(verts, 5.5, z_out, -1))
            tools.append(_drafted(verts, 3.0, z_in, 1, 1.0))
    return cut(body, tools, "web details")


def _outer_ribs(plus):
    """Saddle collar, split-line flanges and the ribs that carry load outwards."""
    g = SPLIT_GAP
    sx = 1 if plus else -1
    collar = lathe_z(poly([(WEB_OUT - 0.5, LINER_R), (RIB_OUT - DECK_SKIN, LINER_R), (RIB_OUT - DECK_SKIN, 39.6),
                           (WEB_OUT, 41.2), (WEB_OUT - 0.5, 41.2)]))
    collar = one(collar & box(g if plus else -50, 50 if plus else -g, -50, 50, 40, 60), "collar")
    inset = _web_face(plus).offset_2d(-1.25).faces()[0].moved(bd.Pos(0, 0, WEB_OUT - 0.5 - WEB_IN))
    clip = bd.Solid.extrude(inset, bd.Vector(0, 0, RIB_OUT - WEB_OUT + 0.5))
    ring_off = cyl((0, 0, 40), (0, 0, 60), 40.4)

    def rib(p0, p1, width):
        d = _unit(p1[0] - p0[0], p1[1] - p0[1])
        n = (-d[1] * width / 2, d[0] * width / 2)
        pts = [(p0[0] + n[0], p0[1] + n[1]), (p0[0] - n[0], p0[1] - n[1]),
               (p1[0] - n[0], p1[1] - n[1]), (p1[0] + n[0], p1[1] + n[1])]
        r = prism_z(poly(pts), WEB_OUT - 0.5, RIB_OUT)
        r = one((r & clip) - ring_off, "rib")
        return safe_chamfer(r, edges_where(r, lambda p, e: abs(p.Z - RIB_OUT) < 1e-3
                                           and math.hypot(p.X, p.Y) > 41.5), 0.9)

    ribs = []
    for s in (1, -1):
        # flange along the case split, top and bottom
        ribs.append(rib((sx * 2.9, s * 37.0), (sx * 2.9, s * 90.0), 4.6))
    if plus:
        for s in (1, -1):
            band = [(32.0, s * 22.8), (59.0, s * 39.8), (82.0, s * 41.6), (82.0, s * 36.9),
                    (60.5, s * 35.2), (35.2, s * 18.6)]
            r = prism_z(poly(band), WEB_OUT - 0.5, RIB_OUT)
            r = one((r & clip) - ring_off, "arm rib")
            ribs.append(safe_chamfer(r, edges_where(r, lambda p, e: abs(p.Z - RIB_OUT) < 1e-3
                                                    and math.hypot(p.X, p.Y) > 41.5), 0.9))
    out = collar
    for r in ribs:
        out += r
    return out


def _foot(plus):
    g = SPLIT_GAP
    x0, x1 = (g, FOOT_X[1]) if plus else (FOOT_X[0], -g)
    y0, y1 = FOOT_Y
    verts = [(x0, WEB_IN, 0 if plus else 8), (x1, WEB_IN, 8 if plus else 0),
             (x1, 56.5, 8 if plus else 0), (x0, 56.5, 0 if plus else 8)]
    path = rounded(verts)
    face = path.face(lambda u, v: bd.Vector(u, y0, v))
    foot = bd.Solid.extrude(face, bd.Vector(0, y1 - y0, 0))
    return safe_chamfer(foot, edges_where(foot, lambda p, e: abs(p.Y - y1) < 1e-3 and abs(p.X) > 1), 1.8)


def _stud_boss(y, z):
    p = poly([(76.0, 0), (76.0, 8.0), (77.8, 9.8), (94.0, 10.5), (96.6, 11.9),
              (DECK_FACE - DECK_SKIN, 11.9), (DECK_FACE - DECK_SKIN, 0)])
    return lathe_x(p, y, z)


def crankcase():
    x_face = DECK_FACE - DECK_SKIN
    mirror = bd.Plane.XY

    # ---- +X half: deck, arms, stud bosses --------------------------------
    web_p = _web_details(_web_half(True), True) + _foot(True)
    web_p = one(web_p + _outer_ribs(True), "web+")
    web_p = one(web_p - _through(WIN_P) - _through(_flip(WIN_P)), "web+ windows")
    upper = web_p + web_p.mirror(mirror)

    deck = _deck_solid(DECK_BACK, x_face)
    deck = safe_chamfer(deck, edges_where(deck, lambda p, e: abs(p.X - DECK_BACK) < 1e-3), 0.8)
    collar = lathe_x(poly([(95.0, 0), (95.0, 55.6), (97.0, 58.0), (DECK_BACK + 0.5, 58.0), (DECK_BACK + 0.5, 0)]))
    collar = one(collar & box(90, 105, -70, 70, -DECK_HZ + 0.3, DECK_HZ - 0.3), "collar")
    deck = one(deck + collar, "deck")

    casting = one(upper + deck, "case+")
    for y, z in S.STUD_YZ:
        casting += _stud_boss(y, z)
    casting = one(casting, "case bosses")

    # oil-jet lug at the bottom of the bore
    lug = prism_z(rounded([(101.0, -53.0, 0), (87.0, -53.0, 2.5), (87.0, -60.0, 2.5), (101.0, -65.0, 0)]), -6.5, 6.5)
    lug = safe_chamfer(lug, edges_where(lug, lambda p, e: abs(abs(p.Z) - 6.5) < 1e-3 and p.X < 100), 1.5)
    casting = one(casting + lug, "jet lug")

    tools = [
        cyl((62, 0, 0), (125, 0, 0), S.CASE_BORE_R),
        cyl((x_face - 0.8, 0, 0), (x_face + 0.4, 0, 0), S.CASE_BORE_R, S.CASE_BORE_R + 1.2),
        cyl((88.0, -50.0, 0), (91.0, -62.0, 0), 2.6),
    ]
    for y, z in S.STUD_YZ:
        tools.append(cyl((79.9, y, z), (125, y, z), 5.05))
        tools.append(cyl((x_face - 0.7, y, z), (x_face + 0.2, y, z), 5.05, 6.0))
    for y, z in OIL_DOWELS:
        tools.append(cyl((102.5, y, z), (120, y, z), 2.6))
    casting = cut(casting, tools, "case+")

    # ---- -X half: the bearing caps, tied by a rear bridge ----------------
    web_m = _web_details(_web_half(False), False) + _foot(False)
    web_m = one(web_m + _outer_ribs(False), "web-")
    web_m = one(web_m - _through(WIN_M), "web- windows")
    lower = web_m + web_m.mirror(mirror)
    bridge = prism_z(rounded([(-60.0, -85.0, 0), (-42.0, -85.0, 0), (-42.0, -77.0, 3.0), (-47.0, -75.0, 3.0),
                              (-55.0, -75.0, 3.0), (-60.0, -77.0, 3.0)]), -WEB_IN - 1.0, WEB_IN + 1.0)
    caps = one(lower + bridge, "case-")
    holes = [cyl((-51.0, -95.0, z), (-51.0, -60.0, z), 4.6) for z in (-19.0, 0.0, 19.0)]
    holes.append(prism_z(rounded([(-56.0, -88.0, 0), (-46.0, -88.0, 0), (-46.0, -80.5, 2.5), (-56.0, -80.5, 2.5)]), -28.0, 28.0))
    caps = cut(caps, holes, "bridge")

    # ---- machining common to both halves ---------------------------------
    common = [cyl((0, 0, -60), (0, 0, 60), LINER_R)]
    for z in (S.MAIN_BEARING_Z, -S.MAIN_BEARING_Z):
        for a in (38, 218):     # oil feeds to the shells
            common.append(cyl((0, 0, z), (39.0 * math.cos(math.radians(a)), 39.0 * math.sin(math.radians(a)), z), 3.2))
        for s in (1, -1):
            common.append(cyl((-TB_X - 0.5, s * TB_Y, z), (TB_X + 0.5, s * TB_Y, z), 4.7))
        # shell-tab notches
        common.append(box(-3.1, 3.1, SADDLE_R - 0.5, SADDLE_R + 1.15, z + 2.0, z + 7.1))
        common.append(box(-3.1, 3.1, -SADDLE_R - 1.15, -SADDLE_R + 0.5, z + 2.0, z + 7.1))
        for s in (1, -1):
            for x, hz in FOOT_HOLES:
                zz = s * hz
                common.append(cyl((x, -90, zz), (x, -70, zz), 3.4))
                common.append(cyl((x, FOOT_Y[1] - 2.2, zz), (x, FOOT_Y[1] + 0.2, zz), 5.6))
    casting = cut(casting, common, "case+ machining")
    caps = cut(caps, common, "case- machining")

    bodies = []
    for part in (casting, caps):
        for sh in part.solids():
            if sh.volume > 5:
                bodies.append(Body(sh, "al_cast"))

    # ---- machined faces ---------------------------------------------------
    skin = _deck_solid(x_face, DECK_FACE)
    skin_tools = [cyl((90, 0, 0), (125, 0, 0), S.CASE_BORE_R + 1.2)]
    skin_tools += [cyl((90, y, z), (125, y, z), 6.0) for y, z in S.STUD_YZ]
    skin_tools += [cyl((90, y, z), (125, y, z), 2.6) for y, z in OIL_DOWELS]
    bodies.append(Body(one(cut(skin, skin_tools, "deck skin"), "deck skin"), "al_machined"))

    for cz in (S.MAIN_BEARING_Z, -S.MAIN_BEARING_Z):
        sz = 1 if cz > 0 else -1
        for plus in (True, False):
            # saddle liners (line-bored surface)
            liner = tube((0, 0, cz - 9.0), (0, 0, cz + 9.0), LINER_R, SADDLE_R)
            liner = liner & box(SPLIT_GAP if plus else -50, 50 if plus else -SPLIT_GAP, -50, 50, cz - 12, cz + 12)
            ty = 1 if plus else -1
            a = math.radians(38 if plus else 218)
            liner = cut(one(liner, "liner"), [
                box(-3.1, 3.1, min(ty * (SADDLE_R - 0.5), ty * (SADDLE_R + 1.15)),
                    max(ty * (SADDLE_R - 0.5), ty * (SADDLE_R + 1.15)), cz + 2.0, cz + 7.1),
                cyl((0, 0, cz), (45 * math.cos(a), 45 * math.sin(a), cz), 3.2),
            ], "liner")
            bodies.append(Body(one(liner, "liner"), "al_machined"))
            # thrust face on the collar
            face = tube((0, 0, sz * (RIB_OUT - DECK_SKIN)), (0, 0, sz * RIB_OUT), 39.2, LINER_R + 0.5)
            face = face & box(SPLIT_GAP if plus else -50, 50 if plus else -SPLIT_GAP, -50, 50, -60, 60)
            bodies.append(Body(one(face, "thrust face"), "al_machined"))

    # ---- through-bolts, washers, nuts ------------------------------------
    stud = lathe_x(poly([(-35.5, 0), (-35.5, 3.4), (-34.5, 4.5), (34.5, 4.5), (35.5, 3.4), (35.5, 0)]))
    washer = lathe_x(poly([(TB_X, 0), (TB_X, 7.7), (TB_X + 0.35, 8.05), (TB_X + 1.7, 8.05), (TB_X + 2.0, 7.7), (TB_X + 2.0, 0)]))
    nut = hex_prism((TB_X + 2.02, 0, 0), (TB_X + 8.8, 0, 0), 12.0)
    nut = nut & lathe_x(poly([(TB_X + 1.9, 0), (TB_X + 1.9, 6.2), (TB_X + 3.0, 7.2), (TB_X + 7.6, 7.2), (TB_X + 8.8, 5.9), (TB_X + 8.8, 0)]))
    nut = one(nut, "tb nut")
    washer_m = washer.mirror(bd.Plane.YZ)
    nut_m = nut.mirror(bd.Plane.YZ)
    for z in (S.MAIN_BEARING_Z, -S.MAIN_BEARING_Z):
        for s in (1, -1):
            at = bd.Pos(0, s * TB_Y, z)
            bodies.append(Body(at * stud, "steel_dark"))
            for w in (washer, washer_m):
                bodies.append(Body(at * w, "steel_zinc"))
            for n in (nut, nut_m):
                bodies.append(Body(at * n, "steel_zinc"))

    # ---- piston oil jet ----------------------------------------------------
    d = bd.Vector(-3.0, 12.0, 0).normalized()
    base = bd.Vector(90.6, -60.4, 0)
    jet_base = hex_prism(tuple(base - d * 4.0), tuple(base - d * 0.6), 8.5)
    bodies.append(Body(jet_base, "steel_zinc"))
    jet = cyl(tuple(base - d * 0.7), tuple(base + d * 9.0), 2.5)
    jet += cyl(tuple(base + d * 9.0), tuple(base + d * 11.0), 2.5, 1.5)
    jet -= cyl(tuple(base + d * 6.0), tuple(base + d * 12.0), 0.8)
    bodies.append(Body(one(jet, "jet"), "bronze"))

    return placed("crankcase", bodies)


def build():
    out = [crankshaft(), connecting_rod(), rod_cap()]
    out += rod_hardware()
    out.append(small_end_bush())
    out += rod_bearings()
    out += main_bearings()
    out.append(crankcase())
    return out
