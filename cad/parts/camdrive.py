"""Intermediate shaft, oil pump and the two chain drives with their housings.

Engine frame (layout.py): +X right, +Y up, +Z towards the pulley end.
Everything is authored at crank angle 0.

Cam drive: the crank gear (28T, crank module) turns the intermediate shaft
(48T), which carries one 24T double-row sprocket per bank. Each chain runs to a
28T sprocket on the camshaft, so the cams turn at half crank speed. All
sprockets turn counter-clockwise seen from the pulley end, so the slack run is
the LOWER one on the right bank and the UPPER one on the left: the right idler
pushes up from outside the chain loop, the left one up from inside it.

Interfaces with other modules (agreed with the case author):
  * bearing shells OD r 20, 18 wide, at z = +/-118 on the shaft axis;
  * chain housings meet the case at |x| = 84 on four M8 studs;
  * the 48T gear has a GAP pointing straight up at its mid-plane, helix 20 deg;
  * each chain housing bolts to its cam housing end face at CHAIN_Z - 21,
    into the tapped holes of cambank.END_HOLES (four M8 for the housing, three
    M6 for the camshaft thrust flange); the cam's half-moon key seat is on top,
    5 mm behind the chain plane.
"""

import json
import math
import os
import sys
from pathlib import Path

import build123d as bd
from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.TopLoc import TopLoc_Location

import layout as L
from lib import Body, box, cyl, hex_prism, placed, premesh, safe_fillet

P = L.CHAIN_PITCH
IS = (L.IS_AXIS[0], L.IS_AXIS[1])
BANKS = ("L", "R")
SX = {"L": -1.0, "R": 1.0}
ZC = L.CHAIN_Z
CAM = L.CAM_AXIS
T_IS, T_CAM, T_IDLER = L.IS_SPROCKET_TEETH, L.CAM_SPROCKET_TEETH, 17
LINKS = 92                                   # the same chain on both banks

# chain tensioning: idler centre, arm pivot, tensioner pad and tensioner axis
IDLER = {"R": (170.0, -69.0), "L": (-185.0, -10.0)}
PIVOT = {"R": (122.0, -100.0), "L": (-132.0, -44.0)}
PAD = {"R": (232.0, -68.0), "L": (-232.0, 13.0)}
PAD_R = 8.0
TENS_H = 59.0                                # tensioner base -> plunger tip
TENS_BASE = {b: PAD[b][1] - PAD_R - TENS_H for b in BANKS}
TENS_DZ = -3.0                               # tensioner axis from the chain plane
# (dx, height above base); on the left a high ear would foul the cam sprocket
TENS_EARS = {"R": ((20.0, 12.0), (-20.0, 30.0)), "L": ((-20.0, 14.0), (20.0, 12.0))}

# z levels of a chain housing, relative to its chain plane
Z_CAMFACE = -21.0        # against the cam housing
Z_BACK = -19.5           # outer face of the back plate (ribs reach Z_CAMFACE)
Z_FLOOR = -16.8          # inner face of the back plate
Z_RIM = 11.8             # inner face of the front rim
Z_SPLIT = 15.0           # front face of the housing
Z_COVER = 15.5           # back face of the cover (gasket between)
Z_FLANGE = 19.5          # front of the cover flange


# =============================================================================
# helpers
# =============================================================================
def V(x, y, z=0.0):
    return bd.Vector(x, y, z)


def norm(shape, min_volume=0.3):
    """The solids of a boolean result as one shape (fails loudly if empty)."""
    solids = [s for s in shape.solids() if s.volume > min_volume]
    if not solids:
        raise ValueError("camdrive: a boolean produced nothing")
    return solids[0] if len(solids) == 1 else bd.Compound(solids)


def bodies(shape, material, min_volume=0.3):
    return Body(norm(shape, min_volume), material)


def coarse(shape, linear=0.16, angular=0.6):
    """Mesh at a coarser tolerance than the exporter's and keep it that way.

    The stored deflection is set just under export.LINEAR_TOL, which is what
    makes the exporter reuse the mesh instead of refining it."""
    BRepMesh_IncrementalMesh(shape.wrapped, linear, False, angular, False)
    for face in shape.faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face.wrapped, loc)
        if tri is None:
            continue
        tri.Deflection(0.049)
        for edge in face.edges():
            poly = BRep_Tool.PolygonOnTriangulation_s(edge.wrapped, tri, loc)
            if poly is not None:
                poly.Deflection(0.049)
    return shape


def polar(r, deg, cx=0.0, cy=0.0):
    a = math.radians(deg)
    return (cx + r * math.cos(a), cy + r * math.sin(a))


def cylz(x, y, r, z0, z1):
    return cyl((x, y, z0), (x, y, z1), r)


def cylx(y, z, r, x0, x1):
    return cyl((x0, y, z), (x1, y, z), r)


def ringz(x, y, r_out, r_in, z0, z1):
    return cylz(x, y, r_out, z0, z1) - cylz(x, y, r_in, z0 - 1, z1 + 1)


def face_xy(start, segments, z=0.0):
    """Planar face from ("L", p) lines and ("A", mid, end) arcs, closed."""
    cur, edges = start, []
    for seg in segments:
        if seg[0] == "L":
            edges.append(bd.Edge.make_line(V(*cur, z), V(*seg[1], z)))
            cur = seg[1]
        else:
            edges.append(bd.Edge.make_three_point_arc(V(*cur, z), V(*seg[1], z), V(*seg[2], z)))
            cur = seg[2]
    if math.dist(cur, start) > 1e-6:
        edges.append(bd.Edge.make_line(V(*cur, z), V(*start, z)))
    return bd.Face(bd.Wire(edges))


def poly_face(points, z=0.0):
    return face_xy(points[0], [("L", p) for p in points[1:]], z)


def prism(face, z0, z1):
    """A face drawn at z = 0, extruded from z0 to z1."""
    return bd.Solid.extrude(face.moved(bd.Location((0, 0, z0))), V(0, 0, z1 - z0))


def inset(face, d):
    return bd.Face(face.outer_wire().offset_2d(-d))


def capsule(c1, r1, c2, r2, z0, z1):
    """Convex hull of two circles, extruded."""
    dx, dy = c2[0] - c1[0], c2[1] - c1[1]
    ang = math.degrees(math.atan2(dy, dx))
    phi = math.degrees(math.acos((r1 - r2) / math.hypot(dx, dy)))
    p1, p2 = polar(r1, ang + phi, *c1), polar(r1, ang - phi, *c1)
    q1, q2 = polar(r2, ang + phi, *c2), polar(r2, ang - phi, *c2)
    face = face_xy(p2, [("L", q2), ("A", polar(r2, ang, *c2), q1), ("L", p1),
                        ("A", polar(r1, ang + 180, *c1), p2)])
    return prism(face, z0, z1)


def at(x, y, z, rz=0.0):
    return bd.Location((x, y, z), (0, 0, rz))


def revolve_z(profile):
    """Solid of revolution about +Z from (r, z) points."""
    face = bd.Face(bd.Wire.make_polygon([V(r, 0, z) for r, z in profile], close=True))
    return bd.Solid.revolve(face, 360.0, bd.Axis((0, 0, 0), (0, 0, 1)))


# =============================================================================
# fasteners (axis +Z, seating face at z = 0)
# =============================================================================
def nut(af, h, bore, washer_r=0.0, washer_t=0.0):
    """Hex nut with chamfered corners, optionally on a washer."""
    ro = af / math.sqrt(3)
    c = (ro - af / 2) * 0.62
    z0 = washer_t
    body = hex_prism((0, 0, z0), (0, 0, z0 + h), af)
    body = body & revolve_z([(0, z0), (af / 2, z0), (ro + 0.2, z0 + c + 0.1), (ro + 0.2, z0 + h - c - 0.1),
                             (af / 2, z0 + h), (0, z0 + h)])
    body = norm(body - cylz(0, 0, bore, -1, z0 + h + 1))
    body = norm(body - revolve_z([(0, z0 + h + 0.2), (bore + 0.9, z0 + h + 0.2), (bore, z0 + h - 0.8), (0, z0 + h - 0.8)]))
    out = [body]
    if washer_t:
        out.append(norm(ringz(0, 0, washer_r, bore + 0.1, 0.0, washer_t - 0.02)))
    return [premesh(s, 0.3) for s in out]


def hex_bolt(af, head_h, shank_r, shank_len, washer_r=0.0, washer_t=0.0):
    """Hex head seated at z = 0 (on its washer), shank towards -Z."""
    ro = af / math.sqrt(3)
    c = (ro - af / 2) * 0.62
    z0 = washer_t
    head = hex_prism((0, 0, z0), (0, 0, z0 + head_h), af)
    head = head & revolve_z([(0, z0), (ro + 0.2, z0), (ro + 0.2, z0 + head_h - c - 0.1), (af / 2, z0 + head_h), (0, z0 + head_h)])
    shank = cylz(0, 0, shank_r, -shank_len, z0)
    out = [premesh(norm(head + shank), 0.3)]
    if washer_t:
        out.append(premesh(norm(ringz(0, 0, washer_r, shank_r + 0.1, 0.0, washer_t - 0.02)), 0.3))
    return out


def stud(r, z0, z1):
    """Plain stud: small and mostly buried, so meshed coarsely (smooth shaded)."""
    return coarse(cylz(0, 0, r, z0, z1), 0.3, 0.75)


def circlip(r_in, r_out, t, gap_deg=60.0):
    """External circlip with its two plier ears (gap towards +Y)."""
    ring = ringz(0, 0, r_out, r_in, 0, t)
    a = math.radians(gap_deg / 2)
    wedge = poly_face([(0, 0), (-(r_out + 4) * math.sin(a), (r_out + 4) * math.cos(a)),
                       ((r_out + 4) * math.sin(a), (r_out + 4) * math.cos(a))])
    ring = ring - prism(wedge, -1, t + 1)
    for sx in (-1, 1):
        ex, ey = polar((r_in + r_out) / 2 + 0.6, 90 + sx * (gap_deg / 2 + 6))
        ear = cylz(ex, ey, 1.9, 0, t) - cylz(ex, ey, 0.75, -1, t + 1) - cylz(0, 0, r_in, -1, t + 1)
        ring = ring + ear
    return premesh(norm(ring), 0.3)


# =============================================================================
# chain path
# =============================================================================
def pitch_r(teeth):
    return P / (2.0 * math.sin(math.pi / teeth))


def _tangent(ci, ri, si, cj, rj, sj):
    """Common tangent leaving wheel i for wheel j (s = +1: wrapped CCW)."""
    dx, dy = cj[0] - ci[0], cj[1] - ci[1]
    phi = math.atan2(dy, dx) - math.asin((sj * rj - si * ri) / math.hypot(dx, dy))
    lx, ly = -math.sin(phi), math.cos(phi)
    return ((ci[0] - si * ri * lx, ci[1] - si * ri * ly), (cj[0] - sj * rj * lx, cj[1] - sj * rj * ly))


class Chain:
    """Pin positions of one bank's chain, and the phase of its three wheels."""

    def __init__(self, bank):
        wheels = [("is", IS, T_IS, 1),
                  ("idler", IDLER[bank], T_IDLER, -1 if bank == "R" else 1),
                  ("cam", CAM[bank], T_CAM, 1)]
        lines = []
        for i, (_, c, z, s) in enumerate(wheels):
            _, c2, z2, s2 = wheels[(i + 1) % 3]
            lines.append(_tangent(c, pitch_r(z), s, c2, pitch_r(z2), s2))
        self.wheels = wheels
        self.segs = []                       # alternating arc, line
        for i, (name, c, z, s) in enumerate(wheels):
            a, b, r = lines[i - 1][1], lines[i][0], pitch_r(z)
            t0 = math.atan2(a[1] - c[1], a[0] - c[0])
            t1 = math.atan2(b[1] - c[1], b[0] - c[0])
            self.segs.append(("arc", name, c, r, s, t0, ((t1 - t0) * s) % (2 * math.pi), z))
            self.segs.append(("line", lines[i][0], lines[i][1]))
        # units of one link per segment: exact on the wheels, spread on the runs
        arc_units = sum(g[6] / (2 * math.pi / g[7]) for g in self.segs if g[0] == "arc")
        run = sum(math.dist(g[1], g[2]) for g in self.segs if g[0] == "line")
        self.run_pitch = run / (LINKS - arc_units)
        self.units = [g[6] / (2 * math.pi / g[7]) if g[0] == "arc" else math.dist(g[1], g[2]) / self.run_pitch
                      for g in self.segs]
        start = sum(self.units[:2])          # the idler arc
        self.u0 = (start + self.units[2] / 2) % 1.0
        self.pins = [self.point(self.u0 + i) for i in range(LINKS)]
        self.phase = {}
        for k, g in enumerate(self.segs):
            if g[0] != "arc":
                continue
            mid = sum(self.units[:k]) + self.units[k] / 2
            u = self.u0 + round(mid - self.u0)
            x, y = self.point(u)
            self.phase[g[1]] = math.degrees(math.atan2(y - g[2][1], x - g[2][0]))

    def point(self, u):
        u %= LINKS
        for g, n in zip(self.segs, self.units):
            if u <= n + 1e-9:
                f = u / n if n > 1e-9 else 0.0
                if g[0] == "arc":
                    _, _, c, r, s, t0, sweep, _ = g
                    t = t0 + s * sweep * f
                    return (c[0] + r * math.cos(t), c[1] + r * math.sin(t))
                a, b = g[1], g[2]
                return (a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f)
            u -= n
        return self.point(0.0)

    def run_between(self, first, second):
        """The straight run (a, b) leaving wheel `first` towards `second`."""
        order = [w[0] for w in self.wheels]
        i = order.index(first)
        assert order[(i + 1) % 3] == second
        g = self.segs[2 * i + 1]
        return g[1], g[2]


CHAINS = {}


def chain_of(bank):
    if bank not in CHAINS:
        CHAINS[bank] = Chain(bank)
    return CHAINS[bank]


# =============================================================================
# chain links (double row, pins at x = 0 and x = P, chain plane z = 0)
# =============================================================================
ROW_Z = 5.12              # row centres
ROLLER_R = 3.175


def link_plate(r_end, waist, z0, z1):
    c, s = math.cos(math.radians(50)), math.sin(math.radians(50))
    face = face_xy((r_end * c, r_end * s), [
        ("A", (P / 2, waist), (P - r_end * c, r_end * s)),
        ("A", (P + r_end, 0), (P - r_end * c, -r_end * s)),
        ("A", (P / 2, -waist), (r_end * c, -r_end * s)),
        ("A", (-r_end, 0), (r_end * c, r_end * s)),
    ])
    return prism(face, z0, z1)


def hidden_plate(r_end, waist, z0, z1):
    """Same outline as a coarse polygon, for plates seen only edge-on."""
    pts = []
    for cx, start in ((P, -60), (0, 120)):
        for k in range(4):
            pts.append(polar(r_end, start + 40 * k, cx, 0))
        if cx == P:
            pts.append((P / 2, waist))
        else:
            pts.append((P / 2, -waist))
    return prism(poly_face(pts), z0, z1)


def chain_links():
    """(inner plates, rollers, outer plates, pin heads) of one link of each kind."""
    inner, rollers, outer, heads = [], [], [], []
    for row in (-ROW_Z, ROW_Z):
        out_side = 1 if row > 0 else -1
        z_out = sorted((row + out_side * 2.86, row + out_side * 4.16))
        z_in = sorted((row - out_side * 2.86, row - out_side * 4.16))
        inner.append(coarse(link_plate(4.1, 3.25, *z_out), 0.3, 1.0))
        inner.append(hidden_plate(4.1, 3.25, *z_in))
        for x in (0.0, P):
            rollers.append(coarse(cylz(x, 0, ROLLER_R, row - 2.86, row + 2.86), 0.4, 1.1))
    for side in (-1, 1):
        outer.append(coarse(link_plate(3.9, 3.0, *sorted((side * 9.32, side * 10.42))), 0.3, 1.0))
        for x in (0.0, P):
            ring = [polar(1.8, 60 * k, x, 0) for k in range(6)]
            heads.append(prism(poly_face(ring), *sorted((side * 10.42, side * 10.95))))
    outer.append(hidden_plate(3.9, 3.0, -0.85, 0.85))
    return inner, rollers, outer, heads


def link_pose(bank, i):
    """(x, y, angle) of link i: pins i and i+1, centred on the chord between them."""
    pins = chain_of(bank).pins
    a, b = pins[i], pins[(i + 1) % LINKS]
    ang = math.atan2(b[1] - a[1], b[0] - a[0])
    return ((a[0] + b[0]) / 2 - math.cos(ang) * P / 2, (a[1] + b[1]) / 2 - math.sin(ang) * P / 2,
            math.degrees(ang))


def master_link(bank):
    """The joining link: an outer (odd) link near the middle of the outer run."""
    pins = chain_of(bank).pins
    for i in range(1, LINKS, 2):
        mx = SX[bank] * (pins[i][0] + pins[(i + 1) % LINKS][0]) / 2
        if 150 < mx < 230 and pins[i][1] + pins[(i + 1) % LINKS][1] > 0:
            return i
    raise ValueError(f"no joining link on bank {bank}")


def link_clip():
    """Spring clip of the joining link, in link space."""
    clip = capsule((0, 0), 2.6, (P, 0), 2.6, 10.97, 11.55) - capsule((0.4, 0), 0.9, (P + 3, 0), 0.9, 10, 13)
    return premesh(norm(clip), 0.4)


def make_link_templates(links):
    """One link of each kind at the origin; the app instances these along chain.json."""
    inner, rollers, outer, heads = links
    c = bd.Compound
    return [placed("chain-link-inner", [Body(c(list(inner)), "steel_forged"), Body(c(list(rollers)), "steel_polished")]),
            placed("chain-link-outer", [Body(c(list(outer)), "steel_valve"), Body(c(list(heads)), "steel_polished")]),
            placed("chain-link-clip", (link_clip(), "steel_dark"))]


def write_chain_json():
    """The chain paths for the app (mm, engine frame): see Chain.point."""
    banks = {}
    for b in BANKS:
        chain = chain_of(b)
        segments = []
        for g, units in zip(chain.segs, chain.units):
            if g[0] == "arc":
                _, _, c, r, sense, t0, sweep, _ = g
                segments.append({"type": "arc", "c": list(c), "r": r, "s": sense, "t0": t0, "sweep": sweep,
                                 "units": units})
            else:
                segments.append({"type": "line", "a": list(g[1]), "b": list(g[2]), "units": units})
        banks[b] = {"z": ZC[b], "u0": chain.u0, "clipLink": master_link(b), "segments": segments}
    data = {"pitch": P, "links": LINKS, "linksPerCrankDeg": T_IS * L.IS_RATIO / 360.0, "banks": banks}
    path = Path(__file__).resolve().parents[2] / "src" / "generated" / "chain.json"
    tmp = path.with_suffix(f".{os.getpid()}.tmp")
    tmp.write_text(json.dumps(data, indent=1) + "\n")
    os.replace(tmp, path)              # several authors may build at once


def make_chain(bank, links):
    inner, rollers, outer, heads = links
    groups = {"inner": [], "rollers": [], "outer": [], "heads": [], "clip": []}
    z = ZC[bank]
    for i in range(LINKS):
        x, y, ang = link_pose(bank, i)
        loc = at(x, y, z, ang)
        if i % 2 == 0:
            groups["inner"] += [s.moved(loc) for s in inner]
            groups["rollers"] += [s.moved(loc) for s in rollers]
        else:
            groups["outer"] += [s.moved(loc) for s in outer]
            groups["heads"] += [s.moved(loc) for s in heads]
    x, y, ang = link_pose(bank, master_link(bank))
    groups["clip"] = [link_clip().moved(at(x, y, z, ang))]
    c = lambda k: bd.Compound(groups[k])
    return [Body(c("outer"), "steel_valve"), Body(c("inner"), "steel_forged"),
            Body(bd.Compound(groups["rollers"] + groups["heads"]), "steel_polished"),
            Body(c("clip"), "steel_dark")]


# =============================================================================
# sprockets
# =============================================================================
def sprocket_outline(teeth):
    """Roller-chain tooth form; a roller seat is centred on +X."""
    rp = pitch_r(teeth)
    ra = P * (0.54 + 1.0 / math.tan(math.pi / teeth)) / 2.0
    rs = ROLLER_R + 0.11
    al = math.radians(62)
    tip = 180.0 / teeth - math.degrees(1.5 / (2 * ra))
    step = 360.0 / teeth
    seat_x, seat_y = rp - rs * math.cos(al), rs * math.sin(al)

    def rot(p, deg):
        a = math.radians(deg)
        return (p[0] * math.cos(a) - p[1] * math.sin(a), p[0] * math.sin(a) + p[1] * math.cos(a))

    t1 = polar(ra, tip)
    flank_mid = ((seat_x + t1[0]) / 2 + 0.02, (seat_y + t1[1]) / 2 - 0.24)
    start = (seat_x, -seat_y)
    segs = []
    for k in range(teeth):
        d = k * step
        segs.append(("A", rot((rp - rs, 0), d), rot((seat_x, seat_y), d)))
        segs.append(("A", rot(flank_mid, d), rot(t1, d)))
        segs.append(("A", polar(ra, d + step / 2), polar(ra, d + step - tip)))
        segs.append(("A", rot((flank_mid[0], -flank_mid[1]), d + step), rot(start, d + step)))
    segs[-1] = ("A", segs[-1][1], start)
    return face_xy(start, segs), ra


def sprocket_row(teeth):
    """One row of teeth, 5.3 wide, z = 0..5.3, tips chamfered both sides."""
    face, ra = sprocket_outline(teeth)
    w = 5.3
    row = prism(face, 0, w)
    trim = revolve_z([(0, 0), (ra - 1.5, 0), (ra + 0.05, 1.35), (ra + 0.05, w - 1.35), (ra - 1.5, w), (0, w)])
    return norm(row & trim)


def sprocket_blank(teeth, recess_r, core_r):
    """Two tooth rows joined by a central web, dished on both faces."""
    row = sprocket_row(teeth)
    body = row.moved(at(0, 0, 2.47)) + row.moved(at(0, 0, -7.77)) + cylz(0, 0, core_r, -2.47, 2.47)
    body -= cylz(0, 0, recess_r, 2.47, 9)
    body -= cylz(0, 0, recess_r, -9, -2.47)
    return norm(body)


CAM_HOLES = 17
CAM_HOLE_R = 29.0
CAM_PIN_HOLE = 3          # which hole of the sprocket takes the dowel


def make_cam_sprocket():
    body = sprocket_blank(T_CAM, 35.5, 38.0)
    body -= cylz(0, 0, 23.05, -9, 9)
    for k in range(CAM_HOLES):
        x, y = polar(CAM_HOLE_R, k * 360.0 / CAM_HOLES)
        body -= cylz(x, y, 2.65, -4, 4)
    return coarse(norm(body), 0.26, 0.72)


def pin_angle(phase):
    return phase + CAM_PIN_HOLE * 360.0 / CAM_HOLES


def make_sprocket_flange(slot, pin_deg):
    """Hub keyed to the camshaft (keyway on top), dowel hole at pin_deg."""
    body = cylz(0, 0, 23.0, -12.0, 2.4) + cylz(0, 0, 33.5, -5.5, -2.5)
    body += cylz(0, 0, 25.5, -8.0, -5.5)
    body -= cylz(0, 0, 16.1, -13, 5)
    body -= cylz(*polar(CAM_HOLE_R, pin_deg), 2.62, -6, -2)
    for k in range(5):
        x, y = polar(29.0, pin_deg + 60 + 60 * k)
        body -= cylz(x, y, 2.4, -7, -2)
    body -= ringz(0, 0, 21.0, 18.8, 1.4, 3)
    body -= slot
    return coarse(norm(body), 0.12, 0.42)


def cam_hardware_shapes():
    # half-moon key, matching the seat the camshaft has on top of its nose
    moon = cylx(22.68, -5.0, 9.42, -2.45, 2.45)
    key = moon & box(-3, 3, 13.3, 18.25, -11.9, 1.9)
    slot = box(-2.5, 2.5, 13.0, 18.35, -14.0, 4.0)
    dowel = revolve_z([(0, -5.4), (1.9, -5.4), (2.55, -4.8), (2.55, 1.7), (1.9, 2.3), (0, 2.3)])
    washer = ringz(0, 0, 26.2, 16.15, 2.5, 4.2) - box(-30, 30, 23.8, 30, 0, 6)
    washer -= cylz(0, -17.2, 3.2, 0, 6)
    ro = 42.0 / math.sqrt(3)
    big = hex_prism((0, 0, 4.25), (0, 0, 13.5), 42.0)
    big = big & revolve_z([(0, 4.25), (21.0, 4.25), (ro + 0.2, 6.0), (ro + 0.2, 11.7), (21.0, 13.5), (0, 13.5)])
    big -= cylz(0, 0, 16.05, 0, 20)
    big -= revolve_z([(0, 13.7), (18.2, 13.7), (16.05, 11.6), (0, 11.6)])
    big -= ringz(0, 0, 20.2, 19.2, 13.0, 15)
    shim = ringz(0, 0, 22.5, 16.2, -13.45, -12.03)
    return {
        "slot": slot,
        "key": key,
        "pin": premesh(norm(dowel), 0.3),
        "washer": premesh(norm(washer), 0.25),
        "nut": premesh(norm(big), 0.2),
        "shim": premesh(norm(shim), 0.2),
    }


# =============================================================================
# camshaft thrust flange (static, on the cam housing end face)
# =============================================================================
# relative to the cam axis, right bank (the left bank is the mirror image)
THRUST_HOLES = [(0.0, 34.0), (0.0, -34.0), (28.0, -19.0)]
THRUST_R = 40.8
THRUST_SEAT = -17.9          # underside of the bolt washers


def thrust_bolts(bank):
    return [(SX[bank] * x, y) for x, y in THRUST_HOLES]


def make_thrust_flange(bank):
    r = THRUST_R
    body = revolve_z([(16.4, -20.4), (r - 0.8, -20.4), (r, -19.6), (r, -14.6), (r - 1.4, -13.5), (36.0, -13.5),
                      (35.0, -15.6), (25.0, -15.6), (24.0, -13.5), (21.5, -13.5), (21.5, -14.2), (18.5, -14.2),
                      (18.5, -13.5), (16.4, -13.5)])
    body -= ringz(0, 0, r + 3, r - 1.6, -18.9, -16.6)                # O-ring groove
    holes = thrust_bolts(bank)
    for x, y in holes:                                              # bolt lands
        body += cylz(x, y, 6.6, -20.3, -13.7) - cylz(0, 0, 25.0, -22, -10)
    for k in range(3):                                              # ribs across the dish
        a = {"R": 40, "L": 140}[bank] + 120 * k
        body += capsule(polar(23.0, a), 1.8, polar(37.0, a), 1.8, -17.0, -14.2)
    for x, y in holes:
        body -= cylz(x, y, 5.5, THRUST_SEAT, -10)
        body -= cylz(x, y, 2.65, -24, -10)
    oring = revolve_z([polar(1.15, 60 * k, r - 0.5, -17.75) for k in range(6)])
    return [Body(coarse(norm(body), 0.22, 0.66), "al_machined"), Body(coarse(oring, 0.28, 0.66), "rubber")]


def make_thrust_gasket(bank):
    g = cylz(0, 0, THRUST_R - 0.8, -20.98, -20.42) - cylz(0, 0, 29.0, -22, -19)
    holes = thrust_bolts(bank)
    for x, y in holes:
        g += cylz(x, y, 6.4, -20.98, -20.42)
    g -= cylz(0, 0, 28.4, -22, -19)
    for x, y in holes:
        g -= cylz(x, y, 2.7, -22, -19)
    return coarse(norm(g), 0.2, 0.55)


# =============================================================================
# idler: arm, sprocket, clips
# =============================================================================
def make_idler_arm(bank):
    zc = ZC[bank]
    pivot, idler, pad = PIVOT[bank], IDLER[bank], PAD[bank]
    z0, z1 = zc + Z_FLOOR + 0.02, zc - 11.8
    web = capsule(pivot, 12.0, idler, 11.0, z0, z1) + capsule(idler, 10.7, pad, PAD_R - 0.3, z0, z1)
    # raised rim: pocket the front face of both limbs
    for a, ra, b, rb in ((pivot, 12.0, idler, 11.0), (idler, 11.0, pad, PAD_R)):
        d = math.dist(a, b)
        ux, uy = (b[0] - a[0]) / d, (b[1] - a[1]) / d
        p = (a[0] + ux * 15.5, a[1] + uy * 15.5)
        q = (b[0] - ux * 14.0, b[1] - uy * 14.0)
        if math.dist(a, b) > 36:
            web -= capsule(p, 5.2, q, 4.6, z1 - 2.2, z1 + 3)
    web += cylz(*pivot, 12.35, z0, zc - 1.0)                         # pivot boss
    web += cylz(*idler, 11.3, z0, z1) + cylz(*idler, 10.4, z1 - 0.1, zc - 7.95)
    web += cylz(*pad, PAD_R, z0, zc + 4.0)                           # tensioner pad
    web -= cylz(*pivot, 7.05, zc - 30, zc + 10)
    web -= cylz(*idler, 7.02, zc - 30, zc + 10)
    out = [Body(coarse(norm(web), 0.17, 0.53), "al_machined")]
    pin = cylz(*idler, 7.0, zc + Z_FLOOR + 0.02, zc + 10.4) - cylz(*idler, 2.6, zc + 4, zc + 12)
    pin -= ringz(*idler, 9, 5.9, zc + 8.05, zc + 9.3)
    out.append(Body(premesh(norm(pin), 0.28), "steel_polished"))
    clip = circlip(5.92, 9.6, 1.2).moved(at(idler[0], idler[1], zc + 8.07))
    out.append(Body(clip, "steel_dark"))
    return out


def make_idler_sprocket():
    body = sprocket_blank(T_IDLER, 18.0, 21.2)
    body += cylz(0, 0, 11.6, -7.9, 7.9)
    body -= cylz(0, 0, 8.6, -9, 9)
    for k in range(6):
        x, y = polar(15.0, 30 + 60 * k)
        body -= cylz(x, y, 2.6, -4, 4)
    bush = ringz(0, 0, 8.58, 7.05, -7.9, 7.9)
    return [Body(coarse(norm(body), 0.24, 0.7), "steel_valve"), Body(premesh(norm(bush), 0.28), "bronze")]


def make_pivot_clip(bank):
    return circlip(5.92, 9.8, 1.2).moved(at(PIVOT[bank][0], PIVOT[bank][1], ZC[bank] - 0.95))


# =============================================================================
# hydraulic tensioner (local: base at origin, plunger up +Y, back plate -Z)
# =============================================================================
def make_tensioner(bank):
    def lathe(profile):
        return revolve_z([(r, s) for s, r in profile]).moved(bd.Location((0, 0, 0), (-90, 0, 0)))

    body = lathe([(4.6, 0), (4.6, 9.0), (6.0, 10.4), (6.0, 11.4), (7.4, 11.4), (8.0, 12), (17.0, 12), (17.8, 11.2),
                  (19.4, 11.2), (20.2, 12), (36.0, 12), (36.0, 13.2), (41.2, 13.2), (42.0, 12.4), (42.0, 9.6),
                  (45.4, 9.0), (45.4, 6.1), (45.4, 0)])
    plate = box(-24, 24, 7, 35 if bank == "R" else 23, -13.8, -8.2)
    plate = safe_fillet(plate, plate.edges().filter_by(bd.Axis.Z), 7.0)
    for dx, h in TENS_EARS[bank]:
        plate += cylz(dx, h, 7.2, -13.8, -8.2)
    neck = box(-8.5, 8.5, 9, 35, -9, -4)
    body = body + plate + neck
    for dx, h in TENS_EARS[bank]:
        body -= cylz(dx, h, 4.05, -20, 0)
    plug = hex_prism((0, 0.0, 0), (0, 4.55, 0), 17.0)
    snap = lathe([(42.0, 6.4), (42.0, 8.6), (43.4, 8.6), (43.4, 6.4)])
    rod = lathe([(45.5, 0), (45.5, 6.0), (55.5, 6.0), (57.4, 5.0), (58.6, 3.0), (59.0, 0)])
    return [Body(premesh(norm(body), 0.22), "steel_zinc"), Body(premesh(plug, 0.3), "steel_dark"),
            Body(premesh(norm(snap), 0.35), "steel_dark"), Body(premesh(norm(rod), 0.25), "steel_polished")]


# =============================================================================
# chain ramps
# =============================================================================
RAMP_LEN = 52.0
RAMP_X = {"R": (126.0, 206.0), "L": (124.0, 187.0)}     # |x| of each ramp centre
RAMP_LUG = (12.0, RAMP_LEN - 12.0)


def ramp_frame(bank, k):
    """Origin on the pitch line, direction along the run, normal to the ramp."""
    chain = chain_of(bank)
    if bank == "R":                       # tight run is the upper one
        a, b = chain.run_between("cam", "is")
        toward = -1.0
    else:                                 # tight run is the lower one
        a, b = chain.run_between("cam", "is")
        toward = 1.0
    if abs(a[0]) > abs(b[0]):
        a, b = b, a                       # walk outwards
    d = math.dist(a, b)
    u = ((b[0] - a[0]) / d, (b[1] - a[1]) / d)
    n = (-u[1], u[0])
    if n[1] * toward < 0:
        n = (-n[0], -n[1])
    t = (SX[bank] * RAMP_X[bank][k] - a[0]) / u[0] - RAMP_LEN / 2
    return (a[0] + u[0] * t, a[1] + u[1] * t), u, n


def ramp_xy(frame, s, d):
    o, u, n = frame
    return (o[0] + u[0] * s + n[0] * d, o[1] + u[1] * s + n[1] * d)


def make_ramp(bank, k):
    zc = ZC[bank]
    f = ramp_frame(bank, k)
    p = lambda s, d: ramp_xy(f, s, d)
    rail = poly_face([p(0, 6.4), p(4.5, 4.3), p(RAMP_LEN - 4.5, 4.3), p(RAMP_LEN, 6.4), p(RAMP_LEN, 9.4),
                      p(RAMP_LEN - 5, 11.6), p(5, 11.6), p(0, 9.4)])
    body = prism(rail, zc - 11.6, zc + 10.4)
    spine = poly_face([p(3, 8), p(RAMP_LEN - 3, 8), p(RAMP_LEN - 3, 11), p(3, 11)])
    body += prism(spine, zc + Z_FLOOR + 0.02, zc - 11.4)
    body += prism(rail, zc + Z_FLOOR + 0.02, zc - 11.55)
    for s in RAMP_LUG:
        body += capsule(p(s, 8.5), 6.0, p(s, 16.5), 6.4, zc + Z_FLOOR + 0.02, zc - 11.55)
    for s in RAMP_LUG:
        body -= cylz(*p(s, 16.5), 3.05, zc - 30, zc)
    # hollow back of the rail between the two ears
    cav = poly_face([p(18, 6.4), p(RAMP_LEN - 18, 6.4), p(RAMP_LEN - 18, 9.4), p(18, 9.4)])
    body -= prism(cav, zc + 6.0, zc + 12)
    return premesh(norm(body), 0.3)


# =============================================================================
# chain housing and cover
# =============================================================================
CAM_ARC_TOP = 107.4

OUTLINE = {
    "R": ((90.0, -143.0), [
        ("L", (258.0, -143.0)),
        ("L", polar(53.0, -50, 292, 0)),
        ("A", (345.0, 0.0), polar(53.0, CAM_ARC_TOP, 292, 0)),
        ("L", (90.0, -8.0)),
    ]),
    "L": ((-90.0, -121.0), [
        ("L", (-90.0, -8.0)),
        ("L", (-185.0, 28.0)),
        ("L", polar(53.0, 180 - CAM_ARC_TOP, -292, 0)),
        ("A", (-345.0, 0.0), polar(53.0, 250.0, -292, 0)),
        ("L", (-283.0, -73.0)),
        ("L", (-254.0, -73.0)),
    ]),
}
CORNERS = {
    "R": {(90.0, -143.0): 8.0, (258.0, -143.0): 22.0, polar(53.0, -50, 292, 0): 22.0, (90.0, -8.0): 5.0},
    "L": {(-90.0, -121.0): 8.0, (-90.0, -8.0): 5.0, (-185.0, 28.0): 60.0, polar(53.0, 250.0, -292, 0): 26.0,
          (-283.0, -73.0): 20.0, (-254.0, -73.0): 40.0},
}
COVER_X = 100.0           # |x| of the cover's inboard edge
WINDOW = {"R": (-135.0, -20.0), "L": (-116.5, -16.0)}      # y of the case-end opening
CASE_STUDS = [(y, dz) for y in (-141.0, -14.0) for dz in (-16.0, 16.0)]
# the four M8 holes of the cam housing end face, relative to the cam axis (right)
CAM_HOLES_8 = [(-21.5, 62.0), (-21.5, -62.0), (37.5, 62.0), (37.5, -62.0)]
CAM_BORE = THRUST_R + 0.6


def cam_bolts(bank):
    cx, cy = CAM[bank]
    return [(cx + SX[bank] * x, cy + y) for x, y in CAM_HOLES_8]


def outline(bank):
    face = face_xy(*OUTLINE[bank])
    for point, r in CORNERS[bank].items():
        verts = [v for v in face.vertices() if math.dist((v.X, v.Y), point) < 0.4]
        try:
            out = face.fillet_2d(r, verts)
            if out.is_valid:
                face = out
        except Exception:
            print(f"  camdrive: corner fillet skipped at {point}")
    return face


def cover_outline(bank):
    x0, x1 = sorted((SX[bank] * COVER_X, SX[bank] * 420.0))
    clip = poly_face([(x0, -200), (x1, -200), (x1, 100), (x0, 100)])
    face = (outline(bank) & clip).faces()[0]
    return face


def _line_y(p0, p1, x):
    return p0[1] + (p1[1] - p0[1]) * (x - p0[0]) / (p1[0] - p0[0])


def cover_studs(bank):
    """Cover stud positions (engine x, y), just inside the outline."""
    inset_d = 3.4
    pts = []
    if bank == "R":
        top0, top1 = (90.0, -8.0), polar(53.0, CAM_ARC_TOP, 292, 0)
        slope = math.atan2(top1[1] - top0[1], top1[0] - top0[0])
        for x in (108.0, 158.0, 214.0, 266.0):
            pts.append((x, _line_y(top0, top1, x) - inset_d / math.cos(slope)))
        pts.append(polar(53.0 - inset_d, 48, 292, 0))
        pts.append(polar(53.0 - inset_d, -20, 292, 0))
        b0, b1 = (258.0, -143.0), polar(53.0, -50, 292, 0)
        ang = math.atan2(b1[1] - b0[1], b1[0] - b0[0])
        y = -92.0
        x = b0[0] + (y - b0[1]) / math.tan(ang)
        pts.append((x - inset_d * math.sin(ang), y + inset_d * math.cos(ang)))
        for x in (244.0, 176.0, 108.0):
            pts.append((x, -143.0 + inset_d))
    else:
        a0, a1, a2 = (-90.0, -8.0), (-185.0, 28.0), polar(53.0, 180 - CAM_ARC_TOP, -292, 0)
        for x, p0, p1 in ((-108.0, a0, a1), (-150.0, a0, a1), (-220.0, a1, a2), (-266.0, a1, a2)):
            pts.append((x, _line_y(p0, p1, x) - inset_d - 0.3))
        pts.append(polar(53.0 - inset_d, 132, -292, 0))
        pts.append(polar(53.0 - inset_d, 200, -292, 0))
        b0, b1 = polar(53.0, 250.0, -292, 0), (-283.0, -73.0)
        pts.append((-296.0, _line_y(b0, b1, -296.0) + inset_d + 1.2))
        for x in (-240.0, -175.0, -108.0):
            pts.append((x, _line_y((-254.0, -73.0), (-90.0, -121.0), x) + inset_d + 0.2))
    return pts


def stud_floors(bank):
    """Where each cover stud starts: bosses near the chain stay above its rows."""
    pins = [(q[0], q[1]) for q in chain_of(bank).pins]

    def gap(p):
        out = []
        for (ax, ay), (bx, by) in zip(pins, pins[1:] + pins[:1]):
            dx, dy = bx - ax, by - ay
            t = max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / (dx * dx + dy * dy)))
            out.append(math.hypot(p[0] - ax - t * dx, p[1] - ay - t * dy))
        return min(out)

    return [11.65 if gap(p) < 10.2 else 5.05 for p in cover_studs(bank)]


def x_range(bank, a, b):
    return tuple(sorted((SX[bank] * a, SX[bank] * b)))


def case_flange(bank, x0, x1, window, corner=6.0):
    """The flat joint against the crankcase, spanning |x| = x0..x1."""
    zc = ZC[bank]
    xa, xb = x_range(bank, x0, x1)
    plate = box(xa, xb, -145.6, -8.0, zc - 21.0, zc + 21.0)
    plate = safe_fillet(plate, plate.edges().filter_by(bd.Axis.X), corner)
    wy0, wy1 = window
    hole = box(xa - 5, xb + 5, wy0, wy1, zc - 14.0, zc + 13.0)
    hole = safe_fillet(hole, hole.edges().filter_by(bd.Axis.X), 5.0)
    plate -= hole
    for y, dz in CASE_STUDS:
        plate -= cylx(y, zc + dz, 4.15, xa - 5, xb + 5)
    return plate


def case_nut_pockets(bank):
    zc = ZC[bank]
    xa, xb = x_range(bank, 89.9, 104.0)
    return [cylx(y, zc + dz, 7.15, xa, xb) for y, dz in CASE_STUDS]


def make_housing(bank):
    zc, sx = ZC[bank], SX[bank]
    cx, cy = CAM[bank]
    face = outline(bank)
    cface = cover_outline(bank)

    # ---- shell: back plate and drafted wall ------------------------------------
    body = prism(face, zc + Z_BACK, zc + Z_SPLIT)
    cavity = prism(inset(face, 3.4), zc + Z_FLOOR, zc + Z_RIM)
    cavity = safe_fillet(cavity, [e for e in cavity.edges() if abs(e.center().Z - (zc + Z_FLOOR)) < 0.01], 3.0)
    body -= cavity
    body -= prism(inset(cface, 7.4), zc + Z_RIM - 0.01, zc + Z_SPLIT + 2)   # open front
    xa, xb = x_range(bank, 80.0, 101.5)
    wy0, wy1 = WINDOW[bank]
    body -= box(xa, xb, wy0, wy1, zc - 14.0, zc + Z_RIM)

    # ---- cover stud bosses ------------------------------------------------------
    studs = cover_studs(bank)
    floors = stud_floors(bank)
    for (x, y), floor in zip(studs, floors):
        if floor > 6:
            body += cylz(x, y, 5.6, zc + floor, zc + Z_SPLIT)
        else:
            body += cylz(x, y, 5.6, zc + 4.0, zc + Z_SPLIT) + cyl((x, y, zc - 3.0), (x, y, zc + 4.0), 3.0, 5.6)

    # ---- back face: cam joint pad, ribs, bosses --------------------------------
    outer = prism(face, zc + Z_CAMFACE, zc + Z_BACK + 0.02)
    deco = cylz(cx, cy, 49.0, zc - 25, zc)
    xin, xout = 90.0, 246.0
    if bank == "R":
        braces = [((xin, -22), (xout, -128)), ((xin, -128), (xout, -22)), ((xin, -75), (xout, -52)),
                  ((172, -143), (172, 5)), ((250, -5), (150, -143))]
    else:
        braces = [((-xin, -22), (-xout, -58)), ((-xin, -108), (-230, 20)), ((-xin, -62), (-250, -12)),
                  ((-170, -100), (-170, 30)), ((-xin, -26), (-196, -86))]
    for a, b in braces:
        deco += capsule(a, 2.3, b, 2.3, zc - 25, zc)
    for x, y in (PIVOT[bank],):
        deco += cylz(x, y, 12.0, zc - 25, zc)
    for dx, h in TENS_EARS[bank]:
        deco += cylz(PAD[bank][0] + dx, TENS_BASE[bank] + h, 7.0, zc - 25, zc)
    # rim bead round the back face
    deco += cylz(0, -60, 600, zc - 25, zc) - prism(inset(face, 4.5), zc - 26, zc + 1)
    body += outer & deco

    # ---- joint to the crankcase ------------------------------------------------
    body += case_flange(bank, 84.5, 90.2, WINDOW[bank])
    xa, xb = x_range(bank, 90.0, 101.0)
    bridge = prism(face, zc + Z_RIM, zc + Z_SPLIT) & box(xa, xb, -200, 100, zc, zc + 30)
    body += bridge
    if bank == "L":                       # webs down to the lower studs
        for dz in (-17.5, Z_SPLIT - 4.0):
            web = poly_face([(-90.0, -143.0), (-90.0, -120.0), (-124.0, -112.0)])
            body += prism(web, zc + dz, zc + dz + 4.0)

    # ---- joint to the cam housing: four lugs and the camshaft opening ----------
    for x, y in cam_bolts(bank):
        d = math.hypot(x - cx, y - cy)
        root = (cx + (x - cx) * 45.0 / d, cy + (y - cy) * 45.0 / d)
        body += capsule(root, 11.0, (x, y), 8.4, zc + Z_CAMFACE, zc + Z_FLOOR)
    body += ringz(cx, cy, 45.0, CAM_BORE, zc + Z_FLOOR - 0.05, zc - 14.0)
    body -= cylz(cx, cy, CAM_BORE, zc - 30, zc - 5)
    for x, y in cam_bolts(bank):
        body -= cylz(x, y, 4.1, zc - 30, zc - 10)

    # ---- top boss with its screwed plug ----------------------------------------
    bx = sx * 150.0
    if bank == "R":
        top_y = _line_y((90.0, -8.0), polar(53.0, CAM_ARC_TOP, 292, 0), bx)
    else:
        top_y = _line_y((-90.0, -8.0), (-185.0, 28.0), bx)
    body += cyl((bx, top_y - 3.0, zc - 5.0), (bx, top_y + 5.0, zc - 5.0), 10.5)
    body -= cyl((bx, top_y - 1.0, zc - 5.0), (bx, top_y + 7.0, zc - 5.0), 6.0)
    # mounting ears on the top wall
    ear_x = sx * 116.0
    ear_y = _line_y((sx * 90.0, -8.0), polar(53.0, CAM_ARC_TOP, 292, 0) if bank == "R" else (-185.0, 28.0), ear_x)
    ear = capsule((ear_x, ear_y - 5), 8.0, (ear_x, ear_y + 6), 6.0, zc - 19.5, zc - 14.5)
    body += ear - cylz(ear_x, ear_y + 6, 3.2, zc - 30, zc)

    for pocket in case_nut_pockets(bank):
        body -= pocket
    for (x, y), floor in zip(studs, floors):
        body -= cylz(x, y, 3.0, zc + floor - 0.05, zc + 30)
    body -= cylz(*PIVOT[bank], 7.0, zc + Z_BACK, zc + 5)
    # nothing may stand proud of the cavity inside the chain or arm planes
    body = norm(body)

    # machined front joint face and crankcase face
    xa, xb = x_range(bank, 84.0, 85.3)
    skin = box(*x_range(bank, 100.2, 400), -200, 90, zc + Z_SPLIT - 0.5, zc + Z_SPLIT + 1) + box(xa, xb, -160, 0, zc - 30, zc + 30)
    for x, y in cam_bolts(bank):                  # clear the lug bolt heads
        body = norm(body - cylz(x, y, 7.6, zc + Z_FLOOR, zc - 10.5))
    out = [Body(coarse(norm(body - skin), 0.22, 0.66), "al_cast"),
           Body(coarse(norm(body & skin), 0.16, 0.52), "al_machined")]

    # ---- parts that stay in the housing ----------------------------------------
    cover_stud = {f: stud(2.95, zc + f, zc + 26.5) for f in set(floors)}
    dark = [cover_stud[f].moved(at(x, y, 0)) for (x, y), f in zip(studs, floors)]
    pivot = revolve_z([(0, Z_BACK), (7.0, Z_BACK), (7.0, -2.0), (5.9, -2.0), (5.9, 0.35), (7.0, 0.35),
                       (7.0, 1.6), (6.0, 2.4), (0, 2.4)])
    out.append(Body(premesh(norm(pivot), 0.28).moved(at(*PIVOT[bank], zc)), "steel_polished"))
    tstud = stud(4.0, zc + Z_FLOOR - 0.5, zc - 3.5)
    dark += [tstud.moved(at(PAD[bank][0] + dx, TENS_BASE[bank] + h, 0)) for dx, h in TENS_EARS[bank]]
    out.append(Body(bd.Compound(dark), "steel_dark"))
    plug = hex_prism((0, 0, 0), (0, 0, 5.0), 17.0) + cylz(0, 0, 5.95, -5.5, 0)
    plug -= hex_prism((0, 0, 1.5), (0, 0, 7), 8.0)
    plug = premesh(norm(plug), 0.3).moved(bd.Location((bx, top_y + 5.0, zc - 5.0), (-90, 0, 0)))
    out.append(Body(plug, "steel_zinc"))
    return out


def make_cover(bank):
    zc, sx = ZC[bank], SX[bank]
    cx, cy = CAM[bank]
    cface = cover_outline(bank)
    studs = cover_studs(bank)

    body = prism(cface, zc + Z_COVER, zc + Z_FLANGE)
    dome = prism(inset(cface, 5.6), zc + Z_FLANGE - 0.1, zc + 27.0)
    top = [e for e in dome.edges() if abs(e.center().Z - (zc + 27.0)) < 0.01]
    body += safe_fillet(dome, top, 5.5)

    # ---- external ribs, tensioner bulge, round bosses --------------------------
    clip = prism(inset(cface, 6.5), zc + 20, zc + 31)
    rib_y = {"R": ((102.0, -48.0), (338.0, 4.0)), "L": ((-102.0, -62.0), (-338.0, -6.0))}[bank]
    ribs = capsule(rib_y[0], 3.2, rib_y[1], 3.2, zc + 24, zc + 29.4)
    other = {"R": [((150.0, -140.0), (214.0, 10.0)), ((112.0, -130.0), (150.0, -37.0))],
             "L": [((-150.0, -104.0), (-185.0, 22.0)), ((-102.0, -62.0), (-140.0, -10.0))]}[bank]
    for a, b in other:
        ribs += capsule(a, 2.0, b, 2.0, zc + 24, zc + 28.3)
    body += ribs & clip
    tx, base = PAD[bank][0], TENS_BASE[bank]
    bulge = cyl((tx, base + 1.0, zc + 21.0), (tx, base + TENS_H + 1.0, zc + 21.0), 9.0)
    ends = [bd.Solid.make_sphere(9.0, bd.Plane(origin=(tx, y, zc + 21.0), z_dir=(0, 1, 0)))
            for y in (base + 1.0, base + TENS_H + 1.0)]
    bulge = bulge.fuse(*ends)
    body += bulge & prism(inset(cface, 3.0), zc + Z_FLANGE, zc + 30.0)
    body += revolve_z([(0, 23.0), (19.0, 23.0), (19.0, 28.2), (17.4, 29.8), (0, 29.8)]).moved(at(cx, cy, zc)) & prism(
        cface, zc + 20, zc + 31)
    small = {"R": [(136.0, -86.0), (268.0, -52.0)], "L": [(-132.0, -62.0), (-262.0, 26.0)]}[bank]
    for x, y in small:
        body += revolve_z([(0, 23.0), (9.5, 23.0), (9.5, 28.0), (8.0, 29.2), (0, 29.2)]).moved(at(x, y, zc))

    # ---- inside ----------------------------------------------------------------
    hollow = prism(inset(cface, 8.8), zc + Z_COVER - 3, zc + 24.2)
    hollow = safe_fillet(hollow, [e for e in hollow.edges() if abs(e.center().Z - (zc + 24.2)) < 0.01], 3.0)
    body -= hollow

    # ---- stud lugs -------------------------------------------------------------
    for x, y in studs:
        body += cylz(x, y, 6.2, zc + Z_COVER, zc + Z_FLANGE)
    for x, y in studs:
        body -= cylz(x, y, 3.1, zc, zc + 40)
        body -= cylz(x, y, 6.5, zc + Z_FLANGE, zc + 40)
    for x, y in [(cx, cy)] + small:
        body -= cylz(x, y, 4.6, zc + 26.0, zc + 40)
    for pocket in case_nut_pockets(bank):
        body -= pocket
    body = norm(body)

    xa, xb = x_range(bank, 95, 400)
    skin = box(xa, xb, -200, 90, zc, zc + Z_COVER + 0.5)
    out = [Body(coarse(norm(body - skin), 0.24, 0.72), "al_cast"),
           Body(coarse(norm(body & skin), 0.18, 0.58), "al_machined")]
    plug = cylz(0, 0, 4.55, 26.0, 29.0) + hex_prism((0, 0, 29.0), (0, 0, 30.0), 7.5)
    plug = premesh(norm(plug - hex_prism((0, 0, 27.0), (0, 0, 31), 4.0)), 0.3)
    out += [Body(plug.moved(at(x, y, zc)), "steel_zinc") for x, y in [(cx, cy)] + small]
    return out


def make_cover_gasket(bank):
    zc = ZC[bank]
    cface = cover_outline(bank)
    z0, z1 = zc + Z_SPLIT + 0.02, zc + Z_COVER - 0.02
    g = prism(cface, z0, z1) - prism(inset(cface, 7.4), z0 - 1, z1 + 1)
    studs = cover_studs(bank)
    for x, y in studs:
        g += cylz(x, y, 5.6, z0, z1)
    for x, y in studs:
        g -= cylz(x, y, 3.15, z0 - 1, z1 + 1)
    for pocket in case_nut_pockets(bank):
        g -= pocket
    return coarse(norm(g), 0.3, 0.72)


def make_case_gasket(bank):
    xa, xb = x_range(bank, 84.02, 84.48)
    return premesh(norm(case_flange(bank, 84.02, 84.48, (-135.5, -20.0))), 0.35)


# =============================================================================
# gears
# =============================================================================
def involute_outline(teeth, module_t, alpha_t, r_tip, r_root, backlash, first_tooth_deg, z=0.0, samples=5):
    """Transverse profile of an involute gear as one closed wire."""
    rp = module_t * teeth / 2.0
    rb = rp * math.cos(alpha_t)
    half = (math.pi * module_t / 2 - backlash) / (2 * rp)
    inv = lambda a: math.tan(a) - a

    def half_angle(r):
        a = math.acos(min(1.0, rb / r))
        return half + inv(alpha_t) - inv(a)

    r0 = max(r_root + 0.25, rb)
    radii = [r0 + (r_tip - r0) * i / (samples - 1) for i in range(samples)]
    pitch = 2 * math.pi / teeth
    first = math.radians(first_tooth_deg)

    def pt(r, a):
        return V(r * math.cos(a), r * math.sin(a), z)

    edges = []
    for k in range(teeth):
        c = first + k * pitch
        rise = [pt(r, c - half_angle(r)) for r in radii]
        fall = [pt(r, c + half_angle(r)) for r in reversed(radii)]
        foot0 = pt(r_root, c - half_angle(r0) - 0.012)
        foot1 = pt(r_root, c + half_angle(r0) + 0.012)
        edges.append(bd.Edge.make_line(foot0, rise[0]))
        edges.append(bd.Edge.make_spline(rise))
        edges.append(bd.Edge.make_three_point_arc(rise[-1], pt(r_tip, c), fall[0]))
        edges.append(bd.Edge.make_spline(fall))
        edges.append(bd.Edge.make_line(fall[-1], foot1))
        nxt = pt(r_root, c + pitch - half_angle(r0) - 0.012)
        mid = c + pitch / 2
        edges.append(bd.Edge.make_three_point_arc(foot1, pt(r_root, mid), nxt))
    return bd.Wire(edges)


HELIX = math.radians(20.0)
M_T = L.GEAR_MODULE                              # transverse module
M_N = M_T * math.cos(HELIX)
GEAR_RP = M_T * L.IS_GEAR_TEETH / 2.0
GEAR_HALF = 8.6


def make_is_gear():
    """48T helical gear, centred on z = 0; a gap points straight up there."""
    alpha_t = math.atan(math.tan(math.radians(20.0)) / math.cos(HELIX))     # 20 deg normal, as the crank gear
    first = 90.0 + 180.0 / L.IS_GEAR_TEETH
    twist = math.degrees(-math.tan(HELIX) / GEAR_RP)                        # per mm
    wire = involute_outline(L.IS_GEAR_TEETH, M_T, alpha_t, GEAR_RP + M_N, GEAR_RP - 1.3 * M_N, 0.2,
                            first - twist * GEAR_HALF, -GEAR_HALF)
    # a true helical sweep: lofting the two end profiles pairs each tooth with its neighbour
    ring = norm(bd.Solid.extrude_linear_with_rotation(bd.Face(wire), (0, 0, -GEAR_HALF), (0, 0, 2 * GEAR_HALF),
                                                      twist * 2 * GEAR_HALF))
    trim = revolve_z([(0, -GEAR_HALF), (GEAR_RP + M_N - 1.0, -GEAR_HALF), (GEAR_RP + M_N + 0.3, -GEAR_HALF + 1.2),
                      (GEAR_RP + M_N + 0.3, GEAR_HALF - 1.2), (GEAR_RP + M_N - 1.0, GEAR_HALF), (0, GEAR_HALF)])
    ring = norm(ring & trim)
    gear = ring - cylz(0, 0, 54.0, -20, 20)
    web = ringz(0, 0, 54.05, 24.0, -3.6, 3.6)
    for k in range(6):
        x, y = polar(40.0, 30 + 60 * k)
        web -= cylz(x, y, 9.5, -10, 10)
    gear = gear + web + ringz(0, 0, 28.0, 18.0, -9.6, 9.6)
    for k in range(6):
        x, y = polar(23.0, 60 * k)
        gear -= cylz(x, y, 2.3, 6.5, 12)
    return coarse(norm(gear), 0.45, 1.05)


# =============================================================================
# intermediate shaft
# =============================================================================
IS_Z = {"L": ZC["L"], "R": ZC["R"]}


def make_is_sprocket(phase, keyed):
    body = sprocket_blank(T_IS, 27.5, 31.8)
    body = body + cylz(0, 0, 25.0, -9.0, 9.0)
    for k in range(6):
        x, y = polar(26.0, 30 + 60 * k)
        body -= cylz(x, y, 3.6, -5, 5)
    body = body.rotate(bd.Axis.Z, phase)
    body -= cylz(0, 0, 18.03, -12, 12)
    if keyed:
        body -= box(-2.5, 2.5, 17.0, 20.4, -12, 12)
    return coarse(norm(body), 0.26, 0.72)


def make_intermediate_shaft():
    """(shaft + gear + left-bank sprocket) bodies, in engine coordinates."""
    def seg(z0, z1, r, c0=0.5, c1=0.5):
        return revolve_z([(0, z0), (r - c0, z0), (r, z0 + c0), (r, z1 - c1), (r - c1, z1), (0, z1)])

    socket = revolve_z([(0, -128.0), (6.4, -128.0), (5.3, -126.8), (5.3, -118.0), (0, -118.0)])
    j1 = norm(seg(-127.0, -109.0, 17.8, 0.8, 0.4) - socket - ringz(0, 0, 19, 16.9, -119.4, -116.6))
    body = seg(-109.0, -104.7, 16.0) + seg(-104.9, 104.9, 13.5, 0, 0) + seg(104.7, 109.0, 16.0)
    body += seg(-5.0, 5.0, 15.2, 1.0, 1.0)
    j2 = norm(seg(109.0, 127.0, 17.8, 0.4, 0.4) - ringz(0, 0, 19, 16.9, 116.6, 119.4))
    nose = seg(127.0, 131.2, 21.5, 0.8, 0.8) + seg(131.0, 160.2, 15.5, 0, 0) + seg(160.0, 217.0, 18.0, 0, 0)
    zl, zg = IS_Z["L"], L.CRANK_GEAR_Z
    nose += ringz(0, 0, 23.0, 17.9, zl + 8.98, zg - 9.58)          # spacer to the gear
    nose += ringz(0, 0, 23.0, 17.9, zg + 9.58, IS_Z["R"] - 9.02)   # spacer to the right sprocket
    nose += ringz(0, 0, 21.5, 17.9, 159.6, zl - 8.98)
    nose += seg(216.8, 240.0, 18.0, 0, 1.2)
    nose -= box(-2.45, 2.45, 14.6, 19.0, IS_Z["R"] - 8.5, IS_Z["R"] + 8.5)     # key seat
    nose -= ringz(0, 0, 20, 16.6, 234.5, 236.1)                    # circlip groove
    nose -= revolve_z([(0, 226.0), (6.0, 229.0), (6.0, 239.0), (7.2, 240.2), (0, 240.2)])
    loc = at(IS[0], IS[1], 0)
    chain = chain_of("L")
    spr = make_is_sprocket(chain.phase["is"], keyed=False)
    gear = make_is_gear()
    return [
        Body(bd.Compound([coarse(norm(body), 0.18, 0.55).moved(loc), coarse(norm(nose), 0.18, 0.55).moved(loc)]),
             "steel_forged"),
        Body(bd.Compound([coarse(j1, 0.15, 0.46).moved(loc), coarse(j2, 0.15, 0.46).moved(loc)]), "steel_polished"),
        Body(bd.Compound([spr.moved(at(IS[0], IS[1], zl)), gear.moved(at(IS[0], IS[1], zg))]), "steel_valve"),
    ]


def make_is_shell(side):
    """Half bearing shell, split on x = 0, centred on z = 0."""
    sx = -1 if side == "L" else 1
    shell = ringz(0, 0, 19.98, 17.86, -9.0, 9.0)
    shell -= ringz(0, 0, 22, 19.3, -1.6, 1.6)
    shell = shell & box(*sorted((sx * 0.08, sx * 25)), -25, 25, -10, 10)
    shell -= cylx(0, 0, 2.4, *sorted((sx * 14, sx * 24)))
    return premesh(norm(shell), 0.2)


# =============================================================================
# oil pump: two gear stages (pressure + scavenge) driven off the shaft end
# =============================================================================
PUMP_T, PUMP_M = 11, 2.0
PUMP_C = PUMP_M * PUMP_T                           # centre distance
PUMP_ANG = -20.0
PUMP_IDLER = polar(PUMP_C, PUMP_ANG, *IS)
PUMP_BOLTS = [(-14.5, -109.2), (-2.0, -117.2), (23.8, -124.5), (36.8, -113.7)]
STAGE = {"scavenge": (-159.5, -147.0), "pressure": (-143.0, -132.5)}


def pump_outline(grow=0.0, r=16.0):
    return capsule(IS, r + grow, PUMP_IDLER, r + grow, 0, 1)


def pump_slab(z0, z1):
    body = capsule(IS, 16.0, PUMP_IDLER, 16.0, z0, z1)
    for x, y in PUMP_BOLTS:
        near = IS if x < 9 else PUMP_IDLER
        body += capsule(((x + near[0]) / 2, (y + near[1]) / 2), 6.0, (x, y), 5.6, z0, z1)
    return body


def gear_pockets(z0, z1):
    return cylz(*IS, 13.3, z0, z1) + cylz(*PUMP_IDLER, 13.3, z0, z1)


def make_pump_gear(z0, z1, centre, first_tooth):
    wire = involute_outline(PUMP_T, PUMP_M, math.radians(25), 13.0, 8.9, 0.22, first_tooth, 0.0, 4)
    gear = prism(bd.Face(wire), z0 + 0.06, z1 - 0.06)
    return premesh(norm(gear - cylz(0, 0, 6.02 if centre != IS else 6.52, z0 - 1, z1 + 1)), 0.3).moved(
        at(centre[0], centre[1], 0))


def make_oil_pump():
    sc, pr = STAGE["scavenge"], STAGE["pressure"]
    # centre body: both gear chambers with the dividing web between them
    body = pump_slab(sc[0], pr[1])
    body -= gear_pockets(*sc)
    body -= gear_pockets(*pr)
    # scavenge pick-up neck (down to the sump) and pressure outlet
    zs = -153.0
    neck = cyl((8.0, -108.0, zs), (8.0, -134.0, zs), 6.3) + cyl((8.0, -133.0, zs), (8.0, -139.0, zs), 8.4)
    neck += cyl((8.0, -129.0, zs), (8.0, -126.5, zs), 7.6)
    body += neck - gear_pockets(*sc)
    body -= cyl((8.0, -104.0, zs), (8.0, -141.0, zs), 4.6)
    zp = -139.0
    outlet = cyl((-12.0, -102.0, zp), (-27.0, -102.0, zp), 7.2) + cyl((-27.0, -102.0, zp), (-33.0, -102.0, zp), 9.0)
    body += outlet - gear_pockets(*pr)
    body -= cyl((-8.0, -102.0, zp), (-40.0, -102.0, zp), 4.8)
    # two mounting ears
    ears = [((-8.0, -106.0), (-26.0, -122.0)), ((26.0, -108.0), (46.0, -104.0))]
    for a, b in ears:
        lug = capsule(a, 8.0, b, 6.6, -150.0, -144.0)
        lug -= gear_pockets(-160, -130) & box(-60, 60, -140, -60, -150, -144)
        body += lug
        body -= cylz(*b, 3.2, -160, -130)
    for x, y in PUMP_BOLTS:
        body -= cylz(x, y, 3.05, -170, -120)
    body -= cylz(*IS, 6.55, -170, -120)
    body -= cylz(*PUMP_IDLER, 6.05, -170, -120)
    body -= pump_slab(pr[1], -127.0) + pump_slab(-166.0, sc[0])         # the covers' faces
    return [Body(coarse(norm(body), 0.18, 0.56), "al_cast")]


def make_pump_cover(front):
    z0, z1 = (-132.45, -128.0) if front else (-164.0, -159.55)
    cover = pump_slab(z0, z1)
    boss_z = (z1 - 0.1, z1 + 0.9) if front else (z0 - 1.6, z0 + 0.1)
    for c in (IS, PUMP_IDLER):
        cover += cylz(*c, 9.5, *boss_z)
    for x, y in PUMP_BOLTS:
        cover -= cylz(x, y, 3.05, -175, -120)
    if front:
        cover -= cylz(*IS, 6.58, -140, -120)
        cover -= cylz(*PUMP_IDLER, 6.05, -140, -130.9)
    else:
        cover -= cylz(*IS, 6.58, -163.1, -150)
        cover -= cylz(*PUMP_IDLER, 6.05, -163.1, -150)
    return [Body(coarse(norm(cover), 0.18, 0.56), "al_cast")]


def make_pump_drive_gear():
    shaft = revolve_z([(0, -163.0), (6.0, -163.0), (6.5, -162.5), (6.5, -128.2), (6.0, -127.4), (0, -127.4)])
    shaft = shaft.moved(at(IS[0], IS[1], 0))
    shaft -= cylz(*IS, 5.3, -134.0, -120)
    out = [Body(premesh(norm(shaft), 0.25), "steel_polished")]
    # a tooth points at the idler; the idler shows a gap back at it
    for z0, z1 in STAGE.values():
        out.append(Body(make_pump_gear(z0, z1, IS, PUMP_ANG), "steel_forged"))
    return out


def make_pump_idler_gear():
    cx, cy = PUMP_IDLER
    shaft = revolve_z([(0, -163.0), (5.5, -163.0), (6.0, -162.5), (6.0, -131.5), (5.5, -131.0), (0, -131.0)])
    out = [Body(premesh(shaft, 0.25).moved(at(cx, cy, 0)), "steel_polished")]
    for z0, z1 in STAGE.values():
        out.append(Body(make_pump_gear(z0, z1, PUMP_IDLER, PUMP_ANG + 180 + 180.0 / PUMP_T), "steel_forged"))
    return out


def make_pump_coupling():
    pin = cylz(0, 0, 5.2, -133.8, -118.4)
    for k in range(10):
        x, y = polar(5.6, 36 * k)
        pin -= cylz(x, y, 0.95, -135, -118)
    pin += cylz(0, 0, 4.3, -133.8, -118.4)
    return premesh(norm(pin), 0.35).moved(at(IS[0], IS[1], 0))


# =============================================================================
# assembly
# =============================================================================
def build():
    out = []

    # ---- intermediate shaft ----------------------------------------------------
    out.append(placed("intermediate-shaft", make_intermediate_shaft()))
    zr = IS_Z["R"]
    spr_r = make_is_sprocket(chain_of("R").phase["is"], keyed=True)
    out.append(placed("is-sprocket", (spr_r.moved(at(IS[0], IS[1], zr)), "steel_valve")))
    key = box(-2.4, 2.4, 14.65, 20.3, zr - 8.0, zr + 8.0)
    key = safe_fillet(key, key.edges().filter_by(bd.Axis.Y), 2.3)
    out.append(placed("is-key", (premesh(norm(key), 0.3).moved(at(IS[0], IS[1], 0)), "steel_dark")))
    clip = circlip(16.65, 22.5, 1.5, 55.0)
    out.append(placed("is-circlip", (clip, "steel_dark"), at(IS[0], IS[1], 234.55)))
    shells = {s: Body(make_is_shell(s), "bearing") for s in BANKS}
    for k, z in enumerate((-118.0, 118.0), 1):
        for s in BANKS:
            out.append(placed(f"is-bearing_{k}{s}", shells[s], at(IS[0], IS[1], z)))

    # ---- oil pump ----------------------------------------------------------------
    out.append(placed("oil-pump", make_oil_pump()))
    out.append(placed("pump-cover_front", make_pump_cover(True)))
    out.append(placed("pump-cover_rear", make_pump_cover(False)))
    out.append(placed("pump-gear_drive", make_pump_drive_gear()))
    out.append(placed("pump-gear_idler", make_pump_idler_gear()))
    out.append(placed("oil-pump-drive", (make_pump_coupling(), "steel_dark")))
    pbolt = [Body(s, "steel_zinc") for s in hex_bolt(8.0, 3.2, 3.0, 35.0, 5.2, 0.8)]
    for i, (x, y) in enumerate(PUMP_BOLTS, 1):
        out.append(placed(f"pump-bolt_{i}", pbolt, bd.Location((x, y, -163.98), (180, 0, 0))))
    pnut = [Body(s, "steel_zinc") for s in nut(10.0, 5.0, 3.05, 6.2, 1.0)]
    for i, (x, y) in enumerate(((-26.0, -122.0), (46.0, -104.0)), 1):
        studs = Body(stud(3.0, -7.0, 7.0), "steel_dark")
        out.append(placed(f"pump-nut_{i}", pnut + [studs], at(x, y, -143.98)))

    # ---- shared shapes for both chain drives ------------------------------------
    links = chain_links()
    write_chain_json()
    # templates sit at the origin, inside other parts: leave them out of clash runs
    if "--check" not in sys.argv:
        out += make_link_templates(links)
    cam_sprocket = make_cam_sprocket()
    hw = cam_hardware_shapes()
    idler = make_idler_sprocket()
    tbolt = [Body(s, "steel_zinc") for s in hex_bolt(8.6, 3.4, 2.55, 9.0, 5.2, 0.8)]
    case_nut = [Body(s, "steel_zinc") for s in nut(11.0, 6.0, 4.03, 6.4, 1.2)]
    joint_bolt = [Body(s, "steel_zinc") for s in hex_bolt(12.0, 4.2, 3.95, 12.2, 6.9, 1.0)]
    cover_nut = [Body(s, "steel_zinc") for s in nut(10.0, 4.8, 3.0, 6.3, 1.1)]
    tens_nut = [Body(s, "steel_zinc") for s in nut(12.0, 5.4, 4.03, 6.4, 1.2)]
    ramp_bolt = [Body(s, "steel_dark") for s in hex_bolt(9.0, 3.4, 2.95, 5.2, 5.6, 0.8)]

    for b in BANKS:
        zc, sx = ZC[b], SX[b]
        cx, cy = CAM[b]
        chain = chain_of(b)
        out.append(placed(f"chain_{b}", make_chain(b, links)))

        # cam sprocket stack
        phase = chain.phase["cam"]
        hub = at(cx, cy, zc)
        out.append(placed(f"cam-sprocket_{b}", (cam_sprocket, "steel_valve"), at(cx, cy, zc, phase)))
        pa = pin_angle(phase)
        out.append(placed(f"sprocket-flange_{b}", (make_sprocket_flange(hw["slot"], pa), "steel_forged"), hub))
        out.append(placed(f"sprocket-key_{b}", (premesh(norm(hw["key"]), 0.25), "steel_dark"), hub))
        out.append(placed(f"sprocket-pin_{b}", (hw["pin"], "steel_polished"), at(*polar(CAM_HOLE_R, pa, cx, cy), zc)))
        out.append(placed(f"lock-washer_{b}", (hw["washer"], "steel_dark"), hub))
        out.append(placed(f"cam-nut_{b}", (hw["nut"], "steel_zinc"), hub))
        out.append(placed(f"thrust-shim_{b}", (hw["shim"], "steel_polished"), hub))
        out.append(placed(f"thrust-flange_{b}", make_thrust_flange(b), hub))
        out.append(placed(f"thrust-gasket_{b}", (make_thrust_gasket(b), "gasket"), hub))
        for i, (x, y) in enumerate(thrust_bolts(b), 1):
            out.append(placed(f"thrust-bolt_{b}{i}", tbolt, at(cx + x, cy + y, zc + THRUST_SEAT + 0.02)))

        # idler, tensioner, ramps
        out.append(placed(f"idler-arm_{b}", make_idler_arm(b)))
        ix, iy = IDLER[b]
        iph = chain.phase["idler"]
        out.append(placed(f"idler-sprocket_{b}", idler, at(ix, iy, zc, iph)))
        out.append(placed(f"arm-clip_{b}", (make_pivot_clip(b), "steel_dark")))
        tloc = at(PAD[b][0], TENS_BASE[b], zc + TENS_DZ)
        out.append(placed(f"tensioner_{b}", make_tensioner(b), tloc))
        for i, (dx, h) in enumerate(TENS_EARS[b], 1):
            out.append(placed(f"tensioner-nut_{b}{i}", tens_nut,
                              at(PAD[b][0] + dx, TENS_BASE[b] + h, zc + TENS_DZ - 8.18)))
        n = 0
        for k in range(2):
            out.append(placed(f"chain-ramp_{b}{k + 1}", (make_ramp(b, k), "plastic_black")))
            f = ramp_frame(b, k)
            for s in RAMP_LUG:
                n += 1
                out.append(placed(f"ramp-bolt_{b}{n}", ramp_bolt, at(*ramp_xy(f, s, 16.5), zc - 11.53)))

        # housing, cover, gaskets, nuts
        out.append(placed(f"chain-housing_{b}", make_housing(b)))
        out.append(placed(f"chaincase-gasket_{b}", (make_case_gasket(b), "gasket")))
        turn = bd.Location((0, 0, 0), (0, 90 * sx, 0))          # nut axis outwards
        for i, (y, dz) in enumerate(CASE_STUDS, 1):
            out.append(placed(f"chaincase-nut_{b}{i}", case_nut, bd.Location((sx * 90.22, y, zc + dz)) * turn))
        for i, (x, y) in enumerate(cam_bolts(b), 1):
            out.append(placed(f"chaincase-bolt_{b}{i}", joint_bolt, at(x, y, zc + Z_FLOOR + 0.02)))
        out.append(placed(f"chaincover-gasket_{b}", (make_cover_gasket(b), "gasket")))
        out.append(placed(f"chain-cover_{b}", make_cover(b)))
        for i, (x, y) in enumerate(cover_studs(b), 1):
            out.append(placed(f"chaincover-nut_{b}{i}", cover_nut, at(x, y, zc + Z_FLANGE + 0.02)))
    return out
