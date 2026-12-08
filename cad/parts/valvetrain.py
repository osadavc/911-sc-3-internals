"""Valve gear, camshaft, cam housing and valve covers of the one-cylinder study.

Everything is authored in the rest pose (phi = 0). Turned parts of a valve are
modelled in a local frame (axis = +X from the valve face) and placed along the
valve axis; repeated hardware is instanced.

Cam lobes are the CONJUGATE of the follower motion: the envelope of the 8 mm
rocker shoe as the app moves it (spec.valve_lift / spec.rocker_arms), so the
shoe stays in contact at every crank angle. The radial law spec.cam_radius is a
knife-edge approximation that differs from it by up to 1.5 mm.
"""

import math

import build123d as bd
import numpy as np
from OCP.BRepMesh import BRepMesh_IncrementalMesh

import spec as S
from export import LINEAR_TOL
from lib import Body, add, box, cyl, hex_prism, placed, safe_chamfer, safe_fillet

CX, CY = S.CAM_X, S.CAM_Y
RHO = S.ROCKER_PAD_R
ORIGIN = (0.0, 0.0, 0.0)


# =============================================================================
# generic helpers
# =============================================================================
def V(x, y, z=0.0):
    return bd.Vector(x, y, z)


def valve_angle(side):
    d = S.SIDES[side]["dir"]
    return math.degrees(math.atan2(d[1], d[0]))


def valve_loc(side, s=0.0, roll=0.0):
    """Local +X -> valve axis (face towards tip), origin at distance s."""
    v = S.SIDES[side]
    p = add(v["face"], v["dir"], s)
    return bd.Location(p, (0, 0, valve_angle(side))) * bd.Location(ORIGIN, (roll, 0, 0))


def turned(start, segments):
    """Solid of revolution about local +X from an (s, r) profile.

    segments: ("L", p) line, ("A", mid, end) arc,
              ("S", [p1, .., end], tangent0, tangent1) spline.
    The profile is closed back to `start`.
    """
    def P(p):
        return V(p[0], p[1], 0)

    edges, cur = [], start
    for seg in segments:
        if seg[0] == "L":
            edges.append(bd.Edge.make_line(P(cur), P(seg[1])))
            cur = seg[1]
        elif seg[0] == "A":
            edges.append(bd.Edge.make_three_point_arc(P(cur), P(seg[1]), P(seg[2])))
            cur = seg[2]
        else:
            pts = [P(cur)] + [P(p) for p in seg[1]]
            edges.append(bd.Edge.make_spline(pts, tangents=[P(seg[2]).normalized(), P(seg[3]).normalized()]))
            cur = seg[1][-1]
    if math.dist(cur, start) > 1e-6:
        edges.append(bd.Edge.make_line(P(cur), P(start)))
    face = bd.Face(bd.Wire(edges))
    return bd.Solid.revolve(face, 360.0, bd.Axis(ORIGIN, (1, 0, 0)))


def poly(pts):
    """("L", p) segments for a list of points (the first is the start)."""
    return pts[0], [("L", p) for p in pts[1:]]


def one(shape):
    """Largest solid of a boolean result (drops numerical slivers)."""
    solids = shape.solids()
    return max(solids, key=lambda s: s.volume)


def bodies_of(shape, material, min_volume=0.5):
    return [Body(s, material) for s in shape.solids() if s.volume > min_volume]


def cylz(x, y, r, z0, z1):
    return cyl((x, y, z0), (x, y, z1), r)


def cylx(y, z, r, x0, x1):
    return cyl((x0, y, z), (x1, y, z), r)


def cyly(x, z, r, y0, y1):
    return cyl((x, y0, z), (x, y1, z), r)


def rbox(x0, x1, y0, y1, z0, z1, r, axis):
    """Box with the four edges parallel to `axis` rounded."""
    b = box(x0, x1, y0, y1, z0, z1)
    if r <= 0:
        return b
    ax = {"x": bd.Axis.X, "y": bd.Axis.Y, "z": bd.Axis.Z}[axis]
    return safe_fillet(b, b.edges().filter_by(ax), r)


def bar_xy(p0, p1, w, z0, z1):
    """Straight rib of width w from p0 to p1 (xy), extruded along z."""
    a, b = V(p0[0], p0[1]), V(p1[0], p1[1])
    t = (b - a).normalized()
    n = V(-t.Y, t.X) * (w / 2)
    pts = [a + n, b + n, b - n, a - n]
    wire = bd.Wire.make_polygon([V(p.X, p.Y, z0) for p in pts], close=True)
    return bd.Solid.extrude(bd.Face(wire), V(0, 0, z1 - z0))


# =============================================================================
# valve, spring seat, retainer, keepers
# =============================================================================
def make_valve(side):
    R = S.SIDES[side]["head_r"]
    rs = S.VALVE_STEM_R - 0.03
    g0, g1 = S.KEEPER_GROOVE_S
    gr = S.KEEPER_GROOVE_R
    r0 = R - 3.5
    back = [(s, rs + (r0 - rs) * k) for s, k in ((6.5, 0.735), (9.0, 0.475), (12.4, 0.250), (16.8, 0.083), (22.0, 0.0))]
    L = S.VALVE_LEN
    segs = [
        # faint dimple on the combustion face
        ("S", [(0.62, R * 0.20), (0.16, R * 0.40), (0.0, R * 0.52)], (0, 1), (0, 1)),
        ("L", (0.0, R - 0.45)),
        ("L", (0.4, R)),
        ("L", (1.2, R)),                       # margin
        ("L", (4.7, r0)),                      # 45 degree seat face
        ("S", back, (0.42, -1.0), (1.0, 0.0)),  # tulip into the stem
        ("L", (g0 - 0.05, rs)),
        ("L", (g0 + 0.07, gr + 0.18)), ("L", (g0 + 0.32, gr)),
        ("L", (g1 - 0.32, gr)), ("L", (g1 - 0.07, gr + 0.18)), ("L", (g1 + 0.05, rs)),
        ("L", (L - 0.7, rs)),
        ("L", (L, rs - 0.62)),
        ("L", (L, 0.0)),
    ]
    solid = turned((0.7, 0.0), segs)
    hot = "steel_valve" if side == "in" else "steel_valve_hot"
    cut1, cut2 = 18.0, L - 2.2
    head = one(solid & box(-2, cut1, -40, 40, -40, 40))
    stem = one(solid & box(cut1, cut2, -40, 40, -40, 40))
    tip = one(solid & box(cut2, L + 2, -40, 40, -40, 40))
    return [Body(head, hot), Body(stem, "steel_polished"), Body(tip, "steel_forged")]


def make_spring_seat():
    s0, s1 = S.SPRING_SEAT_S[0] + 0.03, S.SPRING_SEAT_S[1] - 0.02
    # above s = 62 the seat stays inside r 17.2: the head closes in around it there
    start, segs = poly([
        (s0, 7.3), (s0, 17.5), (s0 + 0.45, S.SPRING_SEAT_R), (s1 - 0.4, S.SPRING_SEAT_R),
        (s1, 17.55), (s1, 17.2), (s1 + 0.7, 17.15), (s1 + 0.95, 16.9), (s1 + 0.7, 16.62), (s1, 16.58),
        (s1, 12.18), (s1 + 0.55, 11.98), (s1 + 0.7, 11.7), (s1 + 0.55, 11.42), (s1, 11.24),
        (s1, 8.02), (s1 + 0.9, 7.9), (s1 + 1.2, 7.55), (s1 + 1.2, 7.25), (s1 + 0.85, 6.92),
        (s0 + 0.4, 6.92),
    ])
    return turned(start, segs)


def _keeper_cone(s):
    return 5.85 + (s - 99.5) * (1.72 / 6.3)


def make_retainer():
    rb = lambda s: _keeper_cone(s) + 0.04
    f = S.SPRING_S[1] + 0.02          # seat face for both springs
    top = S.RETAINER_S[1]
    segs = [
        ("L", (98.2, 7.55)), ("L", (98.6, 7.95)), ("L", (f, 7.95)),          # inner spring pilot
        ("L", (f, 11.2)), ("L", (98.95, 11.38)), ("L", (98.85, 11.7)), ("L", (98.95, 12.02)),
        ("L", (f, 12.2)),
        ("L", (f, S.RETAINER_R - 0.4)), ("L", (f + 0.38, S.RETAINER_R)),
        ("L", (101.5, S.RETAINER_R)), ("L", (101.82, 16.84)), ("L", (101.95, 16.5)),
        ("S", [(102.7, 13.9), (104.0, 12.0)], (0.2, -1.0), (1.0, -0.7)),
        ("L", (top - 0.25, 11.55)), ("L", (top - 0.07, 11.38)), ("L", (top, 11.15)),
        ("L", (top, 10.1)), ("L", (top - 0.35, 9.9)), ("L", (top - 0.35, 9.2)), ("L", (top, 9.0)),
        ("L", (top, rb(top) + 0.35)), ("L", (top - 0.35, rb(top - 0.35))),
        ("L", (98.2, rb(98.2))),
    ]
    return turned((98.2, rb(98.2)), segs)


def make_keeper():
    g0, g1 = S.KEEPER_GROOVE_S
    bore, rib = S.VALVE_STEM_R + 0.03, S.KEEPER_GROOVE_R + 0.04
    k = _keeper_cone
    start, segs = poly([
        (99.5, bore), (g0, bore), (g0 + 0.34, rib), (g1 - 0.34, rib), (g1, bore),
        (105.8, bore), (105.8, k(105.8) - 0.35), (105.45, k(105.45)),
        (99.8, k(99.8)), (99.5, k(99.8) - 0.3),
    ])
    full = turned(start, segs)
    half = one(full & box(90, 115, -12, 12, 0.18, 12))
    return half


# =============================================================================
# rockers, adjusters, locknuts, shafts
# =============================================================================
ADJ_BOSS = (111.2, 120.4)     # s along the valve axis
ADJ_R = 3.98

_ISECTION = [
    (1.00, 0.00), (0.76, 0.98), (0.37, 0.66), (0.00, 0.58), (-0.37, 0.66), (-0.76, 0.98),
    (-1.00, 0.00), (-0.76, -0.98), (-0.37, -0.66), (0.00, -0.58), (0.37, -0.66), (0.76, -0.98),
]


def _bezier(p, t):
    a, b, c, d = (np.array(q, float) for q in p)
    u = 1 - t
    pos = u**3 * a + 3 * u * u * t * b + 3 * u * t * t * c + t**3 * d
    tan = 3 * u * u * (b - a) + 6 * u * t * (c - b) + 3 * t * t * (d - c)
    return pos, tan / np.linalg.norm(tan)


def forged_arm(ctrl, stations, z):
    """I-section arm lofted along a cubic Bezier in XY.

    stations: (t, in-plane height, width along Z).
    """
    wires = []
    for t, h, w in stations:
        p, tg = _bezier(ctrl, t)
        n = (-tg[1], tg[0])
        pts = [V(p[0] + n[0] * a * h / 2, p[1] + n[1] * a * h / 2, z + b * w / 2) for a, b in _ISECTION]
        wires.append(bd.Wire([bd.Edge.make_spline(pts, periodic=True)]))
    return bd.Solid.make_loft(wires, False)


def pad_center(side):
    a = math.radians(S.SIDES[side]["contact_deg"])
    fx, fy = S.follower_point(side)
    return (fx + RHO * math.cos(a), fy + RHO * math.sin(a))


def make_rocker(side):
    v = S.SIDES[side]
    px, py = v["pivot"]
    z = v["lobe_z"]
    d = v["dir"]
    sig = 1 if side == "in" else -1
    e = (sig * d[1], -sig * d[0])                    # from valve axis towards pivot
    face = v["face"]

    def vp(s, off=0.0):                              # (s, offset) -> xy
        return (face[0] + s * d[0] + off * e[0], face[1] + s * d[1] + off * e[1])

    # --- boss ---------------------------------------------------------------
    br = S.ROCKER_BOSS_R - 0.1
    hw = 8.4
    boss_prof = turned((-hw, 0.0), [
        ("L", (-hw, br - 1.7)), ("L", (-hw + 0.45, br - 0.55)), ("L", (-hw + 1.5, br)),
        ("L", (hw - 1.5, br)), ("L", (hw - 0.45, br - 0.55)), ("L", (hw, br - 1.7)),
        ("L", (hw, 0.0)),
    ])
    boss = boss_prof.moved(bd.Location((px, py, z), (0, -90, 0)))

    # --- arm to the adjuster --------------------------------------------------
    pp = (px, py)
    valve_arm = forged_arm(
        [pp, vp(118.5, 29.0), vp(120.0, 15.0), vp(115.9, 2.5)],
        [(0.04, 19.0, 15.0), (0.28, 13.6, 11.6), (0.55, 10.4, 9.8), (0.80, 9.4, 10.8), (1.0, 8.4, 12.0)],
        z,
    )
    # locknut spot face (taken off the arm before it meets the boss)
    valve_arm = one(valve_arm - cyl(add(face, d, ADJ_BOSS[1] - 0.2), add(face, d, ADJ_BOSS[1] + 9), 7.05))
    # --- arm to the follower shoe --------------------------------------------
    pc = pad_center(side)
    a = math.radians(v["contact_deg"])
    nb = (math.cos(a), math.sin(a))                  # away from the cam
    end = (pc[0] + nb[0] * 3.4, pc[1] + nb[1] * 3.4)
    cam_arm = forged_arm(
        [pp, (px + 2.8, py - sig * 11.0), (end[0] + 4.0, end[1] + sig * 8.0), end],
        [(0.04, 19.0, 15.0), (0.34, 12.0, 11.0), (0.68, 9.4, 10.4), (1.0, 7.4, 11.2)],
        z,
    )

    # --- adjuster boss -------------------------------------------------------
    s0, s1 = ADJ_BOSS
    adj_boss = turned((s0, 0.0), [
        ("L", (s0, 5.9)), ("L", (s0 + 0.4, 6.8)), ("L", (s0 + 1.3, 7.25)),
        ("L", (s1 - 1.0, 7.25)), ("L", (s1 - 0.3, 6.9)), ("L", (s1, 6.2)),
        ("L", (s1, 0.0)),
    ]).moved(valve_loc(side))

    # --- shoe carrier and shoe ------------------------------------------------
    split = 1.2                                      # shoe/forging parting plane

    def half(sign, r, w):
        c = cylz(pc[0], pc[1], r, z - w, z + w)
        ang = math.degrees(a)
        slab = box(split, 30, -30, 30, -15, 15) if sign > 0 else box(-30, split, -30, 30, -15, 15)
        return one(c & slab.moved(bd.Location((pc[0], pc[1], z), (0, 0, ang))))

    carrier = half(1, RHO - 0.35, 6.3)
    shoe = half(-1, RHO, 6.9)
    shoe = safe_chamfer(shoe, shoe.edges(), 0.4)

    # the flared first loft sections give the forged blend into the boss
    cam_end = one(cam_arm + carrier)
    body = boss
    for part in (valve_arm, cam_end, adj_boss):
        body = one(body + part)
    body = body.clean()

    body -= cylz(px, py, 10.6, z - 20, z + 20)                       # bush bore
    body -= cyl(add(face, d, 101.0), add(face, d, s0), 8.6)          # clear the retainer
    body -= cyl(add(face, d, s0 - 2), add(face, d, s1 + 8), ADJ_R + 0.05)
    body -= cylz(pc[0], pc[1], RHO - 0.001, z - 6.9, z + 6.9) & box(-30, split, -30, 30, -15, 15).moved(
        bd.Location((pc[0], pc[1], z), (0, 0, math.degrees(a))))
    # oil squirt hole from the bush up through the boss
    oil_dir = (-1.0, 0.0, 0.0)
    body -= cyl((px - 8, py, z), add((px, py, z), oil_dir, 20), 1.1)
    body = one(body)
    if not body.is_valid or body.volume < 8000:      # a lost arm drops below this
        print(f"  !! rocker_{side}: forging boolean failed (volume {body.volume:.0f})")

    bush = turned((-8.5, S.ROCKER_SHAFT_R + 0.03), [
        ("L", (-8.5, 10.25)), ("L", (-8.2, 10.58)), ("L", (8.2, 10.58)), ("L", (8.5, 10.25)),
        ("L", (8.5, S.ROCKER_SHAFT_R + 0.28)), ("L", (8.25, S.ROCKER_SHAFT_R + 0.03)),
        ("L", (-8.25, S.ROCKER_SHAFT_R + 0.03)), ("L", (-8.5, S.ROCKER_SHAFT_R + 0.28)),
    ]).moved(bd.Location((px, py, z), (0, -90, 0)))
    bush = one(bush - cyl((px, py, z), (px - 20, py, z), 1.1))

    return [Body(body, "steel_forged"), Body(shoe, "steel_polished"), Body(bush, "bronze")]


def make_adjuster():
    L = S.VALVE_LEN + 0.03
    rt = 5.0                                          # domed tip radius
    r_edge = 3.1
    s_edge = L + rt - math.sqrt(rt * rt - r_edge * r_edge)
    s_mid = L + rt - math.sqrt(rt * rt - (r_edge * 0.6) ** 2)
    top = 129.0
    segs = [
        ("A", (s_mid, r_edge * 0.6), (s_edge, r_edge)),
        ("L", (110.0, 3.1)), ("L", (110.5, ADJ_R)),
        ("L", (125.35, ADJ_R)),
    ]
    s = 125.35
    while s + 0.8 < top - 0.5:                        # visible thread above the nut
        segs += [("L", (s + 0.4, ADJ_R - 0.48)), ("L", (s + 0.8, ADJ_R))]
        s += 0.8
    segs += [("L", (top - 0.5, ADJ_R)), ("L", (top, ADJ_R - 0.55)), ("L", (top, 0.0))]
    solid = turned((L, 0.0), segs)
    solid -= box(top - 2.2, top + 1, -6, 6, -0.7, 0.7)          # screwdriver slot
    tip = one(solid & box(100, 110.0, -8, 8, -8, 8))
    shank = one(solid & box(110.0, 140, -8, 8, -8, 8))
    return tip, shank


def make_locknut():
    s0, h = ADJ_BOSS[1] + 0.05, 4.8
    af = 11.4
    a = hex_prism((s0, 0, 0), (s0 + h, 0, 0), af)
    b = a.rotate(bd.Axis.X, 30)
    star = one(a + b)
    env = turned((s0, 0.0), [
        ("L", (s0, 6.05)), ("L", (s0 + 0.55, 6.5)), ("L", (s0 + h - 0.7, 6.5)),
        ("L", (s0 + h, 5.7)), ("L", (s0 + h, 0.0)),
    ])
    nut = one(star & env)
    nut -= turned((s0 - 1, 0.0), [
        ("L", (s0 - 1, ADJ_R + 0.04)), ("L", (s0 + h - 0.35, ADJ_R + 0.04)),
        ("L", (s0 + h + 0.1, ADJ_R + 0.5)), ("L", (s0 + h + 1, ADJ_R + 0.5)), ("L", (s0 + h + 1, 0.0)),
    ])
    return one(nut)


def make_rocker_shaft():
    """Hollow shaft with expander screws; axis along local +X, centred."""
    R = S.ROCKER_SHAFT_R - 0.01
    h = S.ROCKER_SHAFT_Z[1] - 0.1
    segs = [
        ("L", (-h, R - 0.8)), ("L", (-h + 0.8, R)),
        ("L", (-h + 12.0, R)), ("L", (-h + 12.3, R - 0.45)), ("L", (-h + 13.7, R - 0.45)), ("L", (-h + 14.0, R)),
        ("L", (h - 14.0, R)), ("L", (h - 13.7, R - 0.45)), ("L", (h - 12.3, R - 0.45)), ("L", (h - 12.0, R)),
        ("L", (h - 0.8, R)), ("L", (h, R - 0.8)),
        ("L", (h, 6.4)), ("L", (h - 1.2, 5.2)), ("L", (h - 12.0, 5.2)), ("L", (h - 12.0, 3.6)),
        ("L", (-h + 12.0, 3.6)), ("L", (-h + 12.0, 5.2)), ("L", (-h + 1.2, 5.2)), ("L", (-h, 6.4)),
    ]
    shaft = turned((-h, 6.4), segs)
    for x in (-9.0, 9.0):
        shaft -= cyl((x, -12, 0), (x, 12, 0), 1.5)
    shaft = one(shaft)

    screws = []
    for sg in (-1, 1):
        head = turned((h - 6.5, 0.0), [
            ("L", (h - 6.5, 2.9)), ("L", (h - 4.2, 2.9)), ("L", (h - 3.4, 5.1)),
            ("L", (h - 1.7, 5.1)), ("L", (h - 1.2, 4.6)), ("L", (h - 1.2, 0.0)),
        ])
        head -= hex_prism((h - 4.6, 0, 0), (h, 0, 0), 5.0)
        head = one(head)
        if sg < 0:
            head = head.mirror(bd.Plane.YZ)
        screws.append(head)
    return shaft, screws


# =============================================================================
# camshaft
# =============================================================================
def cam_profile(side, step=1.0):
    """(alpha_deg, r): envelope of the follower shoe seen from the camshaft."""
    v = S.SIDES[side]
    arm = S.rocker_arms(side)[0]
    sig = 1 if side == "in" else -1
    px, py = v["pivot"]
    ux, uy = (c - p for c, p in zip(pad_center(side), v["pivot"]))
    phi = np.arange(0.0, 720.0, 0.05)
    p = (phi - v["open"]) % 720.0
    dur = v["close"] - v["open"]
    lift = np.where(p < dur, v["lift"] * np.sin(np.pi * p / dur) ** 2, 0.0)
    th = sig * lift / arm
    qx = px + np.cos(th) * ux - np.sin(th) * uy - CX
    qy = py + np.sin(th) * ux + np.cos(th) * uy - CY
    c, s = np.cos(np.radians(-phi / 2)), np.sin(np.radians(-phi / 2))
    qx, qy = c * qx - s * qy, s * qx + c * qy
    alphas = np.arange(0.0, 360.0, step)
    radii = np.empty_like(alphas)
    for i, al in enumerate(np.radians(alphas)):
        dot = qx * math.cos(al) + qy * math.sin(al)
        cross = qx * math.sin(al) - qy * math.cos(al)
        m = (np.abs(cross) < RHO) & (dot > 0)
        radii[i] = np.min(dot[m] - np.sqrt(RHO * RHO - cross[m] ** 2))
    return alphas, radii


def _lobe_face(alphas, radii, z, step=3.0):
    """Exact base-circle arc, closed by a tangent spline over the lifting arc."""
    base = radii.min()
    lifting = radii > base + 0.03
    n = len(alphas)
    first = next(i for i in range(n) if lifting[i] and not lifting[i - 1])
    count = next(k for k in range(n) if not lifting[(first + k) % n])
    a0 = alphas[first] - 3.0
    a1 = a0 + (count * (360.0 / n)) + 5.0

    def r_at(a):
        return float(np.interp(a % 360.0, alphas, radii, period=360.0))

    def pt(a, r):
        return V(CX + r * math.cos(math.radians(a)), CY + r * math.sin(math.radians(a)), z)

    def tangent(a):
        return V(-math.sin(math.radians(a)), math.cos(math.radians(a)), 0)

    angs = np.linspace(a0, a1, int(round((a1 - a0) / step)) + 1)
    pts = [pt(a, r_at(a)) for a in angs]
    pts[0], pts[-1] = pt(a0, base), pt(a1, base)
    spline = bd.Edge.make_spline(pts, tangents=[tangent(a0), tangent(a1)])
    arc = bd.Edge.make_three_point_arc(pt(a1, base), pt((a1 + a0 + 360.0) / 2, base), pt(a0, base))
    return bd.Face(bd.Wire([spline, arc]))


def _cam_turned(start, segs):
    """Revolved about the cam axis; profile s = engine z."""
    return turned(start, segs).moved(bd.Location((CX, CY, 0), (0, -90, 0)))


def make_camshaft(profiles):
    core_r = S.CAM_CORE_R
    jr = S.CAM_JOURNAL_R - 0.03
    j0, j1 = S.CAM_JOURNAL_Z
    hw = S.CAM_LOBE_W / 2 - 0.05
    z0, z1 = S.CAM_Z
    zi, ze = S.SIDES["in"]["lobe_z"], S.SIDES["ex"]["lobe_z"]

    # core shaft with shoulders between the lobes and a thrust collar
    core = _cam_turned((z0, 0.0), [
        ("L", (z0, 12.6)), ("L", (z0 + 0.9, 13.6)), ("L", (-j1, 13.6)), ("L", (-j1, core_r)),
        ("L", (zi - hw - 2.6, core_r)), ("L", (zi - hw - 1.8, 15.4)), ("L", (zi + hw, 15.4)),
        ("L", (zi + hw, 14.9)), ("L", (zi + hw + 0.7, 14.2)), ("L", (ze - hw - 0.7, 14.2)),
        ("L", (ze - hw, 14.9)), ("L", (ze - hw, 15.4)), ("L", (ze + hw + 1.8, 15.4)),
        ("L", (ze + hw + 2.6, core_r)),
        ("L", (28.0, core_r)), ("L", (28.8, 14.4)), ("L", (32.2, 14.4)), ("L", (33.0, core_r)),
        ("L", (j0 - 5.4, core_r)), ("L", (j0 - 4.2, 13.5)), ("L", (j0 - 3.8, 14.6)),
        ("L", (j0 - 3.8, 18.3)), ("L", (j0 - 3.1, 19.2)), ("L", (j0, 19.2)),
        ("L", (j1, 19.2)), ("L", (j1, 14.6)), ("L", (z1 - 0.7, 14.6)), ("L", (z1, 13.9)),
        ("L", (z1, 0.0)),
    ])

    journals = []
    for lo, hi in ((-j1, -j0), (j0, j1)):
        mid = (lo + hi) / 2
        jn = _cam_turned((lo, 13.0), [
            ("L", (lo, jr - 0.9)), ("L", (lo + 0.9, jr)),
            ("L", (mid - 1.7, jr)), ("L", (mid - 0.9, jr - 1.0)), ("L", (mid + 0.9, jr - 1.0)), ("L", (mid + 1.7, jr)),
            ("L", (hi - 0.9, jr)), ("L", (hi, jr - 0.9)), ("L", (hi, 13.0)),
        ])
        journals.append(jn)

    lobes = []
    for side in ("in", "ex"):
        z = S.SIDES[side]["lobe_z"]
        al, r = profiles[side]
        lobe = bd.Solid.extrude(_lobe_face(al, r - 0.02, z - hw), V(0, 0, 2 * hw))
        lobe = safe_chamfer(lobe, lobe.edges(), 0.7)
        lobes.append(lobe)

    # cuts shared by every body: end bores, keyway, dowel and oil holes
    cuts = [
        _cam_turned((z1 - 20.0, 0.0), [
            ("L", (z1 - 20.0, 4.2)), ("L", (z1 - 17.0, 5.2)), ("L", (z1 - 1.3, 5.2)),
            ("L", (z1 + 0.1, 6.8)), ("L", (z1 + 0.1, 0.0)),
        ]),
        _cam_turned((z0 - 0.1, 0.0), [
            ("L", (z0 - 0.1, 6.4)), ("L", (z0 + 2.2, 4.1)), ("L", (z0 + 12.0, 4.1)),
            ("L", (z0 + 14.0, 0.0)),
        ]),
        box(CX - 2.0, CX + 2.0, CY + 9.2, CY + 15.5, z1 - 7.0, z1 + 1.0),      # woodruff key slot
        cylz(CX - 14.4, CY - 9.0, 2.0, j1 - 7.0, j1 + 1.0),                     # dowel holes
        cylz(CX + 14.4, CY - 9.0, 2.0, j1 - 7.0, j1 + 1.0),
    ]
    mid = (j0 + j1) / 2
    for zz in (-mid, mid):
        for ang in (100.0, 280.0):
            a = math.radians(ang)
            cuts.append(cyl((CX, CY, zz), (CX + 26 * math.cos(a), CY + 26 * math.sin(a), zz), 1.4))
    for side in ("in", "ex"):
        al, r = profiles[side]
        a = math.radians(al[np.argmax(r)] + 168.0)               # on the base circle
        z = S.SIDES[side]["lobe_z"]
        cuts.append(cyl((CX, CY, z), (CX + 20 * math.cos(a), CY + 20 * math.sin(a), z), 1.5))

    inner = cylz(CX, CY, 12.99, z0 - 2, z1 + 2)
    bodies = []
    core_cut = core
    for lobe in lobes:
        core_cut -= one(lobe - inner)
    for jn in journals:
        core_cut -= jn
    for c in cuts:
        core_cut -= c
    bodies += bodies_of(core_cut, "steel_forged")
    for part in [one(lobe - inner) for lobe in lobes] + journals:
        for c in cuts:
            part -= c
        bodies += bodies_of(part, "steel_polished")
    return bodies


# =============================================================================
# nuts and washers
# =============================================================================
def make_nut(af, height, hole_r, washer_r, washer_t):
    """Washer + chamfered hex nut, axis local +X, seating face at x = 0."""
    washer = turned((0.0, hole_r + 0.15), [
        ("L", (0.0, washer_r - 0.25)), ("L", (0.25, washer_r)), ("L", (washer_t - 0.35, washer_r)),
        ("L", (washer_t, washer_r - 0.35)), ("L", (washer_t, hole_r + 0.15)),
    ])
    x0, x1 = washer_t + 0.03, washer_t + 0.03 + height
    rc = af / math.sqrt(3)
    hexa = hex_prism((x0, 0, 0), (x1, 0, 0), af)
    ch = (rc - af / 2 + 0.05)
    env = turned((x0, 0.0), [
        ("L", (x0, af / 2)), ("L", (x0 + ch * 0.6, rc + 0.05)), ("L", (x1 - ch * 0.6, rc + 0.05)),
        ("L", (x1, af / 2)), ("L", (x1, 0.0)),
    ])
    nut = one(hexa & env)
    nut -= turned((x0 - 1, 0.0), [
        ("L", (x0 - 1, hole_r)), ("L", (x1 - 0.5, hole_r)), ("L", (x1 + 0.05, hole_r + 0.55)),
        ("L", (x1 + 1, hole_r + 0.55)), ("L", (x1 + 1, 0.0)),
    ])
    return one(nut), washer


def stud(p0, p1, r):
    """Plain stud with a chamfered, drill-pointed far end."""
    a, b = V(*p0), V(*p1)
    n = (b - a).normalized()
    length = (b - a).length
    s = turned((0.0, 0.0), [
        ("L", (0.0, r)), ("L", (length - 0.6, r)), ("L", (length, r - 0.6)),
        ("L", (length, 0.9)), ("L", (length - 0.5, 0.0)),
    ])
    return s.moved(bd.Plane(origin=a, x_dir=n, z_dir=(0, 0, 1) if abs(n.Z) < 0.9 else (0, 1, 0)).location)


# =============================================================================
# cam housing
# =============================================================================
CAM_NUT_FACE = 268.02
WASHER_CAM = 1.2
NUT_CAM = 5.5
SPRAY_X, SPRAY_R = 328.2, 2.6
SPOT_T = 0.6                                           # raised spot face on cover ears
RELIEF_DX = 3.0


def _pocket(region, keep, fillet_axis, floor, r_corner=2.5, r_floor=1.6):
    """Pocket tool = region minus the raised features, with cast radii."""
    tool = region
    for k in keep:
        tool -= k
    cells = []
    idx = {"x": 0, "z": 2}[fillet_axis]
    ax = {"x": bd.Axis.X, "z": bd.Axis.Z}[fillet_axis]
    for cell in tool.solids():
        if cell.volume < 40:
            continue
        c = cell
        for r in (r_corner, r_corner * 0.5, 0.8):
            try:
                out = c.fillet(r, c.edges().filter_by(ax))
                if out.is_valid and out.volume > 0:
                    c = out
                    break
            except Exception:
                pass

        def on_floor(ed, i=idx):
            bb = ed.bounding_box()
            lo = (bb.min.X, bb.min.Y, bb.min.Z)[i]
            hi = (bb.max.X, bb.max.Y, bb.max.Z)[i]
            return abs(lo - floor) < 0.02 and abs(hi - floor) < 0.02

        for r in (r_floor, r_floor * 0.6, 0.5):
            try:
                out = c.fillet(r, [ed for ed in c.edges() if on_floor(ed)])
                if out.is_valid and out.volume > 0:
                    c = out
                    break
            except Exception:
                pass
        cells.append(c)
    return cells


def _housing_outline():
    """Plan outline: soft outboard corners, near-sharp corners on the head face
    (a larger radius there would break into the head-stud clearances)."""
    x0, x1 = S.CAMBOX_X
    hy, hz = S.CAMBOX_HALF_Y, S.CAMBOX_HALF_Z
    b = box(x0, x1, -hy, hy, -hz, hz)
    b = safe_fillet(b, [e for e in b.edges().filter_by(bd.Axis.Y) if e.center().X > x1 - 1], 5.0)
    return safe_fillet(b, [e for e in b.edges().filter_by(bd.Axis.Y) if e.center().X < x0 + 1], 0.7)


def make_cam_housing(profiles):
    x0, x1 = S.CAMBOX_X
    hy, hz = S.CAMBOX_HALF_Y, S.CAMBOX_HALF_Z
    ox0, ox1 = S.CAMBOX_OPENING["x"]
    oz = S.CAMBOX_OPENING["z"][1]
    pivots = [S.SIDES[s]["pivot"] for s in ("in", "ex")]

    body = _housing_outline()

    # ---- end walls: pocketed webs between ribs and bosses --------------------
    floor = 50.4
    keep = [cylz(CX, CY, 30.0, 40, 60)]
    keep += [cylz(px, py, 13.8, 40, 60) for px, py in pivots]
    for sy in (1, -1):
        keep += [
            bar_xy((CX, CY), (318.0, sy * 40.0), 5.0, 40, 60),
            bar_xy((CX, CY), (301.0, sy * 61.0), 4.2, 40, 60),
            bar_xy((318.0, sy * 40.0), (330.0, sy * 76.0), 4.2, 40, 60),
            bar_xy((301.0, sy * 58.0), (270.0, sy * 74.0), 4.2, 40, 60),
        ]
    keep.append(bar_xy((CX, CY), (336.0, CY), 4.6, 40, 60))
    keep.append(cylz(SPRAY_X, 0.0, 8.6, 40, 60))
    region = rbox(x0 + 5.0, x1 - 4.6, -hy + 6.0, hy - 6.0, floor, 60.0, 6.0, "z")
    for cell in _pocket(region, keep, "z", floor):                        # +Z end
        body -= cell
    for cell in _pocket(region, keep + [cylz(303.0, -57.0, 8.6, 40, 60)], "z", floor):
        body -= cell.mirror(bd.Plane.XY)                                  # -Z end, with drain boss

    # head-stud tunnels and cover-stud bosses standing proud of the webs
    outline = _housing_outline()
    for sz in (1, -1):
        slab = outline & box(x0, x1, -hy, hy, min(sz * (floor - 0.6), sz * hz), max(sz * (floor - 0.6), sz * hz))
        for sy in (1, -1):
            tunnel = cylx(sy * 43.0, sz * 43.0, 11.6, x0, 281.0) + cyl(
                (281.0, sy * 43.0, sz * 43.0), (285.0, sy * 43.0, sz * 43.0), 11.6, 8.4)
            body += tunnel & slab
        for x, z in S.COVER_NUT_XZ:
            if z * sz < 0:
                continue
            for sy in (1, -1):
                boss = cyly(x, sz * 49.0, 5.0, min(sy * 64, sy * hy), max(sy * 64, sy * hy)) + cyl(
                    (x, sy * 57.0, sz * 49.0), (x, sy * 64.0, sz * 49.0), 2.8, 5.0)
                body += boss & slab

    # ---- outboard wall -------------------------------------------------------
    xf = 335.4
    region = rbox(xf, 346, -hy + 6.5, hy - 6.5, -hz + 5.5, hz - 5.5, 6.0, "x")

    def rib_yz(p0, p1, w):
        """Rib on the outboard wall from (y, z) to (y, z)."""
        a, b = V(0, p0[0], p0[1]), V(0, p1[0], p1[1])
        n = V(1, 0, 0).cross((b - a).normalized()) * (w / 2)
        pts = [a + n, b + n, b - n, a - n]
        wire = bd.Wire.make_polygon([V(300, q.Y, q.Z) for q in pts], close=True)
        return bd.Solid.extrude(bd.Face(wire), V(60, 0, 0))

    keep = [cylx(0.0, 0.0, 12.5, 300, 360)]
    for sy in (1, -1):
        keep.append(rib_yz((sy * 40.0, -70), (sy * 40.0, 70), 5.0))
        keep.append(rib_yz((0.0, 0.0), (sy * 40.0, 36.0), 4.2))
        keep.append(rib_yz((0.0, 0.0), (sy * 40.0, -36.0), 4.2))
        keep.append(rib_yz((sy * 40.0, 0.0), (sy * 80.0, 0.0), 4.2))
        keep.append(cylx(sy * 58.0, 0.0, 7.5, 300, 360))
    for cell in _pocket(region, keep, "x", xf):
        body -= cell

    # ---- window --------------------------------------------------------------
    body -= rbox(ox0, ox1, -hy - 10, hy + 10, -oz, oz, 5.0, "y")

    # ---- inner bosses ----------------------------------------------------------
    for sg in (1, -1):
        for px, py in pivots:
            boss = turned((39.2, 0.0), [
                ("L", (39.2, 11.8)), ("L", (39.7, 12.7)), ("L", (40.6, 13.1)), ("L", (43.6, 13.1)),
                ("L", (45.2, 14.6)), ("L", (46.0, 14.6)), ("L", (46.0, 0.0)),
            ]).moved(bd.Location((px, py, 0), (0, -90 * sg, 0)))
            body += boss - box(ox1 + 0.5, 350, -hy, hy, -60, 60)
        ring = turned((43.6, 0.0), [
            ("L", (43.6, 27.2)), ("L", (44.2, 28.0)), ("L", (46.0, 28.0)), ("L", (46.0, 0.0)),
        ]).moved(bd.Location((CX, CY, 0), (0, -90 * sg, 0)))
        body += ring & box(ox0, ox1, -hy, hy, -60, 60)
    # spray-bar carriers on the outboard wall
    for z in (-26.0, 26.0):
        body += rbox(SPRAY_X, ox1 + 1.0, -4.2, 4.2, z - 3.0, z + 3.0, 2.4, "x") + cylz(SPRAY_X, 0, 4.2, z - 3.0, z + 3.0)

    body = body.clean()

    # ---- clearances ------------------------------------------------------------
    for side, v in S.SIDES.items():
        # started at s = 40, not SPRING_CLEARANCE's 55, so the whole head pedestal clears
        body -= cyl(add(v["face"], v["dir"], 40.0), add(v["face"], v["dir"], S.SPRING_CLEARANCE["s"][1]),
                    S.SPRING_CLEARANCE["r"])
        px, py = v["pivot"]
        z = v["lobe_z"]
        body -= cylz(px, py, 14.9, z - 10.0, z + 10.0)                  # rocker boss relief
        # relief for the follower end at full lift
        ang = (1 if side == "in" else -1) * v["lift"] / S.rocker_arms(side)[0]
        ux, uy = (c - p for c, p in zip(pad_center(side), v["pivot"]))
        body -= cylz(px + math.cos(ang) * ux - math.sin(ang) * uy,
                     py + math.sin(ang) * ux + math.cos(ang) * uy, RHO + 0.7, z - 8.5, z + 8.5)
    for y, z in S.STUD_YZ:
        body -= cylx(y, z, 10.2, 255.0, 281.0)

    # lobe clearance scallop in the inboard wall
    reach = max(r.max() for _, r in profiles.values())
    body -= cylz(CX, CY, reach + 0.8, -oz, oz) & box(250, ox0 + 0.4, -60, 60, -60, 60)

    # ---- bores -----------------------------------------------------------------
    body -= cylz(CX, CY, S.CAM_JOURNAL_R + 0.15, -70, 70)
    # +Z end: an eccentric oil relief that also lets the lobes (taller than the
    # journals) pass as the camshaft is drawn out
    al = np.radians(profiles["in"][0])
    reach_r = max(
        np.hypot(r * np.cos(al) - RELIEF_DX, r * np.sin(al)).max() for _, r in profiles.values())
    body -= cylz(CX + RELIEF_DX, CY, reach_r + 0.3, 40.0, 60.0)
    for px, py in pivots:
        body -= cylz(px, py, S.ROCKER_SHAFT_R + 0.03, -70, 70)
        for sg in (1, -1):
            body -= turned((hz - 1.0, 0.0), [
                ("L", (hz - 1.0, 9.03)), ("L", (hz + 0.1, 10.1)), ("L", (hz + 0.1, 0.0)),
            ]).moved(bd.Location((px, py, 0), (0, -90 * sg, 0)))
    for sg in (1, -1):                                   # cam bearing face groove
        body -= (cylz(CX, CY, 28.9, -0.8, 0.8) - cylz(CX, CY, 28.0, -2, 2)).moved(bd.Location((0, 0, sg * hz)))

    # ---- stud holes and drain / oil details -----------------------------------
    for x, z in S.COVER_NUT_XZ:
        for sy in (1, -1):
            body -= cyly(x, z, 3.02, min(sy * 66, sy * 85), max(sy * 66, sy * 85))
    for _, y, z in S.CAM_NUT_POS:
        body -= cylx(y, z, 3.97, 255.0, ox0 + 0.5)
    for sg in (1, -1):                                   # oil union (+Z) and plug (-Z)
        body -= cylz(SPRAY_X, 0.0, 5.6, min(sg * 48.5, sg * 60), max(sg * 48.5, sg * 60))
    body -= cylz(SPRAY_X, 0.0, SPRAY_R + 0.03, -50.0, 50.0)
    body -= cylz(303.0, -57.0, 5.6, -60, -50.0)
    body -= cylz(303.0, -57.0, 3.2, -60, -40.0)
    body -= cylx(0.0, 0.0, 7.2, 334.0, 350.0)            # outboard gallery plug
    for y in (-58.0, 58.0):                              # oil drain drillings
        body -= cylx(y, 0.0, 3.2, 255.0, ox0 + 1.0)
        body -= cylx(y, 0.0, 2.6, 330.0, 345.0)          # tapped bosses outboard
        body -= cylx(y, 0.0, 3.8, x1 - 0.8, 345.0)
    for side, v in S.SIDES.items():                      # seal counterbores on the head face
        d = v["dir"]
        sf = lambda s: add(v["face"], d, s)
        ring = cyl(sf(30), sf(80), S.SPRING_CLEARANCE["r"] + 2.2)
        body -= ring & box(x0 - 2, x0 + 0.7, -hy + 2, hy - 2, -hz, hz)
    for y, z in S.STUD_YZ:
        body -= cylx(y, z, 11.8, x0 - 2, x0 + 0.7) & box(x0 - 2, x0 + 1, -hy, hy, -hz + 1.2, hz - 1.2)

    # ---- split into cast skin and machined faces --------------------------------
    faces = box(x0 - 5, x1 + 5, hy - 0.5, hy + 5, -70, 70)
    faces += box(x0 - 5, x1 + 5, -hy - 5, -hy + 0.5, -70, 70)
    faces += box(x0 - 5, x0 + 0.4, -hy - 5, hy + 5, -70, 70)
    for sg in (1, -1):
        zz = (min(sg * (hz - 0.35), sg * (hz + 3)), max(sg * (hz - 0.35), sg * (hz + 3)))
        faces += cylz(CX, CY, 26.4, *zz)
        for px, py in pivots:
            faces += cylz(px, py, 12.2, *zz)
    cast = body - faces
    machined = body & faces
    out = bodies_of(cast, "al_cast") + bodies_of(machined, "al_machined")

    # ---- hardware that stays in the housing -------------------------------------
    for x, z in S.COVER_NUT_XZ:
        for sy in (1, -1):
            out.append(Body(stud((x, sy * 68.0, z), (x, sy * 92.3, z), 2.98), "steel_dark"))
    cam_end = CAM_NUT_FACE + WASHER_CAM + NUT_CAM - 0.25
    for _, y, z in S.CAM_NUT_POS:
        out.append(Body(stud((x0 + 0.1, y, z), (cam_end, y, z), 3.94), "steel_dark"))

    # oil spray bar facing the camshaft
    bar = _cam_turned((-49.9, 0.0), [
        ("L", (-49.9, SPRAY_R - 0.4)), ("L", (-49.4, SPRAY_R)), ("L", (49.4, SPRAY_R)),
        ("L", (49.9, SPRAY_R - 0.4)), ("L", (49.9, 0.0)),
    ]).moved(bd.Location((SPRAY_X - CX, 0 - CY, 0)))
    for z in (-14.0, -9.0, -4.0, 4.0, 9.0, 14.0):
        bar -= cyl((SPRAY_X, 0, z), (SPRAY_X - 5, 0, z), 0.8)
    out += bodies_of(bar, "steel_polished")

    # union, plugs
    def socket_plug(r, length, af):
        p = turned((0.0, 0.0), [
            ("L", (0.0, r - 0.4)), ("L", (0.4, r)), ("L", (length - 0.7, r)),
            ("L", (length, r - 0.7)), ("L", (length, 0.0)),
        ])
        return one(p - hex_prism((length - 3.0, 0, 0), (length + 1, 0, 0), af))

    plug = socket_plug(5.5, 4.0, 5.0)
    for pos, rot in (((SPRAY_X, 0.0, 49.8), (0, -90, 0)), ((SPRAY_X, 0.0, -49.8), (0, 90, 0)),
                     ((303.0, -57.0, -49.8), (0, 90, 0))):
        out.append(Body(plug.moved(bd.Location(pos, rot)), "steel_zinc"))
    out.append(Body(socket_plug(7.1, 3.6, 7.0).moved(bd.Location((334.1, 0, 0))), "steel_dark"))
    return out


# =============================================================================
# valve covers (modelled as the upper cover, +Y; the lower one is turned over)
# =============================================================================
COVER_Y0 = S.CAMBOX_HALF_Y + S.COVER_GASKET_T          # flange underside
COVER_Y1 = COVER_Y0 + S.COVER_FLANGE_T                 # flange top


def rr_wire_y(x0, x1, hz, r, y):
    """Rounded rectangle in the XZ plane at height y."""
    def P(x, z):
        return V(x, y, z)
    k = r * (1 - math.cos(math.pi / 4))
    L = bd.Edge.make_line
    A = bd.Edge.make_three_point_arc
    return bd.Wire([
        L(P(x0 + r, -hz), P(x1 - r, -hz)),
        A(P(x1 - r, -hz), P(x1 - k, -hz + k), P(x1, -hz + r)),
        L(P(x1, -hz + r), P(x1, hz - r)),
        A(P(x1, hz - r), P(x1 - k, hz - k), P(x1 - r, hz)),
        L(P(x1 - r, hz), P(x0 + r, hz)),
        A(P(x0 + r, hz), P(x0 + k, hz - k), P(x0, hz - r)),
        L(P(x0, hz - r), P(x0, -hz + r)),
        A(P(x0, -hz + r), P(x0 + k, -hz + k), P(x0 + r, -hz)),
    ])


def flange_outline(y0, y1, inset=0.0):
    """Perimeter flange with round ears at the six studs."""
    f = rbox(264.6 + inset, 335.9 - inset, y0, y1, -50.4 + inset, 50.4 - inset, 8.0, "y")
    for x, z in S.COVER_NUT_XZ:
        f += cyly(x, z, 6.1 - inset, y0, y1)
    hz = S.CAMBOX_HALF_Z
    f &= box(S.COVER_X[0] + inset, S.COVER_X[1] - inset, y0 - 1, y1 + 1, -hz + inset, hz - inset)
    f = one(f).clean()
    ups = [e for e in f.edges().filter_by(bd.Axis.Y)]
    for r in (3.0, 1.8, 1.0):
        try:
            out = f.fillet(r, ups)
            if out.is_valid and out.volume > 0:
                return out
        except Exception:
            pass
    return f


def make_cover():
    flange = flange_outline(COVER_Y0, COVER_Y1)
    flange = safe_chamfer(flange, flange.faces().sort_by(bd.Axis.Y)[-1].edges(), 0.8)

    dome = bd.Solid.make_loft([
        rr_wire_y(265.6, 335.2, 43.5, 10.0, COVER_Y1 - 1.4),
        rr_wire_y(266.4, 334.9, 42.9, 11.0, 90.0),
        rr_wire_y(268.6, 333.3, 41.2, 12.5, 94.6),
        rr_wire_y(272.4, 330.0, 38.4, 13.5, 97.4),
        rr_wire_y(276.5, 326.4, 35.4, 12.5, 98.3),
    ], False)
    body = one(flange + dome)
    junction = [e for e in body.edges()
                if abs(e.center().Y - COVER_Y1) < 0.05 and abs(e.center().Z) < 45.5 and 264.5 < e.center().X < 336.2
                and e.bounding_box().max.Y - e.bounding_box().min.Y < 0.05]
    junction = [e for e in junction if abs(e.center().Z) < 44.0 or e.length < 12]
    for r in (2.0, 1.2, 0.7):
        try:
            out = body.fillet(r, junction)
            if out.is_valid and out.volume > body.volume * 0.98:
                body = out
                break
        except Exception:
            pass

    # cooling ribs along the cam axis, with an outer frame
    top = S.COVER_OUTER_Y - 0.15
    for i, x in enumerate((282.0, 291.7, 301.3, 311.0, 320.6)):
        half_len = 31.0 if i in (0, 4) else 34.0
        foot = 95.8 if i in (0, 4) else 96.6
        side_pts = [(-half_len - 1.5, foot), (half_len + 1.5, foot), (half_len + 1.5, 96.9),
                    (half_len - 3.6, top), (-half_len + 3.6, top), (-half_len - 1.5, 96.9)]
        wire = bd.Wire.make_polygon([V(x - 1.7, y, z) for z, y in side_pts], close=True)
        rib = bd.Solid.extrude(bd.Face(wire), V(3.4, 0, 0))
        crown = [e for e in rib.edges().filter_by(bd.Axis.Z) if e.center().Y > top - 0.1]
        rib = safe_fillet(rib, crown, 1.4)
        body += rib
    body = one(body)

    cavity = bd.Solid.make_loft([
        rr_wire_y(269.0, 332.9, 43.0, 7.0, COVER_Y0 - 1.0),
        rr_wire_y(269.2, 332.7, 40.8, 8.5, 87.0),
        rr_wire_y(270.4, 331.8, 39.4, 10.0, 91.5),
        rr_wire_y(273.8, 329.0, 36.4, 11.0, 94.6),
        rr_wire_y(277.5, 325.6, 33.6, 10.0, 95.5),
    ], False)
    body -= cavity
    for x, z in S.COVER_NUT_XZ:
        body -= cyly(x, z, 3.15, COVER_Y0 - 2, COVER_Y1 + 3)
    body = one(body)

    spots = []
    for x, z in S.COVER_NUT_XZ:
        disc = turned((COVER_Y1 - 0.05, 3.15), [
            ("L", (COVER_Y1 - 0.05, 4.7)), ("L", (COVER_Y1 + SPOT_T - 0.3, 4.7)),
            ("L", (COVER_Y1 + SPOT_T, 4.4)), ("L", (COVER_Y1 + SPOT_T, 3.15)),
        ]).moved(bd.Location((x, 0, z), (0, 0, 90)))
        spots.append(disc)
    for d in spots:
        body -= d
    body = one(body)
    return body, spots


def make_gasket():
    g = flange_outline(S.CAMBOX_HALF_Y + 0.03, COVER_Y0 - 0.03, inset=0.14)
    g -= rbox(269.15, 332.6, 70, 90, -42.8, 42.8, 7.0, "y")
    for x, z in S.COVER_NUT_XZ:
        g -= cyly(x, z, 3.4, 70, 90)
    return one(g)


# =============================================================================
MESH_ANGLE = 0.28      # rad; the linear tolerance still governs larger radii


def premesh(items):
    """Tessellate ahead of export.py, which keeps an existing mesh that already
    meets its linear tolerance. Its default angular tolerance spends ~8k
    triangles on every small toroidal radius and breaks the module budget."""
    done = set()
    for item in items:
        for body in item.bodies:
            if id(body.shape) not in done:
                done.add(id(body.shape))
                BRepMesh_IncrementalMesh(body.shape.wrapped, LINEAR_TOL, False, MESH_ANGLE, True)
    return items


def build():
    out = []

    spring_seat = make_spring_seat()
    retainer = make_retainer()
    keeper = make_keeper()
    adj_tip, adj_shank = make_adjuster()
    locknut = make_locknut()
    shaft, shaft_screws = make_rocker_shaft()

    for side, v in S.SIDES.items():
        loc = valve_loc(side)
        out.append(placed(f"valve_{side}", make_valve(side), loc))
        out.append(placed(f"spring-seat_{side}", (spring_seat, "steel_dark"), loc))
        out.append(placed(f"retainer_{side}", (retainer, "steel_forged"), loc))
        out.append(placed(f"keeper_{side}-a", (keeper, "steel_polished"), loc))
        out.append(placed(f"keeper_{side}-b", (keeper, "steel_polished"), valve_loc(side, roll=180)))
        out.append(placed(f"rocker_{side}", make_rocker(side)))
        out.append(placed(f"adjuster_{side}", [Body(adj_tip, "steel_polished"), Body(adj_shank, "steel_dark")], loc))
        out.append(placed(f"locknut_{side}", (locknut, "steel_zinc"), loc))
        px, py = v["pivot"]
        out.append(placed(
            f"rocker-shaft_{side}",
            [Body(shaft, "steel_polished"), *[Body(s, "steel_dark") for s in shaft_screws]],
            bd.Location((px, py, 0), (0, -90, 0)),
        ))

    profiles = {side: cam_profile(side) for side in S.SIDES}
    out.append(placed("camshaft", make_camshaft(profiles)))
    out.append(placed("cam-housing", make_cam_housing(profiles)))

    cn, cw = make_nut(10.0, NUT_CAM, 4.0, 6.0, WASHER_CAM)
    for i, (_, y, z) in enumerate(S.CAM_NUT_POS, 1):
        out.append(placed(f"cam-nut_{i}", [Body(cn, "steel_zinc"), Body(cw, "steel_zinc")],
                          bd.Location((CAM_NUT_FACE, y, z))))

    cover, spots = make_cover()
    gasket = make_gasket()
    vn, vw = make_nut(7.9, 5.0, 3.04, 4.55, 1.1)
    for name, sy, roll in (("up", 1, 0), ("lo", -1, 180)):
        turn = bd.Location(ORIGIN, (roll, 0, 0))
        out.append(placed(f"valve-cover_{name}",
                          [Body(cover, "mg_cover"), *[Body(d, "al_machined") for d in spots]], turn))
        out.append(placed(f"cover-gasket_{name}", (gasket, "gasket"), turn))
        for i, (x, z) in enumerate(S.COVER_NUT_XZ, 1):
            at = bd.Location((x, sy * (COVER_Y1 + SPOT_T + 0.02), z), (0, 0, 90 * sy))
            out.append(placed(f"cover-nut_{name}-{i}", [Body(vn, "steel_zinc"), Body(vw, "steel_zinc")], at))
    return premesh(out)
