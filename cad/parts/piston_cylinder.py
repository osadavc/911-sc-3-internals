"""Piston, rings, wrist pin, barrel, gaskets and head-stud hardware (cylinder 1).

Modelled in the rest pose (piston at TDC). Angles "theta" around the cylinder
axis are measured from +Y (up / intake) towards +Z.
"""
import math

import build123d as bd
from OCP.BRepMesh import BRepMesh_IncrementalMesh

import spec as S
from lib import Body, box, cyl, hex_prism, placed, safe_chamfer, safe_fillet, sphere, tube

PX = S.PIN_X_TDC                  # wrist-pin centre
PIN_R = 10.97                     # wrist pin
PIN_BORE = 11.03                  # bore in the piston bosses
CLIP_Z = S.CIRCLIP_Z
CLIP_WIRE = 0.9
CLIP_R = 11.15                    # centre-line radius of the wire clip


# ---------------------------------------------------------------------------
# helpers
# ---------------------------------------------------------------------------
def _face(segs, to3d):
    """Planar face from a 2-D outline.

    segs[0] is the start point; then (u, v) = line to, or ("arc", mid, end).
    """
    edges = []
    start = cur = segs[0]
    for seg in segs[1:]:
        if seg[0] == "arc":
            _, mid, end = seg
            edges.append(bd.Edge.make_three_point_arc(to3d(cur), to3d(mid), to3d(end)))
        else:
            end = seg
            if math.dist(cur, end) > 1e-6:
                edges.append(bd.Edge.make_line(to3d(cur), to3d(end)))
        cur = end
    if math.dist(cur, start) > 1e-6:
        edges.append(bd.Edge.make_line(to3d(cur), to3d(start)))
    return bd.Face(bd.Wire(edges))


def rev_x(segs, angle=360.0, turn=0.0):
    """Revolve an (x, r) outline about the cylinder axis, then roll it by `turn`."""
    face = _face(segs, lambda p: bd.Vector(p[0], p[1], 0))
    solid = bd.Solid.revolve(face, angle, bd.Axis((0, 0, 0), (1, 0, 0)))
    return solid.rotate(bd.Axis.X, turn) if turn else solid


def rev_pin(segs):
    """Revolve a (z, r) outline about the wrist-pin axis (x = PIN_X_TDC)."""
    face = _face(segs, lambda p: bd.Vector(PX + p[1], 0, p[0]))
    return bd.Solid.revolve(face, 360.0, bd.Axis((PX, 0, 0), (0, 0, 1)))


def prism_z(segs, z0, z1):
    """Outline in (x, y), extruded along Z."""
    face = _face(segs, lambda p: bd.Vector(p[0], p[1], z0))
    return bd.Solid.extrude(face, bd.Vector(0, 0, z1 - z0))


def prism_y(segs, y0, y1):
    """Outline in (x, z), extruded along Y."""
    face = _face(segs, lambda p: bd.Vector(p[0], y0, p[1]))
    return bd.Solid.extrude(face, bd.Vector(0, y1 - y0, 0))


def common(a, b):
    got = a.intersect(b)
    solids = [s for part in (got if isinstance(got, (list, tuple)) else [got]) for s in part.solids()]
    return solids[0] if len(solids) == 1 else bd.Compound(solids)


def meshed(shape, angle):
    """Tessellate ahead of the exporter with a coarser angular step.

    Small radii (fin tips, wire, threads) would otherwise take most of the
    triangle budget. The exporter keeps an existing mesh that meets its linear
    tolerance, and its normals come from the exact surface, so shading stays
    round.
    """
    BRepMesh_IncrementalMesh(shape.wrapped, 0.05, False, angle, True)
    return shape


def one(shape, what):
    """The largest solid of a boolean result; complain if real material is lost."""
    solids = sorted(shape.solids(), key=lambda s: -s.volume)
    lost = sum(s.volume for s in solids[1:])
    if lost > 0.5:
        print(f"  {what}: dropped {len(solids) - 1} slivers, {lost:.1f} mm^3")
    return solids[0]


def radial(theta_deg, r, x):
    t = math.radians(theta_deg)
    return (x, r * math.cos(t), r * math.sin(t))


# ---------------------------------------------------------------------------
# piston
# ---------------------------------------------------------------------------
OIL_G = (177.96, 182.04)
SECOND_G = (184.96, 186.80)
TOP_G = (189.96, 191.54)
GROOVE_FLOOR = S.RING_INNER_R - 0.30
POCKET_CLEAR = 6.2                # valve face -> pocket floor, along valve axis


def _groove(a, b, land_lo, land_hi, floor):
    c, f = 0.16, 0.3
    return [
        (a - c, land_lo), (a, land_lo - c), (a, floor + f), (a + f, floor),
        (b - f, floor), (b, floor + f), (b, land_hi - c), (b + c, land_hi),
    ]


def _torisphere(x_toe, r_toe, normal_deg, knuckle, apex):
    """Knuckle arc running tangentially into a spherical cap centred on the axis.

    Starts at (x_toe, r_toe), where the surface normal sits `normal_deg` from +X.
    Returns the knuckle arc and (cap centre x, cap radius, join x).
    """
    n = (math.cos(math.radians(normal_deg)), math.sin(math.radians(normal_deg)))
    kx, kr = x_toe - knuckle * n[0], r_toe - knuckle * n[1]
    a = apex - kx
    big = (a * a + kr * kr - knuckle ** 2) / (2 * (a - knuckle))
    cx = apex - big
    d = math.hypot(kx - cx, kr)
    ux, ur = (kx - cx) / d, kr / d
    join = (cx + big * ux, big * ur)
    mx, mr = ux + n[0], ur + n[1]
    m = math.hypot(mx, mr)
    mid = (kx + knuckle * mx / m, kr + knuckle * mr / m)
    return ("arc", mid, join), (cx, big, join[0])


def _cap(cap, pole=0.25):
    """Profile segments for the spherical cap, stopping just short of the axis:
    a revolved pole tessellates with bad normals and shows as a dimple."""
    cx, big, x_join = cap
    a0 = math.acos((x_join - cx) / big)
    a1 = math.asin(pole / big)
    mid = (a0 + a1) / 2
    end = (cx + big * math.cos(a1), pole)
    return [("arc", (cx + big * math.cos(mid), big * math.sin(mid)), end), (end[0], 0)]


def _piston_blank():
    R = S.PISTON_R
    x0, top = S.SKIRT_BOTTOM_X, S.CROWN_X
    segs = [(x0, 0), (x0, R - 0.9), (x0 + 0.9, R)]
    segs += _groove(*OIL_G, R, R - 0.05, GROOVE_FLOOR)
    segs += _groove(*SECOND_G, R - 0.05, R - 0.10, GROOVE_FLOOR)
    # accumulator groove in the second land
    segs += [(187.85, R - 0.10), (188.25, R - 0.85), (188.50, R - 0.85), (188.90, R - 0.10)]
    segs += _groove(*TOP_G, R - 0.10, R - 0.18, GROOVE_FLOOR)
    # top land, crown chamfer, squish band, blend and dome
    segs += [(top - 0.55, R - 0.18), (top, R - 0.73), (top, 43.1),
             ("arc", (top + 0.152, 42.335), (top + 0.586, 41.686))]
    knuckle, cap = _torisphere(top + 0.586, 41.686, 45.0, 12.0, top + S.DOME_H)
    segs += [knuckle, *_cap(cap), (x0, 0)]
    # roll the revolve seam away from anything that is cut later
    return rev_x(segs, turn=128.0)


def _valve_pocket(side, spare):
    """Relief cutter: flat floor square to the valve axis, blended corners and
    floor radius. The walls stop short of the crown edge, leaving a squish rim."""
    v = S.SIDES[side]
    f, d = bd.Vector(*v["face"]), bd.Vector(*v["dir"]).normalized()
    floor_at = f - d * POCKET_CLEAR
    r = v["head_r"] + spare
    with bd.BuildSketch() as sk:
        with bd.Locations((f.Y, f.Z)):
            bd.Ellipse(r * 0.95, r)
        bd.Circle(44.2, mode=bd.Mode.INTERSECT)
        bd.fillet(sk.vertices(), 6.0)
    face = bd.Plane(origin=(180, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * sk.sketch.faces()[0]
    prism = bd.Solid.extrude(face, bd.Vector(60, 0, 0))
    below = bd.Solid.make_box(200, 200, 80, bd.Plane(origin=floor_at, x_dir=(0, 0, 1), z_dir=-d).shift_origin((-100, -100)))
    tool = one(prism - below, "pocket tool")
    floor = min(tool.faces().filter_by(bd.GeomType.PLANE), key=lambda fc: abs((fc.center() - floor_at).dot(d)))
    return safe_fillet(tool, floor.edges(), 1.4)


def _cavity_envelope():
    knuckle, cap = _torisphere(184.0, 39.8, 90.0, 6.0, 194.4)
    return rev_x([
        (110, 0), (110, 43.9), (171.5, 43.9), (175.8, 39.8), (184.0, 39.8),
        knuckle, *_cap(cap),
    ], turn=128.0)


def _round_faces(solid, r, which=(0, 1)):
    """Casting radius on the two end faces (by Z) of a plain extrusion."""
    caps = solid.faces().sort_by(bd.Axis.Z)
    edges = [e for i in which for e in (caps[0] if i == 0 else caps[-1]).edges()]
    return safe_fillet(solid, edges, r)


def _tombstone(r, top_x, top_half, z0, z1):
    """Boss end with flanks running tangent into the crown."""
    d = math.hypot(top_x - PX, top_half)
    a = math.atan2(top_half, top_x - PX) + math.acos(r / d)
    tx, ty = PX + r * math.cos(a), r * math.sin(a)
    return prism_z([(top_x, -top_half), (top_x, top_half), (tx, ty),
                    ("arc", (PX - r, 0), (tx, -ty))], z0, z1)


def _internal_structure():
    """Material left standing inside the cavity: bosses, struts, walls, ribs."""
    parts = []
    zi, zo = S.PIN_BOSS_INNER_Z, S.PIN_BOSS_OUTER_Z
    for sz in (1, -1):
        z = lambda a, b: sorted((sz * a, sz * b))
        inner_end = 0 if sz > 0 else 1
        # boss face and the strut carrying it up into the crown, in one piece
        parts.append(_round_faces(_tombstone(17.4, 197, 12.5, *z(zi, 21.0)), 1.6, (inner_end,)))
        parts.append(cyl((PX, 0, sz * 19.0), (PX, 0, sz * zo), 17.4))
        # twin webs behind the strut, leaving a cored pocket between them
        for sy in (1, -1):
            parts.append(_round_faces(prism_z(
                [(PX, sy * 8.6), (PX, sy * 13.2), (197, sy * 12.0), (197, sy * 8.0)], *z(20.0, 31.5)), 1.2))
        # side wall tying the two thrust skirts to the boss
        parts.append(box(139.0, 181.0, -45, 45, *z(30.0, 33.5)))
        # diagonal gussets from the boss out to the skirt
        for sy in (1, -1):
            parts.append(_round_faces(prism_z(
                [(163.0, sy * 12.0), (174.0, sy * 47.0), (181.0, sy * 47.0), (175.0, sy * 12.0)],
                *z(zi + 0.4, 19.4)), 1.4))
    # cooling rib across the underside of the crown
    rib = box(190.0, 197, -2.0, 2.0, -18, 18)
    parts.append(safe_fillet(rib, rib.faces().sort_by(bd.Axis.X)[0].edges().filter_by(bd.Axis.Z), 1.6))
    # stiffeners inside the thrust faces
    for sy in (1, -1):
        for sz in (1, -1):
            parts.append(_round_faces(prism_z(
                [(147, sy * 47), (155, sy * 42.4), (180, sy * 38.6), (180, sy * 47)],
                sz * 9.5 - 1.3, sz * 9.5 + 1.3), 0.9))
    return parts


def _skirt_cutaways():
    tools = []
    for sz in (1, -1):
        # recessed pin sides, radiused into the ring belt
        tools.append(prism_y(
            [(100, sz * 33.5), (169.0, sz * 33.5),
             ("arc", (173.6, sz * 35.4), (175.5, sz * 40.0)),
             (175.5, sz * 62), (100, sz * 62)], -62, 62))
    # crowned lower edge of the thrust faces
    low = box(100, 152, -62, 62, -62, 62) - cyl((S.SKIRT_BOTTOM_X + 90, -70, 0), (S.SKIRT_BOTTOM_X + 90, 70, 0), 90)
    tools.append(low)
    # scalloped lower edge of the side walls
    ellipse = bd.Edge.make_ellipse(30.0, 9.8, bd.Plane(origin=(S.SKIRT_BOTTOM_X, 0, -50), x_dir=(0, 1, 0), z_dir=(0, 0, 1)))
    tools.append(bd.Solid.extrude(bd.Face(bd.Wire([ellipse])), bd.Vector(0, 0, 100)))
    return tools


def _boss_pads():
    """Machined faces standing proud of the recessed sides."""
    pads = []
    for sz in (1, -1):
        za, zb = sorted((sz * 32.5, sz * S.PIN_BOSS_OUTER_Z))
        pad = prism_z([(176.4, -18.6), (176.4, 18.6), (PX, 18.6),
                       ("arc", (PX - 18.6, 0), (PX, -18.6))], za, zb)
        cap = pad.faces().sort_by(bd.Axis.Z)[-1 if sz > 0 else 0]
        pads.append(safe_chamfer(pad, cap.edges(), 0.9))
    return pads


def _piston_drillings():
    tools = []
    # gudgeon bore, countersunk on all four boss faces
    c = 0.75
    zi, zo = S.PIN_BOSS_INNER_Z, S.PIN_BOSS_OUTER_Z
    tools.append(rev_pin([
        (-48, 0), (-48, PIN_BORE + c), (-zo, PIN_BORE + c), (-zo + c, PIN_BORE),
        (-zi - c, PIN_BORE), (-zi, PIN_BORE + c), (zi, PIN_BORE + c), (zi + c, PIN_BORE),
        (zo - c, PIN_BORE), (zo, PIN_BORE + c), (48, PIN_BORE + c), (48, 0),
    ]))
    for sz in (1, -1):
        # circlip groove and the notch for prising the clip out
        tools.append(cyl((PX, 0, sz * (CLIP_Z - 1.0)), (PX, 0, sz * (CLIP_Z + 1.0)), CLIP_R + CLIP_WIRE + 0.1))
        tools.append(cyl((PX - 10.9, 0, sz * (CLIP_Z - 1.0)), (PX - 10.9, 0, sz * 45), 2.7))
        # splash-oil holes into the pin bore
        for a in (38.0, -38.0):
            d = (math.cos(math.radians(a)), math.sin(math.radians(a)), 0)
            tools.append(cyl((PX + 9 * d[0], 9 * d[1], sz * 25.5), (PX + 24 * d[0], 24 * d[1], sz * 25.5), 1.5))
    # oil drain holes behind the oil ring
    xm = sum(OIL_G) / 2
    for base in (0, 180):
        for off in (-68, -46, -22, 22, 46, 68):
            tools.append(cyl(radial(base + off, 31, xm), radial(base + off, 46, xm), 1.3))
    return tools


def _coating_patch(sy, r_in, r_out):
    x0, x1, hz, rc = 142.2, 171.5, 23.5, 8.0
    k = 1 - math.cos(math.pi / 4)
    outline = [
        (x0 + rc, -hz), (x1 - rc, -hz), ("arc", (x1 - rc * k, -hz + rc * k), (x1, -hz + rc)),
        (x1, hz - rc), ("arc", (x1 - rc * k, hz - rc * k), (x1 - rc, hz)),
        (x0 + rc, hz), ("arc", (x0 + rc * k, hz - rc * k), (x0, hz - rc)),
        (x0, -hz + rc), ("arc", (x0 + rc * k, -hz + rc * k), (x0 + rc, -hz)),
    ]
    prism = prism_y(outline, min(sy * 30, sy * 55), max(sy * 30, sy * 55))
    shell = tube((x0 - 2, 0, 0), (x1 + 2, 0, 0), r_out, r_in)
    return one(common(shell, prism), "coating")


def _crown_arrow(depth=0.3):
    """Fitting-direction arrow stamped in the crown, pointing to the exhaust."""
    top = S.CROWN_X
    _, (cx, big, _) = _torisphere(top + 0.586, 41.686, 45.0, 12.0, top + S.DOME_H)
    z = -17.0
    outline = [(-6.5, z), (-1.5, z + 2.6), (-1.5, z + 0.7), (5.5, z + 0.7),
               (5.5, z - 0.7), (-1.5, z - 0.7), (-1.5, z - 2.6)]
    face = _face(outline, lambda p: bd.Vector(top, p[0], p[1]))
    prism = bd.Solid.extrude(face, bd.Vector(20, 0, 0))
    return one(prism - sphere((cx, 0, 0), big - depth, pole=(0, 0, 1)), "crown stamp")


def build_piston():
    body = _piston_blank()
    pockets = [_valve_pocket("in", 2.0), _valve_pocket("ex", 2.0)]
    body = one(body.cut(*pockets), "piston pockets")
    body = one(body - _crown_arrow(), "crown stamp")

    void = _cavity_envelope().cut(*_internal_structure())
    body = one(body.cut(*void.solids()), "piston cavity")
    body = one(body.cut(*_skirt_cutaways()), "piston skirt")
    body = one(body.fuse(*_boss_pads()).clean(), "piston pads")
    body = one(body.cut(*_piston_drillings()), "piston drillings")

    coats = []
    for sy in (1, -1):
        body = one(body - _coating_patch(sy, 47.20, 48.5), "coating recess")
        coats.append(_coating_patch(sy, 47.20, 47.375))

    return [Body(meshed(body, 0.22), "al_piston"), *[Body(c, "coating_skirt") for c in coats]]


# ---------------------------------------------------------------------------
# rings
# ---------------------------------------------------------------------------
def _gap_angle(gap_mm, r=S.RING_OUTER_R):
    return math.degrees(gap_mm / r)


def _split_ring(segs, gap_theta, gap_mm):
    g = _gap_angle(gap_mm)
    return meshed(rev_x(segs, angle=360.0 - g, turn=gap_theta + g / 2), 0.3)


def ring_top():
    lo, hi = S.RING_X["ring-top"]
    lo, hi = lo + 0.03, hi - 0.03
    ri, ro, face = S.RING_INNER_R, S.RING_OUTER_R, 47.05
    core = [(lo + 0.1, ri), (hi - 0.45, ri), (hi, ri + 0.45), (hi, face), (lo, face), (lo, ri + 0.1)]
    plate = [(lo, face), (hi, face), (hi, ro - 0.14),
             ("arc", ((lo + hi) / 2, ro), (lo, ro - 0.14))]
    return [Body(_split_ring(core, 38.0, 1.1), "steel_dark"),
            Body(_split_ring(plate, 38.0, 1.1), "steel_polished")]


def ring_second():
    lo, hi = S.RING_X["ring-second"]
    lo, hi = lo + 0.03, hi - 0.03
    ri, ro = S.RING_INNER_R, S.RING_OUTER_R
    # taper-faced Napier ring: running edge just above a hooked step
    segs = [
        (lo + 0.1, ri), (hi - 0.1, ri), (hi, ri + 0.1), (hi, ro - 0.30), (hi - 0.08, ro - 0.22),
        (lo + 0.52, ro), (lo + 0.46, ro - 0.04),
        ("arc", (lo + 0.40, ro - 0.62), (lo, ro - 0.72)),
        (lo, ri + 0.1),
    ]
    return [Body(_split_ring(segs, 218.0, 1.3), "steel_forged")]


def ring_oil():
    """Three-piece ring: two thin chromed rails on a crenellated expander."""
    lo, hi = S.RING_X["ring-oil"]
    lo, hi = lo + 0.04, hi - 0.04
    ro, t = S.RING_OUTER_R, 0.68

    def rail(a, theta):
        segs = [
            (a + 0.08, 43.75), (a + t - 0.08, 43.75), (a + t, 43.83), (a + t, ro - 0.30),
            ("arc", (a + t / 2, ro), (a, ro - 0.30)),
            (a, 43.83),
        ]
        return _split_ring(segs, theta, 1.6)

    a, b = lo + t + 0.03, hi - t - 0.03
    mid = (a + b) / 2
    ri, rs = S.RING_INNER_R, 46.55
    spacer = _split_ring([(a, ri), (b, ri), (b, rs - 0.15), (b - 0.15, rs), (a + 0.15, rs),
                          (a, rs - 0.15)], 300.0, 1.4)
    n, w = 52, 2.7
    cuts = []
    for k in range(n):
        for start, end, phase in ((mid - 0.36, b + 1, 0.0), (a - 1, mid + 0.36, 0.5)):
            theta = (k + phase) * 360.0 / n
            cuts.append(box(start, end, 44.35, 48.5, -w / 2, w / 2).rotate(bd.Axis.X, theta))
    spacer = meshed(one(spacer.cut(*cuts), "oil expander"), 0.3)
    return [Body(rail(lo, 128.0), "steel_polished"),
            Body(spacer, "steel_dark"),
            Body(rail(hi - t, 72.0), "steel_polished")]


# ---------------------------------------------------------------------------
# wrist pin and clips
# ---------------------------------------------------------------------------
def wrist_pin():
    h = S.WRIST_PIN_HALF_Z
    ri, c = S.WRIST_PIN_BORE_R, 0.8
    end = ri + 1.5
    segs = [
        (-h, end + 0.5), (-h, PIN_R - c), (-h + c, PIN_R), (h - c, PIN_R), (h, PIN_R - c),
        (h, end + 0.5), (h - 0.5, end),
        # tapered bore: thinner at the ends, where the bending moment is low
        (22.0, ri), (-22.0, ri), (-h + 0.5, end),
    ]
    return rev_pin(segs)


def wire_clip():
    """Round-wire circlip with one inward tang, built about the origin (axis Z)."""
    R, rb = CLIP_R, 1.7
    a0, a1 = 196.0, 520.0                    # gap centred on -X (towards the notch)

    def on(a, r=R):
        return bd.Vector(r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), 0)

    def disc(at, normal):
        return bd.Face(bd.Wire([bd.Edge.make_circle(CLIP_WIRE, bd.Plane(origin=at, z_dir=normal))]))

    tangent = lambda a: bd.Vector(-math.sin(math.radians(a)), math.cos(math.radians(a)), 0)
    ring = bd.Solid.revolve(disc(on(a0), tangent(a0)), a1 - a0, bd.Axis((0, 0, 0), (0, 0, 1)))
    inward = -on(a1, 1.0)
    centre = on(a1) + inward * rb
    bend = bd.Solid.revolve(disc(on(a1), tangent(a1)), 90.0, bd.Axis(centre, (0, 0, 1)))
    start = centre + tangent(a1) * rb
    tang = bd.Solid.make_cylinder(CLIP_WIRE, 2.4, bd.Plane(origin=start, z_dir=inward))
    return meshed(one(ring.fuse(bend, tang), "circlip"), 0.38)


# ---------------------------------------------------------------------------
# barrel
# ---------------------------------------------------------------------------
FIN_COUNT = 16
FIN_PITCH = 4.7
FIN_T = 1.5
FIN_X0 = 121.6
DECK_PLATE_X = 195.8
SLEEVE = S.BARREL_SLEEVE_R
LAND_R = 54.7                     # machined sealing land, inside the stud holes


def _fin_size(i):
    """(half-height, half-width, corner circle): the fins grow towards the head."""
    t = i / (FIN_COUNT - 1)
    g = t * t * (3 - 2 * t) * 0.45 + t * 0.55
    return 60.5 + (S.BARREL_FIN_HALF_Y - 60.5) * g, 55.8 + (S.FIN_HALF_Z - 0.1 - 55.8) * g, 70.0 + 8.0 * g


def _fin_outline(x, hy, hz, rc, corner):
    with bd.BuildSketch() as sk:
        bd.Circle(rc)
        bd.Rectangle(2 * hy, 2 * hz, mode=bd.Mode.INTERSECT)
        bd.fillet(sk.vertices(), corner)
    return bd.Plane(origin=(x, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * sk.sketch.faces()[0]


def _cap_edges(solid, which):
    caps = solid.faces().filter_by(bd.GeomType.PLANE).filter_by(bd.Axis.X).sort_by(bd.Axis.X)
    return caps[0 if which == 0 else -1].outer_wire().edges()


def _fin(i):
    hy, hz, rc = _fin_size(i)
    x = FIN_X0 + i * FIN_PITCH
    plate = bd.Solid.extrude(_fin_outline(x - FIN_T / 2, hy, hz, rc, 11.0), bd.Vector(FIN_T, 0, 0))
    return safe_fillet(plate, [*_cap_edges(plate, 0), *_cap_edges(plate, 1)], 0.7)


def _core():
    """Spigot and sleeve, with a chamfered root at every fin."""
    c = 1.0
    segs = [(S.SPIGOT_X, 0), (S.SPIGOT_X, S.SPIGOT_R - 1.5), (S.SPIGOT_X + 1.5, S.SPIGOT_R),
            (110.9, S.SPIGOT_R), (111.4, S.SPIGOT_R - 0.6), (S.BARREL_FLANGE_X[0], S.SPIGOT_R - 0.6),
            (S.BARREL_FLANGE_X[0], SLEEVE),
            (S.BARREL_FLANGE_X[1] - 0.1, SLEEVE), (S.BARREL_FLANGE_X[1] - 0.1, SLEEVE + 1.5),
            (S.BARREL_FLANGE_X[1] + 1.4, SLEEVE)]
    for i in range(FIN_COUNT):
        x = FIN_X0 + i * FIN_PITCH
        lo, hi = x - FIN_T / 2, x + FIN_T / 2
        segs += [(lo - c, SLEEVE), (lo, SLEEVE + c), (hi, SLEEVE + c), (hi + c, SLEEVE)]
    segs += [(DECK_PLATE_X - 1.1, SLEEVE), (DECK_PLATE_X + 0.1, SLEEVE + 1.2),
             (DECK_PLATE_X + 0.4, SLEEVE + 1.2), (S.DECK_X, SLEEVE + 1.2), (S.DECK_X, 0)]
    return rev_x(segs, turn=90.0)


def _base_flange():
    x0, x1 = S.BARREL_FLANGE_X
    with bd.BuildSketch() as sk:
        bd.Circle(56.8)
        with bd.Locations(*S.STUD_YZ):
            bd.Circle(10.6)
        bd.Rectangle(124, 2 * (S.FIN_HALF_Z - 0.1), mode=bd.Mode.INTERSECT)
        bd.fillet(sk.vertices(), 5.0)
    face = bd.Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * sk.sketch.faces()[0]
    flange = bd.Solid.extrude(face, bd.Vector(x1 - x0, 0, 0))
    return safe_chamfer(flange, _cap_edges(flange, 1), 0.9)


def _deck_plate():
    plate = bd.Solid.extrude(_fin_outline(DECK_PLATE_X, 66.5, S.FIN_HALF_Z - 0.1, 75.0, 11.0),
                             bd.Vector(S.DECK_X - DECK_PLATE_X, 0, 0))
    plate = safe_chamfer(plate, _cap_edges(plate, 1), 0.5)
    return safe_fillet(plate, _cap_edges(plate, 0), 0.8)


def _fin_bridges():
    """Short cast ties between neighbouring fins (they stop the fins ringing).
    Staggered, and set back from the tips so they read as ties, not as a rod."""
    top = [(1, 17.0), (4, -22.0), (7, 25.0), (10, -16.0), (12, 21.0)]
    flank = [(2, -22.0), (6, 14.0), (9, -12.0), (13, 24.0)]
    out = []
    for i, off in top:
        hy = _fin_size(i)[0]
        x0 = FIN_X0 + i * FIN_PITCH
        for sy in (1, -1):
            y, z = sy * (hy - 6.0), sy * off
            out.append(cyl((x0, y, z), (x0 + FIN_PITCH, y, z), 1.6))
    for i, off in flank:
        hz = _fin_size(i)[1]
        x0 = FIN_X0 + i * FIN_PITCH
        for sz in (1, -1):
            y, z = sz * off, sz * (hz - 5.5)
            out.append(cyl((x0, y, z), (x0 + FIN_PITCH, y, z), 1.6))
    return out


def barrel():
    parts = [_base_flange(), _deck_plate(), *[_fin(i) for i in range(FIN_COUNT)], *_fin_bridges()]
    for y, z in S.STUD_YZ:                                   # spot-faced bosses on the flange
        parts.append(cyl((S.BARREL_FLANGE_X[1] - 0.5, y, z), (119.4, y, z), 8.8))
    body = one(_core().fuse(*parts), "barrel fuse")

    bore = rev_x([(80, 0), (80, S.BORE_R + 1.0), (S.SPIGOT_X, S.BORE_R + 1.0), (S.SPIGOT_X + 1.0, S.BORE_R),
                  (S.DECK_X - 0.55, S.BORE_R), (S.DECK_X, S.BORE_R + 0.55), (210, S.BORE_R + 0.55), (210, 0)],
                 turn=90.0)
    cuts = [bore]
    cuts += [cyl((80, y, z), (220, y, z), S.STUD_HOLE_R) for y, z in S.STUD_YZ]
    gi, go = S.HEAD_GASKET_R
    cuts.append(tube((S.HEAD_GASKET_X[0], 0, 0), (210, 0, 0), go, gi))
    # the sealing land stands a whisker proud of the rest of the top face
    cuts.append(tube((S.DECK_X - 0.15, 0, 0), (210, 0, 0), 90, LAND_R))
    body = one(body.cut(*cuts), "barrel cuts")

    # hard-plated bore, machined spigot and sealing land: a separate bright body
    region = rev_x([(80, 0), (80, 51.3), (S.BARREL_FLANGE_X[0], 51.3), (S.BARREL_FLANGE_X[0], 49.0),
                    (S.HEAD_GASKET_X[0] - 0.25, 49.0), (S.HEAD_GASKET_X[0] - 0.25, LAND_R),
                    (210, LAND_R), (210, 0)], turn=90.0)
    liner = one(common(body, region), "liner")
    finned = one(body - region, "finned body")
    return [Body(meshed(finned, 0.38), "al_fin"), Body(liner, "al_machined")]


# ---------------------------------------------------------------------------
# gaskets and stud hardware
# ---------------------------------------------------------------------------
def head_gasket():
    x0, x1 = S.HEAD_GASKET_X[0] + 0.03, S.HEAD_GASKET_X[1] - 0.03
    ri, ro = S.HEAD_GASKET_R[0] + 0.08, S.HEAD_GASKET_R[1] - 0.08
    m = (ri + ro) / 2
    return rev_x([(x0 + 0.18, ri), (x1 - 0.18, ri), (x1, ri + 0.18), (x1, m - 0.45), (x1 - 0.22, m),
                  (x1, m + 0.45), (x1, ro - 0.18), (x1 - 0.18, ro), (x0 + 0.18, ro), (x0, ro - 0.18),
                  (x0, ri + 0.18)], turn=90.0)


def base_gasket():
    x0, x1 = S.BASE_GASKET_X[0] + 0.03, S.BASE_GASKET_X[1] - 0.03
    ri = S.CASE_BORE_R - 0.2
    ro = math.hypot(*S.STUD_YZ[0]) - S.STUD_R - 0.2          # inside the studs
    return rev_x([(x0, ri + 0.1), (x0 + 0.1, ri), (x1 - 0.1, ri), (x1, ri + 0.1), (x1, ro - 0.1),
                  (x1 - 0.1, ro), (x0 + 0.1, ro), (x0, ro - 0.1)], turn=90.0)


def _threads(x0, x1, pitch=2.0, major=S.STUD_R, minor=S.STUD_R - 0.7):
    n = int((x1 - x0) // pitch)
    pitch = (x1 - x0) / n
    segs = []
    for k in range(n):
        x = x0 + k * pitch
        segs += [(x, major), (x + 0.2 * pitch, major), (x + 0.6 * pitch, minor)]
    return segs + [(x1, major)]


def head_stud():
    x0, x1 = S.STUD_X
    R = S.STUD_R
    segs = [(x0, 0), (x0, R - 0.9), (x0 + 0.9, R)]
    segs += _threads(x0 + 1.6, 111.0)
    segs += [(122.0, R), ("arc", (124.6, R - 0.22), (127.0, R - 0.75)),
             (246.0, R - 0.75), ("arc", (248.4, R - 0.22), (251.0, R))]
    # the stud stops inside the nut, leaving the nut's hex socket clear
    segs += _threads(256.0, x1 - 0.9)
    segs += [(x1 - 0.6, R), (x1, R - 0.6), (x1, 0)]
    return meshed(one(rev_x(segs, turn=90.0), "stud"), 0.28)


def head_washer():
    x0, x1 = S.HEAD_WASHER_X[0] + 0.03, S.HEAD_WASHER_X[1] - 0.03
    ri, ro, c = 5.15, 8.8, 0.45
    return rev_x([(x0, ri + 0.15), (x0 + 0.15, ri), (x1 - 0.15, ri), (x1, ri + 0.15), (x1, ro - c),
                  (x1 - c, ro), (x0 + c * 0.5, ro), (x0, ro - c * 0.5)], turn=90.0)


def head_nut():
    """Long barrel nut driven by an internal hex around the stud end."""
    x0, x1 = S.HEAD_NUT_X
    R, ri = S.HEAD_NUT_R, 5.05
    segs = [(x0, ri + 0.4), (x0, R - 0.5), (x0 + 0.5, R), (x0 + 2.4, R),
            ("arc", (x0 + 2.75, R - 0.5), (x0 + 3.4, R - 0.65)),
            (x1 - 5.4, R - 0.65), ("arc", (x1 - 4.75, R - 0.5), (x1 - 4.4, R)),
            (x1 - 0.45, R), (x1, R - 0.45), (x1, ri), (x0 + 0.4, ri)]
    nut = rev_x(segs, turn=90.0)
    drive = hex_prism((x1 - 6.2, 0, 0), (x1 + 1.0, 0, 0), 11.4)
    return meshed(one(nut - drive, "head nut"), 0.28)


# ---------------------------------------------------------------------------
def build():
    out = [placed("piston", build_piston())]
    out.append(placed("ring-top", ring_top()))
    out.append(placed("ring-second", ring_second()))
    out.append(placed("ring-oil", ring_oil()))
    out.append(placed("wrist-pin", (wrist_pin(), "steel_polished")))
    clip = Body(wire_clip(), "steel_dark")
    out.append(placed("wrist-clip_1", clip, bd.Location((PX, 0, CLIP_Z))))
    out.append(placed("wrist-clip_2", clip, bd.Location((PX, 0, -CLIP_Z), (180, 0, 0))))

    out.append(placed("base-gasket", (base_gasket(), "gasket")))
    out.append(placed("cylinder-barrel", barrel()))
    out.append(placed("head-gasket", (head_gasket(), "gasket_metal")))

    stud = Body(head_stud(), "steel_dark")
    washer = Body(head_washer(), "steel_zinc")
    nut = Body(head_nut(), "steel_zinc")
    for i, ((y, z), clock) in enumerate(zip(S.STUD_YZ, (8.0, 37.0, 21.0, 49.0)), 1):
        out.append(placed(f"head-stud_{i}", stud, bd.Location((0, y, z), (clock, 0, 0))))
        out.append(placed(f"head-washer_{i}", washer, bd.Location((0, y, z))))
        out.append(placed(f"head-nut_{i}", nut, bd.Location((0, y, z), (clock, 0, 0))))
    return out
