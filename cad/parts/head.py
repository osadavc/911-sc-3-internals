"""Air-cooled cylinder head: casting, valve guides, seat rings, spark plug, port studs.

The casting is built the way a pattern maker would think about it:
core masses (deck, combustion dome, stud columns, port runners, spring seat
stubs, plug well, flanges, cam housing deck) -> cooling fins -> machining
(chamber, seats, ports, bores) -> thin bright skins on the machined faces.
"""

import math

import build123d as bd

from lib import Body, add, box, cyl, placed, revolve_profile, safe_chamfer, safe_fillet, vec
import spec as S

DECK_X = S.DECK_X
FACE_X = S.HEAD_FACE_X


# ---------------------------------------------------------------- helpers
def _solids(x):
    if x is None:
        return []
    if isinstance(x, (list, tuple)):
        out = []
        for s in x:
            out += list(s.solids())
        return out
    return list(x.solids())


def one(x, label):
    """The single solid of a boolean result; complains about anything dropped."""
    ss = sorted(_solids(x), key=lambda s: -s.volume)
    if not ss:
        raise RuntimeError(f"head: {label}: boolean returned nothing")
    junk = [s.volume for s in ss[1:] if s.volume > 0.5]
    if junk:
        print(f"  head: {label}: dropped {len(junk)} loose solids {[round(v, 1) for v in junk[:8]]}")
    return ss[0]


def check(shape, label):
    if not shape.is_valid:
        print(f"  head: {label}: INVALID solid")
    return shape


def vunit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def valve_frame(side):
    v = S.SIDES[side]
    return v["face"], vunit(v["dir"])


def along(side, s):
    f, d = valve_frame(side)
    return add(f, d, s)


def interp(table, t):
    if t <= table[0][0]:
        return table[0][1]
    for (a, va), (b, vb) in zip(table, table[1:]):
        if t <= b:
            u = (t - a) / (b - a)
            u = u * u * (3 - 2 * u)
            return va + (vb - va) * u
    return table[-1][1]


# ------------------------------------------------------------ 2D outlines
# An outline is a ring of lobes (circles) in the (y, z) plane, joined by
# straight tangents or by concave blends: exact arcs, so it booleans cleanly.
def outline(lobes, x, grow=0.0):
    """lobes: [(cy, cz, r, blend)], counter-clockwise from +y towards +z.

    blend None = straight tangent to the next lobe, else concave radius.
    grow offsets the whole outline (negative = inwards)."""
    n = len(lobes)
    joins = []
    for i in range(n):
        ay, az, ar, blend = lobes[i]
        by, bz, br, _ = lobes[(i + 1) % n]
        ar, br = ar + grow, br + grow
        L = math.hypot(by - ay, bz - az)
        uy, uz = (by - ay) / L, (bz - az) / L
        oy, oz = uz, -uy                      # outward side of the chord
        if blend is None:
            c = (ar - br) / L
            w = math.sqrt(1 - c * c)
            ny, nz = c * uy + w * oy, c * uz + w * oz
            joins.append(((ay + ar * ny, az + ar * nz), (by + br * ny, bz + br * nz), None))
        else:
            R = blend - grow
            p, q = ar + R, br + R
            t = (p * p - q * q + L * L) / (2 * L)
            h = math.sqrt(p * p - t * t)
            cy, cz = ay + t * uy + h * oy, az + t * uz + h * oz
            ta = (ay + ar * (cy - ay) / p, az + ar * (cz - az) / p)
            tb = (by + br * (cy - by) / q, bz + br * (cz - bz) / q)
            my, mz = (ta[0] + tb[0]) / 2 - cy, (ta[1] + tb[1]) / 2 - cz
            m = math.hypot(my, mz)
            joins.append((ta, tb, (cy + R * my / m, cz + R * mz / m)))

    V = lambda q: bd.Vector(x, q[0], q[1])
    edges = []
    for i in range(n):
        cy, cz, r, _ = lobes[i]
        r += grow
        start, end = joins[i - 1][1], joins[i][0]
        a0 = math.atan2(start[1] - cz, start[0] - cy)
        sweep = (math.atan2(end[1] - cz, end[0] - cy) - a0) % (2 * math.pi)
        if sweep > 1.8 * math.pi:
            raise ValueError(f"outline: lobe {i} sweeps backwards")
        mid = (cy + r * math.cos(a0 + sweep / 2), cz + r * math.sin(a0 + sweep / 2))
        edges.append(bd.Edge.make_three_point_arc(V(start), V(mid), V(end)))
        ta, tb, m = joins[i]
        if m is None:
            edges.append(bd.Edge.make_line(V(ta), V(tb)))
        else:
            edges.append(bd.Edge.make_three_point_arc(V(ta), V(m), V(tb)))
    return bd.Wire(edges)


def prism(lobes, x0, x1):
    return bd.Solid.extrude(bd.Face(outline(lobes, x0)), bd.Vector(x1 - x0, 0, 0))


def rim_edges(solid, x, tol=0.01):
    return [e for e in solid.edges() if abs(e.bounding_box().min.X - x) < tol and abs(e.bounding_box().max.X - x) < tol]


# ------------------------------------------------------------------- ports
PORT_RADII = {
    "in": [(0.0, 21.05), (0.22, 20.7), (0.48, 19.7), (0.75, 19.0), (1.0, 19.0)],
    "ex": [(0.0, 17.28), (0.22, 16.5), (0.48, 16.0), (0.75, 16.5), (1.0, 17.0)],
}
RUNNER_RADII = {
    "in": [(0.0, 25.6), (0.3, 24.8), (0.65, 23.6), (1.0, 23.2)],
    "ex": [(0.0, 22.0), (0.3, 21.8), (0.65, 21.6), (1.0, 21.8)],
}


def port_path(side):
    """Centre line of a port: an arc leaving the seat along the valve axis that
    turns to vertical, then a straight run to the exit. Returns t -> (point,
    tangent) with t the fraction of the length. The arc radius (about 30 mm)
    stays larger than the tube, so the sweep never folds on itself."""
    f, d = valve_frame(side)
    ex, ey, ez = S.SIDES[side]["port_exit"]
    sy = 1 if ey > 0 else -1
    p0 = add(f, d, 5.5)
    a0 = math.atan2(abs(d[1]), d[0])                 # heading from +X
    R = (ex - p0[0]) / (1.0 - math.sin(a0))
    arc_len = R * (math.pi / 2 - a0)
    y_arc = abs(p0[1]) + R * math.cos(a0)
    line_len = abs(ey) - y_arc

    def at(t):
        s = t * (arc_len + line_len)
        if s <= arc_len:
            a = a0 + s / R
            x = p0[0] + R * (math.sin(a) - math.sin(a0))
            y = abs(p0[1]) + R * (math.cos(a0) - math.cos(a))
            return (x, sy * y, ez), (math.cos(a), sy * math.sin(a), 0.0)
        return (ex, sy * (y_arc + s - arc_len), ez), (0.0, sy * 1.0, 0.0)

    at.junction = arc_len / (arc_len + line_len)
    return at


def swept(path, table, t1=1.0):
    """Tube along a port path: lofted round the bend, conical on the straight."""
    tj = path.junction
    wires = []
    for i in range(5):
        t = tj * i / 4
        p, tan = path(t)
        plane = bd.Plane(origin=p, x_dir=(0, 0, 1), z_dir=tan)
        wires.append(bd.Wire([bd.Edge.make_circle(interp(table, t), plane)]))
    bend = bd.Solid.loft(wires, False)
    straight = cyl(path(tj)[0], path(t1)[0], interp(table, tj), interp(table, t1))
    return one(bend.fuse(straight), "port tube")


def port_cutter(side):
    v = S.SIDES[side]
    ex, ey, ez = v["port_exit"]
    sy = 1 if ey > 0 else -1
    port = swept(port_path(side), PORT_RADII[side])
    # the guide boss hangs from the port roof: it is simply not cut away
    f, d = valve_frame(side)
    boss = revolve_profile([(23.5, 0), (23.5, 7.2), (25.0, 7.7), (50.0, 10.8), (50.0, 0)], f, d)
    port = one(port - boss, f"port {side} minus guide boss")
    exit_ = cyl((ex, ey - sy * 0.02, ez), (ex, ey + sy * 8, ez), v["port_r"])
    return port, exit_


# ---------------------------------------------------------------- flanges
def flange_outline(side, grow=0.0):
    """Two-stud 'rounded diamond' flange, as a wire in the plane y = 0."""
    v = S.SIDES[side]
    ex, _, ez = v["port_exit"]
    za, zb = v["port_stud_z"]
    h = abs(za - zb) / 2
    big, small = v["port_r"] + 6.3 + grow, 9.6 + grow
    phi = math.acos((big - small) / h)

    def P(dz, dx):
        return bd.Vector(ex + dx, 0, ez + dz)

    c, s = math.cos(phi), math.sin(phi)
    edges = []
    # big arc over +x, tangent lines, stud lobes, big arc under -x
    edges.append(bd.Edge.make_three_point_arc(P(big * c, big * s), P(0, big), P(-big * c, big * s)))
    edges.append(bd.Edge.make_line(P(-big * c, big * s), P(-h - small * c, small * s)))
    edges.append(bd.Edge.make_three_point_arc(P(-h - small * c, small * s), P(-h - small, 0), P(-h - small * c, -small * s)))
    edges.append(bd.Edge.make_line(P(-h - small * c, -small * s), P(-big * c, -big * s)))
    edges.append(bd.Edge.make_three_point_arc(P(-big * c, -big * s), P(0, -big), P(big * c, -big * s)))
    edges.append(bd.Edge.make_line(P(big * c, -big * s), P(h + small * c, -small * s)))
    edges.append(bd.Edge.make_three_point_arc(P(h + small * c, -small * s), P(h + small, 0), P(h + small * c, small * s)))
    edges.append(bd.Edge.make_line(P(h + small * c, small * s), P(big * c, big * s)))
    return bd.Wire(edges)


def flange_prism(side, y0, y1, grow=0.0):
    sy = 1 if S.SIDES[side]["port_exit"][1] > 0 else -1
    face = bd.Face(flange_outline(side, grow))
    face = face.moved(bd.Location((0, sy * y0, 0)))
    return bd.Solid.extrude(face, bd.Vector(0, sy * (y1 - y0), 0))


FLANGE_BACK = 72.8
FLANGE_BOSS_BACK = 68.4
FLANGE_FACE = abs(S.SIDES["in"]["port_exit"][1])   # 84


def flange(side):
    sy = 1 if S.SIDES[side]["port_exit"][1] > 0 else -1
    body = flange_prism(side, FLANGE_BACK, FLANGE_FACE)
    front = [e for e in body.edges() if abs(e.center().Y - sy * FLANGE_FACE) < 0.01]
    body = safe_chamfer(body, front, 0.7)
    back = [e for e in body.edges() if abs(e.center().Y - sy * FLANGE_BACK) < 0.01]
    body = safe_chamfer(body, back, 2.0)
    v = S.SIDES[side]
    ex, _, _ = v["port_exit"]
    bosses = [revolve_profile([(0, 0), (0, 6.6), (1.2, 7.8), (FLANGE_BACK - FLANGE_BOSS_BACK + 3.0, 9.2),
                               (FLANGE_BACK - FLANGE_BOSS_BACK + 3.0, 0)],
                              (ex, sy * FLANGE_BOSS_BACK, z), (0, sy, 0)) for z in v["port_stud_z"]]
    return one(body.fuse(*bosses), f"flange {side}")


# ------------------------------------------------------------ core masses
def deck_plate():
    lobes = []
    for y, z in ((43.0, 43.0), (-43.0, 43.0), (-43.0, -43.0), (43.0, -43.0)):
        lobes += [(0.0, 0.0, 56.0, 7.0), (y, z, 11.6, 7.0)]
    plate = prism(lobes, DECK_X, DECK_X + 4.4)
    return safe_chamfer(plate, rim_edges(plate, DECK_X + 4.4), 1.2)


PED_CENTRE = {side: along(side, (FACE_X - S.SIDES[side]["face"][0]) / valve_frame(side)[1][0]) for side in S.SIDES}


def face_plate():
    """The deck the cam housing bolts to."""
    _, iy, iz = PED_CENTRE["in"]
    _, ey, ez = PED_CENTRE["ex"]
    lobes = [
        (iy, iz, 19.2, 14.0),
        (43.0, 43.0, 11.4, 150.0),
        (-43.0, 43.0, 11.4, 14.0),
        (ey, ez, 19.2, 14.0),
        (-43.0, -43.0, 11.4, 150.0),
        (43.0, -43.0, 11.4, 14.0),
    ]
    plate = prism(lobes, 253.6, FACE_X)
    plate = safe_chamfer(plate, rim_edges(plate, FACE_X), 0.8)
    return safe_chamfer(plate, rim_edges(plate, 253.6), 2.0)


def stud_boss(y, z):
    return revolve_profile(
        [(0, 0), (0, 11.2), (4.4, 11.2), (11.0, 9.3), (50.0, 9.0), (56.0, 10.4), (FACE_X - DECK_X - 0.5, 10.4),
         (FACE_X - DECK_X - 0.5, 0)],
        (DECK_X, y, z), (1, 0, 0))


def dome():
    """The thick wall around the combustion chamber, blending into the neck."""
    return revolve_profile(
        [(1, 0), (1, 52.5), (7, 49.0), (16, 46.5), (26, 44.0), (33, 40.0), (40, 33.0), (46, 0)],
        (DECK_X, 0, 0), (1, 0, 0))


def neck():
    n = bd.Solid.make_box(40, 56, 70, bd.Plane(origin=(220, -28, -35)))
    n = safe_fillet(n, n.edges().filter_by(bd.Axis.X), 12.0)
    return one(n & box(220, 256, -40, 40, -45, 45), "neck")


def spring_stub(side):
    """Tilted boss carrying the spring seat washer; flat top at SPRING_SEAT_S[0]."""
    f, d = valve_frame(side)
    top = S.SPRING_SEAT_S[0]
    return revolve_profile(
        [(24, 0), (24, 12.5), (40, 15.0), (52, 18.7), (top - 0.7, 18.8), (top, 18.15), (top, 0)], f, d)


def plug_axis():
    return S.PLUG_TIP, vunit(S.PLUG_DIR)


def plug_lathe(profile):
    """Solid of revolution on the plug axis; s = distance from PLUG_TIP."""
    p, d = plug_axis()
    return revolve_profile(profile, p, d)


def plug_tube(t0, t1, r):
    p, d = plug_axis()
    return cyl(add(p, d, t0), add(p, d, t1), r)


def plug_boss():
    b = plug_lathe([(4.5, 0), (4.5, 10.5), (10.0, 12.8), (22.5, 13.4), (31.0, 13.4), (33.0, 12.0), (33.0, 0)])
    return one(b & box(DECK_X + 0.6, 260, -60, 60, -57.7, 57.7), "plug boss")


def cam_stud_bosses():
    out = []
    for _, y, z in S.CAM_NUT_POS:
        out.append(revolve_profile([(0, 0), (0, 4.5), (4, 7.6), (14, 7.6), (14, 0)], (243.0, y, z), (1, 0, 0)))
    return out


def runner(side):
    return swept(port_path(side), RUNNER_RADII[side], 0.9)


def core():
    parts = [dome(), neck(), face_plate()]
    parts += [stud_boss(y, z) for y, z in S.STUD_YZ]
    parts += cam_stud_bosses()
    for side in S.SIDES:
        parts += [runner(side), spring_stub(side), flange(side)]
    parts.append(plug_boss())
    body = check(one(deck_plate().fuse(*parts), "core"), "core")
    return cast_radii(body)


def cast_radii(body):
    """Foundry radius where each port neck runs into the back of its flange.

    The spring stubs get none: it would stand proud of the cam housing face."""
    for side, v in S.SIDES.items():
        ex, ey, ez = v["port_exit"]
        y = FLANGE_BACK if ey > 0 else -FLANGE_BACK
        neck = []
        for e in body.edges():
            bb = e.bounding_box()
            if abs(bb.min.Y - y) < 0.01 and abs(bb.max.Y - y) < 0.01 and "CIRCLE" in str(e.geom_type):
                mid = e.position_at(0.5)
                if 19 < math.hypot(mid.X - ex, mid.Z - ez) < 24.5:
                    neck.append(e)
        body = safe_fillet(body, neck, 3.0)
    return check(body, "cast radii")


# -------------------------------------------------------------------- fins
FIN_X = [206.4 + 5.25 * i for i in range(9)]
FIN_TOP = 0.85       # flat face above the fin centre plane
FIN_ROOT = 1.55      # drafted underside at the root ...
FIN_TIP = 0.55       # ... and at the tip
FIN_DEPTH = 10.0     # radial length of the drafted part
Z_FLAT = 57.6        # flat flanks (neighbouring cylinders)


def fin_lobes(x):
    u = (x - 227.4) / 21.0                      # -1 at the first fin, +1 at the last
    ex = 81.9 - 13.5 * u * u - 2.0 * max(u, 0)  # exhaust fins reach furthest
    it = 76.5 - 11.5 * u * u - 2.0 * max(-u, 0)
    zr = 61.0 - 9.0 * max(-u - 0.45, 0) - 11.0 * max(u - 0.5, 0)
    return [
        (it - 18.0, 9.0 - 3.0 * u * u, 18.0, 7.0),
        (43.0, 43.0, 13.2, 5.0),
        (15.0, zr - 16.0, 16.0, None),
        (-15.0, zr - 16.0, 16.0, 5.0),
        (-43.0, 43.0, 13.2, 5.0),
        (-(ex - 23.0), 23.0 - 4.0 * u * u, 23.0, 90.0),
        (-(ex - 22.0), -20.0 + 3.0 * u * u, 22.0, 5.0),
        (-43.0, -43.0, 13.2, 5.0),
        (-15.0, -(zr - 16.0), 16.0, None),
        (15.0, -(zr - 16.0), 16.0, 5.0),
        (43.0, -43.0, 13.2, 5.0),
        (it - 18.0, -22.0 + 3.0 * u * u, 18.0, None),
    ]


def fin(x):
    """Thin plate with the foundry draft on its underside and a flat top."""
    lobes = fin_lobes(x)
    draft = bd.Solid.loft([outline(lobes, x - FIN_ROOT, -FIN_DEPTH), outline(lobes, x - FIN_TIP)], True)
    plate = bd.Solid.extrude(bd.Face(outline(lobes, x - FIN_TIP)), bd.Vector(FIN_TIP + FIN_TOP, 0, 0))
    solid = one(draft.fuse(plate), f"fin {x} blank")
    solid = one(solid & box(x - 3, x + 3, -S.HEAD_FIN_HALF_Y, S.HEAD_FIN_HALF_Y, -Z_FLAT, Z_FLAT), f"fin {x}")
    for side in S.SIDES:
        # fins die into the back of each port flange, never past it
        solid = one(solid - flange_prism(side, FLANGE_BACK + 1.3, 100.0, grow=2.2), f"fin {x} flange {side}")
    return check(solid, f"fin {x}")


# --------------------------------------------------------------- machining
def chamber_void():
    # Pole along +Z and seam on the far (-X) side: an X pole would sit on the
    # chamber apex, where the exported vertex normals are garbage (a dark patch).
    ball = bd.Solid.make_sphere(
        S.CHAMBER_SPHERE_R, bd.Plane(origin=(S.CHAMBER_SPHERE_X, 0, 0), x_dir=(-1, 0, 0), z_dir=(0, 0, 1)))
    mouth = cyl((DECK_X - 6, 0, 0), (DECK_X + 40, 0, 0), S.CHAMBER_MOUTH_R)
    void = one(ball & mouth, "chamber")
    cap = S.CHAMBER_SPHERE_X + S.CHAMBER_SPHERE_R - (DECK_X - 6)      # sanity: the boolean can fail silently
    full = math.pi * cap * cap * (3 * S.CHAMBER_SPHERE_R - cap) / 3
    if not 0.9 * full < void.volume <= full + 1:
        raise RuntimeError(f"head: chamber boolean failed (volume {void.volume:.0f}, cap {full:.0f})")
    return void


def seat_land(side):
    """Restores the chamber wall around each seat ring (blends into the dome)."""
    f, d = valve_frame(side)
    r = S.SIDES[side]["head_r"]
    return revolve_profile([(1.2, 0), (1.2, r + 2.0), (2.0, r + 2.5), (8.5, r + 3.0), (9.0, 0)], f, d)


def valve_cutters(side):
    f, d = valve_frame(side)
    r = S.SIDES[side]["head_r"]
    pocket = cyl(along(side, -14), along(side, 1.2), r + 0.4)
    counterbore = cyl(along(side, 1.2), along(side, 6.0), r + 1.6)
    guide = cyl(along(side, 16), along(side, 75), S.GUIDE_R + 0.03)
    spring = cyl(along(side, S.SPRING_SEAT_S[0]), along(side, 125), 19.5)
    leadin = cyl(along(side, S.SPRING_SEAT_S[0] - 0.8), along(side, S.SPRING_SEAT_S[0] + 0.01),
                 S.GUIDE_R + 0.03, S.GUIDE_R + 0.85)
    return [pocket, counterbore, guide, spring, leadin]


PED_CLEAR_S = 40.0   # the cam housing clears the spring stubs from this s outwards


def over_face_cutter():
    """Everything beyond the cam housing face except the spring seat stubs."""
    slab = box(FACE_X, 300, -100, 100, -80, 80)
    keep = [cyl(along(side, PED_CLEAR_S), along(side, S.SPRING_SEAT_S[0] + 0.01), 19.0) for side in S.SIDES]
    return one(slab.cut(*keep), "over-face cutter")


PLUG_SEAT_T = 18.0
BOOT_R = 14.0                       # free space the plug lead's connector needs
BANK_PITCH = 118.0                  # the same head repeats this far along z
BOOT_T = math.dist(S.PLUG_TIP, S.PLUG_BOOT_END)


def plug_pocket():
    """Round recess in the chamber wall, square to the wall: the plug crosses it
    at a slant, so its nose sits half sunk in a tidy spot face."""
    c = (S.CHAMBER_SPHERE_X, 0.0, 0.0)
    n = vunit(tuple(t - o for t, o in zip(S.PLUG_TIP, c)))
    r = S.CHAMBER_SPHERE_R
    return revolve_profile([(r - 11.0, 0), (r - 11.0, 10.2), (r + 6.4, 10.2), (r + 8.2, 8.4), (r + 8.2, 0)], c, n)


def plug_cutters():
    """This head's own plug: tapping, seat well, the channel up through the
    fins and the bay for the lead connector."""
    bore = plug_tube(-3.5, PLUG_SEAT_T + 0.01, 7.05)
    well = plug_lathe([(PLUG_SEAT_T, 0), (PLUG_SEAT_T, 9.6), (PLUG_SEAT_T + 0.5, 9.95), (33.0, 9.95),
                       (33.0, 7.35), (37.4, 7.35), (37.4, 5.5), (S.PLUG_LEN, 5.5), (S.PLUG_LEN, 0)])
    # the plug runs close past a head stud: open the fins, spare the column
    y, z = max(S.STUD_YZ, key=lambda q: (q[0], q[1]))
    channel = one(plug_tube(33.0, S.PLUG_LEN, 9.95) - cyl((DECK_X - 5, y, z), (FACE_X + 5, y, z), 7.4),
                  "plug channel")
    boot = plug_tube(S.PLUG_LEN - 0.05, BOOT_T + 0.2, BOOT_R + 0.05)
    return [plug_pocket(), bore, well, channel, boot]


def neighbour_relief():
    """The connector of the next head's plug leans over into this one. The bay
    starts a little low so that it also swallows the top of that insulator."""
    return [plug_tube(55.4, BOOT_T + 0.2, BOOT_R + 0.05).moved(bd.Location((0, 0, -BANK_PITCH)))]


def hole_cutters():
    out = [cyl((DECK_X - 8, y, z), (FACE_X + 20, y, z), S.STUD_HOLE_R) for y, z in S.STUD_YZ]
    for side in S.SIDES:
        v = S.SIDES[side]
        ex, ey, _ = v["port_exit"]
        sy = 1 if ey > 0 else -1
        for z in v["port_stud_z"]:
            out.append(revolve_profile(
                [(-3, 0), (-3, 4.9), (0.0, 4.9), (0.85, 4.05), (14.2, 4.05), (15.2, 1.4), (15.2, 0)],
                (ex, ey, z), (0, -sy, 0)))
    for _, y, z in S.CAM_NUT_POS:
        out.append(revolve_profile([(-1, 0), (-1, 4.8), (0.8, 4.05), (12.0, 4.05), (13.0, 1.4), (13.0, 0)],
                                   (FACE_X, y, z), (-1, 0, 0)))
    return out


def cylx(y, z, r, x0, x1):
    return cyl((x0, y, z), (x1, y, z), r)


def deck_pocket():
    """As-cast recess in the cam housing face, leaving machined lands around it."""
    tool = box(FACE_X - 2.4, FACE_X + 2, -44.8, 44.8, -43, 43)
    keep = [cylx(y, z, 12.4, 250, 270) for y, z in S.STUD_YZ]
    keep += [cylx(y, z, 8.6, 250, 270) for _, y, z in S.CAM_NUT_POS]
    keep += [cyl(along(side, 30), along(side, 80), 23.0) for side in S.SIDES]
    # a cross of stiffening ribs with a central boss
    keep += [box(250, 270, -3.0, 3.0, -50, 50), box(250, 270, -50, 50, -3.0, 3.0), cylx(0, 0, 10.0, 250, 270)]
    cells = []
    for cell in _solids(tool.cut(*keep)):
        if cell.volume < 150:
            continue
        out = safe_fillet(cell, cell.edges().filter_by(bd.Axis.X), 2.4)
        cells.append(out)
    return cells


def fin_bridges():
    """Small cast ties between neighbouring fins, staggered, just below the tips."""
    out = []

    def web(y0, y1, z0, z1, first, last):
        out.append(box(FIN_X[first], FIN_X[last], min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1)))

    for y, sz, first, last in (
            (-9.0, 1, 1, 3), (-19.0, 1, 5, 7), (-28.0, 1, 3, 5),
            (12.0, -1, 2, 4), (-15.0, -1, 5, 7), (-13.0, -1, 0, 2)):
        web(y - 0.7, y + 0.7, sz * 46.0, sz * 56.2, first, last)
    web(-66.0, -56.0, -38.7, -37.3, 2, 4)
    web(-66.0, -56.0, -38.7, -37.3, 5, 6)
    web(54.0, 63.0, 22.3, 23.7, 3, 5)
    return out


def sensor_boss():
    """Temperature-sender boss on the flank (blind tapping)."""
    y, x = 17.0, 238.2
    boss = revolve_profile([(0, 0), (0, 9.0), (9.0, 7.4), (13.4, 7.4), (14.0, 6.8), (14.0, 0)],
                           (x, y, -43.8), (0, 0, -1))
    hole = revolve_profile([(-1, 0), (-1, 5.0), (0.0, 5.0), (0.9, 4.0), (9.0, 4.0), (10.6, 1.4), (10.6, 0)],
                           (x, y, -57.8), (0, 0, 1))
    return boss, hole


def casting():
    body = core()
    fins = [fin(x) for x in FIN_X]
    boss, hole = sensor_boss()
    body = check(one(body.fuse(*fins, *fin_bridges(), boss), "core + fins"), "core + fins")
    envelope = box(DECK_X, 290, -FLANGE_FACE, FLANGE_FACE, -57.8, 57.8)
    body = one(body & envelope, "envelope")
    body = check(one(body - over_face_cutter(), "over face"), "over face")
    body = check(one(body - chamber_void(), "chamber"), "chamber")
    body = check(one(body.fuse(*[seat_land(s) for s in S.SIDES]), "seat lands"), "seat lands")

    cuts = []
    for side in S.SIDES:
        cuts += valve_cutters(side)
    body = check(one(body.cut(*cuts), "valve cuts"), "valve cuts")
    for side in S.SIDES:
        port, exit_ = port_cutter(side)
        body = check(one(body.cut(port, exit_), f"port {side}"), f"port {side}")
    body = check(one(body.cut(*plug_cutters()), "plug"), "plug")
    body = check(one(body.cut(*neighbour_relief()), "neighbour plug relief"), "neighbour plug relief")
    body = check(one(body.cut(*hole_cutters(), hole), "holes"), "holes")
    body = check(one(body.cut(*deck_pocket()), "deck pocket"), "deck pocket")
    return body


def machined_skins(body):
    """Split thin bright skins off the machined faces. Returns (cast, skins)."""
    t = 0.12
    tools = []
    tools.append(box(DECK_X - 1, DECK_X + t, -90, 90, -70, 70))
    face = box(FACE_X - t, FACE_X + 0.5, -90, 90, -70, 70)
    face = one(face.cut(*[cyl(along(s, 20), along(s, 80), 19.3) for s in S.SIDES]), "face skin tool")
    tools.append(face)
    tools.append(box(150, 300, FLANGE_FACE - t, FLANGE_FACE + 1, -70, 70))
    tools.append(box(150, 300, -FLANGE_FACE - 1, -FLANGE_FACE + t, -70, 70))
    top = S.SPRING_SEAT_S[0]
    for side in S.SIDES:
        tools.append(cyl(along(side, top - t), along(side, top + 0.5), 18.4))
    skins = []
    for tool in tools:
        skins += [s for s in _solids(body & tool) if s.volume > 0.5]
    cast = check(one(body.cut(*tools), "cast body"), "cast body")
    return cast, skins


# ------------------------------------------------------------ small parts
def guide(side):
    f, d = valve_frame(side)
    s0, s1 = S.GUIDE_S
    ri, ro = S.VALVE_STEM_R + 0.04, S.GUIDE_R
    profile = [
        (s0, ri + 0.45), (s0, 5.35), (s0 + 0.5, 5.75), (s0 + 4.2, ro),
        (s1 - 0.8, ro), (s1, ro - 0.8), (s1, ri + 0.45), (s1 - 0.45, ri),
        (s0 + 0.45, ri),
    ]
    return revolve_profile(profile, f, d)


def seat(side):
    """Pressed-in seat ring: (ring body, bright 45 degree contact band)."""
    f, d = valve_frame(side)
    r = S.SIDES[side]["head_r"]
    ro = r + 1.57
    cone = lambda s: r - (s - 1.2) + 0.05            # valve face + 0.05
    s0, s1 = 1.22, 5.97
    throat = r - 3.45
    full = revolve_profile([
        (s0, cone(s0)), (s0, ro - 0.3), (s0 + 0.3, ro), (s1 - 0.8, ro), (s1, ro - 0.8),
        (s1, throat + 0.05), (5.4, throat), (4.7, throat),
    ], f, d)
    band = revolve_profile([
        (1.5, cone(1.5)), (1.5, cone(1.5) + 0.32), (4.35, cone(4.35) + 0.32), (4.35, cone(4.35)),
    ], f, d)
    ring = one(full - band, f"seat {side} ring")
    band = one(full & band, f"seat {side} band")
    return ring, band


def sawtooth(pts, a, b, r_root, r_crest, pitch=1.25):
    """Appends (s, r) V-thread grooves between a and b to a revolve profile."""
    s = a
    while s + pitch <= b + 1e-6:
        pts.extend([(s, r_root), (s + 0.5 * pitch, r_crest)])
        s += pitch
    pts.append((s, r_root))


def port_stud():
    """M8 stud lying along +Y: s = 0 at the bottom of the hole, 14 buried."""
    r, rr = 4.0, 3.45
    pts = [(0.0, 0.0), (0.0, 2.9)]
    sawtooth(pts, 0.7, 7.5, rr, r, 1.6)
    pts.extend([(13.6, 3.9), (17.4, 3.9)])
    sawtooth(pts, 17.9, 30.9, rr, r, 1.6)
    pts.extend([(32.0, 2.7), (32.0, 0.0)])
    return revolve_profile(pts, (0, 0, 0), (0, 1, 0))


def spark_plug():
    p, d = plug_axis()
    at = lambda t: add(p, d, t)
    rev = lambda pts: revolve_profile(pts, p, d)
    # local radial frame for the ground strap and the hex flats
    n = vec(d)
    ref = bd.Vector(1, 0, 0)
    u = (ref - n * ref.dot(n)).normalized()
    v = n.cross(u)

    # --- shell: threaded nose, seat, chamfered hex, crimp collar
    face_t, bore_r = 1.6, 4.55
    pts = [(face_t, bore_r), (face_t, 6.05), (face_t + 0.4, 6.4)]
    sawtooth(pts, face_t + 0.9, 16.4, 6.35, 6.98, 1.2)
    pts += [(16.7, 6.35), (16.9, 6.6), (19.9, 6.6), (19.9, 9.05), (20.4, 9.55), (21.2, 9.55),
            (21.2, 7.85), (28.6, 7.85), (28.6, 7.7), (29.3, 7.7), (29.9, 7.15), (30.9, 7.15), (31.8, 6.5), (31.8, bore_r)]
    shell = rev(pts)
    af = 16.0                          # compact (5/8 in) hex: the head studs are close
    r_hex = af / math.sqrt(3)
    corners = [vec(at(21.0)) + u * (r_hex * math.cos(math.pi / 3 * i)) + v * (r_hex * math.sin(math.pi / 3 * i))
               for i in range(6)]
    hexa = bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(corners, close=True)), n * 7.8)
    hexa = one(hexa & rev([(21.0, 0), (21.0, 8.3), (21.8, 9.3), (28.0, 9.3), (28.8, 8.3), (28.8, 0)]), "hex")
    hexa = one(hexa - cyl(at(18), at(34), bore_r), "hex bore")
    shell = check(one(shell + hexa, "plug shell"), "plug shell")

    gasket = rev([(18.02, 6.65), (18.02, 8.75), (18.35, 9.4), (18.8, 9.5), (19.25, 9.1), (19.45, 8.7),
                  (19.7, 9.15), (19.87, 8.85), (19.87, 6.65)])

    # --- insulator: firing nose, sealed middle, corrugated top
    ins = [(0.85, 1.28), (0.85, 1.85), (6.2, 4.0), (8.0, 4.5), (31.83, 4.5), (31.83, 5.9), (32.5, 6.6),
           (35.2, 6.6), (36.4, 5.15)]
    s = 36.8
    for _ in range(5):
        ins += [(s, 4.5), (s + 0.75, 5.2), (s + 1.7, 5.05), (s + 2.15, 4.5)]
        s += 2.5
    ins += [(49.6, 4.45), (50.5, 4.1), (51.2, 3.5), (51.2, 1.28)]
    insulator = rev(ins)

    electrode = rev([(0.0, 0), (0.0, 1.0), (0.2, 1.25), (8.0, 1.25), (8.0, 0)])
    terminal = rev([(51.23, 0), (51.23, 3.1), (51.9, 3.1), (52.05, 2.55), (52.35, 3.1), (52.65, 3.1),
                    (52.8, 2.55), (53.1, 3.0), (53.35, 4.15), (54.4, 4.15), (54.8, 3.25), (55.9, 3.25),
                    (56.3, 4.15), (57.4, 4.15), (58.0, 3.4), (58.0, 0)])

    # --- ground strap: bent flat bar from the shell rim over the centre wire
    def P(a, t):
        return vec(at(t)) + u * a - v * 1.3

    edges = [
        bd.Edge.make_line(P(4.75, 1.62), P(6.15, 1.62)),
        bd.Edge.make_line(P(6.15, 1.62), P(6.15, -0.2)),
        bd.Edge.make_three_point_arc(P(6.15, -0.2), P(5.59, -1.54), P(4.25, -2.1)),
        bd.Edge.make_line(P(4.25, -2.1), P(-1.1, -2.1)),
        bd.Edge.make_line(P(-1.1, -2.1), P(-1.1, -0.8)),
        bd.Edge.make_line(P(-1.1, -0.8), P(4.0, -0.8)),
        bd.Edge.make_three_point_arc(P(4.0, -0.8), P(4.53, -0.58), P(4.75, -0.05)),
        bd.Edge.make_line(P(4.75, -0.05), P(4.75, 1.62)),
    ]
    strap = bd.Solid.extrude(bd.Face(bd.Wire(edges)), v * 2.6)

    return [
        Body(shell, "steel_zinc"), Body(gasket, "steel_polished"), Body(insulator, "ceramic"),
        Body(electrode, "steel_polished"), Body(terminal, "steel_polished"), Body(strap, "steel_polished"),
    ]


# ------------------------------------------------------------------ build
def build():
    cast, skins = machined_skins(casting())
    out = [placed("cylinder-head", [Body(cast, "al_cast")] + [Body(s, "al_machined") for s in skins])]
    for side in S.SIDES:
        out.append(placed(f"valve-guide_{side}", (guide(side), "bronze")))
        ring, band = seat(side)
        out.append(placed(f"valve-seat_{side}", [Body(ring, "steel_forged"), Body(band, "steel_polished")]))
    out.append(placed("spark-plug", spark_plug()))
    stud = port_stud()
    for side, v in S.SIDES.items():
        ex, ey, _ = v["port_exit"]
        sy = 1 if ey > 0 else -1
        for k, z in zip("ab", v["port_stud_z"]):
            loc = bd.Location((ex, ey - sy * 14.0, z), (0 if sy > 0 else 180, 0, 0))
            out.append(placed(f"port-stud_{side}-{k}", (stud, "steel_dark"), loc))
    return out
