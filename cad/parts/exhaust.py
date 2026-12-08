"""Exhaust system: two heat exchangers with their header pipes, crossover pipe,
catalytic converter, silencer and tailpipe, with joints, gaskets and hardware.

Engine frame, mm. Both heat exchangers are authored on the right-hand side
(x > 0) and the left one is mirrored across x = 0; their z layouts differ
because the banks are staggered.

Gas path in this model: right bank -> flywheel-end flange -> crossover pipe ->
through the left exchanger (joined by the left bank) -> pulley-end flange ->
catalytic converter -> silencer -> tailpipe.

Interface for the cooling module: each exchanger takes heater air through a
60 mm spigot whose mouth centre is (+/-285, -150, 120), axis (+/-0.766, 0.643, 0).
"""

import math

import build123d as bd
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt, gp_Trsf
from OCP.ShapeFix import ShapeFix_Shape

import layout as L
import spec as S
from lib import Body, cyl, placed, premesh, revolve_profile, vec
from parts.head import flange_outline

V = bd.Vector

# ---------------------------------------------------------------- layout
HE_X, HE_Y = 245.0, -170.0            # exchanger axis (right-hand side)
PORT_X = S.SIDES["ex"]["port_exit"][0]
PORT_FACE_Y = S.SIDES["ex"]["port_exit"][1]                  # -84
PORT_GASKET_T = 1.4
PORT_FLANGE_Y = (PORT_FACE_Y - PORT_GASKET_T, PORT_FACE_Y - PORT_GASKET_T - 8.0)
NECK_RO, NECK_RI = 18.6, 17.0
STUB_DIR = (0.766, 0.643, 0.0)        # heater-air inlet spigot (right side)
STUB_MOUTH = (285.0, -150.0, 120.0)

# Three-bolt joints: face centre of the up-stream flange, normal down-stream.
_A = math.radians(40.0)
JOINT = {
    "xr": ((240.0, -170.0, -196.0), (-math.sin(_A), 0.0, -math.cos(_A))),    # right exchanger -> crossover
    "xl": ((-240.0, -170.0, -196.0), (math.sin(_A), 0.0, -math.cos(_A))),    # left exchanger <- crossover socket
    "ci": ((-254.0, -172.0, 151.0), (0.0, 0.0, 1.0)),                        # left exchanger -> converter
    "co": ((-262.0, -168.0, 288.0), (0.0, 0.0, 1.0)),                        # converter -> silencer
}
# "ci" is turned so that no lug points at the heater inlet; the two crossover
# joints (mirror images) so that no bolt head sits on a primary pipe
JOINT_TURN = {"ci": 60.0, "xr": -7.0, "xl": 7.0}
BOLT_CIRCLE = 33.0
BOLT_ANGLES = (30.0, 150.0, 270.0)
FLANGE_T, JOINT_GASKET_T = 8.0, 1.4
CONV_BRACKET_T = 2.5

CAT_X, CAT_Y = -262.0, -168.0
MUF_Y, MUF_Z, MUF_R = -115.0, 375.0, 74.0
STRAP_X = (-95.0, 120.0)
STRAP_W = 24.0
STRAP_GAP_DEG = -8.0                  # clamp angle: 0 = forward (-Z), -90 = down
EAR_REACH = 12.0                      # clamp screw axis, out from the can
EAR_GAP = 5.4                         # half the opening between a strap's ears


# ---------------------------------------------------------------- helpers
def unit(v):
    return vec(v).normalized()


def tup(v):
    return (v.X, v.Y, v.Z)


def solids_of(x):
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
    ss = sorted(solids_of(x), key=lambda s: -s.volume)
    if not ss:
        raise RuntimeError(f"exhaust: {label}: boolean returned nothing")
    junk = [s.volume for s in ss[1:] if s.volume > 1.0]
    if junk:
        print(f"  exhaust: {label}: dropped {len(junk)} loose solids {[round(v, 1) for v in junk[:6]]}")
    return ss[0]


def fuse(parts, label):
    """Union of overlapping parts into one solid. OpenCascade sometimes fails on
    a many-argument union of thin plates and lofts, so fall back to one at a
    time (parts must then be listed so that each touches what came before)."""
    if len(parts) == 1:
        return parts[0]
    ss = sorted(solids_of(parts[0].fuse(*parts[1:])), key=lambda s: -s.volume)
    if ss and ss[0].is_valid and sum(s.volume for s in ss[1:]) < 1.0:
        return ss[0]
    cur, waiting = parts[0], list(parts[1:])
    while waiting:
        for i, p in enumerate(waiting):
            ss = sorted(solids_of(cur.fuse(p)), key=lambda s: -s.volume)
            if len(ss) == 1 and ss[0].is_valid and ss[0].volume >= cur.volume - 1.0:
                cur = ss[0]
                waiting.pop(i)
                break
        else:
            print(f"  exhaust: {label}: {len(waiting)} parts would not join")
            break
    return cur


def repair(shape, label):
    """Heal the odd slightly-broken face a boolean on a lofted shell leaves."""
    if shape.is_valid:
        return shape
    fixer = ShapeFix_Shape(shape.wrapped)
    fixer.Perform()
    fixed = one(bd.Shape.cast(fixer.Shape()), label)
    if not fixed.is_valid:
        print(f"  exhaust: {label}: INVALID solid")
    return fixed


def cut(a, cutters, label):
    return repair(one(a.cut(*cutters), label), label)


def bent_path(points, radii):
    """Wire along a polyline with each corner replaced by a tangent arc.
    radii: one number, or one per interior corner."""
    pts = [vec(p) for p in points]
    if not isinstance(radii, (list, tuple)):
        radii = [radii] * (len(pts) - 2)
    edges, last = [], pts[0]
    for i in range(1, len(pts) - 1):
        p = pts[i]
        a, b = (p - pts[i - 1]).normalized(), (pts[i + 1] - p).normalized()
        turn = math.acos(max(-1.0, min(1.0, a.dot(b))))
        if turn < 1e-3:
            continue
        R = radii[i - 1]
        t = R * math.tan(turn / 2)
        t1, t2 = p - a * t, p + b * t
        inward = (b - a).normalized()
        centre = p + inward * (R / math.cos(turn / 2))
        mid = centre - inward * R
        if (t1 - last).length > 1e-4:
            edges.append(bd.Edge.make_line(last, t1))
        edges.append(bd.Edge.make_three_point_arc(t1, mid, t2))
        last = t2
    if (pts[-1] - last).length > 1e-4:
        edges.append(bd.Edge.make_line(last, pts[-1]))
    return bd.Wire(edges)


def pipe(points, radii, r_out, r_in=0.0, label="pipe"):
    """Round tube along a bent polyline, built from exact cylinders and tori
    (these tessellate far lighter than a swept surface)."""
    path = bent_path(points, radii)
    segments = []
    for edge in path.edges():
        a, b = edge.position_at(0), edge.position_at(1)
        tan = edge.tangent_at(0)
        plane = bd.Plane(origin=a, z_dir=tan)
        outer = bd.Wire([bd.Edge.make_circle(r_out, plane)])
        face = bd.Face(outer, [bd.Wire([bd.Edge.make_circle(r_in, plane)])]) if r_in > 0 else bd.Face(outer)
        if edge.geom_type == bd.GeomType.LINE:
            segments.append(bd.Solid.extrude(face, b - a))
            continue
        centre = edge.arc_center
        angle = math.degrees(edge.length / edge.radius)
        axis = (a - centre).cross(tan).normalized()
        segments.append(bd.Solid.revolve(face, angle, bd.Axis(centre, axis)))
    return fuse(segments, label)


def ring(origin, axis, profile):
    """Solid of revolution; profile is [(s, r)] along `axis` from `origin`."""
    return revolve_profile(profile, origin, axis)


def weld(origin, axis, r, size):
    """Fillet weld round a pipe of radius r, standing on the face at `origin`
    and running `size` along `axis`."""
    return ring(origin, axis, [(0.0, r - 0.5), (0.0, r + size), (size * 1.35, r - 0.5)])


def sector(origin, axis, e0, s0, s1, r0, r1, a0, a1):
    """Part-ring: axial s0..s1, radial r0..r1, from angle a0 to a1 (degrees,
    right-handed about `axis`, measured from direction e0)."""
    o, n = vec(origin), unit(axis)
    e = vec(e0)
    e = (e - n * e.dot(n)).normalized()
    f = n.cross(e)
    ea = e * math.cos(math.radians(a0)) + f * math.sin(math.radians(a0))
    pts = [o + n * s0 + ea * r0, o + n * s1 + ea * r0, o + n * s1 + ea * r1, o + n * s0 + ea * r1]
    face = bd.Face(bd.Wire.make_polygon(pts, close=True))
    return bd.Solid.revolve(face, a1 - a0, bd.Axis(o, n))


def hull_outline(circles, z):
    """Closed outline round circles [(x, y, r)] listed counter-clockwise,
    joined by straight tangents, in the plane Z = z."""
    n = len(circles)
    joins = []
    for i in range(n):
        ax, ay, ar = circles[i]
        bx, by, br = circles[(i + 1) % n]
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length
        c = (ar - br) / length
        w = math.sqrt(1 - c * c)
        nx, ny = c * ux + w * uy, c * uy - w * ux
        joins.append(((ax + ar * nx, ay + ar * ny), (bx + br * nx, by + br * ny)))
    edges = []
    for i, (cx, cy, r) in enumerate(circles):
        start, end = joins[i - 1][1], joins[i][0]
        a0 = math.atan2(start[1] - cy, start[0] - cx)
        sweep = (math.atan2(end[1] - cy, end[0] - cx) - a0) % (2 * math.pi)
        if sweep > 1e-4:
            mid = (cx + r * math.cos(a0 + sweep / 2), cy + r * math.sin(a0 + sweep / 2))
            edges.append(bd.Edge.make_three_point_arc(V(*start, z), V(*mid, z), V(*end, z)))
        edges.append(bd.Edge.make_line(V(*joins[i][0], z), V(*joins[i][1], z)))
    return bd.Wire(edges)


def joint_plane(key, mirrored_right=False):
    """Local frame of a three-bolt joint: z = down-stream normal, y = up."""
    c, n = JOINT[key]
    if mirrored_right:       # the same joint expressed on the right-hand side
        c, n = (-c[0], c[1], c[2]), (-n[0], n[1], n[2])
    up = V(0, 1, 0)
    x = up.cross(vec(n))
    # the turn is applied after mirroring: "ci"'s lugs are symmetric left to right
    a = math.radians(JOINT_TURN.get(key, 0.0))
    x = x * math.cos(a) + vec(n).cross(x) * math.sin(a)
    return bd.Plane(origin=c, x_dir=x, z_dir=n)


def jpt(plane, x, y, s):
    """Point in a joint frame."""
    return tup(plane.origin + plane.x_dir * x + plane.y_dir * y + plane.z_dir * s)


def bolt_xy(angle):
    a = math.radians(angle)
    return BOLT_CIRCLE * math.cos(a), BOLT_CIRCLE * math.sin(a)


def tri_prism(s0, s1, grow=0.0):
    """Three-lobe flange outline extruded in joint-local coordinates."""
    circles = []
    for a in BOLT_ANGLES:
        x, y = bolt_xy(a)
        circles += [(x, y, 9.5 + grow), (0.0, 0.0, 27.0 + grow)]
    return bd.Solid.extrude(bd.Face(hull_outline(circles, s0)), V(0, 0, s1 - s0))


def tri_flange(s0, s1, bore, label):
    body = tri_prism(s0, s1)
    holes = [cyl((0, 0, s0 - 1), (0, 0, s1 + 1), bore)]
    holes += [cyl((*bolt_xy(a), s0 - 1), (*bolt_xy(a), s1 + 1), 4.4) for a in BOLT_ANGLES]
    return cut(body, holes, label)


def joint_gasket(bore):
    g = tri_flange(0.0, JOINT_GASKET_T, bore, "joint gasket")
    # a pressed sealing bead round the bore
    bead = ring((0, 0, 0), (0, 0, 1), [(0.0, bore), (0.0, bore + 3.0), (JOINT_GASKET_T, bore + 2.0),
                                       (JOINT_GASKET_T, bore)])
    return fuse([g, bead], "joint gasket")


# ---------------------------------------------------------------- hardware
def chamfered_hex(af, h, z0=0.0, chamfer=0.9, both=True):
    """Hex with chamfered corners along +Z; flats face +/-Y."""
    rc = af / math.sqrt(3)
    pts = [V(rc * math.cos(math.pi / 3 * i), rc * math.sin(math.pi / 3 * i), z0) for i in range(6)]
    hexa = bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(pts, close=True)), V(0, 0, h))
    r0 = af / 2
    prof = [(z0, 0.0), (z0, r0 if both else rc + 0.2)]
    if both:
        prof.append((z0 + chamfer, rc + 0.2))
    prof += [(z0 + h - chamfer, rc + 0.2), (z0 + h, r0), (z0 + h, 0.0)]
    return one(hexa & revolve_profile(prof, (0, 0, 0), (0, 0, 1)), "hex")


def threads(pts, a, b, r_root, r_crest, pitch=1.25):
    s = a
    while s + pitch <= b + 1e-6:
        pts.extend([(s, r_root), (s + 0.5 * pitch, r_crest)])
        s += pitch
    pts.append((s, r_root))


def hex_bolt(af, head_h, r, length, thread_len=0.0, pitch=1.25):
    """Head from z = -head_h to 0, shank along +Z."""
    head = chamfered_hex(af, head_h, -head_h, both=False)
    pts = [(-0.6, 0.0), (-0.6, af / 2 - 0.3), (0.0, af / 2 - 0.3), (0.0, r)]
    if thread_len:
        start = length - thread_len
        pts.append((start, r))
        threads(pts, start + 0.4, length - 1.4, r - 0.55, r, pitch)
    pts += [(length - 1.0, r), (length, r - 0.9), (length, 0.0)]
    shank = revolve_profile(pts, (0, 0, 0), (0, 0, 1))
    return premesh(fuse([head, shank], "bolt"), 0.4)


def lock_nut(af=13.0, bore=4.05):
    """All-metal self-locking nut, seating face at z = 0."""
    body = chamfered_hex(af, 6.0, 0.0, both=True)
    collar = revolve_profile([(5.9, 0.0), (5.9, 5.9), (7.3, 5.6), (8.0, 4.9), (8.0, 0.0)], (0, 0, 0), (0, 0, 1))
    nut = fuse([body, collar], "lock nut")
    return premesh(cut(nut, [cyl((0, 0, -1), (0, 0, 10), bore)], "lock nut bore"), 0.4)


def port_nut():
    """Plain flanged M8 exhaust nut for the port stud, seating face at z = 0."""
    body = chamfered_hex(12.0, 8.0, 0.0, both=True)
    return premesh(cut(body, [cyl((0, 0, -1), (0, 0, 10), 4.05)], "port nut bore"), 0.4)


def barrel_nut():
    """Long round socket-head nut (hex recess in the end) for the other stud."""
    body = revolve_profile([(0.0, 0.0), (0.0, 5.7), (0.6, 6.2), (11.8, 6.2), (13.0, 5.2), (13.0, 0.0)],
                           (0, 0, 0), (0, 0, 1))
    recess = bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(
        [V(3.8 * math.cos(math.pi / 3 * i), 3.8 * math.sin(math.pi / 3 * i), 9.4) for i in range(6)], close=True)),
        V(0, 0, 5.0))
    groove = ring((0, 0, 0), (0, 0, 1), [(7.6, 5.5), (8.0, 5.5), (8.4, 5.5), (8.4, 7.0), (7.6, 7.0)])
    return premesh(cut(body, [cyl((0, 0, -1), (0, 0, 9.4), 4.05), recess, groove], "barrel nut"), 0.4)


def port_gasket():
    """In the cylinder frame (spec.py)."""
    face = bd.Face(flange_outline("ex")).moved(bd.Location((0, PORT_FACE_Y, 0)))
    g = bd.Solid.extrude(face, V(0, -PORT_GASKET_T, 0))
    ex, _, ez = S.SIDES["ex"]["port_exit"]
    holes = [cyl((ex, -80, ez), (ex, -90, ez), 17.6)]
    holes += [cyl((ex, -80, z), (ex, -90, z), 4.3) for z in S.SIDES["ex"]["port_stud_z"]]
    return premesh(cut(g, holes, "port gasket"), 0.3)


# ---------------------------------------------------------- heat exchanger
# The jacket is turned from lines and end radii only: exact cylinders, cones and
# tori shade cleanly, and the shallow steps read as pressed swage lines.
END_SHIFT = 6.0                 # the pulley end sits this much nearer the engine
END_R = 36.0

JACKETS = {  # main flats (z from, z to, radius); then the shifted pulley-end can
    "R": {"z0": -122.0, "flats": ((-105.0, -80.0, 41.5), (-52.0, -30.0, 38.0), (2.0, 30.0, 41.5), (60.0, 80.0, 38.0)),
          "end": (102.0, 148.0)},
    "L": {"z0": -162.0, "flats": ((-145.0, -118.0, 41.5), (-90.0, -68.0, 38.0), (-36.0, -8.0, 41.5), (24.0, 70.0, 38.0)),
          "end": (92.0, 142.0)},
}


def _dome(z_face, inward, r, corner):
    """Rounded edge from an end face (at z_face) up to a flat of radius r."""
    pt = lambda f: (z_face + inward * corner * (1 - math.cos(f)), r - corner + corner * math.sin(f))
    return (pt(0), pt(math.pi / 4), pt(math.pi / 2))


def _turn(cx, segments, label):
    """Revolve a chain of (z, r) lines (pairs) and arcs (triples) about x = cx."""
    P = lambda p: V(cx + p[1], HE_Y, p[0])
    edges = []
    for seg in segments:
        if len(seg) == 2:
            edges.append(bd.Edge.make_line(P(seg[0]), P(seg[1])))
        else:
            edges.append(bd.Edge.make_three_point_arc(P(seg[0]), P(seg[1]), P(seg[2])))
    za, zb = segments[0][0][0], segments[-1][-1][0]
    start, end = segments[0][0], segments[-1][-1]
    edges += [bd.Edge.make_line(P(end), P((zb, 0.0))), bd.Edge.make_line(P((zb, 0.0)), P((za, 0.0))),
              bd.Edge.make_line(P((za, 0.0)), P(start))]
    solid = bd.Solid.revolve(bd.Face(bd.Wire(edges)), 360.0, bd.Axis((cx, HE_Y, 0), (0, 0, 1)))
    if not solid.is_valid:
        print(f"  exhaust: {label} INVALID")
    return solid


def jacket(side):
    """(solids, outline) where outline is [(z, width outboard, width inboard)]."""
    spec = JACKETS[side]
    z0, flats, (zs, z1) = spec["z0"], spec["flats"], spec["end"]
    r_first, r_last = flats[0][2], flats[-1][2]
    zf = flats[0][0]
    nose = [(z0, r_first - 15.0), (z0 + 4.0, r_first - 5.0), (zf, r_first)]
    main = [(nose[0], nose[1]), (nose[1], nose[2])]
    for i, (a, b, r) in enumerate(flats):
        main.append(((a, r), (b, r)))
        if i + 1 < len(flats):
            main.append(((b, r), (flats[i + 1][0], flats[i + 1][2])))
    zm = flats[-1][1]
    cx = HE_X - END_SHIFT
    circle = lambda x, z, r: bd.Wire([bd.Edge.make_circle(r, bd.Plane(origin=(x, HE_Y, z)))])
    shoulder = bd.Solid.loft([circle(HE_X, zm, r_last), circle(cx, zs, END_R)], True)
    corner = 12.0
    tip = _dome(z1, -1.0, END_R, corner)
    end = [((zs, END_R), (z1 - corner, END_R)), (tip[2], tip[1], tip[0])]
    solids = [_turn(HE_X, main, f"jacket {side}"), shoulder, _turn(cx, end, f"jacket end {side}")]

    outline = [(z, r, r) for z, r in nose]
    for a, b, r in flats:
        outline += [(a, r, r), (b, r, r)]
    outline = [p for i, p in enumerate(outline) if i == 0 or p[0] > outline[i - 1][0] + 0.5]
    outline += [(z, END_R - END_SHIFT, END_R + END_SHIFT) for z in (zs, z1 - corner)]
    outline += [(z, r - END_SHIFT, r + END_SHIFT) for z, r in (tip[1], tip[0])]
    return solids, outline


def seam(sections):
    """Rolled seam where the two stamped jacket halves are folded together."""
    z0, z1 = sections[0][0], sections[-1][0]
    out = []
    for lip, t in ((5.2, 2.4), (3.0, 4.2)):
        pts = [(HE_X + sections[0][1] * 0.55, z0 - lip)]
        pts += [(HE_X + wo + lip, z) for z, wo, wi in sections]
        pts += [(HE_X + sections[-1][1] * 0.55, z1 + lip), (HE_X - sections[-1][2] * 0.55, z1 + lip)]
        pts += [(HE_X - wi - lip, z) for z, wo, wi in reversed(sections)]
        pts += [(HE_X - sections[0][2] * 0.55, z0 - lip)]
        wire = bd.Wire.make_polygon([V(x, HE_Y - t / 2, z) for x, z in pts], close=True)
        out.append(bd.Solid.extrude(bd.Face(wire), V(0, t, 0)))
    return out


def width_at(sections, z, index):
    for a, b in zip(sections, sections[1:]):
        if a[0] <= z <= b[0]:
            u = (z - a[0]) / (b[0] - a[0])
            return a[index] + (b[index] - a[index]) * u
    return sections[-1][index]


def crimps(sections, zs):
    """Little folded tabs that lock the seam, as on a pressed jacket."""
    out = []
    for z in zs:
        wo, wi = width_at(sections, z, 1), width_at(sections, z, 2)
        for u in (wo + 3.6, -wi - 3.6):
            out.append(bd.Solid.make_box(2.6, 5.4, 9.0, bd.Plane(origin=(HE_X + u - 1.3, HE_Y - 2.7, z - 4.5))))
    return out


def header(pz, toward):
    """One header pipe: port flange, weld, bent tube down into the jacket.

    `toward` is +1 / -1: the way (in z) the pipe turns as it dives in."""
    turn = math.radians(42.0)
    h = unit((0.34, 0.0, toward * 0.94))
    y0 = PORT_FLANGE_Y[1]
    start = V(PORT_X, y0 + 3.0, pz)
    R = 34.0
    corner = V(PORT_X, y0 - 5.0 - R * math.tan(turn / 2), pz)
    out_dir = V(0, -math.cos(turn), 0) + h * math.sin(turn)
    end = corner + out_dir * 58.0
    tube = pipe([tup(start), tup(corner), tup(end)], R, NECK_RO, 0.0, "header")
    below = bd.Solid.make_box(120.0, 60.0, 200.0, bd.Plane(origin=(PORT_X - 60.0, HE_Y - 46.0, pz - 100.0)))
    bore = cyl((PORT_X, PORT_FACE_Y, pz), (PORT_X, y0 - 11.0, pz), NECK_RI)
    tube = cut(tube, [below, bore], "header")

    face = bd.Face(flange_outline("ex")).moved(bd.Location((0, PORT_FLANGE_Y[0], pz - S.SIDES["ex"]["port_exit"][2])))
    flange = bd.Solid.extrude(face, V(0, PORT_FLANGE_Y[1] - PORT_FLANGE_Y[0], 0))
    ex, _, ez = S.SIDES["ex"]["port_exit"]
    holes = [cyl((ex, -80, pz), (ex, -100, pz), NECK_RI)]
    holes += [cyl((ex, -80, pz + z - ez), (ex, -100, pz + z - ez), 4.3) for z in S.SIDES["ex"]["port_stud_z"]]
    flange = cut(flange, holes, "port flange")
    flange_weld = weld((PORT_X, y0, pz), (0, -1, 0), NECK_RO, 1.4)

    # pressed socket where the pipe meets the top of the jacket
    tangent_end = corner + out_dir * (R * math.tan(turn / 2))
    entry = tangent_end + out_dir * ((tangent_end.Y - (HE_Y + 39.5)) / math.cos(turn))
    collar = ring(tup(entry - out_dir * 7.0), tup(out_dir), [
        (0.0, NECK_RO - 0.6), (0.0, NECK_RO + 0.6), (3.0, NECK_RO + 2.5), (13.0, NECK_RO + 2.5),
        (13.0, NECK_RO - 0.6)])
    return tube, flange, flange_weld, collar


STUB_NECK = 22.0


def heater_stub(mouth, axis, r, length):
    """Flared, beaded spigot for a heater hose; returns (solid, bore cutter)."""
    m, n = vec(mouth), unit(axis)
    base = m - n * length
    wall = 1.6
    stub = ring(tup(base), tup(n), [
        (0.0, STUB_NECK - wall), (0.0, STUB_NECK), (length - 12.5, STUB_NECK), (length - 8.5, r + 2.0),
        (length - 6.0, r + 2.0), (length - 3.5, r), (length - 1.0, r), (length, r - 0.6), (length, r - wall),
        (length - 8.0, r - wall), (length - 12.5, STUB_NECK - wall)])
    # a hair under the spigot's bore: coincident cylinders upset OpenCascade
    bore = cyl(tup(m - n * (length - 8.0)), tup(m - n * 6.0), STUB_NECK - wall - 0.25)
    return stub, bore


def horn(z):
    """Heated-air outlet at the flywheel end: a waisted, flared spigot."""
    base = V(HE_X + 8.0, HE_Y + 12.0, z)
    d = unit((0.62, 0.62, -0.48))
    return ring(tup(base), tup(d), [
        (0.0, 21.5), (0.0, 23.4), (30.0, 20.6), (47.0, 23.6), (50.0, 27.4), (52.4, 27.4), (52.4, 24.6),
        (30.0, 18.9)])


def exchanger(side):
    """Returns the bodies of one heat exchanger in the engine frame."""
    cyls = (4, 5, 6) if side == "R" else (1, 2, 3)
    ports = [L.to_engine(n, S.SIDES["ex"]["port_exit"])[2] for n in cyls]
    toward = -1.0 if side == "R" else 1.0          # towards that bank's collector
    shells, sections = jacket(side)
    inlet, inlet_bore = heater_stub(STUB_MOUTH, STUB_DIR, 30.0, 44.0)
    # open the jacket under the heater inlet before the pipes go in, so the
    # exhaust pipe is what you see down the spigot
    shells[2] = cut(shells[2], [inlet_bore], f"jacket {side} inlet")
    seams = seam(sections)
    main, necks, welds, flanges, studs = list(shells), [], [], [], []
    zs = (-96, -44, 6, 56) if side == "R" else (-134, -80, -26, 28, 76)
    main += crimps(sections, zs)
    for pz in ports:
        tube, flange, flange_weld, collar = header(pz, toward)
        necks.append(tube)
        flanges += [flange, collar]
        welds.append(flange_weld)

    # heater air: inlet spigot at the pulley end, flared outlet at the flywheel end
    outlet = horn(-84.0 if side == "R" else -132.0)
    # the seam stops where the inlet spigot passes through it
    m, n = vec(STUB_MOUTH), unit(STUB_DIR)
    footprint = cyl(tup(m - n * 52.0), tup(m + n * 8.0), STUB_NECK - 0.6)
    main += [one(plate - footprint, f"seam {side}") for plate in seams]
    main += [inlet, outlet]

    plane = joint_plane("xr")                      # flywheel-end joint, right-hand copy
    flange_bore = 22.0
    end_flange = tri_flange(-FLANGE_T, 0.0, flange_bore, "exchanger flange").moved(plane.location)
    main.append(end_flange)
    welds.append(weld(jpt(plane, 0, 0, -FLANGE_T), tup(-plane.z_dir), 23.8, 2.4))
    bores = [cyl(jpt(plane, 0, 0, -13.0), jpt(plane, 0, 0, 1.0), 20.4)]

    if side == "R":
        # three primaries leave the jacket and merge into the joint flange
        beyond = bd.Solid.make_box(120.0, 120.0, 40.0, bd.Plane(origin=(-60.0, -60.0, -3.0))).moved(plane.location)
        for du, dv, ox, oy in ((8.0, 16.0, 0.0, 7.0), (-14.5, -9.0, 6.6, -4.4), (14.5, -9.0, -6.6, -4.4)):
            end = vec(jpt(plane, ox, oy, -1.0))
            pts = [(HE_X + du, HE_Y + dv, -104.0), (HE_X + du, HE_Y + dv, -141.0), tup(end)]
            main.append(one(pipe(pts, 42.0, 14.0, 0.0, "primary") - beyond, "primary end"))
            welds.append(weld((HE_X + du, HE_Y + dv, -123.0), (0, 0, -1), 14.0, 3.0))
        main.append(ring(jpt(plane, 0, 0, -22.0), tup(plane.z_dir),
                         [(0.0, 0.0), (0.0, 20.0), (14.5, 25.0), (18.0, 25.0), (18.0, 0.0)]))
    else:
        # the right bank's gas comes in here and runs through to the pulley end
        end = vec(jpt(plane, 0, 0, -4.0))
        corner = end - plane.z_dir * 25.0
        main.append(pipe([(corner.X, HE_Y, -128.0), tup(corner), tup(end)], 33.0, 22.0, 0.0, "left inlet"))
        welds.append(weld((corner.X, HE_Y, -163.0), (0, 0, -1), 22.0, 3.0))
        out_plane = joint_plane("ci", mirrored_right=True)
        cx, cy, cz = tup(out_plane.origin)
        main.append(tri_flange(-FLANGE_T, 0.0, flange_bore, "outlet flange").moved(out_plane.location))
        main.append(pipe([(HE_X, cy, 102.0), (HE_X, cy, 117.0), (cx, cy, 134.0), (cx, cy, cz - 4.0)],
                         30.0, 23.0, 0.0, "left outlet"))
        welds.append(weld((cx, cy, cz - FLANGE_T), (0, 0, -1), 23.0, 1.6))
        bores.append(cyl((cx, cy, cz - 14.0), (cx, cy, cz + 1.0), 21.0))
        # the converter joint uses studs fixed in this flange: a bolt head
        # behind it would sit inside the heater inlet
        for a in BOLT_ANGLES:
            x, y = bolt_xy(a)
            studs.append(ring(jpt(out_plane, x, y, -FLANGE_T), (0, 0, 1),
                              [(0.0, 0.0), (0.0, 3.95), (25.4, 3.95), (26.4, 3.0), (26.4, 0.0)]))

    body = fuse(main, f"exchanger {side}")
    body = cut(body, bores, f"exchanger {side} bores")
    if side == "L":
        body = body.mirror(bd.Plane.YZ)
        flanges = [s.mirror(bd.Plane.YZ) for s in flanges]
        necks = [s.mirror(bd.Plane.YZ) for s in necks]
        welds = [s.mirror(bd.Plane.YZ) for s in welds]
        studs = [s.mirror(bd.Plane.YZ) for s in studs]
    out = [Body(premesh(body, 0.3), "steel_exhaust"),
           Body(premesh(bd.Compound(flanges), 0.3), "steel_exhaust"),
           Body(premesh(bd.Compound(necks), 0.3), "steel_valve_hot"),
           Body(premesh(bd.Compound(welds), 0.4), "steel_forged")]
    if studs:
        out.append(Body(premesh(bd.Compound(studs), 0.4), "steel_dark"))
    return out


# ------------------------------------------------------------ crossover pipe
def crossover():
    pr, pl = joint_plane("xr"), joint_plane("xl")
    run_z = -236.8
    back = (JOINT["xr"][0][2] - run_z) / math.cos(_A)          # distance to the corner
    k1 = jpt(pr, 0, 0, back)
    k2 = jpt(pl, 0, 0, back)
    points = [jpt(pr, 0, 0, 4.0), k1, k2, jpt(pl, 0, 0, 17.0)]
    tube = pipe(points, 62.0, 22.0, 0.0, "crossover")
    flange = tri_flange(JOINT_GASKET_T, JOINT_GASKET_T + FLANGE_T, 20.4, "crossover flange").moved(pr.location)
    toe = weld(jpt(pr, 0, 0, JOINT_GASKET_T + FLANGE_T), tup(pr.z_dir), 22.0, 2.6)
    body = fuse([tube, flange], "crossover")
    body = cut(body, [cyl(jpt(pr, 0, 0, -1.0), jpt(pr, 0, 0, 28.0), 20.4),
                      cyl(jpt(pl, 0, 0, 15.0), jpt(pl, 0, 0, 29.0), 20.4)], "crossover ends")
    beads = [toe]
    for x in (128.0, -128.0):     # welds where the mandrel bends join the middle run
        beads.append(ring((x, HE_Y, run_z), (1, 0, 0), [(-2.6, 21.6), (-1.2, 23.0), (1.2, 23.0), (2.6, 21.6)]))
    return [Body(premesh(body, 0.3), "steel_exhaust"), Body(premesh(bd.Compound(beads), 0.4), "steel_forged")]


def slip_joint():
    """Socket, seal, support ring and the two clamp halves, in engine frame."""
    p = joint_plane("xl")
    o, n = tup(p.origin), tup(p.z_dir)
    socket_flange = tri_flange(JOINT_GASKET_T, JOINT_GASKET_T + FLANGE_T, 22.6, "socket flange").moved(p.location)
    cup = ring(o, n, [(8.0, 22.6), (20.6, 22.6), (22.0, 26.9), (27.4, 26.9), (27.4, 29.8),
                      (21.4, 29.8), (19.4, 25.2), (8.0, 25.2)])
    socket = fuse([socket_flange, cup], "socket")
    seal = ring(o, n, [(22.1, 24.0), (23.3, 22.5), (26.3, 22.5), (27.4, 23.6), (27.4, 26.85),
                       (22.9, 26.85), (22.1, 25.4)])
    support = ring(o, n, [(27.4, 22.5), (27.4, 27.4), (28.4, 27.4), (30.0, 24.0), (30.0, 22.5)])

    band = ring(o, n, [(19.4, 25.3), (21.4, 29.9), (21.6, 30.0), (27.45, 30.0), (28.5, 27.6), (30.1, 24.3),
                       (32.2, 24.3), (32.2, 31.0), (30.0, 33.5), (21.6, 33.5), (19.4, 31.0)])
    keep = bd.Solid.make_box(120, 60, 60, bd.Plane(origin=jpt(p, -60, 0.35, -5), x_dir=tup(p.x_dir), z_dir=n))
    parts = [one(band & keep, "clamp half")]
    for sx in (1.0, -1.0):
        ear = bd.Solid.make_box(13.0, 4.0, 10.0, bd.Plane(origin=jpt(p, 31.0 if sx > 0 else -44.0, 0.35, 19.8),
                                                          x_dir=tup(p.x_dir), z_dir=n))
        hole = cyl(jpt(p, sx * 39.0, -9, 24.8), jpt(p, sx * 39.0, 9, 24.8), 3.15)
        parts.append(cut(ear, [hole, ring(o, n, [(10, 0), (10, 32.0), (40, 32.0), (40, 0)])], "clamp ear"))
    half = fuse(parts, "clamp half")
    return socket, seal, support, half


# ------------------------------------------------------- catalytic converter
O2_DIR = (-0.866, 0.5, 0.0)
PLUG_DIR = (0.0, -1.0, 0.0)
PROBE_Z = 173.5
BOSS_END = 48.0
SHIELD_SCREW_Z = (196.0, 256.0)


def half_turn(plane):
    """Location that turns a shape 180 degrees about a plane's normal."""
    t = gp_Trsf()
    o, n = plane.origin, plane.z_dir
    t.SetRotation(gp_Ax1(gp_Pnt(o.X, o.Y, o.Z), gp_Dir(n.X, n.Y, n.Z)), math.pi)
    return bd.Location(t)


def circle_at(x, y, z, r):
    return bd.Wire([bd.Edge.make_circle(r, bd.Plane(origin=(x, y, z)))])


def converter():
    ci, co = joint_plane("ci"), joint_plane("co")
    ix, iy, iz = tup(ci.origin)
    ox, oy, oz = tup(co.origin)
    in_face = iz + JOINT_GASKET_T
    inlet = bd.Solid.loft([circle_at(ix, iy, in_face + 6.0, 24.0), circle_at(ix, iy, 171.5, 24.0),
                           circle_at(ix - 3.0, iy + 1.5, 176.0, 37.0), circle_at(CAT_X + 1.5, CAT_Y - 0.8, 180.5, 45.5),
                           circle_at(CAT_X, CAT_Y, 185.0, 48.5), circle_at(CAT_X, CAT_Y, 187.0, 48.5)], True)
    shell = ring((CAT_X, CAT_Y, 0), (0, 0, 1), [
        (186.0, 0.0), (186.0, 50.6), (187.5, 51.8), (191.0, 51.8), (192.5, 49.0), (194.0, 48.5),
        (250.0, 48.5), (251.5, 49.0), (253.0, 51.8), (256.5, 51.8), (258.0, 50.6), (258.0, 48.0),
        (264.0, 45.0), (268.0, 37.0), (271.0, 27.0), (272.0, 24.0), (oz - FLANGE_T + 4.0, 24.0),
        (oz - FLANGE_T + 4.0, 0.0)])
    in_flange = tri_flange(JOINT_GASKET_T, JOINT_GASKET_T + FLANGE_T, 21.0, "converter inlet").moved(ci.location)
    out_flange = tri_flange(-FLANGE_T, 0.0, 21.0, "converter outlet").moved(co.location)
    parts = [shell, inlet, in_flange, out_flange]
    # longitudinal weld seams of the shell
    for ang in (90.0, 0.0):
        parts.append(sector((CAT_X, CAT_Y, 0), (0, 0, 1), (1, 0, 0), 190.0, 254.0, 47.0, 50.2, ang - 2.4, ang + 2.4))
    for zc in SHIELD_SCREW_Z:
        parts.append(cyl((CAT_X, CAT_Y - 40.0, zc), (CAT_X, CAT_Y - 52.4, zc), 7.0))
    holes = []
    for d, hole_r, boss_r in ((O2_DIR, 8.9, 12.5), (PLUG_DIR, 5.95, 10.0)):
        c = V(CAT_X, CAT_Y, PROBE_Z)
        n = unit(d)
        parts.append(ring(tup(c), tup(n), [(26.0, 0.0), (26.0, boss_r + 1.5), (BOSS_END - 4.0, boss_r + 1.5),
                                           (BOSS_END - 3.0, boss_r), (BOSS_END, boss_r), (BOSS_END, 0.0)]))
        holes.append(cyl(tup(c + n * (BOSS_END - 12.0)), tup(c + n * (BOSS_END + 2.0)), hole_r))
    body = fuse(parts, "converter")
    holes += [cyl((ix, iy, in_face - 1.0), (ix, iy, 171.0), 21.0),
              cyl((ox, oy, 266.0), (ox, oy, oz + 1.0), 21.0)]
    holes += [cyl((CAT_X, CAT_Y - 44.0, zc), (CAT_X, CAT_Y - 56.0, zc), 3.05) for zc in SHIELD_SCREW_Z]
    body = cut(body, holes, "converter bores")
    beads = [weld((ix, iy, in_face + FLANGE_T), (0, 0, 1), 23.9, 2.4),
             weld((ox, oy, oz - FLANGE_T), (0, 0, -1), 23.9, 1.8)]
    premesh(body, 0.4)
    return [Body(body, "steel_exhaust"), Body(premesh(bd.Compound(beads), 0.4), "steel_forged")]


def oxygen_sensor():
    """Screwed into its boss; lead runs back to a connector near the tin."""
    c = V(CAT_X, CAT_Y, PROBE_Z)
    n = unit(O2_DIR)
    at = lambda s: tup(c + n * s)
    thread_pts = [(BOSS_END - 11.0, 0.0), (BOSS_END - 11.0, 7.8)]
    threads(thread_pts, BOSS_END - 10.5, BOSS_END - 4.0, 8.2, 8.85, 2.0)
    thread_pts += [(BOSS_END, 8.2), (BOSS_END, 0.0)]
    thread = ring(tup(c), tup(n), thread_pts)
    washer = ring(tup(c), tup(n), [(BOSS_END, 0.0), (BOSS_END, 11.8), (BOSS_END + 1.6, 11.8), (BOSS_END + 1.6, 0.0)])
    plane = bd.Plane(origin=at(BOSS_END + 1.5), z_dir=tup(n))
    hexa = chamfered_hex(22.0, 8.0).moved(plane.location)
    body = ring(tup(c), tup(n), [
        (BOSS_END + 9.0, 0.0), (BOSS_END + 9.0, 9.2), (BOSS_END + 17.0, 9.2), (BOSS_END + 18.0, 7.6),
        (BOSS_END + 24.0, 7.6), (BOSS_END + 24.6, 8.4), (BOSS_END + 26.0, 8.4), (BOSS_END + 26.6, 6.4),
        (BOSS_END + 28.0, 6.4), (BOSS_END + 28.0, 0.0)])
    metal = premesh(fuse([thread, washer, hexa, body], "o2 body"), 0.35)
    boot = premesh(ring(tup(c), tup(n), [
        (BOSS_END + 27.0, 0.0), (BOSS_END + 27.0, 6.0), (BOSS_END + 29.0, 5.4), (BOSS_END + 30.0, 6.0),
        (BOSS_END + 32.0, 5.0), (BOSS_END + 34.0, 3.4), (BOSS_END + 34.0, 0.0)]), 0.35)
    p0 = c + n * (BOSS_END + 31.0)
    p1 = c + n * (BOSS_END + 46.0)
    p2 = V(p1.X + 1.0, p1.Y + 10.0, PROBE_Z + 30.0)
    p3 = V(-322.0, -108.0, 240.0)
    lead = pipe([tup(p0), tup(p1), tup(p2), tup(p3)], 11.0, 2.8, 0.0, "o2 lead")
    d = (p3 - p2).normalized()
    cp = bd.Plane(origin=tup(p3 - d * 1.0), z_dir=tup(d))
    shell = bd.Solid.make_box(11.0, 9.0, 19.0, bd.Plane(origin=(-5.5, -4.5, 0))).moved(cp.location)
    collar = ring(tup(p3 - d * 5.0), tup(d), [(0.0, 0.0), (0.0, 3.6), (6.0, 4.8), (6.0, 0.0)])
    nose = bd.Solid.make_box(8.0, 6.0, 7.0, bd.Plane(origin=(-4.0, -3.0, 19.0))).moved(cp.location)
    latch = bd.Solid.make_box(4.0, 2.0, 12.0, bd.Plane(origin=(-2.0, 4.0, 5.0))).moved(cp.location)
    plug = fuse([shell, collar, nose, latch], "o2 connector")
    return [Body(metal, "steel_polished"), Body(premesh(bd.Compound([boot, lead]), 0.4), "rubber"),
            Body(plug, "plastic_black")]


def test_plug():
    c = V(CAT_X, CAT_Y, PROBE_Z)
    n = unit(PLUG_DIR)
    plane = bd.Plane(origin=tup(c + n * (BOSS_END + 1.5)), z_dir=tup(n))
    hexa = chamfered_hex(14.0, 7.5).moved(plane.location)
    pts = [(BOSS_END - 10.0, 0.0), (BOSS_END - 10.0, 5.2), (BOSS_END - 9.2, 5.85), (BOSS_END - 0.6, 5.85),
           (BOSS_END, 5.35), (BOSS_END + 1.5, 5.35), (BOSS_END + 1.5, 0.0)]
    stem = ring(tup(c), tup(n), pts)
    washer = ring(tup(c), tup(n), [(BOSS_END, 6.0), (BOSS_END, 9.4), (BOSS_END + 1.5, 9.4), (BOSS_END + 1.5, 6.0)])
    body = premesh(fuse([hexa, stem], "test plug"), 0.4)
    return [Body(body, "steel_zinc"), Body(premesh(washer, 0.35), "copper")]


def converter_shield():
    """Pressed tray that keeps the converter's heat off what is below it."""
    o, n, e = (CAT_X, CAT_Y, 0), (0, 0, 1), (1, 0, 0)
    a0, a1 = 158.0, 312.0
    parts = [sector(o, n, e, 188.0, 266.0, 52.7, 54.3, a0, a1)]
    for s0, s1 in ((188.0, 190.2), (263.8, 266.0)):
        parts.append(sector(o, n, e, s0, s1, 52.2, 55.4, a0, a1))
    for ang in (a0, a1):
        a = math.radians(ang)
        x, y = CAT_X + 54.0 * math.cos(a), CAT_Y + 54.0 * math.sin(a)
        parts.append(cyl((x, y, 188.0), (x, y, 266.0), 1.9))
    for ang in (214.0, 244.0, 296.0):      # pressed stiffening swages
        parts.append(sector(o, n, e, 198.0, 256.0, 53.8, 55.6, ang - 2.2, ang + 2.2))
    shield = fuse(parts, "shield")
    holes = [cyl((CAT_X, CAT_Y - 45.0, z), (CAT_X, CAT_Y - 62.0, z), 3.4) for z in SHIELD_SCREW_Z]
    return premesh(cut(shield, holes, "shield holes"), 0.4)


def shield_screw():
    """M6 screw with washer; z = 0 is the washer's seating face, shank along +Z."""
    washer = ring((0, 0, 0), (0, 0, 1), [(0.0, 3.1), (0.0, 7.0), (-1.4, 7.0), (-1.4, 3.1)])
    head = chamfered_hex(10.0, 4.4, -5.8, both=False)
    pts = [(-1.5, 0.0), (-1.5, 3.0), (8.4, 3.0), (9.4, 2.2), (9.4, 0.0)]
    stem = ring((0, 0, 0), (0, 0, 1), pts)
    return premesh(fuse([washer, head, stem], "shield screw"), 0.45)


def converter_bracket():
    """Support plate held under the converter's outlet bolts."""
    co = joint_plane("co")
    z0 = -FLANGE_T - CONV_BRACKET_T
    plate = tri_prism(z0, -FLANGE_T, grow=-0.5)
    leg = bd.Solid.make_box(34.0, 26.2, CONV_BRACKET_T, bd.Plane(origin=(-17.0, -57.6, z0)))
    plate = fuse([plate, leg], "converter bracket plate")
    holes = [cyl((0, 0, z0 - 1), (0, 0, 1), 26.4)]
    holes += [cyl((*bolt_xy(a), z0 - 1), (*bolt_xy(a), 1), 4.4) for a in BOLT_ANGLES]
    plate = cut(plate, holes, "converter bracket holes").moved(co.location)
    ox, oy, oz = tup(co.origin)
    face_z = oz - FLANGE_T
    foot = bd.Solid.make_box(30.0, 2.0, face_z - 248.0, bd.Plane(origin=(ox - 15.0, oy - 57.6, 248.0)))
    gussets = []
    for sx in (-15.0, 13.0):
        pts = [V(ox + sx, oy - 55.7, 268.0), V(ox + sx, oy - 55.7, face_z - 1.0), V(ox + sx, oy - 41.0, face_z - 1.0)]
        gussets.append(bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(pts, close=True)), V(2.0, 0, 0)))
    body = fuse([plate, foot] + gussets, "converter bracket")
    zc = SHIELD_SCREW_Z[1]
    return cut(body, [cyl((CAT_X, CAT_Y - 45.0, zc), (CAT_X, CAT_Y - 66.0, zc), 3.4)], "bracket screw hole")


# ------------------------------------------------------------------ silencer
_KNUCKLE = (248.0, 43.4, 30.0)                     # centre x, centre radius, corner radius of the dome
_APEX = 297.0


def _crown():
    """(centre x, radius, tangent angle) of the dished end, tangent to the corner."""
    kx, ky, kr = _KNUCKLE
    d = _APEX - kr
    xc = (d * d - kx * kx - ky * ky) / (2 * (d - kx))
    return xc, _APEX - xc, math.degrees(math.atan2(ky, kx - xc))


_CROWN = _crown()


def muffler_profile():
    """(x, radius) of the can, end to end (used for the seam outline)."""
    half = [(0.0, MUF_R), (225.0, MUF_R), (229.0, 75.8), (233.0, 75.8), (237.0, MUF_R - 0.6), (248.0, MUF_R - 0.6)]
    kx, ky, kr = _KNUCKLE
    xc, rc, tangent = _CROWN
    for i in (1, 2, 3, 4):
        a = math.radians(90.0 - (90.0 - tangent) * i / 4)
        half.append((kx + kr * math.cos(a), ky + kr * math.sin(a)))
    for i in (1, 2, 3, 4):
        a = math.radians(tangent * (1 - i / 4))
        half.append((xc + rc * math.cos(a), rc * math.sin(a)))
    left = [(-x, r) for x, r in reversed(half[1:])]
    return left + half[1:]


def muffler_can():
    """Rolled middle with two raised beads, closed by two domed pressings."""
    kx, ky, kr = _KNUCKLE
    xc, rc, tangent = _CROWN

    def P(x, r):
        return V(x, MUF_Y + r, MUF_Z)

    def on(cx, cy, r, a):
        return (cx + r * math.cos(math.radians(a)), cy + r * math.sin(math.radians(a)))

    lip = ky + kr                       # the beads' root: where the domes start
    flats = [(-kx, lip), (-237.0, lip), (-233.0, 75.8), (-229.0, 75.8), (-225.0, MUF_R),
             (225.0, MUF_R), (229.0, 75.8), (233.0, 75.8), (237.0, lip), (kx, lip)]
    edges = [bd.Edge.make_line(P(*a), P(*b)) for a, b in zip(flats, flats[1:])]
    for sx in (1.0, -1.0):
        for cx, cy, r, a0, a1 in ((kx, ky, kr, 90.0, tangent), (xc, 0.0, rc, tangent, 0.0)):
            p0, pm, p1 = (on(cx, cy, r, a) for a in (a0, (a0 + a1) / 2, a1))
            edges.append(bd.Edge.make_three_point_arc(P(sx * p0[0], p0[1]), P(sx * pm[0], pm[1]),
                                                      P(sx * p1[0], p1[1])))
    edges.append(bd.Edge.make_line(P(xc + rc, 0.0), P(-(xc + rc), 0.0)))
    face = bd.Face(bd.Wire(edges))
    return bd.Solid.revolve(face, 360.0, bd.Axis((0, MUF_Y, MUF_Z), (1, 0, 0)))


def muffler_r(x):
    prof = muffler_profile()
    for (a, ra), (b, rb) in zip(prof, prof[1:]):
        if a <= x <= b:
            return ra + (rb - ra) * (x - a) / (b - a) if b > a else ra
    return 0.0


TAIL_PATH = [(-203.0, -138.0, 398.0), (-203.0, -171.0, 438.0), (-203.0, -178.0, 480.0)]


def tail_end():
    end = vec(TAIL_PATH[-1])
    d = (end - vec(TAIL_PATH[-2])).normalized()
    return end, d


def muffler():
    prof = muffler_profile()
    can = muffler_can()
    if not can.is_valid:
        print("  exhaust: muffler can INVALID")
    parts = [can]
    # rolled seam round the two stamped halves, interrupted under the straps
    for lip, t in ((4.4, 2.6), (2.4, 4.4)):
        top = [(x, r + lip) for x, r in prof if r > 1.0]
        pts = [(-297.0 - lip, 0.0)] + top + [(297.0 + lip, 0.0)] + [(x, -r) for x, r in reversed(top)]
        wire = bd.Wire.make_polygon([V(x, MUF_Y - t / 2, MUF_Z + dz) for x, dz in pts], close=True)
        plate = bd.Solid.extrude(bd.Face(wire), V(0, t, 0))
        notches = [bd.Solid.make_box(STRAP_W + 1.0, 12.0, 220.0,
                                     bd.Plane(origin=(x - STRAP_W / 2 - 0.5, MUF_Y - 6.0, MUF_Z - 110.0)))
                   for x in STRAP_X]
        plate = plate.cut(*notches)
        parts += [s for s in solids_of(plate)]
    crimp = []
    for x in (-205.0, -150.0, -40.0, 15.0, 70.0, 175.0, 222.0):
        for sz in (-1.0, 1.0):
            zc = MUF_Z + sz * (muffler_r(x) + 2.8)
            crimp.append(bd.Solid.make_box(11.0, 5.8, 2.8, bd.Plane(origin=(x - 5.5, MUF_Y - 2.9, zc - 1.4))))
    parts += crimp

    co = joint_plane("co")
    ox, oy, oz = tup(co.origin)
    face_z = oz + JOINT_GASKET_T
    flange = tri_flange(JOINT_GASKET_T, JOINT_GASKET_T + FLANGE_T, 21.0, "silencer flange").moved(co.location)
    stub = cyl((ox, oy, face_z + 5.0), (ox, oy, 346.0), 24.0)
    patch = ring((ox, oy, 0), (0, 0, 1), [(316.0, 23.0), (316.0, 27.0), (323.0, 30.0), (332.0, 30.0), (332.0, 23.0)])
    tail = pipe(TAIL_PATH, 55.0, 28.0, 0.0, "tailpipe")
    parts += [flange, stub, patch, tail]
    body = fuse(parts, "muffler")
    end, d = tail_end()
    bores = [cyl((ox, oy, face_z - 1.0), (ox, oy, 350.0), 21.0),
             cyl(tup(end - d * 44.0), tup(end + d * 2.0), 26.0)]
    body = cut(body, bores, "muffler bores")
    premesh(body, 0.3)

    beads = [weld((ox, oy, face_z + FLANGE_T), (0, 0, 1), 23.9, 2.6)]
    # reinforcing collar where the tailpipe leaves the can
    p0, p1 = vec(TAIL_PATH[0]), vec(TAIL_PATH[1])
    td = (p1 - p0).normalized()
    beads.append(ring(tup(p0 + td * 18.0), tup(td), [
        (0.0, 27.0), (0.0, 33.0), (7.0, 32.0), (11.0, 29.4), (13.0, 27.9), (13.0, 27.0)]))
    return [Body(body, "steel_exhaust"), Body(premesh(bd.Compound(beads), 0.4), "steel_forged")]


def tailpipe_tip():
    end, d = tail_end()
    o = end - d * 29.0
    tip = ring(tup(o), tup(d), [
        (0.0, 28.1), (0.0, 29.6), (2.0, 30.4), (4.0, 29.8), (30.0, 29.8), (32.0, 31.2), (33.5, 31.4),
        (35.0, 31.0), (35.8, 29.6), (35.0, 28.4), (33.0, 28.1)])
    slot = bd.Solid.make_box(3.0, 60.0, 17.0, bd.Plane(origin=(-1.5, 0, -1.0), z_dir=(0, 0, 1)))
    slot = slot.moved(bd.Plane(origin=tup(o), x_dir=(1, 0, 0), z_dir=tup(d)).location)
    return premesh(cut(tip, [slot], "tip slot"), 0.28)


def _polar(theta, r):
    """Offset (y, z) from the silencer axis: 0 deg = forward, -90 = down."""
    t = math.radians(theta)
    return r * math.sin(t), -r * math.cos(t)


def strap(x):
    """Steel band round the silencer, with turned-out ears for its screw."""
    o, n = (0, MUF_Y, MUF_Z), (1, 0, 0)
    e0 = (0.0, 0.0, -1.0)          # forward
    # an angle about +X measured from -Z is the same angle _polar takes
    gap = 4.2
    a0, a1 = STRAP_GAP_DEG + gap, 360.0 + STRAP_GAP_DEG - gap
    band = sector(o, n, e0, x - STRAP_W / 2, x + STRAP_W / 2, MUF_R + 0.15, MUF_R + 2.55, a0, a1)
    rib = sector(o, n, e0, x - 4.0, x + 4.0, MUF_R + 2.0, MUF_R + 3.8, a0, a1)
    parts = [band, rib]
    radial = V(0, *_polar(STRAP_GAP_DEG, 1.0))
    tang = V(0, *_polar(STRAP_GAP_DEG + 90.0, 1.0))
    for sign in (1.0, -1.0):
        away = tang * sign
        root = V(x, MUF_Y, MUF_Z) + radial * (MUF_R + 0.15) + away * EAR_GAP
        plane = bd.Plane(origin=tup(root), x_dir=tup(radial), z_dir=tup(away))
        ear = bd.Solid.make_box(EAR_REACH + 6.0, STRAP_W, 3.0, bd.Plane(origin=(0, -STRAP_W / 2, 0))).moved(plane.location)
        parts.append(ear)
    body = fuse(parts, "strap")
    mid, tang = strap_screw_frame(x)
    nut_origin = mid - tang * (_ear_half())
    nut = chamfered_hex(16.0, 7.0).moved(bd.Plane(origin=tup(nut_origin), x_dir=(1, 0, 0), z_dir=tup(-tang)).location)
    body = fuse([body, nut], "strap nut")
    return cut(body, [cyl(tup(mid - tang * 30.0), tup(mid + tang * 30.0), 5.1)], "strap hole")


def _ear_half():
    """Distance from the middle of the clamp gap to the outer face of an ear."""
    return EAR_GAP + 3.0


def strap_screw_frame(x):
    radial = V(0, *_polar(STRAP_GAP_DEG, 1.0))
    tang = V(0, *_polar(STRAP_GAP_DEG + 90.0, 1.0))
    return V(x, MUF_Y, MUF_Z) + radial * (MUF_R + EAR_REACH), tang


def strap_screw():
    """M10 pan-head screw: seating face at z = 0, shank along +Z."""
    head = revolve_profile([(-6.5, 0.0), (-6.5, 5.5), (-5.4, 7.6), (-3.6, 8.6), (0.0, 8.6), (0.0, 0.0)],
                           (0, 0, 0), (0, 0, 1))
    pts = [(-0.5, 0.0), (-0.5, 5.0), (5.0, 5.0)]
    threads(pts, 11.4, 20.4, 4.35, 5.0, 1.5)
    pts += [(22.0, 3.8), (22.0, 0.0)]
    stem = revolve_profile(pts, (0, 0, 0), (0, 0, 1))
    body = fuse([head, stem], "strap screw")
    socket = bd.Solid.extrude(bd.Face(bd.Wire.make_polygon(
        [V(4.6 * math.cos(math.pi / 3 * i), 4.6 * math.sin(math.pi / 3 * i), -7.0) for i in range(6)], close=True)),
        V(0, 0, 4.2))
    return premesh(cut(body, [socket], "strap screw socket"), 0.4)


BRACKET_BOLTS = ((-45.0, -104.0), (45.0, -104.0))
BRACKET_Z = 262.0
CASE_FACE_Z = 246.45          # the case's rear face under the two bolts


def muffler_bracket():
    """Support pressing: bolted to the pulley end of the case on two spacer
    sleeves (it bridges the parting flange), with a saddle under each strap."""
    z0 = BRACKET_Z
    outline = [(-62.0, -154.0), (62.0, -154.0), (62.0, -118.0), (56.0, -96.0), (34.0, -93.0), (26.0, -116.0),
               (-26.0, -116.0), (-34.0, -93.0), (-56.0, -96.0), (-62.0, -118.0)]
    wire = bd.Wire.make_polygon([V(x, y, z0) for x, y in outline], close=True)
    back = bd.Solid.extrude(bd.Face(wire), V(0, 0, 3.0))
    slot = fuse([bd.Solid.make_box(30.0, 11.0, 5.0, bd.Plane(origin=(-15.0, -139.5, z0 - 1.0))),
                 cyl((-15.0, -134.0, z0 - 1.0), (-15.0, -134.0, z0 + 4.0), 5.5),
                 cyl((15.0, -134.0, z0 - 1.0), (15.0, -134.0, z0 + 4.0), 5.5)], "slot")
    sleeves = [cyl((x, y, CASE_FACE_Z), (x, y, z0 + 1.0), 8.0) for x, y in BRACKET_BOLTS]
    holes = [cyl((x, y, CASE_FACE_Z - 1.0), (x, y, z0 + 4.0), 4.4) for x, y in BRACKET_BOLTS]
    back = cut(fuse([back] + sleeves, "bracket plate"), [slot] + holes, "bracket plate")
    floor_ = bd.Solid.make_box(268.0, 3.0, 30.0, bd.Plane(origin=(-120.0, -156.0, z0)))
    lip = bd.Solid.make_box(268.0, 10.0, 3.0, bd.Plane(origin=(-120.0, -156.0, z0 + 27.0)))
    parts = [back, floor_, lip]
    for x in STRAP_X:
        # web from the floor back to a curved saddle against the strap
        pts = [(-155.8, z0 + 4.0), (-153.0, z0 + 29.0)]
        for theta in (-40.0, -48.0, -56.0):
            dy, dz = _polar(theta, MUF_R + 4.6)
            pts.append((MUF_Y + dy, MUF_Z + dz))
        pts.append((-176.0, z0 + 40.0))
        for sx in (-12.0, 9.6):
            w = bd.Wire.make_polygon([V(x + sx, y, z) for y, z in pts], close=True)
            parts.append(bd.Solid.extrude(bd.Face(w), V(2.4, 0, 0)))
        parts.append(sector((0, MUF_Y, MUF_Z), (1, 0, 0), (0, 0, -1), x - 12.0, x + 12.0,
                            MUF_R + 3.9, MUF_R + 6.3, -58.0, -38.0))
    return fuse(parts, "muffler bracket")


# --------------------------------------------------------------------- build
def build():
    out = [placed("heat-exchanger_R", exchanger("R")), placed("heat-exchanger_L", exchanger("L"))]

    # port joints on the heads
    gasket = Body(port_gasket(), "gasket_metal")
    hexn = Body(port_nut(), "steel_zinc")
    barrel = Body(barrel_nut(), "steel_zinc")
    za, zb = S.SIDES["ex"]["port_stud_z"]
    for n in L.CYLINDERS:
        out.append(placed(f"exhaust-port-gasket_c{n}", gasket, L.cyl_location(n)))
        for node, body, z in (("exhaust-nut", hexn, za), ("exhaust-barrel-nut", barrel, zb)):
            p = L.to_engine(n, (PORT_X, PORT_FLANGE_Y[1], z))
            plane = bd.Plane(origin=p, x_dir=(1, 0, 0), z_dir=(0, -1, 0))
            out.append(placed(f"{node}_c{n}", body, plane.location))

    # three-bolt joints
    bolt = Body(hex_bolt(13.0, 5.5, 3.95, 27.0, 8.0), "steel_zinc")
    nut = Body(lock_nut(), "steel_zinc")
    gasket_x = Body(premesh(joint_gasket(22.2), 0.25), "gasket_metal")
    for key in JOINT:
        plane = joint_plane(key)
        out.append(placed(f"exhaust-joint-gasket_{key}", gasket_x, plane.location))
        grip = FLANGE_T + (CONV_BRACKET_T if key == "co" else 0.0)
        for k, a in enumerate(BOLT_ANGLES, 1):
            x, y = bolt_xy(a)
            head = bd.Plane(origin=jpt(plane, x, y, -grip), x_dir=tup(plane.x_dir), z_dir=tup(plane.z_dir))
            seat = bd.Plane(origin=jpt(plane, x, y, JOINT_GASKET_T + FLANGE_T),
                            x_dir=tup(plane.x_dir), z_dir=tup(plane.z_dir))
            if key != "ci":
                out.append(placed(f"exhaust-bolt_{key}{k}", bolt, head.location))
            out.append(placed(f"exhaust-lock-nut_{key}{k}", nut, seat.location))

    out.append(placed("crossover-pipe", crossover()))
    socket, seal, support, half = slip_joint()
    out.append(placed("crossover-socket", (premesh(socket, 0.3), "steel_exhaust")))
    out.append(placed("crossover-seal", (premesh(seal, 0.25), "steel_dark")))
    out.append(placed("crossover-support-ring", (premesh(support, 0.25), "steel_polished")))
    clamp = Body(premesh(half, 0.35), "steel_forged")
    out.append(placed("crossover-clamp_up", clamp))
    out.append(placed("crossover-clamp_lo", clamp, half_turn(joint_plane("xl"))))
    clamp_bolt = Body(hex_bolt(10.0, 4.2, 3.0, 16.0), "steel_zinc")
    small_nut = lock_nut(10.0, 3.05)
    clamp_nut = Body(small_nut, "steel_zinc")
    p = joint_plane("xl")
    for k, sx in enumerate((1.0, -1.0), 1):
        top = bd.Plane(origin=jpt(p, sx * 39.0, 4.35, 24.8), x_dir=tup(p.x_dir), z_dir=tup(-p.y_dir))
        bot = bd.Plane(origin=jpt(p, sx * 39.0, -4.35, 24.8), x_dir=tup(p.x_dir), z_dir=tup(-p.y_dir))
        out.append(placed(f"crossover-clamp-bolt_{k}", clamp_bolt, top.location))
        out.append(placed(f"crossover-clamp-nut_{k}", clamp_nut, bot.location))

    out.append(placed("catalytic-converter", converter()))
    out.append(placed("oxygen-sensor", oxygen_sensor()))
    out.append(placed("exhaust-test-plug", test_plug()))
    out.append(placed("converter-shield", (converter_shield(), "al_fin")))
    screw = Body(shield_screw(), "steel_zinc")
    for k, (zc, r) in enumerate(zip(SHIELD_SCREW_Z, (54.3, 57.6)), 1):
        plane = bd.Plane(origin=(CAT_X, CAT_Y - r - 1.4, zc), x_dir=(1, 0, 0), z_dir=(0, 1, 0))
        out.append(placed(f"converter-shield-screw_{k}", screw, plane.location))
    out.append(placed("converter-bracket", (premesh(converter_bracket(), 0.35), "paint_black")))

    out.append(placed("muffler", muffler()))
    out.append(placed("tailpipe-tip", (tailpipe_tip(), "steel_polished")))
    band = Body(premesh(strap(0.0), 0.3), "steel_forged")
    pan = Body(strap_screw(), "steel_dark")
    for k, x in enumerate(STRAP_X, 1):
        out.append(placed(f"muffler-strap_{k}", band, bd.Location((x, 0, 0))))
        mid, tang = strap_screw_frame(x)
        plane = bd.Plane(origin=tup(mid + tang * _ear_half()), x_dir=(1, 0, 0), z_dir=tup(-tang))
        out.append(placed(f"muffler-strap-screw_{k}", pan, plane.location))
    out.append(placed("muffler-bracket", (premesh(muffler_bracket(), 0.35), "paint_black")))
    bracket_bolt = Body(hex_bolt(13.0, 5.5, 3.95, BRACKET_Z + 3.0 - CASE_FACE_Z), "steel_zinc")
    for k, (x, y) in enumerate(BRACKET_BOLTS, 1):
        plane = bd.Plane(origin=(x, y, BRACKET_Z + 3.0), x_dir=(1, 0, 0), z_dir=(0, 0, -1))
        out.append(placed(f"muffler-bracket-bolt_{k}", bracket_bolt, plane.location))
    return out
