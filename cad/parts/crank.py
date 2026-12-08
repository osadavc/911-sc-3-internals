"""Crankshaft and everything on its two ends: main shells, nose bearing and
seals, timing and distributor drive gears, flywheel, clutch and crank pulley.

Engine frame (see layout.py): +Z towards the pulley end. Authored at crank
angle 0; everything that turns does so by -phi about +Z.

Interfaces other modules may import: TIMING_GEAR, DIST_DRIVE, PULLEY_GROOVE.
"""

import math

import build123d as bd
from OCP.BRep import BRep_Tool
from OCP.TopLoc import TopLoc_Location

import layout as L
import spec as S
from lib import Body, box, cyl, hex_prism, placed, premesh, safe_chamfer, safe_fillet, tube
from parts.bottom_end import Path, _half_shell, cut, drill, edges_where, lathe_z, one, poly, prism_z

# --- interfaces ------------------------------------------------------------
# Timing gear: helical, meshing with the 48T intermediate-shaft gear. At crank
# angle 0 a tooth points straight down (-Y) in the mid-plane; at dz from there
# the profile is turned by +tan(helix) * dz / pitch_r (right hand about +Z).
# The mating gear turns the other way.
TIMING_GEAR = dict(
    teeth=L.CRANK_GEAR_TEETH, module=L.GEAR_MODULE, pressure_deg=20.0, helix_deg=20.0,
    z=L.CRANK_GEAR_Z, width=18.0, tooth_at_deg=270.0,
    pitch_r=L.GEAR_MODULE * L.CRANK_GEAR_TEETH / 2,
    tip_r=L.GEAR_MODULE * L.CRANK_GEAR_TEETH / 2 + 0.95 * L.GEAR_MODULE,
    root_r=L.GEAR_MODULE * L.CRANK_GEAR_TEETH / 2 - 1.25 * L.GEAR_MODULE,
)

# Distributor drive: crossed-axis helical pair, 7 starts on the crank and a
# 14-tooth pinion on DIST_ORIGIN/DIST_DIR (centre distance 40, pinion turns at
# half crank speed). Both are RIGHT hand about their own axis. Crank gear:
# angle(z) = a0 + tan(helix) / pitch_r * (z - DIST_GEAR_Z); at crank angle 0 a
# tooth SPACE is centred on the line of centres in that mid-plane, so the
# pinion needs a TOOTH centred towards the crank axis in its mid-plane s = 0:
# angle(s) = a1 + tan(pinion_helix) / pinion_pitch_r * s.
DIST_DRIVE = dict(
    teeth=7, pinion_teeth=14, normal_module=1.8, pressure_deg=20.0, hand="right",
    helix_deg=76.5, pinion_helix_deg=13.5,
    pitch_r=27.0, outer_r=28.8, root_r=24.75, width=14.0,
    pinion_pitch_r=13.0, pinion_outer_r=14.8, pinion_root_r=10.75,
    centres_deg=math.degrees(math.atan2(L.DIST_ORIGIN[1], L.DIST_ORIGIN[0])),
)

# V groove of the crank pulley: a belt about 10 mm wide on top sits with its
# outer face near r 61.5, centred on BELT_Z.
PULLEY_GROOVE = dict(centre_z=L.BELT_Z, outer_r=L.PULLEY_R, bottom_r=52.0, top_width=13.0, half_angle_deg=19.0)

# --- crankshaft dimensions --------------------------------------------------
PIN_H = L.PIN_HALF_Z
MAIN_H = (11.1, 9.5, 9.5, 9.5, 9.5, 9.5, 9.5)   # journal half widths; main 1 takes the thrust flanges
PIN_COLLAR_R = 28.85
WEB_PIN_R = 29.0        # web outline round the crankpin ...
WEB_CLIP_R = 61.9       # ... turned off at this radius from the crank axis
HUB_CW, HUB_LINK = 40.0, 37.0
CW_R = 59.4
CW_R_END = 50.0         # last web, kept short beside the left cam chain
FLANGE_R = 45.0         # flywheel flange, also the rear seal land
FLY_BOLT_CIRCLE = 33.0
FLY_BOLT_DEG = [90.0 + 40.0 * i for i in range(9)]
PP_BOLT_CIRCLE = 123.5
PP_BOLT_DEG = [70.0 + 40.0 * i for i in range(9)]
KEY_R, KEY_Y, KEY_TOP, KEY_Z = 16.25, 32.25, 24.0, 207.0    # woodruff key (disc about an X axis)


def rz(points, cx=0.0, cy=0.0):
    """Solid of revolution about an axis parallel to Z, from (z, r) points."""
    return lathe_z(poly(points), cx, cy)


def turned(deg, z=0.0):
    return bd.Location((0, 0, z), (0, 0, deg))


def polar(r, deg, z=0.0):
    a = math.radians(deg)
    return (r * math.cos(a), r * math.sin(a), z)


def wire_ring(major, minor, z, sides=8):
    """Ring of round wire about the Z axis, faceted in section to stay light."""
    step = 2 * math.pi / sides
    return rz([(z + minor * math.sin(step * (i + 0.5)), major + minor * math.cos(step * (i + 0.5)))
               for i in range(sides)])


def ngon_prism(p, r, z0, z1, sides=10):
    """Small round pin or pocket along Z, faceted."""
    return prism_z(poly([(p[0] + r * math.cos(2 * math.pi * i / sides), p[1] + r * math.sin(2 * math.pi * i / sides))
                         for i in range(sides)]), z0, z1)


def arc_points(cz, cr, radius, a0, a1, n=4):
    """(z, r) points along an arc, for turned fillets."""
    return [(cz + radius * math.cos(math.radians(a0 + (a1 - a0) * i / n)),
             cr + radius * math.sin(math.radians(a0 + (a1 - a0) * i / n))) for i in range(n + 1)]


def light(shape, angular=0.4, sag=0.12):
    """Mesh now, a little coarser than the exporter would (0.12 mm of sag is far
    below a pixel), to stay inside the triangle budget. The mesh is labelled
    with the exporter's own tolerance so that it is kept."""
    premesh(shape, angular, sag)
    for face in shape.faces():
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face.wrapped, loc)
        if tri is None:
            continue
        tri.Deflection(0.045)
        for edge in face.edges():
            polygon = BRep_Tool.PolygonOnTriangulation_s(edge.wrapped, tri, loc)
            if polygon is not None:
                polygon.Deflection(0.045)
    return shape


# ===========================================================================
# Crankshaft
# ===========================================================================
def _unit(x, y):
    n = math.hypot(x, y)
    return x / n, y / n


def _pin_flank(hub_r):
    """Straight flank tangent to the pin-end circle and the hub circle."""
    alpha = math.acos((hub_r - WEB_PIN_R) / S.CRANK_R)
    ta = (S.CRANK_R + WEB_PIN_R * math.cos(alpha), WEB_PIN_R * math.sin(alpha))
    tm = (hub_r * math.cos(alpha), hub_r * math.sin(alpha))
    return ta, tm


def _cw_outline(cw_r):
    """Counterweighted web, crankpin towards +X."""
    fil, conc, theta = 7.0, 23.0, math.radians(113.0)
    c1 = ((cw_r - fil) * math.cos(theta), (cw_r - fil) * math.sin(theta))
    d = math.hypot(*c1)
    r0, r1 = HUB_CW + conc, conc + fil
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(r0 * r0 - a * a)
    u = (c1[0] / d, c1[1] / d)
    cc = (u[0] * a + u[1] * h, u[1] * a - u[0] * h)
    t3 = tuple(HUB_CW * v for v in _unit(*cc))
    v2 = _unit(cc[0] - c1[0], cc[1] - c1[1])
    t2 = (c1[0] + fil * v2[0], c1[1] + fil * v2[1])
    t1 = (cw_r * math.cos(theta), cw_r * math.sin(theta))
    ta, tm = _pin_flank(HUB_CW)
    p = Path(S.CRANK_R + WEB_PIN_R, 0)
    p.arc((S.CRANK_R, 0), ta).line(*tm).arc((0, 0), t3).arc(cc, t2, ccw=False)
    p.arc(c1, t1).arc((0, 0), (-cw_r, 0))
    return p.mirrored()


def _link_outline():
    """Plain web: just the cheek joining main journal and crankpin."""
    ta, tm = _pin_flank(HUB_LINK)
    p = Path(S.CRANK_R + WEB_PIN_R, 0)
    p.arc((S.CRANK_R, 0), ta).line(*tm).arc((0, 0), (-HUB_LINK, 0))
    return p.mirrored()


def _web(z0, z1, counterweight, cw_r=CW_R, main_side=1, drillings=(), chain_relief=False):
    """One crank web between z0 and z1, crankpin towards +X.

    `main_side` is the face that looks at the neighbouring main bearing.
    """
    t = z1 - z0
    web = prism_z(_cw_outline(cw_r) if counterweight else _link_outline(), z0, z1)
    web = safe_chamfer(web, edges_where(web, lambda p, e: abs(p.Z - z0) < 1e-3 or abs(p.Z - z1) < 1e-3),
                       1.3 if counterweight else 0.9)
    clip = rz([(z0 - 1, 0), (z0 - 1, WEB_CLIP_R - 1.9), (z0 + 0.9, WEB_CLIP_R), (z1 - 0.9, WEB_CLIP_R),
               (z1 + 1, WEB_CLIP_R - 1.9), (z1 + 1, 0)])
    web = one(web & clip, "crank web clip")
    if chain_relief:
        # The left cam chain passes 51.5 mm from the crank axis, starting 1.4 mm
        # beyond the last crankpin, so this web is cut back all round.
        web = one(web & rz([(z0 - 1, 0), (z0 - 1, WEB_CLIP_R), (z0 + 0.35, WEB_CLIP_R), (z0 + 1.15, CW_R_END + 0.5),
                            (z1 + 1, CW_R_END + 0.5), (z1 + 1, 0)]), "crank web chain relief")
    if not counterweight:
        return premesh(web, 0.35, 0.05)
    ch = min(2.7, 0.3 * t)
    env = rz([(z0 - 1, 0), (z0 - 1, cw_r - ch - 0.4), (z0 + ch, cw_r + 0.6), (z1 - ch, cw_r + 0.6),
              (z1 + 1, cw_r - ch - 0.4), (z1 + 1, 0)])
    web = one(web & (env + box(-2, 90, -90, 90, z0 - 2, z1 + 2)), "crank web rim")
    # forged relief on the face of the counterweight
    face, s = (z1, 1) if main_side > 0 else (z0, -1)
    ri = cw_r - 12.0
    relief = rz([(face - s * 1.6, ri + 2.0), (face, ri), (face + s * 3, ri), (face + s * 3, 80),
                 (face - s * 1.6, 80)]) & box(-80, -3, -80, 80, face - 5, face + 5)
    web = cut(web, [relief], "crank web relief")
    # balancing drillings in the rim
    hr = min(3.6, t / 2 - 1.4)
    holes = []
    for ang, depth in drillings:
        d = (-math.cos(math.radians(ang)), -math.sin(math.radians(ang)), 0)
        start = polar(cw_r, ang, (z0 + z1) / 2)
        floor = tuple(start[i] + d[i] * depth for i in range(3))
        tip = tuple(start[i] + d[i] * (depth + 0.55 * hr) for i in range(3))
        holes.append(drill(start, d, hr, depth, 0.6) + cyl(floor, tip, hr, 0.2))
    return premesh(one(cut(web, holes, "crank web drillings"), "crank web"), 0.35, 0.05)


def _main_journal(zc, h):
    r, f = S.MAIN_JOURNAL_R, 1.2
    left = [(-h, 0)] + arc_points(-h + f, r + f, f, 180, 270, 2)
    right = [(-z, rr) for z, rr in reversed(left)]
    j = rz(left + right)
    holes = []
    for ang in (62, 242):
        d = (-math.cos(math.radians(ang)), -math.sin(math.radians(ang)), 0)
        holes.append(drill(polar(r, ang), d, 3.2, 20))
    return light(one(cut(j, holes, "main journal"), "main journal")).moved(turned(0, zc))


def _crankpin(zc, throw):
    h, r, fr = PIN_H, S.CRANKPIN_R, 2.2
    left = [(-h, 0), (-h, PIN_COLLAR_R), (-h + 0.45, PIN_COLLAR_R)]
    left += arc_points(-h + 0.45 + fr, r + fr, fr, 180, 270, 3)
    right = [(-z, rr) for z, rr in reversed(left)]
    pin = rz(left + right, S.CRANK_R, 0)
    pin = one(pin & cyl((0, 0, -h - 1), (0, 0, h + 1), WEB_CLIP_R), "crankpin clip")
    holes = []
    for ang in (72, 232):
        d = (-math.cos(math.radians(ang)), -math.sin(math.radians(ang)), 0)
        start = (S.CRANK_R + r * math.cos(math.radians(ang)), r * math.sin(math.radians(ang)), 0)
        holes.append(drill(start, d, 3.0, r + 1.5, 1.2))
    return light(one(cut(pin, holes, "crankpin"), "crankpin"), 0.45, 0.12).moved(turned(throw, zc))


def _flange():
    """Flywheel flange: rear seal land and nine tapped holes."""
    z0, z1 = L.CRANK_FLANGE_Z, L.MAIN_Z[0] - MAIN_H[0]
    r = FLANGE_R
    f = rz([(z0 + 8, 0), (z0 + 8, 14.0), (z0 + 7, 15.0), (z0 + 0.8, 15.0), (z0, 15.8), (z0, r - 1.2),
            (z0 + 1.2, r), (z0 + 19.6, r), (z0 + 21, r - 1.4), (z0 + 21, 37.5), (z0 + 21.9, 36.4),
            (z1, 36.4), (z1, 0)])
    holes = [drill(polar(FLY_BOLT_CIRCLE, a, z0), (0, 0, 1), 5.0, 18.0) for a in FLY_BOLT_DEG]
    return light(one(cut(f, holes, "flange"), "flange"), 0.45, 0.12)


def _nose():
    """Pulley end: gear seat, front bearing journal, seal land and pulley seat."""
    z0 = L.MAIN_Z[-1] + MAIN_H[-1]
    n = rz([(z0, 0), (z0, 27.0), (188.4, 27.0), (189.0, 26.4), (189.0, 21.0),
            (224.35, 21.0), (224.35, 19.9), (226.55, 19.9), (226.55, 21.0), (227.0, 21.0), (227.8, 20.2),
            (227.8, 19.0), (249.4, 19.0), (250.0, 18.4), (250.0, 15.0), (261.6, 15.0), (262.0, 14.6),
            (262.0, 14.0), (279.8, 14.0), (280.8, 13.0), (280.8, 0)])
    tools = [
        cyl((-3.03, KEY_Y, KEY_Z), (3.03, KEY_Y, KEY_Z), KEY_R + 0.05),      # keyway
        drill((0, 0, 280.8), (0, 0, -1), 6.05, 29.0, 1.2),                   # pulley bolt
        drill((0, 10.0, 280.8), (0, 0, -1), 3.02, 6.2, 0.4),                 # pulley dowel
        drill((19.0, 0, 241.0), (-1, 0, 0), 2.5, 12.0, 0.8),                 # oil feed to the front bearing
    ]
    return light(one(cut(n, tools, "nose"), "nose"), 0.45, 0.12)


def crankshaft():
    bodies = []
    by_z = sorted(L.CYLINDERS, key=lambda n: L.CYLINDERS[n]["z"])
    drill_sets = [((171, 6.5), (191, 5.0)), ((166, 5.0), (186, 6.5)), ((176, 7.0), (197, 4.0)),
                  ((162, 4.0), (181, 6.0)), ((170, 6.0), (192, 6.5)), ((180, 5.0),)]
    for i, n in enumerate(by_z):
        zc, throw = L.CYLINDERS[n]["z"], L.THROW_DEG[n]
        spans = [(L.MAIN_Z[i] + MAIN_H[i], zc - PIN_H, -1), (zc + PIN_H, L.MAIN_Z[i + 1] - MAIN_H[i + 1], 1)]
        heavy = max(spans, key=lambda s: s[1] - s[0])
        for z0, z1, side in spans:
            cw = (z0, z1, side) == heavy
            last = i == len(by_z) - 1 and side > 0
            web = _web(z0, z1, cw, CW_R_END if last else CW_R, side, drill_sets[i] if cw else (), last)
            bodies.append(Body(web.moved(turned(throw)), "steel_forged"))
        bodies.append(Body(_crankpin(zc, throw), "steel_polished"))
    for zc, h in zip(L.MAIN_Z, MAIN_H):
        bodies.append(Body(_main_journal(zc, h), "steel_polished"))
    bodies.append(Body(_flange(), "steel_polished"))
    bodies.append(Body(_nose(), "steel_polished"))
    return placed("crankshaft", bodies)


# ===========================================================================
# Main bearings, nose bearing, oil seals
# ===========================================================================
THRUST_IN, THRUST_OUT, THRUST_R = S.MAIN_BEARING_W / 2 + 0.05, S.MAIN_BEARING_W / 2 + 2.05, 40.0


def _shell(plus, width):
    # same shell, tab and oil-hole positions as the one-cylinder study
    return _half_shell(0.0, 0.0, S.MAIN_JOURNAL_R + 0.05, S.MAIN_BEARING_OUTER_R - 0.02, width,
                       plus, (4.6, 0.9), 38 if plus else 218, 4.5, 0.03)


def _thrust_flange(plus, s):
    """Half thrust washer on one side of a main-1 shell (s = +/-1 along Z)."""
    z0, z1 = THRUST_IN, THRUST_OUT
    ri = S.MAIN_JOURNAL_R + 0.05
    ring = rz([(s * z0, ri + 0.5), (s * z0, THRUST_R - 0.5), (s * (z0 + 0.5), THRUST_R),
               (s * (z1 - 0.5), THRUST_R), (s * z1, THRUST_R - 0.5), (s * z1, ri + 0.9),
               (s * (z1 - 0.9), ri), (s * (z0 - 0.4), ri), (s * (z0 - 0.4), ri + 0.5)])
    x0, x1 = (0.03, 50) if plus else (-50, -0.03)
    ring = one(ring & box(x0, x1, -50, 50, -20, 20), "thrust flange")
    base = 0 if plus else 180
    grooves = []
    for a in (-42, 42):             # oil grooves across the thrust face
        g = box(29.0, 41.5, -1.9, 1.9, z1 - 0.7, z1 + 1.0)
        g = g if s > 0 else g.mirror(bd.Plane.XY)
        grooves.append(g.moved(turned(base + a)))
    return light(one(cut(ring, grooves, "thrust grooves"), "thrust flange"), 0.5)


def main_bearings():
    out = []
    for plus, tag in ((False, "L"), (True, "R")):
        lining, back = (light(x, 0.4) for x in _shell(plus, S.MAIN_BEARING_W - 0.2))
        bodies = [Body(lining, "bearing"), Body(back, "steel_valve")]   # shared by mains 2..7
        lining1, back1 = (light(x, 0.4) for x in _shell(plus, 2 * THRUST_IN))
        thrust = [Body(lining1, "bearing"), Body(back1, "steel_valve")]
        thrust += [Body(_thrust_flange(plus, s), "bearing") for s in (1, -1)]
        out.append(placed(f"thrust-bearing_{tag}", thrust, turned(0, L.MAIN_Z[0])))
        for i, z in enumerate(L.MAIN_Z[1:], start=2):
            out.append(placed(f"main-bearing_{i}{tag}", bodies, turned(0, z)))
    return out


NOSE_OUT_R = 28.0
ORING_Z = 245.6


def nose_bearing():
    z0, z1 = L.NOSE_BEARING_Z
    ri = 19.05
    lining = rz([(z0, ri + 0.6), (z0 + 0.6, ri), (z1 - 0.6, ri), (z1, ri + 0.6), (z1, 21.4), (z0, 21.4)])
    body = rz([(z0, 21.4), (z1, 21.4), (z1, NOSE_OUT_R - 0.7), (z1 - 0.7, NOSE_OUT_R),
               (ORING_Z + 1.6, NOSE_OUT_R), (ORING_Z + 1.6, 25.6), (ORING_Z - 1.6, 25.6),
               (ORING_Z - 1.6, NOSE_OUT_R), (z0 + 11.0, NOSE_OUT_R), (z0 + 10.2, 25.8), (z0 + 7.4, 25.8),
               (z0 + 6.6, NOSE_OUT_R), (z0 + 0.7, NOSE_OUT_R), (z0, NOSE_OUT_R - 0.7)])
    # thrust-face recess and the oil holes from the outer groove
    body = cut(body, [tube((0, 0, z0 - 1), (0, 0, z0 + 1.4), 25.2, 23.0)], "nose bearing face")
    holes = [cyl((0, 0, z0 + 8.8), polar(30.0, a, z0 + 8.8), 2.4) for a in (20, 140, 260)]
    dowel_hole = cyl(polar(22.6, 180, z0 + 3.4), polar(30.0, 180, z0 + 3.4), 2.52)
    body = one(cut(body, holes + [dowel_hole], "nose bearing"), "nose bearing")
    lining = one(cut(lining, holes, "nose lining"), "nose lining")
    pin = cyl(polar(22.7, 180, z0 + 3.4), polar(27.95, 180, z0 + 3.4), 2.45)
    pin = safe_chamfer(pin, pin.edges(), 0.5)
    ring = light(wire_ring(26.8, 1.15, ORING_Z, 8), 0.5)
    return [
        placed("nose-bearing", [Body(light(body), "al_machined"), Body(light(lining), "bearing")]),
        placed("nose-bearing-oring", Body(ring, "rubber")),
        placed("nose-bearing-dowel", Body(light(pin, 0.7), "steel_polished")),
    ]


def _seal(node, r_in, r_out, z_open, z_closed):
    """Radial lip seal: lip and garter spring face the oil (z_open)."""
    w = abs(z_closed - z_open)
    s = 1 if z_closed > z_open else -1
    profile = [(0.0, r_out - 2.0), (0.0, r_out - 0.5), (0.5, r_out), (w - 0.5, r_out), (w, r_out - 0.5),
               (w, r_out - 2.2), (w - 0.7, r_out - 2.9), (w - 0.7, r_in + 4.0), (w, r_in + 3.3),
               (w, r_in + 1.4), (w - 0.5, r_in + 0.5), (w - 2.0, r_in + 2.2), (w * 0.55, r_in + 1.2),
               (w * 0.43, r_in), (w * 0.37, r_in + 1.9), (w * 0.16, r_in + 1.9), (w * 0.14, r_in + 3.4),
               (w * 0.5, r_in + 4.4), (w - 2.4, r_in + 4.6), (w - 2.4, r_out - 2.0)]
    rubber = rz([(z_open + s * u, r) for u, r in profile])
    spring = light(wire_ring(r_in + 2.9, 0.95, z_open + s * w * 0.27, 6), 0.5)
    return placed(node, [Body(light(rubber, 0.4), "rubber"), Body(spring, "steel_zinc")])


def seals():
    f0, f1 = L.FLYWHEEL_SEAL_Z
    p0, p1 = L.PULLEY_SEAL_Z
    return [_seal("flywheel-seal", FLANGE_R, 55.0, f1, f0), _seal("pulley-seal", 15.0, 25.0, p0, p1)]


# ===========================================================================
# Gears, spacer, circlip and key on the nose
# ===========================================================================
def _spin_extrude(face, z0, width, twist_deg):
    return bd.Solid.extrude_linear_with_rotation(face, (0, 0, z0), (0, 0, width), twist_deg)


def _closed_face(edges):
    return bd.Face(bd.Wire(edges))


def _involute_face(g, z, tooth_deg, backlash=0.12):
    n, m, rp = g["teeth"], g["module"], g["pitch_r"]
    # pressure_deg is the normal angle; this profile is the transverse section
    pa = math.atan(math.tan(math.radians(g["pressure_deg"])) / math.cos(math.radians(g["helix_deg"])))
    rb, tip, root = rp * math.cos(pa), g["tip_r"], g["root_r"]
    inv = lambda a: math.tan(a) - a
    half = (math.pi * m / 2 - backlash) / (2 * rp)

    def psi(r):
        return half + inv(pa) - inv(math.acos(min(1.0, rb / r)))

    def pt(r, a):
        return bd.Vector(r * math.cos(a), r * math.sin(a), z)

    start = max(rb, root + 0.2)
    radii = [start + (tip - start) * i / 5 for i in range(6)]
    pitch = 2 * math.pi / n
    edges = []
    for k in range(n):
        c = math.radians(tooth_deg) + pitch * k
        edges.append(bd.Edge.make_line(pt(root, c - psi(start)), pt(start, c - psi(start))))
        edges.append(bd.Edge.make_spline([pt(r, c - psi(r)) for r in radii]))
        edges.append(bd.Edge.make_three_point_arc(pt(tip, c - psi(tip)), pt(tip, c), pt(tip, c + psi(tip))))
        edges.append(bd.Edge.make_spline([pt(r, c + psi(r)) for r in reversed(radii)]))
        edges.append(bd.Edge.make_line(pt(start, c + psi(start)), pt(root, c + psi(start))))
        edges.append(bd.Edge.make_three_point_arc(
            pt(root, c + psi(start)), pt(root, c + pitch / 2), pt(root, c + pitch - psi(start))))
    return _closed_face(edges)


def _keyed_bore(shape, r, z0, z1, node):
    return one(cut(shape, [
        cyl((0, 0, z0 - 2), (0, 0, z1 + 2), r),
        cyl((0, 0, z0 - 0.1), (0, 0, z0 + 0.8), r + 0.9, r),
        cyl((0, 0, z1 - 0.8), (0, 0, z1 + 0.1), r, r + 0.9),
        box(-3.08, 3.08, 0, KEY_TOP + 0.12, z0 - 2, z1 + 2),
    ], node), node)


def timing_gear():
    g = TIMING_GEAR
    w, zc, rp, tip = g["width"], g["z"], g["pitch_r"], g["tip_r"]
    z0, z1 = zc - w / 2, zc + w / 2
    twist = math.degrees(math.tan(math.radians(g["helix_deg"])) / rp)   # degrees per mm
    face = _involute_face(g, z0, g["tooth_at_deg"] - twist * w / 2)
    gear = _spin_extrude(face, z0, w, twist * w)
    env = rz([(z0, 0), (z0, tip - 1.3), (z0 + 1.2, tip + 0.1), (z1 - 1.2, tip + 0.1), (z1, tip - 1.3), (z1, 0)])
    gear = one(gear & env, "timing gear")
    recess = [tube((0, 0, z0 - 1), (0, 0, z0 + 2.2), 31.0, 25.5), tube((0, 0, z1 - 2.2), (0, 0, z1 + 1), 31.0, 25.5)]
    gear = cut(gear, recess, "timing gear recess")
    gear = _keyed_bore(gear, 21.03, z0, z1, "timing gear")
    # The distributor pinion (tip radius 14.8, axis 40 mm out at DIST_GEAR_Z) overlaps the pulley-end
    # face, so the teeth are chamfered back over everything it sweeps as the crank turns.
    reach, centre = 15.4, math.hypot(*L.DIST_ORIGIN[:2])
    zs = [L.DIST_GEAR_Z - reach + 0.01] + [z1 - 5.0 + i for i in range(7) if z1 - 5.0 + i > L.DIST_GEAR_Z - reach + 0.01]
    relief = [(z, centre - math.sqrt(reach ** 2 - (L.DIST_GEAR_Z - z) ** 2)) for z in zs]
    gear = cut(gear, [rz([*relief, (zs[-1], tip + 3), (zs[0], tip + 3)])], "pinion relief")
    # punch mark on the hub face, in line with the tooth that points down at crank angle 0
    dot = polar(23.4, g["tooth_at_deg"] + twist * w / 2, z1 + 0.35)
    gear = cut(gear, [bd.Solid.make_sphere(1.1, bd.Plane(origin=dot, z_dir=(0, 0, 1)))], "timing mark")
    return placed("timing-gear", Body(premesh(one(gear, "timing gear"), 0.6, 0.05), "steel_forged"))


def distributor_drive_gear():
    g = DIST_DRIVE
    n, rp, tip, root, w = g["teeth"], g["pitch_r"], g["outer_r"], g["root_r"], g["width"]
    z0 = L.DIST_GEAR_Z - w / 2
    beta = math.radians(g["helix_deg"])
    per_mm = math.degrees(math.tan(beta) / rp)
    tan_t = math.tan(math.radians(g["pressure_deg"])) / math.cos(beta)
    half_pitch_circle = math.pi * g["normal_module"] / math.cos(beta) / 4 - 0.12

    def half(r):
        return (half_pitch_circle - (r - rp) * tan_t) / r

    pitch = 2 * math.pi / n
    first = math.radians(g["centres_deg"] - per_mm * w / 2) + pitch / 2     # a space on the line of centres

    def pt(r, a):
        return bd.Vector(r * math.cos(a), r * math.sin(a), z0)

    edges = []
    for k in range(n):
        c = first + pitch * k
        edges.append(bd.Edge.make_line(pt(root, c - half(root)), pt(tip, c - half(tip))))
        edges.append(bd.Edge.make_three_point_arc(pt(tip, c - half(tip)), pt(tip, c), pt(tip, c + half(tip))))
        edges.append(bd.Edge.make_line(pt(tip, c + half(tip)), pt(root, c + half(root))))
        edges.append(bd.Edge.make_three_point_arc(
            pt(root, c + half(root)), pt(root, c + pitch / 2), pt(root, c + pitch - half(root))))
    gear = _spin_extrude(_closed_face(edges), z0, w, per_mm * w)
    env = rz([(z0, 0), (z0, tip - 1.4), (z0 + 1.4, tip + 0.1), (z0 + w - 1.4, tip + 0.1),
              (z0 + w, tip - 1.4), (z0 + w, 0)])
    gear = one(gear & env, "distributor drive gear")
    gear = _keyed_bore(gear, 21.03, z0, z0 + w, "distributor drive gear")
    return placed("distributor-drive-gear", Body(light(gear, 0.6), "bronze"))


def nose_hardware():
    z0 = L.CRANK_GEAR_Z + TIMING_GEAR["width"] / 2
    z1 = L.DIST_GEAR_Z - DIST_DRIVE["width"] / 2
    spacer = rz([(z0 + 0.02, 21.04), (z0 + 0.02, 25.2), (z0 + 0.5, 25.8), (z1 - 0.52, 25.8),
                 (z1 - 0.02, 25.2), (z1 - 0.02, 21.04)])
    spacer = one(cut(spacer, [box(-3.08, 3.08, 0, KEY_TOP + 0.12, z0 - 1, z1 + 1)], "spacer"), "spacer")

    c0, c1 = 224.45, 226.45
    clip = tube((0, 0, c0), (0, 0, c1), 23.9, 19.95)
    clip = clip + cyl((-6.6, -22.9, c0), (-6.6, -22.9, c1), 2.9) + cyl((6.6, -22.9, c0), (6.6, -22.9, c1), 2.9)
    clip -= cyl((0, 0, c0 - 1), (0, 0, c1 + 1), 19.95)
    clip = one(cut(clip, [box(-3.2, 3.2, -30, 0, c0 - 1, c1 + 1),
                          cyl((-6.2, -23.2, c0 - 1), (-6.2, -23.2, c1 + 1), 1.2),
                          cyl((6.2, -23.2, c0 - 1), (6.2, -23.2, c1 + 1), 1.2)], "circlip"), "circlip")

    key = cyl((-3.0, KEY_Y, KEY_Z), (3.0, KEY_Y, KEY_Z), KEY_R) & box(-4, 4, 0, KEY_TOP, KEY_Z - 20, KEY_Z + 20)
    key = one(key, "woodruff key")
    key = safe_chamfer(key, key.edges(), 0.45)
    return [
        placed("gear-spacer", Body(light(spacer, 0.5), "steel_polished")),
        placed("gear-circlip", Body(light(clip, 0.5), "steel_dark")),
        placed("woodruff-key", Body(key, "steel_polished")),
    ]


# ===========================================================================
# Flywheel, its bolts and the pilot bearing
# ===========================================================================
RING_TEETH = 130
RING_ROOT_R = 129.4
RING_Z = (-224.6, -213.6)
RIM_Z = -239.5            # the clutch cover seats here
FRICTION_Z = L.FLYWHEEL_Z[0]
BOLT_SEAT_Z = -224.0


def _ring_gear():
    z0, z1 = RING_Z
    tip, root = L.RING_GEAR_R, RING_ROOT_R
    pitch = 360.0 / RING_TEETH
    pts = []
    for k in range(RING_TEETH):
        a = k * pitch
        for r, da in ((root, -0.30), (tip, -0.16), (tip, 0.16), (root, 0.30)):
            pts.append(polar(r, a + da * pitch, z0)[:2])
    ring = prism_z(poly(pts), z0, z1) - cyl((0, 0, z0 - 1), (0, 0, z1 + 1), 122.02)
    return light(one(ring, "ring gear"), 0.5)


def flywheel():
    zf = L.CRANK_FLANGE_Z
    skin = 0.35
    body = rz([(BOLT_SEAT_Z, 17.0), (zf, 17.0), (zf, 46.4), (zf - 0.8, 46.4), (zf - 0.8, 50.0),
               (-221.5, 60.0), (-221.5, 101.0), (-212.6, 111.0), (-212.6, 121.0), (-213.6, 122.0),
               (RING_Z[0], 122.0), (RING_Z[0], 130.0), (RIM_Z + 1.0, 130.0), (RIM_Z, 129.0), (RIM_Z, 117.4),
               (FRICTION_Z + skin, 116.0), (FRICTION_Z + skin, 72.0), (-230.6, 64.0), (-230.6, 50.0),
               (BOLT_SEAT_Z, 45.0)])
    tools = [drill(polar(FLY_BOLT_CIRCLE, a, BOLT_SEAT_Z), (0, 0, 1), 5.15, 13.0) for a in FLY_BOLT_DEG]
    tools += [drill(polar(PP_BOLT_CIRCLE, a, RIM_Z), (0, 0, 1), 4.0, 11.0, 0.9) for a in PP_BOLT_DEG]
    # balancing drillings in the engine face
    tools += [drill(polar(95.0, a, -221.5), (0, 0, -1), 5.5, d, 0.6) for a, d in ((196, 7.0), (208, 8.0), (220, 5.0))]
    body = one(cut(body, tools, "flywheel"), "flywheel")
    face = rz([(FRICTION_Z + skin, 72.0), (FRICTION_Z, 72.4), (FRICTION_Z, 115.6), (FRICTION_Z + skin, 116.0)])
    return placed("flywheel", [Body(light(body, 0.5, 0.11), "steel_forged"), Body(light(face, 0.5, 0.11), "steel_polished"),
                               Body(_ring_gear(), "steel_dark")])


def _socket_screw(shank_r, length, head_r, head_h, thread_from, pitch, drive_af, twelve_point):
    """Socket-head screw on the Z axis: head underside at z = 0, head towards -Z,
    shank towards +Z."""
    p = Path(-head_h, 0).line(-head_h, head_r - 0.9).line(-head_h + 0.9, head_r).line(-0.4, head_r)
    p.line(0, head_r - 0.45).line(0, shank_r + 0.5).line(0.6, shank_r)
    z = thread_from
    p.line(z, shank_r)
    while z + pitch < length - 0.9:
        p.line(z + 0.5 * pitch, shank_r - 0.62 * pitch * 0.75).line(z + pitch, shank_r)
        z += pitch
    p.line(length - 0.8, shank_r).line(length, shank_r - 0.9).line(length, 0)
    screw = lathe_z(p)
    depth = head_h * 0.62
    socket = hex_prism((0, 0, -head_h - 1), (0, 0, -head_h + depth), drive_af)
    if twelve_point:
        socket = socket + socket.moved(turned(30))
    screw = cut(screw, [socket, cyl((0, 0, -head_h - 0.05), (0, 0, -head_h + 0.7), drive_af / math.sqrt(3) + 0.7,
                                     drive_af / math.sqrt(3))], "screw socket")
    return light(one(screw, "screw"), 0.5)


def flywheel_bolts():
    seat = BOLT_SEAT_Z
    bolt = _socket_screw(4.95, 29.0, 7.8, 9.0, 20.0, 1.6, 8.4, True)
    return [placed(f"flywheel-bolt_{i}", Body(bolt, "steel_dark"), bd.Location(polar(FLY_BOLT_CIRCLE, a, seat)))
            for i, a in enumerate(FLY_BOLT_DEG, start=1)]


def pilot_bearing():
    z0, z1 = -223.9, -212.2
    cup = rz([(z0, 14.6), (z0 + 0.6, 14.0), (z0 + 1.6, 14.0), (z0 + 1.6, 15.1), (z1 - 1.6, 15.1),
              (z1 - 1.6, 14.0), (z1 - 0.6, 14.0), (z1, 14.6), (z1, 16.4), (z1 - 0.6, 16.97),
              (z0 + 0.6, 16.97), (z0, 16.4)])
    cage = tube((0, 0, z0 + 1.7), (0, 0, z0 + 2.7), 14.9, 12.9) + tube((0, 0, z1 - 2.7), (0, 0, z1 - 1.7), 14.9, 12.9)
    needle = ngon_prism((0, 0), 1.55, z0 + 1.7, z1 - 1.7, 8)
    bodies = [Body(light(cup), "steel_valve"), Body(light(cage), "brass")]
    bodies += [Body(needle.moved(bd.Location(polar(13.5, 360.0 * i / 22))), "steel_polished") for i in range(22)]
    return placed("pilot-bearing", bodies)


# ===========================================================================
# Clutch disc (rubber-damped hub)
# ===========================================================================
LINING_R = (76.0, L.CLUTCH_R)
LINING_A = (-241.4, -238.1)       # flywheel side
LINING_B = (-247.9, -244.6)       # pressure-plate side


def _lining(z0, z1, friction_side, rivet_deg):
    ri, ro = LINING_R
    ring = rz([(z0, ri + 0.6), (z0 + 0.6, ri), (z1 - 0.6, ri), (z1, ri + 0.6), (z1, ro - 0.6),
               (z1 - 0.6, ro), (z0 + 0.6, ro), (z0, ro - 0.6)])
    face = z1 if friction_side > 0 else z0
    tools = []
    for i in range(12):
        groove = box(ri - 3, ro + 3, -1.3, 1.3, face - 0.9, face + 0.9).moved(turned(30 * i + 15))
        tools.append(groove)
    for a in rivet_deg:
        lo, hi = sorted((face - friction_side * 1.8, face + friction_side * 0.5))
        tools.append(ngon_prism(polar(94.0, a)[:2], 3.7, lo, hi))
    return light(one(cut(ring, tools, "lining"), "lining"))


def _splined_bore(r_major, r_minor, n, z0, z1):
    pts = []
    for i in range(n):
        a = 360.0 * i / n
        step = 360.0 / n
        for r, f in ((r_minor, 0.05), (r_major, 0.18), (r_major, 0.48), (r_minor, 0.62)):
            pts.append(polar(r, a + f * step)[:2])
    return prism_z(poly(pts), z0, z1)


def clutch_disc():
    rivet_a = [30 * i + 5 for i in range(12)]
    rivet_b = [30 * i + 25 for i in range(12)]
    bodies = [Body(_lining(*LINING_A, 1, rivet_a), "gasket"), Body(_lining(*LINING_B, -1, rivet_b), "gasket")]
    # copper rivet heads, sunk below the friction faces
    for a in rivet_a:
        bodies.append(Body(ngon_prism(polar(94.0, a)[:2], 3.2, -240.2, -239.2), "copper"))
    for a in rivet_b:
        bodies.append(Body(ngon_prism(polar(94.0, a)[:2], 3.2, -246.8, -245.8), "copper"))

    # carrier plate: a disc with twelve waved cushion paddles
    plate = tube((0, 0, -243.6), (0, 0, -242.4), 78.0, 44.0)
    holes = [ngon_prism(polar(66.0, 30 * i)[:2], 6.0, -246, -240) for i in range(12)]
    bodies.append(Body(light(one(cut(plate, holes, "carrier"), "carrier")), "steel_forged"))
    for i in range(12):
        z = -241.4 - 0.5 if i % 2 else -244.6 + 0.5
        z0, z1 = (z - 0.5, z + 0.5)
        wide = rz([(z0, 77.9), (z0, 108.0), (z1, 108.0), (z1, 77.9)])
        pie = prism_z(poly([(0, 0), polar(130, -11.5)[:2], polar(130, 11.5)[:2]]), z0 - 1, z1 + 1)
        paddle = one(wide & pie, "paddle")
        neck = box(72.0, 80.0, -5.0, 5.0, min(z0, -243.4), max(z1, -242.6))
        bodies.append(Body(one(paddle + neck, "paddle").moved(turned(30 * i + 15)), "steel_valve"))

    # retaining plates over the rubber element, riveted to the carrier
    for z0, z1 in ((-245.6, -243.6), (-242.4, -240.4)):
        ring = tube((0, 0, z0), (0, 0, z1), 57.0, 44.0)
        bodies.append(Body(light(ring, 0.5), "steel_dark"))
    for i in range(9):
        at = polar(51.0, 40 * i + 10)[:2]
        bodies.append(Body(ngon_prism(at, 3.4, -240.4, -238.8), "steel_polished"))
        bodies.append(Body(ngon_prism(at, 3.4, -247.2, -245.6), "steel_polished"))

    rubber = rz([(-239.4, 30.0), (-237.2, 34.0), (-237.2, 40.0), (-239.8, 44.0), (-246.2, 44.0),
                 (-248.8, 40.0), (-248.8, 34.0), (-246.6, 30.0)])
    bodies.append(Body(light(rubber, 0.5), "rubber"))

    hub = rz([(-229.0, 0), (-229.0, 18.6), (-230.4, 20.0), (-237.4, 20.0), (-239.4, 24.0), (-239.4, 30.0),
              (-246.6, 30.0), (-246.6, 24.0), (-248.6, 21.0), (-254.2, 21.0), (-255.6, 19.6), (-255.6, 0)])
    hub = cut(hub, [_splined_bore(12.7, 11.3, 20, -258.0, -227.0),
                    cyl((0, 0, -229.9), (0, 0, -228.9), 11.9, 13.4),
                    cyl((0, 0, -255.7), (0, 0, -254.7), 13.4, 11.9)], "clutch hub")
    bodies.append(Body(light(one(hub, "clutch hub")), "steel_forged"))
    return placed("clutch-disc", bodies)


# ===========================================================================
# Pressure plate (diaphragm spring)
# ===========================================================================
RING_BACK = -261.0


def _diaphragm_z(r):
    return -264.0 - (104.0 - r) * 0.25


def _clutch_cover():
    shell = rz([(RIM_Z, 129.4), (-243.5, 129.4), (-243.5, 118.4), (-246.0, 116.7), (-267.0, 115.2),
                (-273.0, 111.0), (-275.0, 105.0), (-275.0, 100.0), (-276.4, 96.5), (-276.4, 85.0),
                (-275.0, 81.5), (-275.0, 74.0), (-271.8, 75.5), (-271.8, 106.0), (-266.0, 112.5),
                (RIM_Z, 114.2)])
    tools = []
    for a in PP_BOLT_DEG:
        tools.append(ngon_prism(polar(PP_BOLT_CIRCLE, a)[:2], 4.3, -250, -230, 8))
        # scallop the flange between the screw ears
        gap = a + 20
        tools.append(cyl(polar(135.0, gap, -250), polar(135.0, gap, -236), 14.0))
        # ventilation window through the wall
        win = box(105.0, 122.0, -16.0, 16.0, -263.0, -249.0).moved(turned(gap))
        tools.append(win)
    for i in range(3):
        tools.append(ngon_prism(polar(92.0, 120 * i + 90)[:2], 7.0, -280, -268, 12))
    return light(one(cut(shell, tools, "clutch cover"), "clutch cover"), 0.5, 0.12)


def _pressure_ring():
    z0, z1 = RING_BACK, LINING_B[0] - 0.4       # back face .. just behind the polished skin
    ring = rz([(z0, 80.0), (z1, 76.0), (z1, L.CLUTCH_R - 0.5), (z1 - 0.8, L.CLUTCH_R - 0.1),
               (z0 + 3.0, L.CLUTCH_R - 0.1), (z0, 107.0), (z0, 104.5), (z0 - 1.7, 103.4), (z0 - 1.7, 101.4),
               (z0, 100.0)])
    lugs = [box(104.0, 112.3, -11.0, 11.0, z0 - 1.6, z0 + 3.0).moved(turned(120 * i + 30)) for i in range(3)]
    body = ring
    for lug in lugs:
        body = body + lug
    body = one(body & cyl((0, 0, -280), (0, 0, -240), L.CLUTCH_R - 0.1), "pressure ring")
    face = rz([(z1, 76.0), (z1 + 0.4, 76.5), (z1 + 0.4, L.CLUTCH_R - 0.8), (z1, L.CLUTCH_R - 0.5)])
    return body, face


def _diaphragm():
    t = 1.15
    cone = rz([(_diaphragm_z(104.0) + t, 104.0), (_diaphragm_z(104.0) - t, 104.0),
               (_diaphragm_z(31.0) - t, 31.0), (_diaphragm_z(31.0) + t, 31.0)])
    tools = []
    for i in range(18):
        a = 20.0 * i
        tools.append(box(26.0, 76.0, -1.4, 1.4, -290, -255).moved(turned(a)))
        tools.append(ngon_prism(polar(77.5, a)[:2], 3.6, -290, -255, 6))
    return light(one(cut(cone, tools, "diaphragm"), "diaphragm"), 0.5)


def pressure_plate():
    ring, face = _pressure_ring()
    bodies = [Body(_clutch_cover(), "steel_dark"), Body(light(ring, 0.5, 0.12), "steel_forged"), Body(light(face, 0.5, 0.12), "steel_polished"),
              Body(_diaphragm(), "steel_valve")]
    bodies.append(Body(light(wire_ring(90.0, 1.5, -270.25, 6), 0.5), "steel_polished"))   # fulcrum wire
    for i in range(9):
        at = polar(90.0, 40.0 * i + 10)[:2]
        bodies.append(Body(ngon_prism(at, 4.6, -277.8, -276.4), "steel_polished"))
        bodies.append(Body(ngon_prism(at, 3.0, -278.8, -277.8), "steel_polished"))
        bodies.append(Body(ngon_prism(at, 2.2, -275.0, -263.4, 8), "steel_polished"))
    # three drive straps, ring to cover
    strap = box(104.6, 111.8, -19.0, 19.0, RING_BACK - 2.7, RING_BACK - 1.65)
    strap = safe_fillet(strap, strap.edges().filter_by(bd.Axis.Z), 3.4)
    for i in range(3):
        a = 120.0 * i + 30
        bodies.append(Body(strap.moved(turned(a)), "steel_polished"))
        for y in (-13.5, 13.5):
            head = ngon_prism((108.2, y), 3.1, RING_BACK - 4.2, RING_BACK - 2.7)
            bodies.append(Body(head.moved(turned(a)), "steel_dark"))
    # release plate on the finger tips
    tip_z = _diaphragm_z(31.0)
    release = rz([(tip_z - 1.2, 17.0), (tip_z - 1.2, 40.0), (tip_z - 3.0, 40.0), (tip_z - 4.2, 36.0),
                  (L.PRESSURE_PLATE_Z[0] + 1.0, 34.0), (L.PRESSURE_PLATE_Z[0], 32.6),
                  (L.PRESSURE_PLATE_Z[0], 21.0), (L.PRESSURE_PLATE_Z[0] + 1.0, 19.6), (tip_z - 4.2, 17.0)])
    bodies.append(Body(light(release), "steel_polished"))
    return placed("pressure-plate", bodies)


def pressure_plate_bolts():
    cover_face = -243.5
    washer_t = 1.6
    screw = _socket_screw(3.9, washer_t + 4.0 + 10.0, 6.2, 7.6, washer_t + 5.6, 1.5, 6.0, False)
    washer = rz([(0, 4.1), (0, 6.4), (0.4, 6.75), (washer_t - 0.4, 6.75), (washer_t, 6.4), (washer_t, 4.1)])
    washer = light(one(washer - box(-0.6, 0.6, 0, 9, -1, 3), "spring washer"), 0.5)
    out = []
    for i, a in enumerate(PP_BOLT_DEG, start=1):
        at = bd.Location(polar(PP_BOLT_CIRCLE, a, cover_face - washer_t))
        out.append(placed(f"pressure-plate-bolt_{i}", [Body(screw, "steel_dark"), Body(washer, "steel_zinc")], at))
    return out


# ===========================================================================
# Crank pulley, bolt, washer, dowel
# ===========================================================================
PULLEY_SEAT_Z = 283.0        # washer face inside the hub
TDC_MARKS = (90.0, 210.0, 330.0)


def crank_pulley():
    g = PULLEY_GROOVE
    R, zc, half = g["outer_r"], g["centre_z"], g["top_width"] / 2
    rb = g["bottom_r"]
    hb = half - (R - rb) * math.tan(math.radians(g["half_angle_deg"]))
    z_in, z_front = L.PULLEY_Z
    body = rz([(262.0, 14.04), (262.0, 20.0), (268.5, 22.0), (268.5, 47.0), (z_in, 51.0), (z_in, R - 1.2),
               (z_in + 1.2, R), (zc - half, R), (zc - hb, rb), (zc + hb, rb), (zc + half, R),
               (z_front - 1.0, R), (z_front, R - 1.0), (z_front, 57.6), (286.0, 55.4), (277.4, 49.0),
               (277.4, 30.0), (286.4, 24.4), (286.4, 16.0), (PULLEY_SEAT_Z, 15.4), (PULLEY_SEAT_Z, 6.4),
               (280.82, 6.4), (280.82, 13.2), (279.9, 14.04)])
    tools = []
    for a in (30.0, 150.0, 270.0):      # holes for a puller
        tools.append(drill(polar(39.0, a, 277.4), (0, 0, -1), 6.0, 14.0, 1.0))
    tools.append(cyl((0, 10.0, 278.0), (0, 10.0, 286.0), 3.02))      # dowel
    for a in TDC_MARKS:                  # timing notches in the front lip
        notch = prism_z(poly([(R - 2.2, 0), (R + 1.0, -1.9), (R + 1.0, 1.9)]), zc + half + 2.0, z_front + 1)
        tools.append(notch.moved(turned(a)))
    # the cylinder-1 mark is doubled by a short stroke on the front face
    tools.append(box(-0.6, 0.6, 58.0, R + 1, z_front - 0.8, z_front + 1))
    body = one(cut(body, tools, "pulley"), "pulley")
    return placed("crank-pulley", Body(light(body, 0.45, 0.11), "al_cast"))


def pulley_hardware():
    z0 = PULLEY_SEAT_Z
    washer = rz([(z0, 6.3), (z0, 14.4), (z0 + 0.5, 15.0), (z0 + 2.2, 15.0), (z0 + 2.7, 14.4), (z0 + 2.7, 6.3)])
    tab = box(-2.6, 2.6, -17.0, -12.0, z0 + 1.6, z0 + 2.7)
    washer = one(washer + tab, "pulley washer")
    washer = one(washer & cyl((0, 0, z0 - 1), (0, 0, z0 + 5), 15.35), "pulley washer")

    s = z0 + 2.72
    flange = rz([(s, 0), (s, 12.2), (s + 0.5, 12.8), (s + 1.6, 12.8), (s + 2.2, 11.6), (s + 2.2, 0)])
    hexa = hex_prism((0, 0, s + 2.0), (0, 0, s + 9.6), 19.0)
    hexa = hexa & rz([(s + 1.9, 0), (s + 1.9, 10.9), (s + 8.2, 10.9), (s + 9.6, 9.4), (s + 9.6, 0)])
    head = one(one(hexa, "pulley bolt head") + flange, "pulley bolt head")
    head = cut(head, [cyl((0, 0, s + 8.4), (0, 0, s + 11), 5.0)], "pulley bolt dish")
    p = Path(253.8, 0).line(253.8, 4.9).line(254.9, 6.0)
    z, pitch = 254.9, 1.75
    while z + pitch < 265.0:
        p.line(z + 0.5 * pitch, 5.3).line(z + pitch, 6.0)
        z += pitch
    p.line(s - 0.6, 6.0).line(s + 0.1, 6.8).line(s + 0.1, 0)
    bolt = one(one(head, "pulley bolt") + lathe_z(p), "pulley bolt")
    light(bolt, 0.5)

    pin = cyl((0, 10.0, 275.0), (0, 10.0, PULLEY_SEAT_Z - 0.1), 3.0)
    pin = safe_chamfer(pin, pin.edges(), 0.5)
    return [
        placed("pulley-washer", Body(light(washer, 0.5), "steel_zinc")),
        placed("pulley-bolt", Body(bolt, "steel_dark")),
        placed("pulley-pin", Body(light(pin, 0.7), "steel_polished")),
    ]


# ===========================================================================
def build():
    out = [crankshaft()]
    out += main_bearings()
    out += nose_bearing()
    out += seals()
    out += [timing_gear(), distributor_drive_gear()]
    out += nose_hardware()
    out += [flywheel(), pilot_bearing(), clutch_disc(), pressure_plate()]
    out += flywheel_bolts() + pressure_plate_bolts()
    out.append(crank_pulley())
    out += pulley_hardware()
    return out
