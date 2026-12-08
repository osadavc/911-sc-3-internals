"""Cam housing, camshaft, valve covers and their hardware for one bank of three.

Everything is in BANK-LOCAL coordinates (layout.py): +X outward, cylinders at
layout.BANK_CYL_Z, and cylinder-local -> bank-local is a plain shift along Z.
So the housing, covers, gaskets, plug and hardware are the same shapes on both
banks (stored once); only the camshaft differs, because the two cams turn
opposite ways in this frame and carry their cylinders' firing order.

Cam lobes are the conjugate of the follower motion: the envelope of the rocker
shoe as the app moves it. The journals are larger than the lobes, as on the real
engine, so each cam slides straight out of its housing lengthways.
"""

import math
from functools import lru_cache

import build123d as bd
import numpy as np

import layout as L
import spec as S
from lib import Body, add, box, cyl, hex_prism, placed, premesh, safe_chamfer, safe_fillet
from parts import valvetrain as vt

V, one, cylx, cyly, cylz, rbox, turned = vt.V, vt.one, vt.cylx, vt.cyly, vt.cylz, vt.rbox, vt.turned
ORIGIN = (0.0, 0.0, 0.0)
SIDES = ("in", "ex")

E0, E1 = L.CAM_HOUSING_Z
ZC = (E0 + E1) / 2                      # the housing and covers are centred here
CYL_Z = L.BANK_CYL_Z
BULK_Z = (ZC - L.PITCH / 2, ZC + L.PITCH / 2)      # bearing walls between cylinders
X0, X1 = S.CAMBOX_X
XI, XO = S.CAMBOX_OPENING["x"]          # inner faces of the two long walls
HY = S.CAMBOX_HALF_Y
CX, CY = S.CAM_X, S.CAM_Y

JOURNAL_R = 26.45                       # larger than the 26.0 intake nose
BORE_R = 26.5
END_T = 11.0                            # end walls
BULK_H = 6.0                            # half thickness of a bearing wall
CBORE_R, CBORE_D = 28.1, 4.0            # counterbore at each end of the cam bore
SPRAY_X, SPRAY_R = vt.SPRAY_X, vt.SPRAY_R
NOSE_R = 15.98
NOSE_PAST_CHAIN = 12.0

# cover studs (x, z): the same pattern top and bottom, symmetric about ZC
COVER_STUDS = [(x, ZC + dz) for x, dz in (
    (269.5, -168.0), (269.5, -59.0), (269.5, 59.0), (269.5, 168.0),
    (330.5, -168.0), (330.5, -59.0), (330.5, 59.0), (330.5, 168.0),
    (301.0, -170.5), (301.0, 170.5))]

# end flange, identical on both faces: (x, y, tapped radius, depth)
END_HOLES = [(270.5, 62.0, 4.0, 9.0), (270.5, -62.0, 4.0, 9.0), (329.5, 62.0, 4.0, 9.0), (329.5, -62.0, 4.0, 9.0),
             (292.0, 34.0, 2.6, 8.0), (292.0, -34.0, 2.6, 8.0), (320.0, -19.0, 2.6, 8.0)]


def bank_cylinders(bank):
    """{bank-local z: cylinder number}"""
    sign = -1.0 if bank == "L" else 1.0
    return {round(sign * c["z"], 1): n for n, c in L.CYLINDERS.items() if c["bank"] == bank}


def chain_dir(bank):
    """+1 / -1: bank-local Z direction of the chain drive."""
    return 1.0 if bank == "R" else -1.0


def about_zc(shape):
    """Mirror a shape across the middle of the housing."""
    return shape.mirror(bd.Plane.XY.offset(ZC))


def turn_over():
    """Half turn about the bank's middle: upper cover -> lower cover."""
    return bd.Location((0, 0, ZC)) * bd.Location(ORIGIN, (180, 0, 0)) * bd.Location((0, 0, -ZC))


def along_z(x, y, start, segs):
    """Revolved about an axis parallel to Z through (x, y); profile s = z."""
    return turned(start, segs).moved(bd.Location((x, y, 0), (0, -90, 0)))


def compound(shapes):
    shapes = list(shapes)
    return shapes[0] if len(shapes) == 1 else bd.Compound(shapes)


def pockets(region, keep, axis, floor, r_corner=2.5, chamfer=0.9):
    """Pocket tools = region minus the raised features, with cast corner radii
    and a chamfered floor (far cheaper to tessellate than a floor fillet)."""
    ax = {"x": bd.Axis.X, "z": bd.Axis.Z}[axis]
    i = {"x": 0, "z": 2}[axis]
    cells = []
    for cell in region.cut(*keep).solids():
        if cell.volume < 60:
            continue
        for r in (r_corner, r_corner * 0.5, 0.7):
            try:
                out = cell.fillet(r, cell.edges().filter_by(ax))
                if out.is_valid and out.volume > 0:
                    cell = out
                    break
            except Exception:
                pass

        def on_floor(e):
            bb = e.bounding_box()
            lo, hi = (bb.min.X, bb.min.Y, bb.min.Z)[i], (bb.max.X, bb.max.Y, bb.max.Z)[i]
            return abs(lo - floor) < 0.02 and abs(hi - floor) < 0.02

        for c in (chamfer, chamfer * 0.5):
            try:
                out = cell.chamfer(c, None, [e for e in cell.edges() if on_floor(e)])
                if out.is_valid and out.volume > 0:
                    cell = out
                    break
            except Exception:
                pass
        cells.append(cell)
    return cells


# =============================================================================
# camshaft
# =============================================================================
def lobe_profile(side, sense, step=1.0):
    """(alpha_deg, r) of the lobe that drives `side` when the cam turns
    sense * local_phi / 2, in the cylinder's own cycle angle."""
    v = S.SIDES[side]
    arm = S.rocker_arms(side)[0]
    sig = 1 if side == "in" else -1
    px, py = v["pivot"]
    ux, uy = (c - p for c, p in zip(vt.pad_center(side), v["pivot"]))
    phi = np.arange(0.0, 720.0, 0.05)
    p = (phi - v["open"]) % 720.0
    dur = v["close"] - v["open"]
    lift = np.where(p < dur, v["lift"] * np.sin(np.pi * p / dur) ** 2, 0.0)
    th = sig * lift / arm
    qx = px + np.cos(th) * ux - np.sin(th) * uy - CX
    qy = py + np.sin(th) * ux + np.cos(th) * uy - CY
    c, s = np.cos(np.radians(-sense * phi / 2)), np.sin(np.radians(-sense * phi / 2))
    qx, qy = c * qx - s * qy, s * qx + c * qy
    alphas = np.arange(0.0, 360.0, step)
    radii = np.empty_like(alphas)
    for i, al in enumerate(np.radians(alphas)):
        dot = qx * math.cos(al) + qy * math.sin(al)
        cross = qx * math.sin(al) - qy * math.cos(al)
        m = (np.abs(cross) < vt.RHO) & (dot > 0)
        radii[i] = np.min(dot[m] - np.sqrt(vt.RHO ** 2 - cross[m] ** 2))
    return alphas, radii


def lobe_phase(bank, n):
    """Rest-pose rotation of cylinder n's lobes from the base profile, degrees."""
    sense = -L.crank_dir(n)
    return -sense * (L.CYLINDERS[n]["fire"] - 360.0) / 2.0


def spin_about_cam(angle, z=0.0):
    return bd.Location((CX, CY, z)) * bd.Location(ORIGIN, (0, 0, angle)) * bd.Location((-CX, -CY, 0))


def cam_lobe(side, sense):
    """One lobe centred on z = 0, with its oil hole. It overlaps the core."""
    hw = S.CAM_LOBE_W / 2 - 0.05
    al, r = lobe_profile(side, sense)
    lobe = bd.Solid.extrude(vt._lobe_face(al, r - 0.02, -hw, 5.0), V(0, 0, 2 * hw))
    lobe = safe_chamfer(lobe, lobe.edges(), 0.7)
    a = math.radians(al[np.argmax(r)] + 168.0)               # on the base circle
    lobe -= cyl((CX, CY, 0), (CX + 20 * math.cos(a), CY + 20 * math.sin(a), 0), 1.5)
    return one(lobe)


def make_camshaft(bank):
    """Core and journals are drawn with the sprocket nose towards +Z and
    mirrored for the left bank, whose chain drive is at its -Z end."""
    sense = -1.0 if bank == "L" else 1.0
    chain = chain_dir(bank)
    # chain plane in bank-local z, and the same measured as if the drive were at +Z
    chain_z = chain * L.CHAIN_Z[bank]
    reach = chain_z if chain > 0 else 2 * ZC - chain_z
    tip = reach + NOSE_PAST_CHAIN

    za = E0 + CBORE_D + 0.6                                   # non-chain end
    m1, m2 = BULK_Z
    jspans = [(za, E0 + 17.0), (m1 - 8.0, m1 + 8.0), (m2 - 8.0, m2 + 8.0), (E1 - 16.0, E1 - 1.4)]
    jz1 = jspans[-1][1]

    zb = za + 0.05
    segs = [("L", (zb, 14.6)), ("L", (zb + 1.0, 15.6))]
    for c in sorted(CYL_Z):
        segs += [("L", (c - 20.0, 15.6)), ("L", (c - 18.8, 16.8)), ("L", (c + 18.8, 16.8)), ("L", (c + 20.0, 15.6))]
    segs += [
        ("L", (jz1 - 0.4, 15.6)), ("L", (jz1 - 0.4, 19.8)), ("L", (jz1 + 0.2, 20.3)), ("L", (E1 - 0.5, 20.3)),
        ("L", (E1 - 0.15, 19.6)), ("L", (E1 - 0.15, 15.2)), ("L", (E1 + 1.4, 15.2)), ("L", (E1 + 2.2, NOSE_R)),
        ("L", (tip - 1.0, NOSE_R)), ("L", (tip, NOSE_R - 1.0)), ("L", (tip, 0.0)),
    ]
    core = along_z(CX, CY, (zb, 0.0), segs)

    # nose: tapped end, half-moon key seat
    core -= along_z(CX, CY, (tip - 24.0, 0.0), [
        ("L", (tip - 24.0, 4.6)), ("L", (tip - 20.0, 5.4)), ("L", (tip - 1.6, 5.4)),
        ("L", (tip + 0.1, 7.2)), ("L", (tip + 0.1, 0.0))])
    key_z = reach - 5.0                                        # under the sprocket key
    core -= cylx(CY + NOSE_R - 2.8 + 9.5, key_z, 9.5, CX - 2.5, CX + 2.5)
    # non-chain end centre drilling
    core -= along_z(CX, CY, (za - 0.1, 0.0), [
        ("L", (za - 0.1, 6.4)), ("L", (za + 2.2, 4.1)), ("L", (za + 14.0, 4.1)), ("L", (za + 16.0, 0.0))])

    journals = []
    for lo, hi in jspans:
        mid = (lo + hi) / 2
        jn = along_z(CX, CY, (lo, 13.0), [
            ("L", (lo, JOURNAL_R - 0.9)), ("L", (lo + 0.9, JOURNAL_R)),
            ("L", (mid - 1.7, JOURNAL_R)), ("L", (mid - 0.9, JOURNAL_R - 1.0)),
            ("L", (mid + 0.9, JOURNAL_R - 1.0)), ("L", (mid + 1.7, JOURNAL_R)),
            ("L", (hi - 0.9, JOURNAL_R)), ("L", (hi, JOURNAL_R - 0.9)), ("L", (hi, 13.0)),
        ])
        for ang in (100.0, 280.0):
            a = math.radians(ang)
            jn -= cyl((CX, CY, mid), (CX + 30 * math.cos(a), CY + 30 * math.sin(a), mid), 1.4)
        journals.append(one(jn))
    core = one(core)
    if chain < 0:
        core = one(about_zc(core))
        journals = [one(about_zc(j)) for j in journals]

    base = {side: cam_lobe(side, sense) for side in SIDES}
    cyls = bank_cylinders(bank)
    lobes = []
    for c, n in cyls.items():
        for side in SIDES:
            z = c + S.SIDES[side]["lobe_z"]
            lobes.append(base[side].moved(spin_about_cam(lobe_phase(bank, n), z)))

    polished = compound(lobes + journals)
    premesh(core, 0.34)
    premesh(polished, 0.34)
    return [Body(core, "steel_forged"), Body(polished, "steel_polished")]


# =============================================================================
# cam housing
# =============================================================================
def end_flange_pockets():
    """Webbed relief of the end face; the same on both ends."""
    floor = E1 - 3.2
    z = (floor - 6.0, E1 + 6.0)
    keep = [cylz(CX, CY, 33.0, *z)]
    keep += [cylz(*S.SIDES[s]["pivot"], 13.8, *z) for s in SIDES]
    keep += [cylz(x, y, 7.0 if r > 3 else 5.6, *z) for x, y, r, _ in END_HOLES]
    keep.append(cylz(SPRAY_X, 0.0, 8.8, *z))
    for sy in (1, -1):
        pivot = (318.0, sy * 40.0)
        keep += [
            vt.bar_xy((CX, CY), pivot, 5.0, *z),
            vt.bar_xy(pivot, (329.5, sy * 62.0), 4.4, *z),
            vt.bar_xy(pivot, (338.0, sy * 40.0), 4.4, *z),
            vt.bar_xy(pivot, (292.0, sy * 62.0), 4.4, *z),
            vt.bar_xy((CX, sy * 30.0), (292.0, sy * 80.0), 4.4, *z),
            vt.bar_xy((292.0, sy * 62.0), (270.5, sy * 62.0), 4.4, *z),
            vt.bar_xy((301.0, sy * 54.0), (301.0, sy * 82.0), 12.0, *z),     # cover stud
        ]
    keep.append(vt.bar_xy((CX, CY), (338.0, CY), 5.0, *z))
    region = rbox(X0 + 4.0, X1 - 4.5, -HY + 5.5, HY - 5.5, floor, E1 + 4.0, 5.0, "z")
    cells = pockets(region, keep, "z", floor)
    return cells + [about_zc(c) for c in cells]


OUTER_FLOOR = 335.2


def outboard_recess():
    """One shallow tray in the outer wall, leaving a rim all round."""
    region = rbox(OUTER_FLOOR, X1 + 8.0, -HY + 7.0, HY - 7.0, E0 + 6.0, E1 - 6.0, 10.0, "x")
    return pockets(region, [], "x", OUTER_FLOOR, r_corner=10.0, chamfer=1.8)


def outboard_ribs():
    """Round-crowned casting ribs standing in the tray: the swelling over the cam
    gallery, ribs over the bearing walls, braces and plug bosses."""
    clip = box(OUTER_FLOOR - 0.4, X1, -HY + 8.0, HY - 8.0, E0 + 7.0, E1 - 7.0)

    def rib(p0, p1, r, crown):                # (y, z) -> (y, z)
        x = crown - r
        return cyl((x, p0[0], p0[1]), (x, p1[0], p1[1]), r) & clip

    def boss(y, z, r):
        return turned((OUTER_FLOOR - 0.4, 0.0), [
            ("L", (OUTER_FLOOR - 0.4, r + 0.6)), ("L", (X1 - 1.4, r)), ("L", (X1, r - 1.4)), ("L", (X1, 0.0)),
        ]).moved(bd.Location((0, y, z))) & clip

    out = [rib((0.0, E0 + 3), (0.0, E1 - 3), 19.0, X1)]
    for z in BULK_Z:
        out.append(rib((-HY, z), (HY, z), 5.6, X1))
        out += [boss(sy * 54.0, z, 8.2) for sy in (1, -1)]
    for c in CYL_Z:
        out.append(boss(0.0, c, 13.0))
        for sy in (1, -1):
            for dz in (-1, 1):
                out.append(rib((sy * 7.0, c + dz * 9.0), (sy * 54.0, c + dz * 59.0), 3.8, X1 - 0.6))
    return out


def bulkhead_trim(m):
    """Drops the top and bottom of a bearing wall below the cover face."""
    pts = [(276.5, 94.0), (283.5, 69.0), (292.0, 60.0), (309.0, 58.0), (318.0, 63.5), (324.0, 94.0)]
    wire = bd.Wire.make_polygon([V(x, y, m - BULK_H - 1.0) for x, y in pts], close=True)
    cut = bd.Solid.extrude(bd.Face(wire), V(0, 0, 2 * BULK_H + 2.0))
    cut = safe_fillet(cut, [e for e in cut.edges().filter_by(bd.Axis.Z) if e.center().Y < 80], 7.0)
    return [cut, cut.mirror(bd.Plane.XZ)]


def spring_notch(zc, sy):
    """Opening in the head-side wall for a valve spring and its retainer. It runs
    out through the cover face so the housing can be drawn straight off."""
    x = X0 - 7.0
    yb, ya, w = 47.2, 76.5, 19.8

    def P(y, z):
        return V(x, sy * y, zc + z)

    line = bd.Edge.make_line
    edges = [
        line(P(94, -w - 3), P(HY, -w - 3)), line(P(HY, -w - 3), P(ya, -w)), line(P(ya, -w), P(yb, -w)),
        bd.Edge.make_three_point_arc(P(yb, -w), P(yb - w, 0), P(yb, w)),
        line(P(yb, w), P(ya, w)), line(P(ya, w), P(HY, w + 3)), line(P(HY, w + 3), P(94, w + 3)),
        line(P(94, w + 3), P(94, -w - 3)),
    ]
    return bd.Solid.extrude(bd.Face(bd.Wire(edges)), V(300.0 - x, 0, 0))


def inner_bosses():
    adds = []
    walls = [(E0 + END_T, 1), (E1 - END_T, -1)]
    walls += [(m + BULK_H * d, d) for m in BULK_Z for d in (1, -1)]
    for face, d in walls:
        end = face in (E0 + END_T, E1 - END_T)

        def prof(h, r, c, face=face, d=d):
            pts = [(face - d * 0.8, r), (face + d * (h - c), r), (face + d * h, r - c), (face + d * h, 0.0)]
            return (face - d * 0.8, 0.0), [("L", p) for p in pts]

        ring = along_z(CX, CY, *prof(2.8, 31.8, 1.2))
        adds.append(ring & box(XI - 1.0, XO, -HY, HY, face - 4, face + 4))
        for s in SIDES:
            px, py = S.SIDES[s]["pivot"]
            boss = along_z(px, py, *prof(4.0 if end else 5.0, 13.0, 1.4))
            adds.append(boss & box(XI, XO + 0.5, -HY, HY, face - 6, face + 6))
    return adds


def cover_stud_bosses():
    out = []
    for x, z in COVER_STUDS:
        for sy in (1, -1):
            boss = cyly(x, z, 5.3, min(sy * 64.0, sy * HY), max(sy * 64.0, sy * HY)) + cyl(
                (x, sy * 56.0, z), (x, sy * 64.0, z), 2.6, 5.3)
            out.append(boss & box(X0, X1, -HY, HY, E0, E1))
    return out


def return_boss(z):
    """Lug under the head side that takes the end of an oil return tube."""
    y = L.RETURN_TUBE_Y
    r = 11.5
    body = turned((246.0, 0.0), [
        ("L", (246.0, r - 1.4)), ("L", (247.4, r)), ("L", (X0 + 2.4, r)), ("L", (X0 + 2.4, 0.0)),
    ]).moved(bd.Location((0, y, z)))
    plate = box(X0, X0 + 2.4, y, -68.0, z - r, z + r)
    body = one(body + plate)
    body -= turned((245.0, 0.0), [
        ("L", (245.0, 10.8)), ("L", (246.2, 9.35)), ("L", (260.6, 9.35)), ("L", (261.4, 7.6)), ("L", (261.4, 0.0)),
    ]).moved(bd.Location((0, y, z)))
    return one(body)


def socket_plug(r, length, af):
    p = turned((0.0, 0.0), [
        ("L", (0.0, r - 0.4)), ("L", (0.4, r)), ("L", (length - 0.7, r)),
        ("L", (length, r - 0.7)), ("L", (length, 0.0)),
    ])
    return one(p - hex_prism((length - 3.0, 0, 0), (length + 1, 0, 0), af))


def make_housing():
    body = box(X0, X1, -HY, HY, E0, E1)
    body = safe_fillet(body, [e for e in body.edges().filter_by(bd.Axis.Y) if e.center().X > X1 - 1], 5.0)
    body = safe_fillet(body, [e for e in body.edges().filter_by(bd.Axis.Y) if e.center().X < X0 + 1], 0.8)

    body = body.cut(*end_flange_pockets())
    body = body.cut(*outboard_recess())

    # --- the three open bays and the shaped bearing walls ---------------------
    bays = [(E0 + END_T, BULK_Z[0] - BULK_H), (BULK_Z[0] + BULK_H, BULK_Z[1] - BULK_H),
            (BULK_Z[1] + BULK_H, E1 - END_T)]
    cuts = [rbox(XI, XO, -HY - 10, HY + 10, z0, z1, 5.0, "y") for z0, z1 in bays]
    for m in BULK_Z:
        cuts += bulkhead_trim(m)
    body = body.cut(*cuts)
    body = body.fuse(*inner_bosses(), *cover_stud_bosses())
    carriers = []
    for c in CYL_Z:
        for z in (c - 30.0, c + 30.0):
            carriers.append(rbox(SPRAY_X, XO + 1.0, -4.2, 4.2, z - 3.0, z + 3.0, 2.4, "x")
                            + cylz(SPRAY_X, 0, 4.2, z - 3.0, z + 3.0))
    body = body.fuse(*carriers)
    body = body.fuse(*outboard_ribs())
    body = one(body.clean())

    # --- clearances ------------------------------------------------------------
    cuts = []
    for c in CYL_Z:
        for side in SIDES:
            v = S.SIDES[side]
            sy = 1 if side == "in" else -1
            z = c + v["lobe_z"]
            cuts.append(spring_notch(c + v["face"][2], sy))
            px, py = v["pivot"]
            cuts.append(cylz(px, py, 14.9, z - 10.0, z + 10.0))              # rocker boss
            ang = sy * v["lift"] / S.rocker_arms(side)[0]                   # shoe at full lift
            ux, uy = (a - b for a, b in zip(vt.pad_center(side), v["pivot"]))
            cuts.append(cylz(px + math.cos(ang) * ux - math.sin(ang) * uy,
                             py + math.sin(ang) * ux + math.cos(ang) * uy, vt.RHO + 0.7, z - 8.5, z + 8.5))
        for y, z in S.STUD_YZ:                                               # head nuts
            cuts.append(cylx(y, c + z, 10.2, X0 - 7.0, 281.0))
        for _, y, z in S.CAM_NUT_POS:
            cuts.append(cylx(y, c + z, 4.05, X0 - 7.0, XI + 1.0))
    body = body.cut(*cuts)
    cuts = []
    for c in CYL_Z:
        cuts += [cylx(y, c + z, 12.0, X0 - 2.0, X0 + 0.8) for y, z in S.STUD_YZ]
        cuts += pockets(rbox(X0 - 3.0, X0 + 1.6, -18.0, 18.0, c - 27.0, c + 27.0, 6.0, "x"), [], "x", X0 + 1.6,
                        r_corner=6.0, chamfer=0.8)
    body = body.cut(*cuts)

    # --- bores -----------------------------------------------------------------
    cuts = [cylz(CX, CY, BORE_R, E0 - 2, E1 + 2)]
    cbore = along_z(CX, CY, (E1 - CBORE_D, 0.0), [
        ("L", (E1 - CBORE_D, CBORE_R)), ("L", (E1 - 0.6, CBORE_R)), ("L", (E1 + 0.4, CBORE_R + 1.0)),
        ("L", (E1 + 0.4, 0.0))])
    cuts += [cbore, about_zc(cbore)]
    for side in SIDES:
        px, py = S.SIDES[side]["pivot"]
        cuts.append(cylz(px, py, S.ROCKER_SHAFT_R + 0.03, E0 - 2, E1 + 2))
        sink = along_z(px, py, (E1 - 1.0, 0.0), [
            ("L", (E1 - 1.0, S.ROCKER_SHAFT_R + 0.03)), ("L", (E1 + 0.1, S.ROCKER_SHAFT_R + 1.1)),
            ("L", (E1 + 0.1, 0.0))])
        cuts += [sink, about_zc(sink)]
    for x, y, r, depth in END_HOLES:
        hole = along_z(x, y, (E1 - depth, 0.0), [
            ("L", (E1 - depth, r)), ("L", (E1 - 0.7, r)), ("L", (E1 + 0.1, r + 0.8)), ("L", (E1 + 0.1, 0.0))])
        cuts += [hole, about_zc(hole)]
    for x, z in COVER_STUDS:
        for sy in (1, -1):
            cuts.append(cyly(x, z, 3.02, min(sy * 66, sy * 85), max(sy * 66, sy * 85)))
    # oil: spray-bar gallery, drains through the bearing walls, plugged outer bosses
    cuts.append(cylz(SPRAY_X, 0.0, SPRAY_R + 0.03, E0 + 3.0, E1 - 3.0))
    for z0, z1 in ((E0 - 2, E0 + 4.4), (E1 - 4.4, E1 + 2)):
        cuts.append(cylz(SPRAY_X, 0.0, 5.6, z0, z1))
    for m in BULK_Z:
        cuts += [cylz(300.0, sy * 46.5, 5.5, m - BULK_H - 6, m + BULK_H + 6) for sy in (1, -1)]
        cuts += [cylx(sy * 58.0, m, 3.4, X1 - 7.0, X1 + 5) for sy in (1, -1)]
    cuts += [cylx(0.0, c, 7.2, X1 - 4.0, X1 + 8) for c in CYL_Z]
    body = one(body.cut(*cuts))

    # --- cast skin and machined faces -------------------------------------------
    faces = [
        box(X0 - 5, X1 + 5, HY - 0.5, HY + 5, E0 - 5, E1 + 5),
        box(X0 - 5, X1 + 5, -HY - 5, -HY + 0.5, E0 - 5, E1 + 5),
        box(X0 - 5, X0 + 0.4, -HY + 0.5, HY - 0.5, E0 - 5, E1 + 5),
        box(X0 + 0.4, X1 + 5, -HY + 0.5, HY - 0.5, E1 - 0.35, E1 + 5),
        box(X0 + 0.4, X1 + 5, -HY + 0.5, HY - 0.5, E0 - 5, E0 + 0.35),
    ]
    faces = faces[0].fuse(*faces[1:])
    cast = body.cut(faces)
    machined = body & faces
    cast = cast.fuse(*[return_boss(z) for z in BULK_Z]).clean()

    cast = compound(s for s in cast.solids() if s.volume > 1.0)
    machined = compound(s for s in machined.solids() if s.volume > 0.5)

    # --- hardware that stays with the housing ------------------------------------
    stud = turned((68.0, 0.0), [("L", (68.0, 2.98)), ("L", (91.7, 2.98)), ("L", (92.3, 2.38)), ("L", (92.3, 0.0))])
    studs = []
    for x, z in COVER_STUDS:
        for sy in (1, -1):
            studs.append(stud.moved(bd.Location((x, 0, z), (0, 0, 90 * sy))))

    bar = along_z(SPRAY_X, 0.0, (E0 + 3.5, 0.0), [
        ("L", (E0 + 3.5, SPRAY_R - 0.4)), ("L", (E0 + 4.0, SPRAY_R)), ("L", (E1 - 4.0, SPRAY_R)),
        ("L", (E1 - 3.5, SPRAY_R - 0.4)), ("L", (E1 - 3.5, 0.0))])
    holes = [cyl((SPRAY_X, 0, c + dz), (SPRAY_X - 5, 0, c + dz), 0.8) for c in CYL_Z for dz in (-13.0, -5.0, 5.0, 13.0)]
    bar = one(bar.cut(*holes))

    plug = socket_plug(5.5, 4.0, 5.0)
    zinc = [plug.moved(bd.Location((SPRAY_X, 0.0, E1 - 4.3), (0, -90, 0))),
            plug.moved(bd.Location((SPRAY_X, 0.0, E0 + 4.3), (0, 90, 0)))]
    gallery = socket_plug(7.1, 4.4, 7.0)
    dark = [gallery.moved(bd.Location((X1 - 4.0, 0, c))) for c in CYL_Z]
    small = socket_plug(3.35, 3.2, 3.4)
    zinc += [small.moved(bd.Location((X1 - 3.4, sy * 58.0, m))) for m in BULK_Z for sy in (1, -1)]

    out = [
        Body(cast, "al_cast"), Body(machined, "al_machined"),
        Body(compound(studs + dark), "steel_dark"), Body(bar, "steel_polished"),
        Body(compound(zinc), "steel_zinc"),
    ]
    for body in out:
        premesh(body.shape, 0.5)
    return out


# =============================================================================
# valve covers (modelled as the upper one, +Y; the lower one is turned over)
# =============================================================================
COVER_Y0 = HY + S.COVER_GASKET_T                        # flange underside
COVER_Y1 = COVER_Y0 + S.COVER_FLANGE_T                  # flange top
COVER_XA, COVER_XB = 264.6, 336.0
FLANGE_HZ = 173.5
SPOT_T = vt.SPOT_T


def cushion(x0, x1, z0, z1, radius, shoulder):
    """Dished block with a rounded-rectangle plan. `shoulder` is its side
    profile as (inset, y) points: foot, knee, (arc mid), crown. Built from
    extrusions and quarter turns so that every surface is analytic."""
    (i0, y0), (i1, y1), (im, ym), (i2, y2) = shoulder
    line, arc = bd.Edge.make_line, bd.Edge.make_three_point_arc

    def across(lo, hi, to3d):
        """Cross-section with both shoulders."""
        a = [to3d(lo + i0, y0), to3d(lo + i1, y1), to3d(lo + im, ym), to3d(lo + i2, y2)]
        b = [to3d(hi - i0, y0), to3d(hi - i1, y1), to3d(hi - im, ym), to3d(hi - i2, y2)]
        return bd.Face(bd.Wire([
            line(a[0], a[1]), arc(a[1], a[2], a[3]), line(a[3], b[3]), arc(b[3], b[2], b[1]),
            line(b[1], b[0]), line(b[0], a[0])]))

    long_ = bd.Solid.extrude(across(x0, x1, lambda x, y: V(x, y, z0 + radius)), V(0, 0, z1 - z0 - 2 * radius))
    short = bd.Solid.extrude(across(z0, z1, lambda z, y: V(x0 + radius, y, z)), V(x1 - x0 - 2 * radius, 0, 0))
    corners = []
    for cx, dx, start in ((x0 + radius, -1, 0), (x1 - radius, 1, 0)):
        for cz, dz in ((z0 + radius, -1), (z1 - radius, 1)):
            def P(inset, y, cx=cx, cz=cz, dx=dx):
                return V(cx + dx * (radius - inset), y, cz)

            face = bd.Face(bd.Wire([
                line(V(cx, y0, cz), P(i0, y0)), line(P(i0, y0), P(i1, y1)), arc(P(i1, y1), P(im, ym), P(i2, y2)),
                line(P(i2, y2), V(cx, y2, cz)), line(V(cx, y2, cz), V(cx, y0, cz))]))
            sweep = 90.0 if dx * dz < 0 else -90.0
            corners.append(bd.Solid.revolve(face, sweep, bd.Axis((cx, 0, cz), (0, 1, 0))))
    return one(long_.fuse(short, *corners).clean())


def cover_outline(y0, y1, inset=0.0):
    """Perimeter flange with round ears at the studs."""
    f = rbox(COVER_XA + inset, COVER_XB - inset, y0, y1,
             ZC - FLANGE_HZ + inset, ZC + FLANGE_HZ - inset, 8.0, "y")
    f = f.fuse(*[cyly(x, z, 6.1 - inset, y0, y1) for x, z in COVER_STUDS])
    f &= box(COVER_XA + inset, COVER_XB - inset, y0 - 1, y1 + 1, E0 + 2.0 + inset, E1 - 2.0 - inset)
    f = one(f).clean()
    ups = list(f.edges().filter_by(bd.Axis.Y))
    for r in (2.6, 1.6, 0.9):
        try:
            out = f.fillet(r, ups)
            if out.is_valid and out.volume > 0:
                return out
        except Exception:
            pass
    return f


def make_cover():
    flange = cover_outline(COVER_Y0, COVER_Y1)
    flange = safe_chamfer(flange, flange.faces().sort_by(bd.Axis.Y)[-1].edges(), 0.8)

    h = FLANGE_HZ - 6.9
    dome = cushion(265.5, 335.3, ZC - h, ZC + h, 15.0,
                   ((0.0, COVER_Y1 - 1.4), (0.8, 90.0), (3.7, 95.8), (10.0, 98.3)))
    dome = one(dome.cut(*[cyly(x, z, 5.9, COVER_Y1, COVER_Y1 + 20) for x, z in COVER_STUDS]))
    body = one(flange + dome)

    # ribs: five along the bank, tied across above the bearing walls
    top = S.COVER_OUTER_Y - 0.15
    ribs = []
    for i, x in enumerate((282.0, 291.7, 301.3, 311.0, 320.6)):
        half = h - 16.0
        foot = 95.8 if i in (0, 4) else 96.6
        pts = [(-half - 1.5, foot), (half + 1.5, foot), (half + 1.5, 96.9),
               (half - 3.6, top), (-half + 3.6, top), (-half - 1.5, 96.9)]
        wire = bd.Wire.make_polygon([V(x - 1.7, y, ZC + z) for z, y in pts], close=True)
        rib = bd.Solid.extrude(bd.Face(wire), V(3.4, 0, 0))
        rib = safe_fillet(rib, [e for e in rib.edges().filter_by(bd.Axis.Z) if e.center().Y > top - 0.1], 1.4)
        ribs.append(rib)
    for z in (*BULK_Z, ZC - h + 17.6, ZC + h - 17.6):
        pts = [(272.0, 95.4), (330.4, 95.4), (330.4, 96.7), (325.0, top - 0.35), (278.0, top - 0.35), (272.0, 96.7)]
        wire = bd.Wire.make_polygon([V(x, y, z - 1.6) for x, y in pts], close=True)
        rib = bd.Solid.extrude(bd.Face(wire), V(0, 0, 3.2))
        rib = safe_fillet(rib, [e for e in rib.edges().filter_by(bd.Axis.X) if e.center().Y > top - 0.5], 1.2)
        ribs.append(rib)
    body = one(body.fuse(*ribs))

    cavity = cushion(269.0, 332.9, ZC - h + 0.5, ZC + h - 0.5, 11.0,
                     ((0.0, COVER_Y0 - 1.0), (0.2, 87.0), (2.6, 92.8), (8.4, 95.5)))
    cavity = one(cavity.cut(*[cyly(x, z, 7.9, 70.0, 96.5) for x, z in COVER_STUDS]))
    body -= cavity
    body = body.cut(*[cyly(x, z, 3.15, COVER_Y0 - 2, COVER_Y1 + 3) for x, z in COVER_STUDS])
    body = one(body)

    spots = []
    for x, z in COVER_STUDS:
        disc = turned((COVER_Y1 - 0.05, 3.15), [
            ("L", (COVER_Y1 - 0.05, 4.7)), ("L", (COVER_Y1 + SPOT_T - 0.3, 4.7)),
            ("L", (COVER_Y1 + SPOT_T, 4.4)), ("L", (COVER_Y1 + SPOT_T, 3.15)),
        ]).moved(bd.Location((x, 0, z), (0, 0, 90)))
        spots.append(disc)
    body = one(body.cut(*spots))
    out = [Body(body, "mg_cover"), Body(compound(spots), "al_machined")]
    for b in out:
        premesh(b.shape, 0.34)
    return out


def make_gasket():
    g = cover_outline(HY + 0.03, COVER_Y0 - 0.03, inset=0.14)
    h = FLANGE_HZ - 7.4
    opening = rbox(269.15, 332.6, 70, 90, ZC - h, ZC + h, 7.0, "y")
    opening = opening.cut(*[cyly(x, z, 5.6, 60, 100) for x, z in COVER_STUDS])
    g = g.cut(*opening.solids())
    g = one(g.cut(*[cyly(x, z, 3.4, 70, 90) for x, z in COVER_STUDS]))
    premesh(g, 0.34)
    return g


# =============================================================================
# end plug, studs, nuts
# =============================================================================
def make_end_plug():
    """Cup plug closing the cam bore at the end away from the chain."""
    z = E0
    plug = along_z(CX, CY, (z + 1.8, 0.0), [
        ("L", (z + 1.8, 18.5)), ("L", (z + 0.3, 21.5)), ("L", (z + 0.3, 27.3)), ("L", (z + 1.0, 28.05)),
        ("L", (z + 3.8, 28.05)), ("L", (z + 3.8, 0.0))])
    premesh(plug, 0.28)
    return [Body(plug, "al_machined")]


@lru_cache(maxsize=None)
def shared():
    cam_nut, cam_washer = vt.make_nut(10.0, vt.NUT_CAM, 4.0, 6.0, vt.WASHER_CAM)
    cov_nut, cov_washer = vt.make_nut(7.9, 5.0, 3.04, 4.55, 1.1)
    end = vt.CAM_NUT_FACE + vt.WASHER_CAM + vt.NUT_CAM + 2.0
    cam_stud = vt.stud((X0 - 11.5, 0.0, 0.0), (end, 0.0, 0.0), 3.94)
    for shape in (cam_nut, cam_washer, cov_nut, cov_washer, cam_stud):
        premesh(shape, 0.3)
    return {
        "housing": make_housing(),
        "cover": make_cover(),
        "gasket": [Body(make_gasket(), "gasket")],
        "plug": make_end_plug(),
        "cam_nut": [Body(cam_nut, "steel_zinc"), Body(cam_washer, "steel_zinc")],
        "cover_nut": [Body(cov_nut, "steel_zinc"), Body(cov_washer, "steel_zinc")],
        "cam_stud": [Body(cam_stud, "steel_dark")],
    }


def build(bank):
    s = shared()
    out = [
        placed("cam-housing", s["housing"]),
        placed("camshaft", make_camshaft(bank)),
        placed("cam-end-plug", s["plug"], bd.Location() if chain_dir(bank) > 0 else turn_over()),
    ]
    # four housing-to-head nuts per cylinder, numbered along the bank
    i = 0
    for c in CYL_Z:
        for _, y, z in S.CAM_NUT_POS:
            i += 1
            out.append(placed(f"cambox-stud_{i}", s["cam_stud"], bd.Location((0, y, c + z))))
            out.append(placed(f"cambox-nut_{i}", s["cam_nut"], bd.Location((vt.CAM_NUT_FACE, y, c + z))))
    for name, sy in (("up", 1), ("lo", -1)):
        turn = bd.Location() if sy > 0 else turn_over()
        out.append(placed(f"valve-cover_{name}", s["cover"], turn))
        out.append(placed(f"cover-gasket_{name}", s["gasket"], turn))
        for i, (x, z) in enumerate(COVER_STUDS, 1):
            at = bd.Location((x, sy * (COVER_Y1 + SPOT_T + 0.02), z), (0, 0, 90 * sy))
            out.append(placed(f"cover-nut_{name}-{i}", s["cover_nut"], at))
    return out
