"""Under the skin: transaxle, shafts, suspension, front compartment, cabin.

Car frame, mm. The gearbox is drawn in the engine's frame (cad/layout.py) and
moved into place, so that it meets the engine's flywheel face exactly.
"""

import numpy as np

import dims as D
import geo as G

ENGINE_AT = np.array([0.0, D.ENGINE_Y, D.ENGINE_Z])
AXLE_Y = D.WHEEL_Y
Z_FRONT = D.z(D.S_FRONT)
Z_REAR = D.z(D.S_REAR)


def at(x, y, s):
    return np.array([x, y, D.z(s)], float)


def path(*points, step=12.0, smooth=0.0):
    p = np.array(points, float)
    q = G.resample(p, step=step)
    return G.smooth_path(q, smooth) if smooth else q


def bent(*points, radius=0.18, n=10):
    p = np.array(points, float)
    return G.resample(G.spline(p, n), step=14)


def rod(a, b, r, n=14):
    return G.tube(np.array([a, b], float), r, n)


def bolt(centre, axis, r=9.0, h=8.0):
    return G.lathe([(r * 1.35, 0), (r * 1.35, 2), (r, 2.2), (r, h), (r * 0.7, h + 1.5), (0.2, h + 1.6)],
                   centre, axis, n=6, crease=30)


def disc_along(r, h0, h1, centre, axis, bevel=4.0, n=48):
    return G.lathe([(0.2, h0), (r - bevel, h0), (r, h0 + bevel), (r, h1 - bevel), (r - bevel, h1), (0.2, h1)],
                   centre, axis, n=n, crease=35)


# --- 915 transaxle -----------------------------------------------------------------
def _section(w, h, yc, z, e, n=72, flat_bottom=0.0):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    c, s = np.cos(a), np.sin(a)
    x = np.sign(c) * np.abs(c) ** e * w / 2
    y = np.sign(s) * np.abs(s) ** e * h / 2 + yc
    return np.stack([x, y, np.full(n, z)], 1)


def _casting(stations):
    """Loft rounded sections: (z, width, height, y centre, squareness)."""
    st = np.array(stations, float)
    zs = np.linspace(st[0, 0], st[-1, 0], 90)
    order = np.argsort(st[:, 0])
    cols = [np.interp(zs, st[order, 0], st[order, k]) for k in range(1, 5)]
    cols = [G.smooth_path(c[:, None], 1.6)[:, 0] for c in cols]
    rows = np.stack([_section(cols[0][i], cols[1][i], cols[2][i], zs[i], cols[3][i]) for i in range(len(zs))])
    side = G.grid(rows, closed_v=True)
    centre = np.stack([np.zeros(len(side.p)), np.interp(side.p[:, 2], zs[::-1], cols[2][::-1]), side.p[:, 2]], 1)
    if np.mean(np.sum((side.p - centre) * side.n, axis=1)) < 0:
        side = side.flip()
    parts = [side]
    for i, sign in ((0, 1), (len(zs) - 1, -1)):
        ring = rows[i]
        v = np.vstack([ring, ring.mean(axis=0)])
        k = len(ring)
        t = np.array([[j, (j + 1) % k, k] for j in range(k)])
        cap = G.Mesh(v, t)
        if cap.n[k, 2] * sign < 0:
            cap = G.Mesh(v, t[:, ::-1])
        parts.append(cap)
    return G.merge(parts), rows, zs


def gearbox():
    """Engine frame: z -205 is the case face; the axle crosses at y -62, z -405."""
    out = {"cast": [], "cast_dark": [], "steel": [], "steel_dark": [], "boot": []}
    shell, rows, zs = _casting([
        (-207, 348, 318, -18, 0.82), (-230, 352, 322, -18, 0.82), (-262, 330, 300, -18, 0.86),
        (-320, 262, 270, -24, 0.82), (-370, 262, 262, -40, 0.76), (-440, 252, 258, -40, 0.74),
        (-482, 212, 236, -18, 0.66), (-560, 196, 224, -14, 0.62), (-640, 188, 214, -14, 0.62),
        (-652, 202, 228, -14, 0.62), (-668, 202, 228, -14, 0.62), (-676, 168, 192, -12, 0.66),
        (-722, 136, 150, -8, 0.78), (-735, 108, 118, -8, 0.82),
    ])
    out["cast"].append(shell)

    def surface(angle, z):
        i = np.argmin(np.abs(zs - z))
        j = int(round(angle / (2 * np.pi) * rows.shape[1])) % rows.shape[1]
        p = rows[i, j]
        c = np.array([0, rows[i, :, 1].mean(), p[2]])
        n = (p - c) / np.linalg.norm(p - c)
        return p, n

    # stiffening ribs along the case and across the bell
    for deg in (22, 62, 90, 118, 158, 205, 250, 290, 335):
        run = []
        for z in np.linspace(-470, -645, 20):
            p, n = surface(np.radians(deg), z)
            run.append(p + n * 3)
        out["cast"].append(G.sweep(np.array(run), G.rounded_rect(8, 10, 3), up=(0, 1, 0)))
    for deg in range(0, 360, 30):
        run = []
        for z in np.linspace(-212, -345, 18):
            p, n = surface(np.radians(deg + 8), z)
            run.append(p + n * 3)
        out["cast"].append(G.sweep(np.array(run), G.rounded_rect(8, 11, 3)))
    # flange against the engine, with its nuts
    ring = _section(362, 332, -18, -213, 0.82)
    out["cast"].append(G.sweep(ring, G.rounded_rect(16, 14, 4), up=(0, 0, 1), closed=True))
    for deg in (35, 90, 145, 215, 270, 325):
        a = np.radians(deg)
        p = np.array([np.cos(a) * 168, np.sin(a) * 153 - 18, -222])
        out["steel_dark"].append(bolt(p, (0, 0, -1), 10, 10))
    # differential: side covers and output flanges across the axle line
    for sx in (-1, 1):
        c = np.array([sx * 118.0, -62, -405])
        out["cast"].append(disc_along(116, -6, 30, c, (sx, 0, 0), 9, n=64))
        out["cast_dark"].append(disc_along(62, 30, 40, c, (sx, 0, 0), 4))
        for k in range(10):
            a = 2 * np.pi * k / 10
            d = np.array([0, np.cos(a), np.sin(a)])
            out["cast"].append(G.sweep(np.array([c + d * 60 + [sx * 31, 0, 0], c + d * 100 + [sx * 31, 0, 0]]),
                                       G.rounded_rect(9, 9, 3), up=(1, 0, 0)))
            out["steel_dark"].append(bolt(c + np.array([sx * 30, np.cos(a + 0.3) * 103, np.sin(a + 0.3) * 103]),
                                          (sx, 0, 0), 7, 7))
        out["steel"].append(disc_along(48, 38, 58, c, (sx, 0, 0), 3))
        for k in range(6):
            a = 2 * np.pi * k / 6
            out["steel_dark"].append(bolt(c + np.array([sx * 58, np.cos(a) * 34, np.sin(a) * 34]), (sx, 0, 0), 6, 6))
    # starter on the upper right of the bell, with its solenoid
    sm = np.array([108.0, 122, -330])
    out["steel_dark"].append(disc_along(48, 0, 150, sm, (0, 0, 1), 10))
    out["cast"].append(disc_along(52, -26, 8, sm, (0, 0, 1), 6))
    out["steel"].append(disc_along(28, 6, 118, sm + [-14, 56, 0], (0, 0, 1), 5, n=32))
    out["boot"].append(G.tube(bent(sm + [-14, 60, 118], sm + [4, 96, 150], sm + [60, 100, 190]), 7, 8))
    # clutch release arm
    out["steel_dark"].append(rod((-165, -30, -268), (-196, -30, -268), 16))
    out["steel_dark"].append(G.sweep(path((-194, -30, -268), (-214, -112, -262)), G.rounded_rect(10, 26, 4),
                                     up=(1, 0, 0)))
    # nose cover bolts, shift shaft, mount ears, drain and fill plugs
    for deg in (45, 135, 225, 315):
        a = np.radians(deg)
        out["steel_dark"].append(bolt(np.array([np.cos(a) * 74, np.sin(a) * 84 - 14, -668]), (0, 0, -1), 7, 8))
    out["steel"].append(rod((0, -8, -735), (0, -8, -772), 11))
    out["boot"].append(G.lathe([(24, 0), (18, 9), (22, 14), (16, 21), (19, 26), (12, 34)], (0, -8, -735),
                               (0, 0, -1), n=32, crease=60))
    for sx in (-1, 1):
        out["cast"].append(G.box((60, 22, 56), r=6).move((sx * 112, 44, -655)))
        out["boot"].append(disc_along(27, 0, 22, (sx * 130, 54, -655), (0, 1, 0), 5))
        out["steel_dark"].append(bolt(np.array([sx * 130.0, 76, -655]), (0, 1, 0), 8, 9))
    for z, y in ((-540, -126), (-590, -126)):
        out["steel_dark"].append(bolt(np.array([0.0, y + 2, z]), (0, -1, 0), 13, 12))
    return {k: [m.move(ENGINE_AT) for m in v] for k, v in out.items()}


# --- drive shafts ----------------------------------------------------------------
def _cv(centre, direction):
    parts = {"steel_dark": [disc_along(52, -4, 30, centre, direction, 4)],
             "steel": [disc_along(54, 30, 36, centre, direction, 2)], "boot": []}
    d = np.array(direction, float)
    prof = [(49, 34), (50, 44), (40, 49), (45, 56), (34, 62), (38, 69), (28, 75), (31, 82), (22, 88),
            (22, 98), (17, 102)]
    parts["boot"].append(G.lathe(prof, centre, direction, n=40, crease=50))
    for k in range(6):
        a = 2 * np.pi * k / 6
        off = G.rot_to((1, 0, 0), direction) @ np.array([0, np.cos(a) * 38, np.sin(a) * 38])
        parts["steel"].append(bolt(centre + off - d * 4, -d, 5, 5))
    return parts


def driveshaft(side):
    """side +1 right, -1 left. Drawn about the axle line, so it can spin."""
    x0, x1 = side * 177.0, side * 566.0
    inner = _cv(np.array([x0, AXLE_Y, Z_REAR]), (side, 0, 0))
    outer = _cv(np.array([x1, AXLE_Y, Z_REAR]), (-side, 0, 0))
    out = {"steel_dark": [], "steel": [], "boot": []}
    for part in (inner, outer):
        for k, v in part.items():
            out[k] += v
    out["steel"].append(rod((x0 + side * 96, AXLE_Y, Z_REAR), (x1 - side * 96, AXLE_Y, Z_REAR), 15, 20))
    return out


# --- rear suspension -----------------------------------------------------------------
TUBE_S, TUBE_Y = 2790.0, 322.0


def torsion_tube():
    out = {"steel_dark": [], "cast_dark": [], "steel": []}
    out["steel_dark"].append(rod(at(-640, TUBE_Y, TUBE_S), at(640, TUBE_Y, TUBE_S), 48, 32))
    for sx in (-1, 1):
        for x, r, w in ((338, 62, 56), (636, 70, 40)):
            out["cast_dark"].append(disc_along(r, -w / 2, w / 2, at(sx * x, TUBE_Y, TUBE_S), (sx, 0, 0), 8))
        out["steel"].append(disc_along(26, 20, 40, at(sx * 636, TUBE_Y, TUBE_S), (sx, 0, 0), 4, n=24))
        out["cast_dark"].append(G.box((90, 60, 80), r=14).move(at(sx * 140, TUBE_Y + 44, TUBE_S)))
    return out


def trailing_arm(side):
    hub = at(side * 590, AXLE_Y, D.S_REAR)
    pivot = at(side * 340, TUBE_Y - 20, 2878)
    out = {"cast": [], "steel_dark": [], "steel": [], "boot": []}
    spine = bent(pivot, at(side * 388, 296, 2975), at(side * 470, 290, 3080), at(side * 548, 300, 3160),
                 at(side * 575, 312, 3205))
    k = np.linspace(0, 1, len(spine))
    scale = np.stack([0.8 + 0.45 * k, 0.8 + 0.55 * np.sin(np.pi * k * 0.9)], 1)
    out["cast"].append(G.sweep(spine, G.rounded_rect(54, 66, 22, n=6), scale=scale, crease=50))
    out["cast"].append(G.sweep(bent(at(side * 470, 296, 3085), at(side * 600, 300, 3100), hub + [side * 12, -6, -60]),
                               G.rounded_rect(30, 50, 12), crease=50))
    out["cast"].append(disc_along(76, -52, 36, hub, (side, 0, 0), 12))
    out["steel"].append(disc_along(40, 36, 56, hub, (side, 0, 0), 4, n=32))
    out["steel_dark"].append(rod(pivot - [side * 46, 0, 0], pivot + [side * 46, 0, 0], 34, 24))
    out["steel"].append(rod(pivot - [side * 58, 0, 0], pivot + [side * 58, 0, 0], 12, 16))
    # shock eye
    out["cast"].append(disc_along(24, -30, 30, at(side * 540, 272, 3280), (side, 0, 0), 5, n=24))
    out["cast"].append(G.sweep(path(hub + [side * -30, -22, 20], at(side * 540, 272, 3280)),
                               G.rounded_rect(34, 40, 12), crease=50))
    return out


def spring_plate(side):
    a = at(side * 664, TUBE_Y, TUBE_S)
    b = at(side * 628, AXLE_Y - 6, D.S_REAR - 20)
    run = path(a, b, step=20)
    k = np.linspace(0, 1, len(run))
    scale = np.stack([np.ones(len(run)), 1.55 - 0.6 * np.sin(np.pi * k)], 1)
    out = {"steel_dark": [G.sweep(run, G.rounded_rect(11, 66, 4), up=(0, 1, 0), scale=scale, crease=50)],
           "steel": []}
    for p, r in ((a, 40), (b, 34)):
        out["steel_dark"].append(disc_along(r, -8, 8, p, (side, 0, 0), 3))
    for dz, dy in ((-18, 22), (-18, -22), (-70, 0)):
        out["steel"].append(bolt(b + [side * 8, dy, dz], (side, 0, 0), 9, 9))
    return out


def damper(bottom, top, r=27.0, spring=False):
    bottom, top = np.array(bottom, float), np.array(top, float)
    axis = top - bottom
    length = np.linalg.norm(axis)
    d = axis / length
    out = {"steel_dark": [], "chrome": [], "boot": [], "cast": [], "spring": []}
    out["steel_dark"].append(rod(bottom + d * 16, bottom + d * length * 0.56, r, 24))
    out["cast"].append(disc_along(r + 4, length * 0.54, length * 0.565, bottom, d, 2, n=32))
    out["chrome"].append(rod(bottom + d * length * 0.55, top - d * 40, 10, 16))
    prof = []
    for k in range(9):
        h = length * (0.68 + 0.2 * k / 8)
        prof.append((r * (0.95 if k % 2 else 0.78), h))
    out["boot"].append(G.lathe(prof, bottom, d, n=28, crease=50))
    out["cast"].append(disc_along(r * 1.9, length - 38, length - 14, bottom, d, 6, n=40))
    out["boot"].append(disc_along(r * 1.5, length - 14, length, bottom, d, 5, n=32))
    out["steel_dark"].append(bolt(top, d, 9, 12))
    out["steel_dark"].append(rod(bottom - np.array([30, 0, 0]), bottom + np.array([30, 0, 0]), 17, 20))
    return out


def rear_damper(side):
    return damper(at(side * 540, 272, 3280), at(side * 500, 690, 3368), 26)


def rear_antiroll():
    run = bent(at(-500, 262, 3226), at(-466, 238, 3320), at(-400, 236, 3350), at(0, 236, 3352),
               at(400, 236, 3350), at(466, 238, 3320), at(500, 262, 3226), n=14)
    out = {"steel_dark": [G.tube(run, 10, 12)], "boot": []}
    for sx in (-1, 1):
        out["boot"].append(rod(at(sx * 360, 236, 3330), at(sx * 360, 236, 3372), 19, 20))
    return out


# --- front suspension --------------------------------------------------------------
def front_strut(side):
    foot = at(side * 604, 262, 940)
    head = at(side * 516, 758, 1000)
    out = damper(foot + np.array([side * -2, 74, 6]), head, 29)
    out["cast"].append(G.sweep(path(foot, foot + [side * -3, 90, 7]), G.rounded_rect(62, 66, 22), up=(0, 0, 1),
                               crease=50))
    hub = at(side * 588, AXLE_Y, 940)
    out["cast"].append(disc_along(58, -40, 40, hub, (side, 0, 0), 12))
    out.setdefault("steel", []).append(disc_along(34, 40, 62, hub, (side, 0, 0), 4, n=32))
    out["cast"].append(G.sweep(path(hub, at(side * 560, 296, 1038)), G.rounded_rect(30, 36, 10), crease=50))
    out["cast"].append(disc_along(30, -30, 14, foot, (0, 1, 0), 8, n=32))
    return out


def control_arm(side):
    ball = at(side * 604, 236, 940)
    front = at(side * 300, 250, 872)
    rear = at(side * 306, 252, 1150)
    out = {"cast_dark": [], "boot": [], "steel": []}
    out["cast_dark"].append(G.sweep(bent(front, at(side * 450, 232, 908), ball), G.rounded_rect(48, 34, 14),
                                    crease=50))
    out["cast_dark"].append(G.sweep(bent(ball, at(side * 470, 236, 1040), rear), G.rounded_rect(40, 30, 12),
                                    crease=50))
    out["cast_dark"].append(rod(front + [0, 0, -34], rear + [0, 0, 34], 24, 20))
    out["steel"].append(disc_along(18, 18, 30, ball, (0, 1, 0), 3, n=20))
    for p in (front, rear):
        out["boot"].append(rod(p + [0, 0, -24], p + [0, 0, 24], 32, 24))
    return out


def front_torsion_bar(side):
    out = {"steel_dark": [rod(at(side * 304, 251, 1150), at(side * 296, 262, 1520), 17, 20)],
           "cast_dark": [disc_along(34, -22, 22, at(side * 296, 262, 1520), (0, 0, 1), 6)]}
    return out


def front_crossmember():
    run = bent(at(-300, 250, 872), at(-150, 232, 870), at(150, 232, 870), at(300, 250, 872), n=12)
    out = {"steel_dark": [G.sweep(run, G.rounded_rect(60, 44, 14), crease=50)], "cast": [], "boot": [], "steel": []}
    # steering rack, boots and tie rods
    out["cast"].append(rod(at(-250, 296, 1060), at(250, 296, 1060), 25, 24))
    out["cast"].append(rod(at(-150, 296, 1060), at(-195, 330, 1104), 24, 20))
    for sx in (-1, 1):
        prof = []
        for k in range(11):
            prof.append((22 - k + (6 if k % 2 else 0), 250 + k * 11.0))
        out["boot"].append(G.lathe(prof, at(0, 296, 1060), (sx, 0, 0), n=28, crease=50))
        out["steel"].append(rod(at(sx * 360, 296, 1060), at(sx * 560, 296, 1040), 9, 12))
    return out


def steering_column():
    run = bent(at(-195, 330, 1104), at(-262, 430, 1250), at(-350, 700, 1590), at(-366, 806, 1752), n=10)
    return {"steel_dark": [G.tube(run, 13, 14)]}


def front_antiroll():
    run = bent(at(-520, 244, 1000), at(-474, 236, 760), at(-420, 236, 720), at(0, 236, 714),
               at(420, 236, 720), at(474, 236, 760), at(520, 244, 1000), n=14)
    out = {"steel_dark": [G.tube(run, 10, 12)], "boot": []}
    for sx in (-1, 1):
        out["boot"].append(rod(at(sx * 390, 236, 700), at(sx * 390, 236, 742), 19, 20))
    return out


# --- front compartment -----------------------------------------------------------------
def fuel_tank():
    out = {"tank": [], "steel_dark": [], "boot": []}
    rows = []
    xs = np.linspace(-450, 450, 60)
    for x in xs:
        k = abs(x) / 450
        round_end = np.sqrt(max(1 - max(k - 0.82, 0) ** 2 / 0.0324 * 0.7, 0.05))
        saddle = np.exp(-(x / 150) ** 2)
        top = 660 - 40 * saddle
        bottom = 470 + 40 * saddle
        yc, hh = (top + bottom) / 2, (top - bottom) / 2 * round_end
        zc, hz = D.z(1195), 128 * round_end
        a = np.linspace(0, 2 * np.pi, 44, endpoint=False)
        c, s = np.cos(a), np.sin(a)
        rows.append(np.stack([np.full(44, x), yc + np.sign(s) * np.abs(s) ** 0.5 * hh,
                              zc + np.sign(c) * np.abs(c) ** 0.5 * hz], 1))
    rows = np.array(rows)
    body = G.grid(rows, closed_v=True)
    if np.mean((body.p - np.array([0, 565, D.z(1195)])) @ np.eye(3) * body.n) < 0:
        body = body.flip()
    out["tank"].append(body)
    for i, sign in ((0, -1), (len(xs) - 1, 1)):
        ring = rows[i]
        v = np.vstack([ring, ring.mean(axis=0)])
        t = np.array([[j, (j + 1) % 44, 44] for j in range(44)])
        cap = G.Mesh(v, t)
        if cap.n[44, 0] * sign < 0:
            cap = G.Mesh(v, t[:, ::-1])
        out["tank"].append(cap)
    # pressed seam and straps
    out["tank"].append(G.sweep(rows[:, 0] * 1.0 + [0, 0, 1], G.rounded_rect(7, 9, 3)))
    for x in (-250, 250):
        i = np.argmin(np.abs(xs - x))
        out["steel_dark"].append(G.sweep(rows[i] * 1.0, G.rounded_rect(34, 7, 2), up=(1, 0, 0), closed=True))
    out["boot"].append(G.tube(bent(at(-300, 662, 1190), at(-420, 724, 1200), at(-540, 784, 1206)), 28, 16))
    out["steel_dark"].append(disc_along(42, -6, 16, at(-548, 788, 1206), (-0.5, 1, 0), 5))
    out["steel_dark"].append(disc_along(36, 0, 16, at(180, 656, 1170), (0, 1, 0), 4))
    return out


def spare_wheel():
    """A collapsible spare lying under the front lid."""
    c = at(0, 500, 590)
    axis = np.array([0, 0.93, -0.36])
    axis /= np.linalg.norm(axis)
    tyre = [(150, -46), (200, -56), (240, -58), (272, -52), (284, -36), (286, 0), (284, 36), (272, 52),
            (240, 58), (200, 56), (150, 46)]
    out = {"tyre": [G.lathe(tyre, c, axis, n=80, crease=40)], "rim_dark": [], "chrome": []}
    out["rim_dark"].append(G.lathe([(160, -50), (150, 20), (132, 34), (70, 18), (58, 36), (0.5, 38)], c, axis, n=64,
                                   crease=40))
    r = G.rot_to((1, 0, 0), axis)
    for k in range(5):
        a = 2 * np.pi * k / 5
        p = c + r @ np.array([24, np.cos(a) * 65, np.sin(a) * 65])
        out["chrome"].append(bolt(p, axis, 9, 12))
    return out


def front_towers():
    out = {"steel_dark": [], "floor": []}
    for sx in (-1, 1):
        out["steel_dark"].append(disc_along(78, -12, 4, at(sx * 516, 752, 1000), (-sx * 0.17, 1, 0.12), 5))
    return out


# --- cabin ---------------------------------------------------------------------------
def _soft(size, centre, e=(0.42, 0.36), tilt=0.0, n=36, m=22):
    mesh = G.superellipsoid(size, e, n=n, m=m)
    return mesh.transform(G.rot_x(tilt), centre)


def seat(side):
    x = side * 355.0
    out = {"fabric": [], "interior": [], "steel_dark": []}
    # cushion and thigh bolsters
    out["fabric"].append(_soft((330, 90, 470), at(x, 372, 2150), (0.35, 0.3), -6))
    for sx in (-1, 1):
        out["interior"].append(_soft((92, 130, 500), at(x + sx * 190, 390, 2146), (0.55, 0.45), -6))
    # backrest, bolsters, headrest: one tombstone shape
    tilt = 18.0
    rot = G.rot_x(tilt)
    hinge = at(x, 380, 2370)

    def put(mesh, up, back=0.0, dx=0.0):
        return mesh.transform(rot, hinge + rot @ np.array([dx, up, back]))

    out["fabric"].append(put(G.superellipsoid((300, 560, 84), (0.3, 0.45)), 300))
    for sx in (-1, 1):
        out["interior"].append(put(G.superellipsoid((92, 580, 140), (0.45, 0.55)), 300, -8, sx * 180))
    out["interior"].append(put(G.superellipsoid((300, 130, 104), (0.5, 0.55)), 628, 4))
    out["steel_dark"].append(put(G.superellipsoid((420, 70, 60), (0.4, 0.4)), 30, 62))
    for sx in (-1, 1):
        out["steel_dark"].append(rod(at(x + sx * 150, 292, 1900), at(x + sx * 150, 292, 2420), 10, 8))
    return out


def rear_seats():
    out = {"fabric": [], "interior": []}
    for sx in (-1, 1):
        out["interior"].append(_soft((380, 80, 270), at(sx * 300, 440, 2630), (0.35, 0.3), -8))
        back = G.superellipsoid((390, 330, 90), (0.35, 0.4))
        out["fabric"].append(back.transform(G.rot_x(24), at(sx * 300, 620, 2815)))
    return out


def dashboard():
    out = {"interior": [], "chrome": [], "rim_dark": [], "lens": []}
    run = bent(at(-668, 842, 1578), at(-420, 862, 1548), at(0, 868, 1530), at(420, 862, 1548), at(668, 842, 1578),
               n=14)
    prof = np.array([(-60, 6), (-52, 34), (-10, 38), (66, 18), (78, -4), (66, -30), (40, -50), (30, -120),
                     (-6, -126), (-40, -70)], float)
    prof = G.spline(prof, 4, closed=True)
    prof[:, 0] *= -1
    prof = prof[::-1]
    out["interior"].append(G.sweep(run, prof, scale=0.86 + 0.14 * np.sin(np.linspace(0, np.pi, len(run))), crease=55))
    # the five round instruments, the big one in the middle
    cx = -366.0
    for dx, r in ((-170, 44), (-93, 52), (0, 62), (98, 52), (174, 44)):
        c = at(cx + dx, 818 - abs(dx) * 0.06, 1612 + abs(dx) * 0.06)
        axis = (0, 0.28, 0.96)
        out["rim_dark"].append(disc_along(r - 3, -14, 6, c, axis, 3, n=40))
        out["chrome"].append(G.lathe([(r - 4, 4), (r - 1, 11), (r + 2, 4)], c, axis, n=48, crease=50))
        out["chrome"].append(rod(c + np.array(axis) * 8, c + np.array(axis) * 8 + [r * 0.42, r * 0.5, -4], 2.2, 6))
    return out


def steering_wheel():
    c = at(-366, 806, 1752)
    axis = np.array([0, 0.32, 0.95])
    axis /= np.linalg.norm(axis)
    u = np.array([1.0, 0, 0])
    v = np.cross(axis, u)
    ring = np.array([c + (u * np.cos(a) + v * np.sin(a)) * 188 for a in np.linspace(0, 2 * np.pi, 90, endpoint=False)])
    out = {"interior": [G.sweep(ring, G.circle_profile(16, 14), up=axis, closed=True)], "rim_dark": [], "chrome": []}
    for a in (np.radians(0), np.radians(180), np.radians(90)):
        d = u * np.cos(a) + v * np.sin(a)
        if a == np.radians(90):
            d = v if v[1] < 0 else -v
        run = np.array([c + d * 40 - axis * 14, c + d * 120 - axis * 4, c + d * 180])
        out["rim_dark"].append(G.sweep(G.resample(run, step=12), G.rounded_rect(34, 10, 4), up=axis))
    out["interior"].append(disc_along(58, -34, 8, c, axis, 12, n=40))
    return out


def shifter():
    out = {"interior": [], "steel": [], "chrome": [], "boot": []}
    base = at(0, 392, 2030)
    out["boot"].append(G.lathe([(58, 0), (44, 22), (30, 44), (20, 70), (12, 82)], base, (0, 1, 0), n=32, crease=40))
    run = bent(base + [0, 60, 0], at(0, 560, 2008), at(0, 628, 2040))
    out["chrome"].append(G.tube(run, 9, 12))
    out["interior"].append(G.superellipsoid((58, 52, 58), (0.8, 1), centre=at(0, 646, 2052)))
    brake = bent(at(0, 380, 2160), at(0, 450, 2240), at(0, 480, 2320))
    out["interior"].append(G.tube(brake, 17, 14))
    # the long shift rod running back to the nose of the gearbox
    nose = ENGINE_AT + [0, -8, -772]
    out["steel"].append(G.tube(bent(at(0, 352, 2010), at(0, 330, 2300), at(0, 345, 2680), nose), 11, 14))
    out["boot"].append(rod(nose + [0, 0, -52], nose + [0, 0, -6], 22, 20))
    return out


def floor_pan():
    """Floor, centre tunnel, toe board and the bulkhead behind the rear seats."""
    xs = np.linspace(-738, 738, 90)
    profile = lambda x: 262 + 108 * np.exp(-(np.abs(x) / 118.0) ** 4) - 24 * np.exp(-((np.abs(x) - 720) / 40.0) ** 2)
    ys = profile(xs)
    ss = [(1350, 0), (1900, 0), (2400, 0), (2660, 0), (2712, 30), (2748, 90)]
    rows = np.array([np.stack([xs, ys + lift, np.full(len(xs), D.z(s))], 1) for s, lift in ss])
    floor = G.grid(rows)
    if np.mean(floor.n[:, 1]) < 0:
        floor = floor.flip()
    out = {"floor": [floor]}
    # toe board up to the cowl
    toe = []
    for s, y, w in ((1350, 0, 738), (1322, 350, 700), (1330, 520, 560), (1345, 700, 590), (1380, 846, 590)):
        x = np.linspace(-w, w, 90)
        base = profile(x) if y == 0 else np.full(len(x), float(y))
        toe.append(np.stack([x, base, np.full(len(x), D.z(s))], 1))
    toe = G.grid(np.array(toe))
    if np.mean(toe.n[:, 2]) < 0:
        toe = toe.flip()
    out["floor"].append(toe)
    shelf = []
    for s, y, w in ((2748, 90, 700), (2830, 460, 640), (2900, 600, 590), (2980, 720, 540), (3100, 760, 500),
                    (3262, 880, 430)):
        x = np.linspace(-w, w, 60)
        shelf.append(np.stack([x, (profile(x) + 90) if y == 90 else np.full(len(x), float(y)),
                               np.full(len(x), D.z(s))], 1))
    shelf = G.grid(np.array(shelf))
    if np.mean(shelf.n[:, 2] * -1 + shelf.n[:, 1]) < 0:
        shelf = shelf.flip()
    out["floor"].append(shelf)
    return out


def engine_mounts():
    """Carrier ears from the engine to the body, behind the cylinders."""
    out = {"steel_dark": [], "boot": [], "chrome": []}
    for sx in (-1, 1):
        a = ENGINE_AT + [sx * 348, -4, 208]
        b = ENGINE_AT + [sx * 470, 38, 228]
        out["steel_dark"].append(G.sweep(bent(a, (a + b) / 2 + [0, 6, 4], b), G.rounded_rect(34, 22, 8), crease=50))
        out["steel_dark"].append(disc_along(26, -10, 10, a, (sx, 0, 0), 4, n=24))
        out["boot"].append(disc_along(36, -24, 18, b, (0, 1, 0), 7))
        out["chrome"].append(bolt(b + [0, 18, 0], (0, 1, 0), 10, 10))
    return out
