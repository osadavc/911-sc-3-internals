"""Wheels, tyres and brakes.

Built about the origin with the axle along +x, +x pointing out of the car.
The wheels are the five-leaf forged alloys of the time: black centres, polished
lips, no crest on the cap.
"""

import numpy as np

import dims as D
import geo as G


def tyre(end):
    t = D.TYRE[end]
    r, w, rim = t["r"], t["w"], t["rim_w"] / 2
    half = w / 2
    prof = [(196, -rim + 2), (212, -rim - 8), (232, -half + 3), (256, -half), (280, -half + 1),
            (298, -half + 7), (309, -half + 15), (315.5, -half + 24), (r - 0.6, -half + 36)]
    for g in (-0.25, -0.083, 0.083, 0.25):
        h = g * w
        prof += [(r, h - 7), (r - 8, h - 4.5), (r - 8, h + 4.5), (r, h + 7)]
    prof += [(r - 0.6, half - 36), (315.5, half - 24), (309, half - 15), (298, half - 7), (280, half - 1),
             (256, half), (232, half - 3), (212, rim + 8), (196, rim - 2)]
    parts = [G.lathe(prof, n=96, crease=32)]
    for side in (-1, 1):
        for radius, lift in ((236, half - 2.6), (292, half - 2.6)):
            ring = G.lathe([(radius - 3, side * lift), (radius, side * (lift + 2.6)), (radius + 3, side * lift)],
                           n=72, crease=60)
            parts.append(ring)
    return G.merge(parts)


def _face_edge(end):
    """Where the forged centre meets the lip, along the axle. The rears sit deep."""
    t = D.TYRE[end]
    return min(t["et"] + 26.0, t["rim_w"] / 2 - 10)


def rim(end):
    """Barrel, and the wide polished lip of a forged five-leaf wheel."""
    t = D.TYRE[end]
    half = t["rim_w"] / 2
    edge = _face_edge(end)
    barrel = [(205, -half - 9), (207, -half - 3), (192, -half + 4), (184, -half + 16), (170, -half + 30),
              (170, edge - 40), (172, edge - 22), (171, edge - 6)]
    deep = half - edge
    lip = [(205, half - 5), (207.5, half + 5), (206, half + 9), (202, half + 11), (197, half + 8),
           (192, half + 1), (188, edge + deep * 0.62), (181, edge + deep * 0.3), (174, edge + 5),
           (166, edge + 3), (163, edge - 1)]
    inside = [(207, -half - 9), (196, -half - 6), (163, -half + 26), (163, edge - 8)]
    return {"rim": [G.lathe(barrel, n=72), G.lathe(inside[::-1], n=48)],
            "rim_lip": [G.lathe(lip, n=96, crease=50)]}


def _smax(a, b, k=11.0):
    return 0.5 * (a + b + np.sqrt((a - b) ** 2 + k * k))


def _leaf_angle(y, z):
    """Angle from the middle of the nearest of the five leaves."""
    sector = 2 * np.pi / 5
    a = np.arctan2(z, y) - np.radians(20)
    return (a + sector / 2) % sector - sector / 2


def _leaf_half(r):
    """Half width of a leaf where it borders the openings: the openings are
    wedges, widest towards the rim."""
    return np.interp(r, [48, 84, 96, 120, 150, 175], [46.0, 52.0, 48.0, 45.0, 54.0, 62.0])


def spoke_field(y, z):
    """Negative inside the five openings between the leaves."""
    r = np.hypot(y, z)
    beside = np.abs(_leaf_angle(y, z)) * r
    return _smax(_smax(86 - r, r - 151, 10.0), _leaf_half(r) - beside, 12.0)


def _face_depth(y, z, end):
    """The forged face: dished to the hub, each leaf standing proud of its web."""
    r = np.hypot(y, z)
    edge = _face_edge(end)
    dish = np.interp(r, [44, 58, 80, 110, 140, 163, 175], [-5.0, -7.0, -18.0, -17.0, -10.0, -2.0, -2.0])
    half = np.interp(r, [70, 150], [15.0, 40.0])
    inside = np.clip((half - np.abs(_leaf_angle(y, z)) * r) / 6.0, 0, 1)
    leaf = 10.0 * inside * np.clip((r - 70) / 16.0, 0, 1) * np.clip((158 - r) / 9.0, 0, 1)
    return edge + dish + leaf


def face(end):
    """The forged centre: front face, back face and the walls of the openings."""
    r = np.concatenate([np.linspace(42, 76, 7), np.linspace(81, 163, 26)])
    a = np.linspace(0, 2 * np.pi, 300, endpoint=False)
    rr, aa = np.meshgrid(r, a, indexing="ij")
    y, z = rr * np.cos(aa), rr * np.sin(aa)
    front = G.grid(np.stack([_face_depth(y, z, end), y, z], -1), closed_v=True)
    if np.mean(front.n[:, 0]) < 0:
        front = front.flip()
    _, solid, loops = G.cut(front, spoke_field(front.p[:, 1], front.p[:, 2]))
    walls, bevel = [], []
    for p, closed in loops:
        q = G.resample(G.smooth_path(p, 1.5, closed), step=5, closed=closed)
        q = np.column_stack([_face_depth(q[:, 1], q[:, 2], end), q[:, 1], q[:, 2]])
        wall = G.grid(np.stack([q, q + [-24, 0, 0]]), closed_v=closed)
        inward = q.mean(axis=0) - wall.p
        inward[:, 0] = 0
        if np.mean(np.sum(inward * wall.n, axis=1)) < 0:
            wall = wall.flip()
        walls.append(wall)
        bevel.append(G.tube(q + [-1.6, 0, 0], 2.4, 6, closed=closed))
    back = solid.copy()
    back.p = back.p + np.array([-24.0, 0, 0])
    return {"rim_dark": [solid, back.flip(), *walls, *bevel]}


def hub(end):
    t = D.TYRE[end]
    h = _face_edge(end) - 6.0
    cap = G.lathe([(46, h - 6), (44, h + 6), (40, h + 11), (31, h + 13), (29, h + 11), (0.5, h + 12)], n=48,
                  crease=30)
    ring = G.lathe([(48.5, h - 4), (49, h + 3), (45.5, h + 5), (44, h + 2)], n=64, crease=40)
    out = {"rim_dark": [cap], "rim": [ring], "steel_dark": [], "chrome": []}
    for k in range(5):
        a = 2 * np.pi * k / 5 + np.radians(20) + np.pi / 5
        y, z = 65 * np.cos(a), 65 * np.sin(a)
        c = np.array([0, y, z])
        nut = float(_face_depth(y, z, end))
        out["steel_dark"].append(G.lathe([(15, nut - 4), (14.5, nut + 1), (11, nut + 2)], c, n=18))
        out["chrome"].append(G.lathe([(10.5, nut), (10.5, nut + 13), (7.5, nut + 17), (0.5, nut + 18)], c, n=6,
                                     crease=30))
    half = t["rim_w"] / 2
    out["steel_dark"].append(G.tube(np.array([[half - 14, 172, 0], [half + 6, 186, 0]]), 5, 10))
    return out


def wheel(end):
    parts = {"tyre": [tyre(end)]}
    for group in (rim(end), face(end), hub(end)):
        for k, v in group.items():
            parts.setdefault(k, []).extend(v)
    return parts


def disc(end):
    """Ventilated brake disc and its hat, inboard of the wheel face."""
    t = D.TYRE[end]
    x = t["et"] - 52
    r = 141 if end == "front" else 145
    outer = [(78, x + 6), (r - 2, x + 6), (r, x + 8), (r, x + 13), (r - 2, x + 15), (86, x + 15), (82, x + 20),
             (76, x + 46), (40, x + 48), (30, x + 48)]
    inner = [(96, x - 5), (r - 2, x - 5), (r, x - 7), (r, x - 12), (r - 2, x - 14), (96, x - 14)]
    parts = {"disc": [G.lathe(outer, n=96, crease=30), G.lathe(inner[::-1], n=96, crease=30)], "steel_dark": []}
    for k in range(30):
        a = 2 * np.pi * k / 30
        rows = []
        for rr in np.linspace(r - 44, r - 5, 5):
            b = a + (rr - r) * 0.004
            rows.append([x - 5, rr * np.cos(b), rr * np.sin(b)])
        parts["steel_dark"].append(G.sweep(np.array(rows) + [5, 0, 0], G.rounded_rect(7, 11, 2), up=(1, 0, 0)))
    return parts


def caliper(end, side):
    """side: +1 right, -1 left. Mounted towards the middle of the car."""
    t = D.TYRE[end]
    x = t["et"] - 52
    r = 141 if end == "front" else 145
    towards = 1.0 if end == "front" else -1.0         # + is towards the car's middle in z
    mid = np.radians(8)
    arc = []
    for a in np.linspace(mid - np.radians(33), mid + np.radians(33), 28):
        arc.append([x, (r - 22) * np.sin(a), towards * (r - 22) * np.cos(a)])
    arc = np.array(arc)
    taper = 0.82 + 0.18 * np.sin(np.linspace(0, np.pi, len(arc)))
    body = G.sweep(arc, G.rounded_rect(62, 64, 16, n=6), up=(1, 0, 0), scale=taper, crease=45)
    pads = []
    for k in (8, 14, 20):
        pads.append(G.superellipsoid((70, 17, 17), (0.5, 1), centre=arc[k]))
    parts = {"caliper": [body], "steel_dark": pads}
    if side < 0:
        parts = {k: [m.mirror_x() for m in v] for k, v in parts.items()}
    return parts
