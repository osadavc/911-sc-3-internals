"""Everything fitted to the shell: lamps, bumpers, window frames and seals,
grille, mirrors, handles. No badges or lettering anywhere."""

import copy

import numpy as np
from scipy.spatial import cKDTree

import body as B
import dims as D
import geo as G


def zs(s):
    return D.z(s)


def both(m):
    return G.merge([m, m.mirror_x()])


def mirror_line(line):
    p, closed = line
    return (p * [-1, 1, 1], closed)


def whole(lines):
    """Right-half polylines that end on the centre plane, joined to their mirror."""
    out = []
    for p, closed in lines:
        a, b = p[0], p[-1]
        if not closed and abs(a[0]) < 12 and abs(b[0]) < 12:
            out.append((np.vstack([p, (p * [-1, 1, 1])[-2:0:-1]]), True))
        elif not closed and (abs(a[0]) < 12 or abs(b[0]) < 12):
            q = p if abs(b[0]) < 12 else p[::-1]
            out.append((np.vstack([q, (q * [-1, 1, 1])[-2::-1]]), False))
        else:
            out.append((p, closed))
    return out


def facing(mesh, direction):
    """Flip a mesh so that it faces the given way."""
    return mesh if np.mean(mesh.n @ np.asarray(direction, float)) >= 0 else mesh.flip()


# --- lying things flat on the shell ------------------------------------------------
def skin_normals(surf):
    """A lookup of the shell's outward normal, for things that must lie flat on it."""
    n = np.cross(np.gradient(surf, axis=0), np.gradient(surf, axis=1))
    n /= np.maximum(np.linalg.norm(n, axis=-1, keepdims=True), 1e-9)
    out = surf - np.stack([np.zeros_like(surf[..., 0]), np.full_like(surf[..., 0], 650.0), surf[..., 2]], -1)
    if np.mean(np.sum(n * out, axis=-1)) < 0:
        n = -n
    p, n = surf.reshape(-1, 3), n.reshape(-1, 3)
    tree = cKDTree(np.vstack([p, p * [-1, 1, 1]]))
    n = np.vstack([n, n * [-1, 1, 1]])

    def at(q):
        d, i = tree.query(q, 6)
        v = (n[i] / (d[..., None] + 2.0)).sum(axis=1)
        return v / np.linalg.norm(v, axis=1, keepdims=True)
    return at


def strip_on(p, closed, normals, half, lift=0.0, high=2.4, deep=6.0):
    """A low flat strip lying on the shell along the line p."""
    strip = [(-half, -deep), (-half, high * 0.35), (-half * 0.7, high * 0.9), (0, high),
             (half * 0.7, high * 0.9), (half, high * 0.35), (half, -deep)]
    q = G.tidy(p, closed, sigma=0.9, step=8)
    up = G.smooth_path(normals(q), 2.0, closed=closed)
    return G.sweep(q + up * lift, strip, up=up, closed=closed, crease=50)


def seals(lines, normals, half=5.0, **kw):
    """The strips over the joints between glass and shell."""
    return G.merge([strip_on(p, c, normals, half, **kw) for p, c in whole(lines) if len(p) > 3])


# --- head lamps ------------------------------------------------------------------
def headlamp():
    """The right-hand lamp: body-colour ring, domed lens, reflector."""
    c, n = B.lamp_frame()
    u = np.cross([0, 1.0, 0], n)
    u /= np.linalg.norm(u)
    v = np.cross(n, u)
    R, r = D.LAMP_RING, D.LAMP_R
    ring = G.lathe([(R - 1, -34), (R + 1, -12), (R, -2), (R - 3, 5), (R - 9, 10), (R - 17, 12.5), (r + 7, 11),
                    (r + 3, 7), (r + 2.5, -6)], c, n, n=96, crease=45)
    bezel = G.lathe([(r + 3, 3), (r + 1.5, 8.5), (r - 2.5, 9), (r - 3.5, 4)], c, n, n=96, crease=60)
    lens = G.lathe([(r - 2, 5), (r - 9, 12), (r - 24, 20), (r - 46, 26), (r - 70, 29.5), (0.6, 31)], c, n, n=80,
                   crease=40)
    bowl = G.lathe([(r - 3, 3), (r - 12, -24), (r - 28, -46), (r - 52, -62), (r - 75, -70), (0.6, -73)], c, n,
                   n=64, crease=40)
    bulb = G.superellipsoid((30, 30, 30), (1, 1), centre=c - n * 40)
    cap = G.lathe([(16, -30), (15, -22), (10, -17), (0.6, -15)], c, n, n=32)
    down = -v if v[1] > 0 else v
    screw = G.superellipsoid((11, 11, 11), (1, 1), centre=c + down * (R - 8) + n * 12)
    angles = np.linspace(0, 2 * np.pi, 72, endpoint=False)
    rim = c + (np.cos(angles)[:, None] * u + np.sin(angles)[:, None] * v) * (R + 1)
    return {"paint": [ring], "chrome": [bezel, bulb, cap, screw], "lens": [lens], "reflector": [bowl]}, rim


# --- bumpers -----------------------------------------------------------------------
def plan_path(points, y, rear=False, step=18.0):
    """A bumper-like line round one end of the car, from (x, s) points of its right half."""
    half = np.array([(x, zs(s)) for x, s in points])
    sp = G.spline(half, 24, phantom_start=half[1] * [-1, 1])
    sp = G.resample(sp, step=step)
    full = np.vstack([(sp * [-1, 1])[:0:-1], sp])
    path = np.column_stack([full[:, 0], np.full(len(full), float(y)), full[:, 1]])
    return path[::-1] if rear else path


def outward(path):
    """Away from the car, for a path running the right way round."""
    return G.frames(path)[1]


def span(path, x0, x1):
    """The part of a path between two x, with exact ends, in the path's own order."""
    order = np.argsort(path[:, 0])
    p = path[order]
    keep = (p[:, 0] > x0 + 4) & (p[:, 0] < x1 - 4)
    ends = [np.array([np.interp(x, p[:, 0], p[:, k]) for k in range(3)]) for x in (x0, x1)]
    out = np.vstack([ends[0], p[keep], ends[1]])
    return out if path[0, 0] < path[-1, 0] else out[::-1]


def loft_profile(path, profile, n=4, sharp=None, **kw):
    prof = G.spline(np.array(profile, float), n, closed=True, sharp=sharp)
    return G.sweep(path, prof, crease=48, **kw)


def end_round(path, length=60.0, to=0.5):
    d = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])
    k = np.clip(np.minimum(d, d[-1] - d) / length, 0, 1)
    return to + (1 - to) * np.sqrt(np.sin(k * np.pi / 2))


def bellows(surface, y0, y1, flank, pitch=17.0):
    """The ribbed rubber joint between a bumper end and the flank (right side)."""
    s0, s1 = flank[0][0], flank[-1][0]
    ss = np.linspace(s0, s1, int((s1 - s0) / 2.2) + 1)
    ys = np.linspace(y0, y1, 22)
    mid, half = (y0 + y1) / 2, (y1 - y0) / 2
    phase = (ss - s0) / pitch
    rib = np.clip(np.abs(np.sin(np.pi * phase)) * 1.7, 0, 1) * 9.0
    grid = np.empty((len(ss), len(ys), 3))
    for j, y in enumerate(ys):
        edge = np.abs(y - mid) / half
        for i, s in enumerate(ss):
            x = np.interp(s, *zip(*flank)) + rib[i] - 4 - 30 * edge ** 8
            if surface is not None:
                x = max(x, surface.side(s, y)[0][0] + 2 + rib[i] - 30 * edge ** 8)
            grid[i, j] = (x, y, zs(s))
    face = facing(G.grid(grid), (1, 0, 0))
    lids = []
    for j, sign in ((0, -1), (len(ys) - 1, 1)):
        inner = grid[:, j].copy()
        inner[:, 0] -= 60
        lids.append(facing(G.grid(np.stack([grid[:, j], inner], 1)), (0, sign, 0)))
    ends = []
    for i, sign in ((0, -1), (len(ss) - 1, 1)):
        inner = grid[i].copy()
        inner[:, 0] -= 60
        ends.append(facing(G.grid(np.stack([grid[i], inner], 1)), (0, 0, sign)))
    out = G.merge([face, *lids, *ends])
    return G.creased(out.p, out.t, 40, weld=0.02)


FRONT_FACE = [(0, 14), (250, 25), (430, 55), (565, 108), (655, 170), (718, 246), (752, 322), (766, 392)]
FRONT_TOP = [(0, 158), (250, 168), (430, 192), (560, 236), (650, 292), (708, 360), (738, 430), (750, 470)]


def front_end(surface):
    out = {"paint": [], "seal": [], "lens_amber": [], "trim": [], "chrome": []}
    path = plan_path(FRONT_FACE, 480)
    bar = [(-150, 74), (-62, 76), (-26, 72), (-8, 60), (0, 42), (1, 0), (0, -40), (-6, -58), (-22, -70),
           (-56, -75), (-140, -76), (-158, 0)]
    out["paint"].append(loft_profile(path, bar, sharp=[0.8, 0.2, 0, 0, 0, 0, 0, 0, 0, 0.3, 0.8, 0.8]))
    # the bumper's top runs back to the body, closed by a wide rubber strip
    back = plan_path(FRONT_TOP, 552)
    face = G.resample(path, n=len(back)) + [0, 72, 0]
    inner = face - outward(face) * 34
    rows = np.stack([inner + (back - inner) * k + [0, 5 * np.sin(np.pi * k), 0] for k in np.linspace(0, 1, 7)])
    out["paint"].append(facing(G.grid(rows), (0, 1, 0)))
    junction = span(back, -722, 722)
    out["seal"].append(loft_profile(junction + [0, 3, 0], [(-22, -8), (-20, 7), (0, 11), (20, 7), (22, -8)],
                                    scale=end_round(junction, 50, 0.4)))
    # the rubber strip across the face, with an indicator let into each end
    strip = [(-8, -26), (11, -24), (17, -12), (17, 12), (11, 24), (-8, 26)]
    mid = span(path, -552, 552)
    out["seal"].append(loft_profile(mid + [0, -4, 0], strip, sharp=[0.9, 0.2, 0, 0, 0.2, 0.9]))
    for lo, hi in ((-742, -706), (706, 742)):
        run = span(path, lo, hi)
        out["seal"].append(loft_profile(run + [0, -4, 0], strip, sharp=[0.9, 0.2, 0, 0, 0.2, 0.9]))
    lamp = [(-8, -23), (9, -21), (14, -10), (14, 10), (9, 21), (-8, 23)]
    for lo, hi in ((-704, -555), (555, 704)):
        run = span(path, lo, hi)
        out["lens_amber"].append(loft_profile(run + [0, -4, 0], lamp, sharp=[0.9, 0.3, 0, 0, 0.3, 0.9]))
        for x in (run[0], run[-1]):
            i = np.argmin(np.abs(path[:, 0] - x[0]))
            o = outward(path)[i]
            out["trim"].append(G.superellipsoid((6, 50, 20), (0.4, 0.4)).transform(
                G.rot_y(np.degrees(np.arctan2(o[0], o[2]))), x + o * 6 + [0, -4, 0]))
    # headlamp-washer buttons
    for x in (-515, 515):
        i = np.argmin(np.abs(path[:, 0] - x))
        o = outward(path)[i]
        out["trim"].append(G.lathe([(13, -4), (12, 4), (7, 8), (0.6, 9)], path[i] + [0, 46, 0], o, n=20))
    # rubber bellows at both ends
    boot = bellows(surface, 405, 549, [(390, 766), (440, 773), (506, 778)])
    out["seal"] += [boot, boot.mirror_x()]
    # valance and the black lip under it
    v = plan_path([(0, 70), (250, 82), (430, 112), (562, 162), (648, 224), (704, 304), (730, 410), (736, 556)], 405)
    skirt = [(-8, 4), (3, -2), (6, -36), (0, -82), (-16, -118), (-30, -130), (-46, -126), (-30, -96), (-18, -50),
             (-18, 4)]
    keep = end_round(v, 150, 0.84)
    out["paint"].append(loft_profile(v, skirt, scale=np.stack([np.ones(len(v)), keep], 1)))
    lip = [(-44, -118), (-26, -116), (-8, -132), (-4, -150), (-14, -170), (-30, -170), (-40, -150)]
    low = span(v, -724, 724)
    out["seal"].append(loft_profile(low, lip, scale=np.stack([np.ones(len(low)), end_round(low, 200, 0.86)], 1)))
    return out


REAR_FACE = [(0, 4218), (260, 4209), (452, 4186), (576, 4142), (652, 4084), (696, 4026), (714, 3974)]


def rear_end(surface):
    out = {"paint": [], "seal": [], "trim": [], "chrome": []}
    path = plan_path(REAR_FACE, 427, rear=True)
    bar = [(-120, 64), (-52, 65), (-20, 62), (-6, 52), (0, 36), (1, 0), (0, -36), (-5, -52), (-20, -63),
           (-52, -66), (-120, -66), (-140, 0)]
    out["paint"].append(loft_profile(path, bar, sharp=[0.8, 0.2, 0, 0, 0, 0, 0, 0, 0, 0.3, 0.8, 0.8]))
    strip = [(-8, -29), (12, -27), (18, -14), (18, 14), (12, 27), (-8, 29)]
    run = span(path, -706, 706)
    out["seal"].append(loft_profile(run, strip, sharp=[0.9, 0.2, 0, 0, 0.2, 0.9]))
    # the two overriders: a side profile whose underside sweeps back to the valance
    side = [(4130, 484), (4180, 492), (4262, 486), (4287, 462), (4291, 420), (4290, 356), (4258, 318),
            (4208, 276), (4176, 270), (4130, 290)]
    profile = [(s - 4180, y - 386) for s, y in side]
    for x in (-366, 366):
        run = np.column_stack([np.linspace(x + 55, x - 55, 15), np.full(15, 386.0), np.full(15, zs(4180))])
        k = end_round(run, 20.0, 0.88)
        out["seal"].append(loft_profile(run, profile, sharp=[0.9, 0.3, 0.2, 0, 0, 0.2, 0.2, 0.3, 0.3, 0.9],
                                        scale=np.stack([k, k], 1)))
    # rear fog lamp, set in the right-hand overrider
    lamp = (366.0, 400.0, zs(4290))
    out["chrome"].append(G.lathe([(25, -6), (25, 3), (21, 4), (20, 1)], lamp, (0, 0, 1), n=36))
    out["lens_red"] = [G.lathe([(20, 1), (14, 4), (0.5, 5)], lamp, (0, 0, 1), n=36)]
    boot = bellows(None, 362, 492, [(3862, 722), (3920, 724), (3976, 716)])
    out["seal"] += [boot, boot.mirror_x()]
    # valance under it, and the tail pipe coming out on the left
    v = plan_path([(0, 4170), (300, 4162), (505, 4128), (628, 4060), (690, 3965), (710, 3875), (712, 3856)], 372,
                  rear=True)
    skirt = [(-10, 4), (2, -2), (4, -34), (-2, -66), (-16, -92), (-30, -100), (-44, -94), (-28, -74), (-18, -36),
             (-18, 4)]
    out["paint"].append(loft_profile(v, skirt, scale=np.stack([np.ones(len(v)), end_round(v, 120, 0.9)], 1)))
    tip = np.array([-540.0, 272.0, zs(4140)])
    out["chrome"].append(G.lathe([(31, -120), (31, -3), (33, 0), (30, 2), (27, 0), (27, -120)], tip, (0, 0, 1),
                                 n=40, crease=40))
    out["trim"].append(G.lathe([(28, -100), (0.6, -100)], tip, (0, 0, 1), n=32))
    return out


# --- tail lamps and reflector band ----------------------------------------------------
TAIL_FACE = [(0, 4140), (300, 4136), (432, 4128), (556, 4104), (645, 4062), (698, 3996), (718, 3950), (722, 3912)]
TAIL_Y = 548.0


def tail_lamps():
    out = {"lens_red": [], "lens_amber": [], "lens": [], "reflector": [], "seal": [], "trim": []}
    path = plan_path(TAIL_FACE, TAIL_Y, rear=True, step=12)
    lens = [(-66, 41), (-12, 41), (-2, 35), (3, 18), (4, 0), (3, -18), (-2, -35), (-12, -41), (-66, -41)]
    sharp = [0.9, 0.3, 0, 0, 0, 0, 0, 0.3, 0.9]
    out["lens_red"].append(loft_profile(span(path, -425, 425), lens, sharp=sharp))
    end = path[:, 0].max()
    for sx in (-1, 1):
        def part(a, b):
            lo, hi = sorted((sx * a, sx * b))
            return span(path, lo, hi)
        out["lens_red"].append(loft_profile(part(437, 509), lens, sharp=sharp))
        clear = part(517, 564)
        out["lens"].append(loft_profile(clear, lens, sharp=sharp))
        out["reflector"].append(loft_profile(clear - outward(clear) * 12, [(-20, 34), (0, 34), (0, -34), (-20, -34)]))
        out["lens_amber"].append(loft_profile(part(572, end - 1), lens, sharp=sharp))
        for x in (431, 513, 568):
            out["seal"].append(loft_profile(part(x - 6, x + 6), [(-60, 42), (-1, 40), (6, 0), (-1, -40), (-60, -42)]))
        # a rounded black end cap on the flank
        tail_end = path[np.argmax(path[:, 0] * sx)]
        out["seal"].append(G.superellipsoid((20, 86, 18), (0.3, 0.6), centre=tail_end - [sx * 9, 0, 2]))
    # surrounds above and below, and the strip that closes up to the bumper
    for dy in (43.0, -43.0):
        out["seal"].append(loft_profile(path + [0, dy, 0], [(-16, -4), (1, -4), (4, 0), (1, 4), (-16, 4)]))
    out["seal"].append(loft_profile(path + [0, -52, 0], [(-60, -8), (-16, -8), (-14, 8), (-60, 8)]))
    # a shelf over the lamp bodies, which would otherwise show red from inside the open engine bay
    out["seal"].append(loft_profile(span(path, -560, 560) + [0, 44, 0], [(-100, -1.5), (-12, -1.5), (-12, 1.5),
                                                                          (-100, 1.5)]))
    return out


# --- window frames --------------------------------------------------------------------
def vent_post(surface):
    """The front quarter light's black divider (right side)."""
    (s0, y0), (s1, y1) = D.VENT_POST
    run = []
    for k in np.linspace(0, 1, 26):
        p, n = surface.side(s0 + (s1 - s0) * k, y0 + (y1 - y0) * k)
        run.append(p + n * 0.5)
    run = np.array(run)
    return G.sweep(run, G.rounded_rect(20, 7, 3), up=(0, 0, 1))


def b_pillar(mesh):
    return mesh.offset(-1.5)


# --- grille ------------------------------------------------------------------------
def grille(surface, loop_lines, normals):
    out = {"trim": [], "seal": [], "liner": []}
    out["seal"].append(seals(loop_lines, normals, half=8.0, lift=0.4, high=3.5, deep=12))
    for s in np.arange(3620, 3812, 19.0):
        half = np.interp(s, [3620, 3650, 3760, 3811], [430, 446, 441, 405])
        run = np.array([[x, surface.top(abs(x), s)[0][1] - 5, zs(s)] for x in np.linspace(-half, half, 30)])
        slat = G.rounded_rect(8.5, 5.5, 2.2)
        c, sn = np.cos(np.radians(20)), np.sin(np.radians(20))
        out["trim"].append(G.sweep(run, slat @ np.array([[c, sn], [-sn, c]]), crease=50))
    for x in (-150, 0, 150):
        run = np.array([[x, surface.top(abs(x), s)[0][1] - 13, zs(s)] for s in np.linspace(3608, 3808, 22)])
        out["trim"].append(G.sweep(run, G.rounded_rect(7, 7, 2.5), crease=50))
    # darkness underneath, so the slats read
    xs = np.linspace(-448, 448, 24)
    rows = np.array([[[x, surface.top(abs(x), s)[0][1] - 21, zs(s)] for x in xs] for s in np.linspace(3592, 3828, 12)])
    out["liner"].append(facing(G.grid(rows), (0, 1, 0)))
    return out


def roof_vents(surface, normals):
    """The row of extractor slots above the rear window."""
    out = []
    edge = np.array([(x, s) for x, s, _ in D.REAR_WINDOW[:4]], float)
    for k in range(-5, 6):                                         # eleven, over 690 mm
        x0 = k * 63.0
        run = []
        for x in np.linspace(x0 - 25, x0 + 25, 8):
            s = np.interp(abs(x), edge[:, 0], edge[:, 1]) - 24.0       # hugging the window seal
            run.append(surface.top(abs(x), s)[0] * [np.sign(x) if x else 1, 1, 1])
        out.append(strip_on(np.array(run), False, normals, 4.2, high=1.4, deep=2))
    return G.merge(out)


def cowl_vent(surface, normals):
    """The fresh-air slot across the cowl."""
    xs = np.linspace(-262, 262, 40)
    run = np.array([surface.top(abs(x), 1346 + 10 * (x / 262.0) ** 2)[0] * [np.sign(x), 1, 1] for x in xs])
    out = [strip_on(run, False, normals, 17.0, high=1.2, deep=3)]
    for dy in (-7.0, 7.0):
        out.append(strip_on(run + [0, 0, dy], False, normals, 2.2, high=3.0, deep=2))
    return G.merge(out)


# --- wipers, mirrors, handles -----------------------------------------------------
def wipers(surface):
    out = []
    edge = np.array([(x, s) for x, s, _ in D.WINDSCREEN[:5]], float)
    base_s = lambda x: np.interp(abs(x), edge[:, 0], edge[:, 1])
    for x0, x1 in ((-430, -2), (4, 436)):
        run = []
        for k in np.linspace(0, 1, 26):
            x = x0 + (x1 - x0) * k
            s = base_s(x) + 30 + 34 * k
            p = surface.top(abs(x), s)[0]
            run.append([x, p[1] + 13, p[2]])
        run = G.smooth_path(np.array(run), 2.2)
        out.append(G.sweep(run[4:] + [0, -8, 6], G.rounded_rect(7, 10, 2)))          # blade
        s0 = base_s(x0) - 16
        p = surface.top(abs(x0), s0)[0]
        base = np.array([x0, p[1], zs(s0)])
        arm = G.resample(np.array([base + [0, 12, 0], run[1] + [0, 6, 0], run[13] + [0, 2, 2]]), step=14)
        out.append(G.sweep(arm, G.rounded_rect(8, 6, 2.5)))
        out.append(G.superellipsoid((34, 22, 34), (0.7, 1), centre=base + [0, 6, 0]))
    return G.merge(out)


def mirror(surface):
    """The right-hand door mirror: a rounded body-colour box on a short foot."""
    foot, _ = surface.side(1722, 884)
    head = np.array([foot[0] + 105, 938.0, zs(1728)])
    th = np.linspace(0, 2 * np.pi, 64, endpoint=False)

    def ring(scale, depth, drop=0.0):
        c, s_ = np.cos(th), np.sin(th)
        x = np.sign(c) * np.abs(c) ** 0.5
        y = np.sign(s_) * np.abs(s_) ** 0.55
        q = np.stack([x * 90, y * 57 * (1 + 0.1 * x) + 3 * x], 1) * scale
        return head + np.column_stack([q[:, 0], q[:, 1] - drop, np.full(len(q), depth)])

    rows = []
    for k in np.concatenate([np.linspace(0.0, 0.2, 9), np.linspace(0.25, 1.0, 14)]):
        size = (1 - (1 - k) ** 2.2) ** 0.5
        rows.append(ring(0.12 + 0.88 * size, -58 + 88 * k, drop=7 * (1 - k) ** 1.6))
    nose = ring(0.0, -58.0, drop=7)
    rows = [nose] + rows + [ring(0.97, 34.0), ring(0.91, 34.5), ring(0.89, 28.0)]
    shell = G.grid(np.array(rows), closed_v=True)
    if np.mean(np.sum((shell.p - head) * shell.n, axis=1)) < 0:
        shell = shell.flip()
    shell = G.creased(shell.p, shell.t, 55, weld=0.02)

    def face(scale, depth):
        q = ring(scale, depth)
        n = len(q)
        m = G.Mesh(np.vstack([q, head + [0, 0, depth]]), np.array([[i, (i + 1) % n, n] for i in range(n)]))
        return facing(m, (0, 0, 1))

    out = {"paint": [shell], "trim": [], "reflector": [face(0.885, 28.5)], "seal": []}
    out["seal"].append(G.tube(ring(0.9, 30.0), 4.0, 8, closed=True))
    stalk = np.array([foot + [-4, -6, 4], foot + [24, 12, 2], head + [-62, -30, -6]])
    stalk = G.resample(G.spline(stalk, 10), step=6)
    out["paint"].append(G.sweep(stalk, G.rounded_rect(62, 26, 11), scale=np.linspace(1.15, 0.9, len(stalk)),
                                crease=50))
    pad = G.superellipsoid((16, 46, 110), (0.6, 1.2), n=32, m=20)
    out["paint"].append(pad.move(foot + [0, -8, 6]))
    return out


def door_handle(surface):
    """A black pull with its lock, in a shallow dish."""
    out = {"chrome": [], "trim": []}
    y = 759.0

    def run(s0, s1, lift, n=22):
        pts = []
        for s in np.linspace(s0, s1, n):
            p, nn = surface.side(s, y)
            pts.append(p + nn * lift)
        return np.array(pts)

    bar = run(2440, 2572, 17)
    out["trim"].append(G.sweep(bar, G.rounded_rect(13, 25, 6), scale=end_round(bar, 26, 0.5), crease=50))
    for s in (2458, 2556):
        p, nn = surface.side(s, y)
        out["trim"].append(G.tube(np.array([p - nn * 4, p + nn * 16]), 8, 10))
    cup = run(2434, 2586, 0.6, 24)
    out["trim"].append(G.sweep(cup, G.rounded_rect(3, 52, 1.4), scale=end_round(cup, 44, 0.35), crease=50))
    p, nn = surface.side(2594, y)
    out["chrome"].append(G.lathe([(12, -4), (11.5, 3), (8, 6), (0.6, 6.5)], p, nn, n=24))
    return out


def repeater(surface):
    """The little amber indicator on the front wing."""
    s, y = D.REPEATER
    p, n = surface.side(s, y)
    r = G.rot_to((1, 0, 0), n)
    return {"lens_amber": [G.superellipsoid((16, 34, 66), (0.3, 0.35)).transform(r, p + n * 3)],
            "seal": [G.superellipsoid((9, 44, 78), (0.3, 0.35)).transform(r, p + n * 1)]}


def sill_strip(surface):
    """The black rubbing strip along the sill (right side)."""
    s0, s1 = D.S_FRONT + D.ARCH["front"][2] + 12, D.S_REAR - D.ARCH["rear"][2] - 12
    ss = np.linspace(s0, s1, 96)
    rows = []
    for y, lift in ((276, -1), (280, 11), (292, 17), (318, 17), (328, 11), (332, -1)):
        pts = []
        for s in ss:
            p, _ = surface.side(s, y)
            pts.append(p + [lift, 0, 0])
        rows.append(G.smooth_path(np.array(pts), 2))
    strip = facing(G.grid(np.array(rows).transpose(1, 0, 2)), (1, 0, 0))
    caps = []
    for i in (0, len(ss) - 1):
        ring = np.array(rows)[:, i]
        v = np.vstack([ring, ring.mean(axis=0)])
        n = len(ring)
        m = G.Mesh(v, np.array([[k, (k + 1) % n, n] for k in range(n)]))
        caps.append(facing(m, (0, 0, -1 if i == 0 else 1)))
    return G.merge([strip, *caps])


# --- arches and wells ------------------------------------------------------------
def arch(lines, inner_x=468.0):
    """Rolled lip round the opening and the dark well behind it (right side)."""
    pts = max(lines, key=lambda l: len(l[0]))[0]
    if pts[0, 2] > pts[-1, 2]:
        pts = pts[::-1]
    q = G.tidy(pts, False, sigma=1.6, step=11)
    lip = G.sweep(q + [-6.5, 0, 0], G.rounded_rect(15, 15, 7), up=(1, 0, 0))
    rows = []
    for k in np.linspace(0, 1, 6):
        row = q.copy()
        row[:, 0] = q[:, 0] * (1 - k) + inner_x * k - 9 * (1 - k)
        rows.append(row)
    well = G.grid(np.array(rows))
    c = q.mean(axis=0)
    c = np.array([inner_x, c[1] - 120, c[2]])
    wall_v = np.vstack([rows[-1], c])
    n = len(q)
    wall = facing(G.Mesh(wall_v, np.array([[i, i + 1, n] for i in range(n - 1)])), (1, 0, 0))
    mid = np.array([well.p[:, 0].mean(), D.WHEEL_Y, well.p[:, 2].mean()])
    towards = mid - well.p
    towards[:, 0] = 0
    if np.mean(np.sum(towards * well.n, axis=1)) < 0:
        well = well.flip()
    return lip, G.merge([well, wall])


def engine_bay(surface):
    """Inner walls of the engine compartment, fitted under the deck, and the
    flange that the engine's rubber seal rests on, just outside the tinware."""
    wall_x, floor_y, tin_x = 506.0, 486.0, 443.0
    out = []

    def under(x, s):
        return min(surface.top(abs(x), s)[0][1] - 30, 1120)

    for sx in (-1, 1):
        rows = []
        for s in np.linspace(3075, 3965, 26):
            top = under(wall_x, s)
            low = min(floor_y if s > 3300 else floor_y + (3300 - s) * 0.4, top - 20)   # clear of the torsion tube
            rows.append([[sx * (wall_x + 6 * k), low + (top - low) * k, D.z(s)] for k in np.linspace(0, 1, 6)])
        out.append(G.grid(np.array(rows)))
        rows = [[[sx * x, floor_y, D.z(s)] for x in np.linspace(tin_x, wall_x, 3)]
                for s in np.linspace(3300, 3965, 8)]
        out.append(G.grid(np.array(rows)))
    # ahead of the engine: the bulkhead and the pan under it, arched over the gearbox
    xs = np.linspace(-wall_x, wall_x, 60)
    hump = np.clip((285.0 - np.abs(xs)) / 45.0, 0, 1)
    hump = hump * hump * (3 - 2 * hump)
    deck = np.array([under(x, 3300.0) for x in xs])
    low = floor_y + (606 - floor_y) * hump
    out.append(G.grid(np.array([np.stack([xs, low + (deck - low) * k, np.full(len(xs), D.z(3300))], 1)
                                for k in np.linspace(0, 1, 7)])))
    out.append(G.grid(np.array([
        np.stack([xs, np.maximum(floor_y + (3300 - s) * 0.4, low), np.full(len(xs), D.z(s))], 1)
        for s in np.linspace(3075, 3300, 6)])))
    # behind the fan pulley: a flange, then the tail wall that backs the lamps
    rows = [[[x, floor_y - 14, D.z(s)] for x in np.linspace(-tin_x, tin_x, 8)] for s in (3928, 4044)]
    out.append(G.grid(np.array(rows)))
    rows = [[[x, floor_y - 14 + (592 - floor_y + 14) * k, D.z(4044)] for k in np.linspace(0, 1, 4)]
            for x in np.linspace(-wall_x, wall_x, 12)]
    out.append(G.grid(np.array(rows)))
    return G.merge(out)


def fuel_flap(surface):
    """Outline of the filler flap on the left front wing."""
    cs, cx, long_, wide = D.FUEL_FLAP
    over = copy.copy(surface)                                      # the flap lies over the wing crest
    over.high, over._cache = sum(D.SAMPLES[:3]), {}
    loop = []
    for u, v in G.rounded_rect(long_, wide, 42, 9):
        p, _ = over.top(cx + v, cs + u)
        loop.append(p * [-1, 1, 1])
    return np.array(loop)
