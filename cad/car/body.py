"""The body shell: a loft through the character lines, trimmed into panels with
real shut gaps. Only the right half is lofted."""

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter, gaussian_filter1d
from scipy.spatial import cKDTree

import dims as D
import geo as G

NC = len(D.COLUMNS)
GAP = 4.2            # width of a shut line
GAP_DEPTH = 9.0      # how far a panel's edge turns down into it
SOFT = 16.0          # normals meeting at less than this are one smooth surface


def _column_functions():
    out = []
    for j, col in enumerate(D.COLUMNS):
        kinks = col.get("kinks", ())
        fx = G.fair(col["x"], kinks=kinks, smooth=34)
        fy = G.fair(col["y"], kinks=kinks, smooth=20)
        if j < 9:      # the haunches are long, soft shapes: fair them harder
            fx, fy = _soften(fx, col["x"]), _soften(fy, col["y"])
        sharp = D.SHARP.get(j)
        fk = (lambda p: (lambda s: np.interp(s, [a for a, _ in p], [b for _, b in p])))(sharp) if sharp else None
        out.append({"x": fx, "y": fy, "k": fk, "s0": col["x"][0][0], "s1": col["x"][-1][0]})
    return out


def _soften(f, points, sigma=80.0, step=5.0):
    s = np.arange(points[0][0], points[-1][0] + step, step)
    s[-1] = points[-1][0]
    v = f(s)
    k = int(3 * sigma / step)
    pad = np.concatenate([2 * v[0] - v[k:0:-1], v, 2 * v[-1] - v[-2:-k - 2:-1]])
    soft = gaussian_filter1d(pad, sigma / step, mode="nearest")[k:k + len(v)]
    w = _ease((s - 2420.0) / 380.0) * _ease((4040.0 - s) / 200.0)
    out = v + (soft - v) * w
    return lambda q: np.interp(q, s, out)


def lines_at(cols, u):
    """The line points (x, y, z) at station u in 0..1."""
    pts = np.zeros((len(u), NC, 3))
    for j, c in enumerate(cols):
        # Ends are stretched so that every line reaches its own nose and tail.
        s = np.interp(u, [0.0, 0.12, 0.86, 1.0], [c["s0"], 640.0, 3560.0, c["s1"]])
        pts[:, j, 0] = c["x"](s)
        pts[:, j, 1] = c["y"](s)
        pts[:, j, 2] = D.z(s)
    return pts


def _stations(cols, spacing=12.0):
    u = np.linspace(0, 1, 4000)
    pts = lines_at(cols, u)
    step = np.linalg.norm(np.diff(pts, axis=0), axis=2).max(axis=1)
    # closer where the shape turns quickly: the nose and the lamps
    s = pts[1:, NC - 1, 2] + D.S_MID
    step = step * np.where(s < 520, 1.9, np.where(s > 3900, 1.4, 1.0))
    arc = np.concatenate([[0], np.cumsum(step)])
    n = int(arc[-1] / spacing) + 1
    return np.interp(np.linspace(0, arc[-1], n), arc, u)


def loft():
    """The right half as a grid (stations, samples, 3) and its line parameter t."""
    cols = _column_functions()
    u = _stations(cols)
    pts = lines_at(cols, u)
    sections = []
    for i in range(len(u)):
        p = pts[i]
        s = p[:, 2] + D.S_MID
        sharp = [cols[j]["k"](s[j]) if cols[j]["k"] else 0.0 for j in range(NC)]
        mirror = p[NC - 2] * [-1, 1, 1]
        sections.append(G.spline(p, D.SAMPLES, sharp=sharp, phantom_end=mirror))
    surf = np.stack(sections)
    t = np.concatenate([j + np.arange(n) / n for j, n in enumerate(D.SAMPLES)] + [[float(NC - 1)]])
    t = np.tile(t, (len(u), 1))
    surf = _lamp_face(_nose(_flare(surf, t), t))
    return surf, t


def _nose(surf, t):
    """Run the sections under the head lamps into one another: the lines end at
    different stations there, which leaves flats and ridges between them."""
    s = surf[..., 2] + D.S_MID
    w = (_ease((430.0 - s) / 150.0) * _ease((t - 1.5) / 1.5) * _ease((6.8 - t) / 0.8)
         * _ease(np.arange(len(surf)) / 6.0)[:, None])
    out = surf
    for _ in range(10):
        out = out + (gaussian_filter(out, sigma=(2.0, 2.0, 0), mode="nearest") - out) * w[..., None]
    return out


def _flare(surf, t):
    """The SC's wider rear wings, and the rolled lips of the arches."""
    s = surf[..., 2] + D.S_MID
    y = surf[..., 1]
    up = PchipInterpolator([0, 1, 2, 3, 4, 5, 6, 11], [0.7, 0.95, 1.0, 1.0, 0.8, 0.22, 0.0, 0.0])(t)
    ss, ws = zip(*D.FLARE)
    add = PchipInterpolator(ss, ws)(np.clip(s, ss[0], ss[-1]))
    lips = np.zeros_like(y)
    for end, (height, width) in D.LIP.items():
        sc, yc, radius = D.ARCH[end]
        r = np.where(y >= yc, np.hypot(s - sc, y - yc), np.abs(s - sc))
        lips += height * np.exp(-((np.maximum(r - radius - 6, 0) / width) ** 2))
    out = surf.copy()
    out[..., 0] += add * up + lips * np.clip((5.0 - t) / 2.0, 0, 1)
    return out


def lamp_frame():
    c = np.array([D.LAMP_C[0], D.LAMP_C[1], D.z(D.LAMP_C[2])])
    n = np.array(D.LAMP_N) / np.linalg.norm(D.LAMP_N)
    return c, n


def _ease(v):
    v = np.clip(v, 0, 1)
    return v * v * (3 - 2 * v)


def _lamp_face(surf):
    """Seat each head lamp in the nose of its wing: the metal round the ring lies
    in the lamp's plane."""
    c, n = lamp_frame()
    rel = surf - c
    along = rel @ n
    radial = np.linalg.norm(rel - along[..., None] * n, axis=-1)
    near = np.abs(along) < 170
    proud = 1 - _ease((radial - (D.LAMP_RING - 2)) / 72.0)      # push back what stands out
    short = 1 - _ease((radial - (D.LAMP_RING - 10)) / 68.0)     # draw out what falls away
    w = np.where(near, np.where(along > 0, proud, short), 0.0)
    move = -n * (along * w)[..., None]
    blend = np.where(near, _ease((radial - (D.LAMP_RING - 4)) / 26.0), 0.0)
    soft = gaussian_filter(move, sigma=(7.0, 4.5, 0), mode="nearest")
    move += (soft - move) * blend[..., None]
    return surf + move


def shell_mesh(surf, t):
    """The grid as a mesh, sharp only where the surfaces really meet at an angle."""
    cut = [0] + [sum(D.SAMPLES[:j]) for j in range(1, NC - 1)] + [surf.shape[1] - 1]
    strips, sums = [], []
    for a, b in zip(cut[:-1], cut[1:]):
        m = G.grid(surf[:, a:b + 1], col=t[:, a:b + 1], s=surf[:, a:b + 1, 2] + D.S_MID)
        total = np.zeros_like(m.p)
        fn = G.face_normals(m.p, m.t)
        for k in range(3):
            np.add.at(total, m.t[:, k], fn)
        strips.append(m)
        sums.append(total.reshape(len(surf), b - a + 1, 3))
    unit = lambda v: v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)
    for i in range(len(strips) - 1):
        left, right = sums[i][:, -1].copy(), sums[i + 1][:, 0].copy()
        smooth = np.sum(unit(left) * unit(right), axis=1) > np.cos(np.radians(SOFT))
        join = left + right
        sums[i][smooth, -1] = join[smooth]
        sums[i + 1][smooth, 0] = join[smooth]
    for m, total in zip(strips, sums):
        m.n = unit(total.reshape(-1, 3))
    m = G.merge(strips)
    outward = m.p - np.stack([np.zeros(len(m.p)), np.full(len(m.p), 650.0), m.p[:, 2]], 1)
    if np.mean(np.sum(outward * m.n, axis=1)) < 0:
        m = m.flip()
    return m


# --- outlines ----------------------------------------------------------------------
def outline(points, mirror=False, step=9.0):
    """A closed smooth polygon from (a, b, sharpness) points."""
    pts = np.array([(p[0], p[1]) for p in points], float)
    sharp = np.array([p[2] if len(p) > 2 else 0.0 for p in points], float)
    if mirror:   # points run from one centre point to the other on the +x side
        other = pts[-2:0:-1] * [-1, 1]
        pts = np.vstack([pts, other])
        sharp = np.concatenate([sharp, sharp[-2:0:-1]])
    counts = [max(int(np.linalg.norm(pts[(i + 1) % len(pts)] - pts[i]) / step), 3) for i in range(len(pts))]
    return G.spline(pts, counts, sharp=sharp, closed=True)


def sz(p):
    return np.stack([p[:, 2] + D.S_MID, p[:, 1]], 1)


def xs(p):
    return np.stack([p[:, 0], p[:, 2] + D.S_MID], 1)


def arch_field(p, end):
    sc, yc, radius = D.ARCH[end]
    s = p[:, 2] + D.S_MID
    y = p[:, 1]
    return np.where(y >= yc, np.hypot(s - sc, y - yc) - radius, np.abs(s - sc) - radius)


def _gate(col, field, lo, hi, far=400.0):
    return np.where((col >= lo) & (col <= hi), field, np.maximum(field, 0) + far)


def _distance(p, lines, step=2.0):
    """How far each point is from the nearest of the polylines."""
    dense = []
    for line, closed in lines:
        q = np.vstack([line, line[:1]]) if closed else line
        for a, b in zip(q[:-1], q[1:]):
            n = max(int(np.linalg.norm(b - a) / step), 1)
            dense.append(a + (b - a) * np.linspace(0, 1, n + 1)[:, None])
    if not dense:
        return np.full(len(p), 1e9)
    return cKDTree(np.vstack(dense)).query(p, distance_upper_bound=60.0)[0]


def boundary_edges(m, weld=0.05):
    """Edges used by one triangle only, as vertex index pairs in face order."""
    key = np.round(m.p / weld).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    wt = inv.ravel()[m.t]
    seen = {}
    for k in range(3):
        a, b = wt[:, k], wt[:, (k + 1) % 3]
        for f, (u, v) in enumerate(zip(a, b)):
            if u != v:
                seen.setdefault((min(u, v), max(u, v)), []).append((m.t[f, k], m.t[f, (k + 1) % 3]))
    return np.array([v[0] for v in seen.values() if len(v) == 1])


def flange(m, edges, depth=GAP_DEPTH):
    """Turn the given boundary edges of a panel down and in."""
    if len(edges) == 0:
        return G.merge([])
    a, b = edges[:, 0], edges[:, 1]
    pa, pb = m.p[a], m.p[b]
    na, nb = m.n[a], m.n[b]
    quads = np.stack([pa, pa - na * depth, pb - nb * depth, pb], 1).reshape(-1, 3)
    k = np.arange(len(edges))[:, None] * 4
    t = np.concatenate([k + [0, 1, 2], k + [0, 2, 3]])
    out = G.Mesh(quads, t)
    return out


def build():
    """Trim the right half. Returns a dict of panels, loops and panel lines."""
    surf, t = loft()
    m = shell_mesh(surf, t)
    loops = {}

    # what the wheels, bumpers and lamps need is removed
    for end in ("front", "rear"):
        field = np.where(m.p[:, 0] > 430, arch_field(m.p, end), 400.0)
        _, m, loops[f"arch_{end}"] = G.cut(m, field)
    s = m.p[:, 2] + D.S_MID
    _, m, _ = G.cut(m, np.maximum(s - D.NOSE_CUT[0], m.p[:, 1] - D.NOSE_CUT[1]))
    s = m.p[:, 2] + D.S_MID
    _, m, _ = G.cut(m, np.maximum(D.TAIL_CUT[0] - s, m.p[:, 1] - D.TAIL_CUT[1]))
    c, n = lamp_frame()
    rel = m.p - c
    along = rel @ n
    radial = np.linalg.norm(rel - along[:, None] * n, axis=1)
    _, m, loops["lamp"] = G.cut(m, np.where(np.abs(along) < 90, radial - (D.LAMP_RING - 9), 400.0))

    # windows are lifted out of the surface
    glass = {}
    for name, points in (("door-glass", D.DOOR_GLASS), ("quarter-glass", D.QUARTER_GLASS)):
        field = _gate(m.a["col"], G.sdf_polygon(sz(m.p), outline(points)), 4.9, 8.2)
        glass[name], m, loops[name] = G.cut(m, field)
    for name, points in (("windscreen", D.WINDSCREEN), ("rear-window", D.REAR_WINDOW)):
        field = _gate(m.a["col"], G.sdf_polygon(xs(m.p), outline(points, mirror=True)), 6.5, 11.0)
        glass[name], m, loops[name] = G.cut(m, field)
    field = _gate(m.a["col"], G.sdf_polygon(sz(m.p), outline(D.B_PILLAR)), 4.9, 8.2)
    pillar, m, _ = G.cut(m, field)
    field = _gate(m.a["col"], G.sdf_polygon(xs(m.p), outline(D.GRILLE, mirror=True)), 6.0, 11.0)
    _, m, loops["grille"] = G.cut(m, field)

    # panels: split along their outlines, then name every triangle
    regions = {
        "front-lid": (lambda p: G.sdf_polygon(xs(p), outline(D.FRONT_LID, mirror=True)), 6.2, 11.0),
        "engine-lid": (lambda p: G.sdf_polygon(xs(p), outline(D.ENGINE_LID, mirror=True)), 6.5, 11.0),
        "door": (lambda p: G.sdf_polygon(sz(p), outline(D.DOOR)), 0.0, 8.3),
    }
    for fn, lo, hi in regions.values():
        m, _, _ = G.split(m, _gate(m.a["col"], fn(m.p), lo, hi))
    for s_cut in (1290.0, 1330.0, 1500.0, 2750.0, 3700.0):
        m, _, _ = G.split(m, m.p[:, 2] + D.S_MID - s_cut)
    m, _, _ = G.split(m, m.p[:, 1] - 340.0)

    centres = m.centroids()
    tc = m.centroids("col")
    inside = {name: _gate(tc, fn(centres), lo, hi) < 0 for name, (fn, lo, hi) in regions.items()}
    s = centres[:, 2] + D.S_MID
    y = centres[:, 1]
    label = np.full(len(m.t), "rear-quarter", dtype=object)
    label[s < 1500] = "front-wing"
    label[(s < 1760) & (y > 700)] = "front-wing"                # the wing runs up to the door's front corner
    label[(tc > 8.0) & (s > 1330) & (s < 3700)] = "roof"
    label[(tc > 5.0) & (s >= 1500) & (s < 2750)] = "roof"
    label[(tc > 6.0 + 1.0 / D.SAMPLES[6]) & (s >= 1290) & (s < 1500)] = "roof"
    label[(s > 1440) & (s < 2660) & (y < 340)] = "sill"
    for name in ("door", "front-lid", "engine-lid"):
        label[inside[name]] = name

    # shut lines: open a gap along the seams of the opening panels
    seams = _seams(m, label)
    gapped = [line for key, lines in seams.items() if {"door", "front-lid", "engine-lid"} & set(key)
              for line in lines if len(line[0]) > 1]
    seam_lines = [(G.tidy(p, c, sigma=0.8, step=8), c) for p, c in gapped if len(p) > 3]
    d = _distance(m.p, seam_lines)
    names = sorted(set(label))
    ids = np.array([names.index(v) for v in label], float)
    # (re-split by distance, carrying each triangle's name with it)
    panels, edges = {}, {}
    for name in names:
        part = m.take(label == name)
        part.a["d"] = _distance(part.p, seam_lines)
        out, inner, _ = G.split(part, part.a["d"] - GAP / 2)
        panel = out.take(~inner)
        panels[name] = panel
        rim = boundary_edges(panel)
        if len(rim):
            mid = (panel.p[rim[:, 0]] + panel.p[rim[:, 1]]) / 2
            rim = rim[_distance(mid, seam_lines) < GAP / 2 + 0.6]
        edges[name] = flange(panel, rim)

    return {"panels": panels, "flanges": edges, "glass": glass, "pillar": pillar, "loops": loops,
            "seams": seams, "seam_lines": seam_lines, "surface": surf, "t": t}


def _seams(m, label, weld=0.05):
    """Polylines where two panels meet: {(panel, panel): [(points, closed)]}."""
    key = np.round(m.p / weld).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    inv = inv.ravel()
    pos = m.p[first]
    wt = inv[m.t]
    edges = {}
    for f in range(len(wt)):
        a, b, c = wt[f]
        for u, v in ((a, b), (b, c), (c, a)):
            if u != v:
                edges.setdefault((min(u, v), max(u, v)), []).append(f)
    groups = {}
    for (u, v), faces in edges.items():
        names = {label[f] for f in faces}
        if len(names) == 2:
            groups.setdefault(tuple(sorted(names)), []).append((u, v))
    return {k: G.chain(np.array(v), pos) for k, v in groups.items()}


def line_along(surf, j, s0, s1):
    """The polyline of character line j between two stations."""
    col = sum(D.SAMPLES[:j])
    p = surf[:, col]
    s = p[:, 2] + D.S_MID
    return p[(s >= s0) & (s <= s1)]


class Surface:
    """Look up smooth points on the loft, to stick details onto it."""

    def __init__(self, surf):
        self.surf = surf
        self.low = sum(D.SAMPLES[:8]) + 1                     # floor edge up to the roof rail
        self.high = sum(D.SAMPLES[:5]) + D.SAMPLES[5] // 2    # belt over to the centre
        self._cache = {}

    def _rows(self, y):
        if y not in self._cache:
            part = self.surf[:, :self.low]
            xs_ = np.empty(len(part))
            zs = np.empty(len(part))
            for i, row in enumerate(part):
                row = row[:int(np.argmax(row[:, 1])) + 1]     # only up to the top of the flank
                order = np.argsort(row[:, 1])
                xs_[i] = np.interp(y, row[order, 1], row[order, 0])
                zs[i] = np.interp(y, row[order, 1], row[order, 2])
            order = np.argsort(zs)
            self._cache[y] = (zs[order], xs_[order])
        return self._cache[y]

    def _side(self, s, y):
        zs, xs_ = self._rows(round(float(y), 1))
        return np.array([np.interp(D.z(s), zs, xs_), y, D.z(s)])

    def _top(self, x, s):
        key = ("top", round(float(x), 1))
        if key not in self._cache:
            part = self.surf[:, self.high:]
            ys = np.empty(len(part))
            zs = np.empty(len(part))
            for i, row in enumerate(part):
                order = np.argsort(row[:, 0])
                ys[i] = np.interp(x, row[order, 0], row[order, 1])
                zs[i] = np.interp(x, row[order, 0], row[order, 2])
            order = np.argsort(zs)
            self._cache[key] = (zs[order], ys[order])
        zs, ys = self._cache[key]
        return np.array([x, np.interp(D.z(s), zs, ys), D.z(s)])

    def side(self, s, y):
        """The right side's point at (s, y), with its outward normal."""
        p = self._side(s, y)
        du = self._side(s + 12, y) - p
        dv = self._side(s, y + 12) - p
        n = np.cross(dv, du)
        n /= np.linalg.norm(n)
        return p, n if n[0] > 0 else -n

    def top(self, x, s):
        """The upper surface at (x, s), with its upward normal."""
        p = self._top(x, s)
        du = self._top(x + 12, s) - p
        dv = self._top(x, s + 12) - p
        n = np.cross(du, dv)
        n /= np.linalg.norm(n)
        return p, n if n[1] > 0 else -n
