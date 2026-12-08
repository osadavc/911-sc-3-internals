"""Mesh tools for the car: splines, lofts, sweeps, lathes and trimming by outlines.

Everything here works in millimetres in the CAR frame:
    +x  the car's right
    +y  up (ground = 0)
    +z  towards the rear (z = 0 midway between the axles)
The exporter converts to scene units (1 = 100 mm).
"""

import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.ndimage import gaussian_filter1d


# --- meshes -------------------------------------------------------------------
class Mesh:
    """Indexed triangles with normals and any number of per-vertex attributes."""

    def __init__(self, p, t, n=None, **attrs):
        self.p = np.asarray(p, float).reshape(-1, 3)
        self.t = np.asarray(t, np.int64).reshape(-1, 3)
        self.n = vertex_normals(self.p, self.t) if n is None else np.asarray(n, float).reshape(-1, 3)
        self.a = {k: np.asarray(v, float) for k, v in attrs.items()}

    def copy(self):
        m = Mesh(self.p.copy(), self.t.copy(), self.n.copy())
        m.a = {k: v.copy() for k, v in self.a.items()}
        return m

    def take(self, mask):
        """The triangles in `mask`, with unused vertices dropped."""
        t = self.t[mask]
        used = np.unique(t)
        remap = np.full(len(self.p), -1)
        remap[used] = np.arange(len(used))
        m = Mesh(self.p[used], remap[t], self.n[used])
        m.a = {k: v[used] for k, v in self.a.items()}
        return m

    def centroids(self, key=None):
        v = self.p if key is None else self.a[key]
        return v[self.t].mean(axis=1)

    def move(self, d):
        m = self.copy()
        m.p = m.p + np.asarray(d, float)
        return m

    def transform(self, rot=None, d=(0, 0, 0)):
        m = self.copy()
        if rot is not None:
            m.p = m.p @ rot.T
            m.n = m.n @ rot.T
        m.p = m.p + np.asarray(d, float)
        return m

    def mirror_x(self):
        m = self.copy()
        m.p[:, 0] *= -1
        m.n[:, 0] *= -1
        m.t = m.t[:, ::-1]
        return m

    def flip(self):
        m = self.copy()
        m.t = m.t[:, ::-1]
        m.n = -m.n
        return m

    def offset(self, d):
        m = self.copy()
        m.p = m.p + m.n * d
        return m

    def __len__(self):
        return len(self.t)


def merge(meshes):
    meshes = [m for m in meshes if m is not None and len(m.t)]
    if not meshes:
        return Mesh(np.zeros((0, 3)), np.zeros((0, 3), int), np.zeros((0, 3)))
    off = np.cumsum([0] + [len(m.p) for m in meshes[:-1]])
    out = Mesh(np.vstack([m.p for m in meshes]),
               np.vstack([m.t + o for m, o in zip(meshes, off)]),
               np.vstack([m.n for m in meshes]))
    keys = set.intersection(*[set(m.a) for m in meshes])
    out.a = {k: np.concatenate([m.a[k] for m in meshes]) for k in keys}
    return out


def face_normals(p, t):
    n = np.cross(p[t[:, 1]] - p[t[:, 0]], p[t[:, 2]] - p[t[:, 0]])
    return n


def vertex_normals(p, t):
    out = np.zeros_like(p)
    if len(t):
        fn = face_normals(p, t)
        for k in range(3):
            np.add.at(out, t[:, k], fn)
    ln = np.linalg.norm(out, axis=1, keepdims=True)
    return out / np.maximum(ln, 1e-12)


def creased(p, t, angle=38.0, weld=1e-3):
    """Weld by position, then split normals where faces meet at more than `angle`."""
    key = np.round(p / weld).astype(np.int64)
    _, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    wt = inv[t]
    keep = (wt[:, 0] != wt[:, 1]) & (wt[:, 1] != wt[:, 2]) & (wt[:, 2] != wt[:, 0])
    t, wt = t[keep], wt[keep]
    fn = face_normals(p, t)
    area = np.linalg.norm(fn, axis=1)
    un = fn / np.maximum(area[:, None], 1e-12)
    cos = np.cos(np.radians(angle))
    corners = {}
    for f in range(len(t)):
        for k in range(3):
            corners.setdefault(wt[f, k], []).append((f, k))
    out_p, out_n = [], []
    out_t = np.zeros_like(t)
    for items in corners.values():
        groups = []      # [seed normal, summed normal, corners]
        for f, k in sorted(items, key=lambda c: -area[c[0]]):
            for g in groups:
                if np.dot(g[0], un[f]) >= cos:
                    g[1] += fn[f]
                    g[2].append((f, k))
                    break
            else:
                groups.append([un[f].copy(), fn[f].copy(), [(f, k)]])
        for _, total, members in groups:
            index = len(out_p)
            f0, k0 = members[0]
            out_p.append(p[t[f0, k0]])
            ln = np.linalg.norm(total)
            out_n.append(total / ln if ln > 1e-12 else np.array([0.0, 1.0, 0.0]))
            for f, k in members:
                out_t[f, k] = index
    return Mesh(np.array(out_p), out_t, np.array(out_n))


# --- curves --------------------------------------------------------------------
def fair(points, kinks=(), smooth=30.0, step=4.0):
    """A fair function y(s) through (s, y) control points.

    Monotone cubic (no overshoot), then Gaussian smoothing of width `smooth`
    between the kinks, keeping ends and end slopes.
    """
    pts = np.array(points, float)
    s0, s1 = pts[0, 0], pts[-1, 0]
    f = PchipInterpolator(pts[:, 0], pts[:, 1])
    cuts = [s0] + [k for k in kinks if s0 < k < s1] + [s1]
    xs, ys = [], []
    for a, b in zip(cuts[:-1], cuts[1:]):
        n = max(int((b - a) / step) + 1, 4)
        x = np.linspace(a, b, n)
        y = f(x)
        if smooth > 0:
            sig = smooth / ((b - a) / (n - 1))
            k = min(int(3 * sig) + 1, n - 1)
            pad = np.concatenate([2 * y[0] - y[k:0:-1], y, 2 * y[-1] - y[-2:-k - 2:-1]])
            y = gaussian_filter1d(pad, sig, mode="nearest")[k:k + n]
        xs.append(x if not xs else x[1:])
        ys.append(y if not ys else y[1:])
    x, y = np.concatenate(xs), np.concatenate(ys)
    return lambda s: np.interp(s, x, y)


def spline(points, counts, sharp=None, closed=False, phantom_end=None, phantom_start=None):
    """Centripetal Catmull-Rom through `points` (n x d).

    counts: samples per segment (the last point is added once more).
    sharp:  per point 0..1, how much the tangent breaks there.
    """
    pts = np.asarray(points, float)
    n = len(pts)
    sharp = np.zeros(n) if sharp is None else np.asarray(sharp, float)
    segs = n if closed else n - 1
    counts = [counts] * segs if np.isscalar(counts) else list(counts)
    out = []
    for i in range(segs):
        p1, p2 = pts[i % n], pts[(i + 1) % n]
        if closed or i > 0:
            p0 = pts[(i - 1) % n]
        else:
            p0 = phantom_start if phantom_start is not None else 2 * p1 - p2
        if closed or i + 2 < n:
            p3 = pts[(i + 2) % n]
        else:
            p3 = phantom_end if phantom_end is not None else 2 * p2 - p1
        d01 = max(np.linalg.norm(p1 - p0), 1e-6) ** 0.5
        d12 = max(np.linalg.norm(p2 - p1), 1e-6) ** 0.5
        d23 = max(np.linalg.norm(p3 - p2), 1e-6) ** 0.5
        m1 = (p2 - p1) + d12 * ((p1 - p0) / d01 - (p2 - p0) / (d01 + d12))
        m2 = (p2 - p1) + d12 * ((p3 - p2) / d23 - (p3 - p1) / (d12 + d23))
        k1, k2 = sharp[i % n], sharp[(i + 1) % n]
        m1 = (1 - k1) * m1 + k1 * (p2 - p1)
        m2 = (1 - k2) * m2 + k2 * (p2 - p1)
        u = np.linspace(0, 1, counts[i] + 1)[:-1][:, None]
        u2, u3 = u * u, u * u * u
        out.append((2 * u3 - 3 * u2 + 1) * p1 + (u3 - 2 * u2 + u) * m1
                   + (-2 * u3 + 3 * u2) * p2 + (u3 - u2) * m2)
    if not closed:
        out.append(pts[-1][None, :])
    return np.vstack(out)


def resample(path, step=None, n=None, closed=False):
    p = np.asarray(path, float)
    if closed:
        p = np.vstack([p, p[:1]])
    d = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])
    if n is None:
        n = max(int(d[-1] / step) + 1, 2)
    u = np.linspace(0, d[-1], n, endpoint=not closed)
    return np.stack([np.interp(u, d, p[:, k]) for k in range(p.shape[1])], axis=1)


def smooth_path(path, sigma, closed=False):
    p = np.asarray(path, float)
    if sigma <= 0 or len(p) < 4:
        return p
    if closed:
        return gaussian_filter1d(p, sigma, axis=0, mode="wrap")
    q = gaussian_filter1d(p, sigma, axis=0, mode="nearest")
    # keep the ends where they were
    w = np.minimum(np.arange(len(p)), np.arange(len(p))[::-1]) / max(3 * sigma, 1)
    w = np.clip(w, 0, 1)[:, None]
    return p * (1 - w) + q * w


# --- surfaces ------------------------------------------------------------------
def grid(points, closed_u=False, closed_v=False, flip=False, **attrs):
    """points: (nu, nv, 3). Returns an indexed mesh with smooth normals."""
    nu, nv = points.shape[:2]
    idx = np.arange(nu * nv).reshape(nu, nv)
    iu = np.arange(nu if closed_u else nu - 1)
    iv = np.arange(nv if closed_v else nv - 1)
    a = idx[np.ix_(iu, iv)]
    b = idx[np.ix_((iu + 1) % nu, iv)]
    c = idx[np.ix_((iu + 1) % nu, (iv + 1) % nv)]
    d = idx[np.ix_(iu, (iv + 1) % nv)]
    t = np.concatenate([np.stack([a, b, c], -1).reshape(-1, 3), np.stack([a, c, d], -1).reshape(-1, 3)])
    if flip:
        t = t[:, ::-1]
    p = points.reshape(-1, 3)
    flat = {k: v.reshape(nu * nv) for k, v in attrs.items()}
    return Mesh(p, t, **flat)


def frames(path, up=(0, 1, 0), closed=False):
    """Tangent, side and normal vectors along a path (side = up x tangent)."""
    p = np.asarray(path, float)
    if closed:
        tan = np.roll(p, -1, axis=0) - np.roll(p, 1, axis=0)
    else:
        tan = np.gradient(p, axis=0)
    tan /= np.maximum(np.linalg.norm(tan, axis=1, keepdims=True), 1e-9)
    up = np.asarray(up, float)
    if up.ndim == 1:
        up = np.tile(up, (len(p), 1))
    side = np.cross(up, tan)
    bad = np.linalg.norm(side, axis=1) < 1e-3
    side[bad] = np.cross([1.0, 0.0, 0.0], tan[bad])
    side /= np.maximum(np.linalg.norm(side, axis=1, keepdims=True), 1e-9)
    nor = np.cross(tan, side)
    return tan, side, nor


def sweep(path, profile, up=(0, 1, 0), closed=False, scale=None, cap=True, crease=None, closed_profile=True):
    """Sweep a 2D profile [(side, normal)] along a path.

    Profiles are given anticlockwise when seen looking back along the path.
    scale: per-path-point (n,) or (n, 2) multiplier of the profile.
    """
    p = np.asarray(path, float)
    prof = np.asarray(profile, float)
    tan, side, nor = frames(p, up, closed)
    s = np.ones((len(p), 2))
    if scale is not None:
        s = np.asarray(scale, float)
        s = np.stack([s, s], 1) if s.ndim == 1 else s
    pts = (p[:, None, :] + side[:, None, :] * (prof[None, :, 0:1] * s[:, None, 0:1])
           + nor[:, None, :] * (prof[None, :, 1:2] * s[:, None, 1:2]))
    m = grid(pts, closed_u=closed, closed_v=closed_profile)
    # make sure the surface faces away from the path
    centre = np.repeat(p, len(prof), axis=0)
    if np.mean(np.sum((m.p - centre) * m.n, axis=1)) < 0:
        m = m.flip()
    parts = [m]
    if cap and not closed and closed_profile:
        for end, sign in ((0, -1), (len(p) - 1, 1)):
            ring = pts[end]
            c = ring.mean(axis=0)
            v = np.vstack([ring, c])
            k = len(ring)
            t = np.array([[i, (i + 1) % k, k] for i in range(k)])
            cm = Mesh(v, t, np.tile(tan[end] * sign, (k + 1, 1)))
            if np.dot(face_normals(cm.p, cm.t).sum(axis=0), tan[end] * sign) < 0:
                cm.t = cm.t[:, ::-1]
            parts.append(cm)
    out = merge(parts)
    return out if crease is None else creased(out.p, out.t, crease)


def circle_profile(r, n=10):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.stack([np.cos(a) * r, np.sin(a) * r], 1)


def tube(path, r, n=10, closed=False, scale=None, cap=True):
    return sweep(path, circle_profile(r, n), closed=closed, scale=scale, cap=cap)


def rounded_rect(w, h, r, n=5):
    """Anticlockwise outline of a w x h rectangle with corner radius r, centred."""
    r = min(r, w / 2 - 1e-3, h / 2 - 1e-3)
    out = []
    for cx, cy, a0 in ((w / 2 - r, h / 2 - r, 0), (-w / 2 + r, h / 2 - r, 90),
                       (-w / 2 + r, -h / 2 + r, 180), (w / 2 - r, -h / 2 + r, 270)):
        for a in np.radians(np.linspace(a0, a0 + 90, n)):
            out.append((cx + r * np.cos(a), cy + r * np.sin(a)))
    return np.array(out)


def rot_to(a, b):
    """Rotation matrix taking direction a to direction b."""
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if c < -0.999999:
        axis = np.cross(a, [1, 0, 0])
        if np.linalg.norm(axis) < 1e-6:
            axis = np.cross(a, [0, 1, 0])
        axis /= np.linalg.norm(axis)
        return 2 * np.outer(axis, axis) - np.eye(3)
    k = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + k + k @ k * (1 / (1 + c))


def rot_x(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def lathe(profile, centre=(0, 0, 0), axis=(1, 0, 0), n=64, crease=35.0, arc=360.0):
    """Revolve a profile [(radius, height along axis)] about `axis`.

    The profile runs so that the outside is on its left when drawn with height
    to the right and radius up; faces are fixed up with crease splitting.
    """
    prof = np.asarray(profile, float)
    full = arc >= 359.9
    a = np.linspace(0, np.radians(arc), n, endpoint=not full)
    pts = np.stack([np.stack([prof[:, 1], np.cos(t) * prof[:, 0], np.sin(t) * prof[:, 0]], 1) for t in a])
    m = grid(pts, closed_u=full)
    m = creased(m.p, m.t, crease, weld=0.01) if crease is not None else m
    r = rot_to((1, 0, 0), axis)
    return m.transform(r, centre)


def superellipsoid(size, e=(0.25, 0.25), n=24, m=16, centre=(0, 0, 0)):
    """A soft box: size (x, y, z), e = squareness (0 box .. 1 ellipsoid)."""
    sx, sy, sz = np.asarray(size, float) / 2

    def f(a, p):
        return np.sign(np.cos(a)) * np.abs(np.cos(a)) ** p, np.sign(np.sin(a)) * np.abs(np.sin(a)) ** p

    u = np.linspace(-np.pi / 2, np.pi / 2, m)
    v = np.linspace(-np.pi, np.pi, n, endpoint=False)
    cu, su = f(u, e[0])
    cv, sv = f(v, e[1])
    pts = np.stack([np.stack([cu[i] * cv * sx, np.full(n, su[i] * sy), cu[i] * sv * sz], 1) for i in range(m)])
    out = grid(pts, closed_v=True)
    if np.mean(np.sum(out.p * out.n, axis=1)) < 0:
        out = out.flip()
    out = creased(out.p, out.t, 60, weld=0.02)
    return out.move(centre)


def box(size, centre=(0, 0, 0), r=4.0):
    """A box with softly rounded edges."""
    w, h, d = size
    r = max(min(r, w / 2 - 0.1, h / 2 - 0.1, d / 2 - 0.1), 0.05)
    zs = [-d / 2, -d / 2 + r * 0.3, -d / 2 + r]
    inset = [r, r * 0.3, 0]
    zs += [-z for z in zs[::-1]]
    inset += inset[::-1]
    rings = []
    for z, i in zip(zs, inset):
        o = rounded_rect(w - 2 * i, h - 2 * i, max(r - i, 0.05), n=4)
        rings.append(np.column_stack([o, np.full(len(o), z)]))
    pts = np.stack(rings)
    side = grid(pts, closed_v=True)
    if np.mean(np.sum(side.p * side.n, axis=1)) < 0:
        side = side.flip()
    parts = [side]
    for k, sign in ((0, -1), (len(rings) - 1, 1)):
        ring = rings[k]
        v = np.vstack([ring, ring.mean(axis=0)])
        c = len(ring)
        t = np.array([[i, (i + 1) % c, c] for i in range(c)])
        cap = Mesh(v, t)
        if cap.n[c, 2] * sign < 0:
            cap = Mesh(v, t[:, ::-1])
        parts.append(cap)
    o = merge(parts)
    return creased(o.p, o.t, 50, weld=0.01).move(centre)


# --- trimming ------------------------------------------------------------------
def sdf_polygon(q, poly):
    """Signed distance of 2D points q to a closed polygon (negative inside)."""
    q = np.asarray(q, float)
    poly = np.asarray(poly, float)
    a = poly
    b = np.roll(poly, -1, axis=0)
    out = np.empty(len(q))
    lo, hi = poly.min(axis=0) - 60, poly.max(axis=0) + 60
    near = np.all((q >= lo) & (q <= hi), axis=1)
    out[~near] = np.linalg.norm(np.maximum(np.maximum(lo - q[~near], q[~near] - hi), 0), axis=1) + 60
    qn = q[near]
    res = np.empty(len(qn))
    ab = b - a
    ab2 = np.maximum((ab ** 2).sum(axis=1), 1e-12)
    for start in range(0, len(qn), 4000):
        c = qn[start:start + 4000]
        ap = c[:, None, :] - a[None, :, :]
        h = np.clip((ap * ab[None]).sum(-1) / ab2, 0, 1)
        d = np.sqrt(((ap - ab[None] * h[..., None]) ** 2).sum(-1).min(axis=1))
        cond = (a[None, :, 1] > c[:, None, 1]) != (b[None, :, 1] > c[:, None, 1])
        with np.errstate(divide="ignore", invalid="ignore"):
            xi = a[None, :, 0] + (c[:, None, 1] - a[None, :, 1]) * ab[None, :, 0] / ab[None, :, 1]
        inside = np.sum(cond & (c[:, None, 0] < xi), axis=1) % 2 == 1
        res[start:start + 4000] = np.where(inside, -d, d)
    out[near] = res
    return out


def split(mesh, f):
    """Split triangles where the vertex field f changes sign.

    Returns (mesh, inside_mask, segments): inside means f < 0, and segments are
    the cut edges as pairs of new vertex indices.
    """
    f = np.where(np.abs(f) < 1e-4, 1e-4, f)
    t = mesh.t
    neg = f[t] < 0
    count = neg.sum(axis=1)
    mixed = (count == 1) | (count == 2)
    keep = t[~mixed]
    keep_inside = count[~mixed] == 3
    mt = t[mixed]
    mneg = neg[mixed]
    # rotate so the lone vertex comes first
    lone = np.where(mneg.sum(axis=1) == 1, np.argmax(mneg, axis=1), np.argmin(mneg, axis=1))
    rows = np.arange(len(mt))
    i = mt[rows, lone]
    j = mt[rows, (lone + 1) % 3]
    k = mt[rows, (lone + 2) % 3]
    edges = np.concatenate([np.stack([i, j], 1), np.stack([i, k], 1)])
    key = np.sort(edges, axis=1)
    uniq, inv = np.unique(key, axis=0, return_inverse=True)
    inv = inv.ravel()
    a, b = uniq[:, 0], uniq[:, 1]
    w = f[a] / (f[a] - f[b])
    base = len(mesh.p)

    def blend(v):
        ww = w.reshape(-1, *([1] * (v.ndim - 1)))
        return np.concatenate([v, v[a] * (1 - ww) + v[b] * ww])

    out = Mesh(blend(mesh.p), np.zeros((0, 3), int), blend(mesh.n))
    out.n /= np.maximum(np.linalg.norm(out.n, axis=1, keepdims=True), 1e-12)
    out.a = {key_: blend(v) for key_, v in mesh.a.items()}
    m = len(mt)
    pij = base + inv[:m]
    pik = base + inv[m:]
    first = np.stack([i, pij, pik], 1)
    second = np.stack([pij, j, k], 1)
    third = np.stack([pij, k, pik], 1)
    out.t = np.concatenate([keep, first, second, third])
    lone_inside = f[i] < 0
    inside = np.concatenate([keep_inside, lone_inside, ~lone_inside, ~lone_inside])
    segments = np.stack([pij, pik], 1)
    # orient segments consistently (inside on one side)
    segments = np.where(lone_inside[:, None], segments, segments[:, ::-1])
    return out, inside, segments


def chain(segments, points, weld=0.05):
    """Join cut segments into polylines. Returns [(points, closed), ...]."""
    if len(segments) == 0:
        return []
    key = np.round(points[segments.ravel()] / weld).astype(np.int64)
    uniq, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    pos = points[segments.ravel()][first]
    seg = inv.ravel().reshape(-1, 2)
    seg = seg[seg[:, 0] != seg[:, 1]]
    adj = {}
    for s, (u, v) in enumerate(seg):
        adj.setdefault(u, []).append((v, s))
        adj.setdefault(v, []).append((u, s))
    used = np.zeros(len(seg), bool)
    lines = []

    def walk(start):
        path = [start]
        cur = start
        while True:
            for nxt, s in adj[cur]:
                if not used[s]:
                    used[s] = True
                    path.append(nxt)
                    cur = nxt
                    break
            else:
                return path

    ends = [v for v, links in adj.items() if len(links) % 2 == 1]
    for v in ends + list(adj):
        while any(not used[s] for _, s in adj[v]):
            path = walk(v)
            closed = len(path) > 3 and path[0] == path[-1]
            lines.append((pos[path[:-1] if closed else path], closed))
    return lines


def tidy(line, closed=False, sigma=1.5, step=8.0):
    """Even out a cut boundary before sweeping or drawing it."""
    p = np.asarray(line, float)
    if len(p) < 3:
        return p
    p = resample(p, step=step, closed=closed)
    return smooth_path(p, sigma, closed)


def cut(mesh, f):
    """(inside, outside, boundary polylines) of a mesh cut by the field f."""
    out, inside, seg = split(mesh, f)
    lines = chain(seg, out.p)
    return out.take(inside), out.take(~inside), lines
