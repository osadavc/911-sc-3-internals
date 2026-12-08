"""Build the whole car and write cad/car/out/car.glb.

    cad/.venv/bin/python cad/car/build.py && bun cad/car/pack.ts

Node name = part id. Extras on each node say what it is (`group`) and how it
lies in the flat lay: `face` turns to the camera, `top` points up the page.
Wheels, discs and drive shafts carry the `pivot` they spin about.
"""

import json
import time
from pathlib import Path

import numpy as np

import body as B
import chassis as C
import dims as D
import geo as G
import glb
import trim as T
import wheels as W

HERE = Path(__file__).resolve().parent
RIGHT, LEFT = np.array([1.0, 0, 0]), np.array([-1.0, 0, 0])
UP, REAR = np.array([0, 1.0, 0]), np.array([0, 0, 1.0])


class Part:
    def __init__(self, group, face=UP, top=RIGHT):
        self.group, self.face, self.top = group, face, top
        self.prims = []
        self.lines = []      # shut lines and edges
        self.creases = []    # character lines, only drawn on glass

    def add(self, material, mesh):
        self.prims.append((material, mesh))

    def take(self, groups):
        for material, meshes in groups.items():
            for m in meshes:
                self.add(material, m)

    def mirrored(self):
        p = Part(self.group, self.face * [-1, 1, 1], self.top * [-1, 1, 1] if abs(self.top[0]) < 0.5 else self.top)
        p.prims = [(mat, m.mirror_x()) for mat, m in self.prims]
        p.lines = [(pts * [-1, 1, 1], c) for pts, c in self.lines]
        p.creases = [(pts * [-1, 1, 1], c) for pts, c in self.creases]
        return p


def lines_of(items, step=14.0, sigma=1.0):
    out = []
    for p, closed in items:
        if len(p) < 3:
            continue
        out.append((G.tidy(p, closed, sigma=sigma, step=step), closed))
    return out


ORDER = ["front-lid", "engine-lid", "door", "sill", "rear-quarter", "front-wing", "roof"]


def lining(panel):
    """A dark trim just inside the cabin's panels, so the windows look into a room."""
    c = panel.centroids()
    s = c[:, 2] + D.S_MID
    part = panel.take((s > 1440) & (s < 3470) & (c[:, 1] > 430))
    return part.offset(-26.0)


def build_body(parts):
    shell = B.build()
    panels, glass, loops = shell["panels"], shell["glass"], shell["loops"]
    surface = B.Surface(shell["surface"])
    normals = T.skin_normals(shell["surface"])

    # panels that straddle the centre line
    for name in ("front-lid", "engine-lid", "roof"):
        p = parts[name] = Part("body")
        p.add("paint", T.both(panels[name]))
        p.add("paint", T.both(shell["flanges"][name]))
    # side panels, drawn on the right and mirrored
    side = {}
    for name in ("front-wing", "door", "rear-quarter", "sill"):
        side[name] = Part("body", face=RIGHT, top=UP)
        side[name].add("paint", panels[name])
        side[name].add("paint", shell["flanges"][name])
    parts["roof"].add("liner", T.both(lining(panels["roof"])))
    for name in ("door", "rear-quarter"):
        side[name].add("liner", lining(panels[name]))

    # seams belong to one of the two panels they separate
    for key, lines in shell["seams"].items():
        owner = sorted(key, key=ORDER.index)[0]
        tidy = lines_of(lines)
        if owner in side:
            side[owner].lines += tidy
        else:
            parts[owner].lines += tidy + [T.mirror_line(l) for l in tidy]
        # the dark at the bottom of each shut gap
        if {"door", "front-lid", "engine-lid"} & set(key):
            floors = [T.strip_on(q, c, normals, 5.5, lift=-B.GAP_DEPTH, high=0.4, deep=1.0)
                      for q, c in lines if len(q) > 3]
            if floors:
                m = G.merge(floors)
                if owner in side:
                    side[owner].add("liner", m)
                else:
                    parts[owner].add("liner", T.both(m))
        # the front wing is bolted on: its joint with the cowl shows
        if set(key) == {"front-wing", "roof"}:
            for q, c in lines:
                if len(q) > 3:
                    side["front-wing"].add("liner", T.strip_on(q, c, normals, 1.6, high=0.6, deep=1.0))

    # character lines
    crest = shell["surface"]
    side["front-wing"].creases.append((B.line_along(crest, 5, 400, 1496), False))
    side["door"].creases.append((B.line_along(crest, 5, 1710, 2640), False))
    side["rear-quarter"].creases.append((B.line_along(crest, 5, 3260, 3840), False))
    side["sill"].creases.append((B.line_along(crest, 1, 1330, 2830), False))
    lid_crease = B.line_along(crest, 9, 760, 1290)
    parts["front-lid"].creases += [(lid_crease, False), (lid_crease * [-1, 1, 1], False)]
    roof_rail = B.line_along(crest, 8, 1960, 2760)
    parts["roof"].creases += [(roof_rail, False), (roof_rail * [-1, 1, 1], False)]
    # the rain gutter over the side windows
    gutter = B.line_along(crest, 8, 1800, 2860)
    bead = G.tube(gutter + normals(gutter) * 1.5, 3.4, 8)
    parts["roof"].add("paint", T.both(bead))

    # arches
    for end, owner, inner in (("front", "front-wing", 468.0), ("rear", "rear-quarter", 536.0)):
        lip, well = T.arch(loops[f"arch_{end}"], inner)
        side[owner].add("paint", lip)
        side[owner].add("liner", well)
        side[owner].lines += lines_of(loops[f"arch_{end}"])

    bay = parts["engine-bay"] = Part("floor")
    bay.add("floor", T.engine_bay(surface))

    # on the sides
    side["door"].take(T.door_handle(surface))
    for loop in loops["door-glass"]:
        side["door"].add("trim", T.strip_on(loop[0], loop[1], normals, 12.0, lift=0.6, high=3.2))
    side["door"].add("trim", T.vent_post(surface))
    side["front-wing"].take(T.repeater(surface))
    side["sill"].add("seal", T.sill_strip(surface))
    joint = np.array([surface.side(s, 497)[0] for s in np.linspace(3565, 3862, 30)])
    side["rear-quarter"].add("liner", T.strip_on(joint, False, normals, 1.8, high=0.7, deep=1.0))
    side["rear-quarter"].lines.append((joint, False))
    parts["roof"].add("trim", T.both(T.b_pillar(shell["pillar"]).offset(2.0)))
    parts["roof"].add("trim", T.roof_vents(surface, normals))
    parts["roof"].add("trim", T.cowl_vent(surface, normals))

    for name, p in side.items():
        parts[f"{name}_R"] = p
        parts[f"{name}_L"] = p.mirrored()
    # the fuel flap is only on the left
    flap = T.fuel_flap(surface)
    parts["front-wing_L"].add("liner", T.strip_on(flap, True, normals, 2.0, lift=1.2, high=1.0, deep=3.0))
    parts["front-wing_L"].lines.append((flap, True))

    # glass
    for name, half in (("windscreen", 13.0), ("rear-window", 14.0)):
        m = T.both(glass[name].offset(-5))
        normal = m.n.mean(axis=0)
        normal /= np.linalg.norm(normal)
        p = parts[name] = Part("glass", face=normal, top=RIGHT)
        p.add("glass", m)
        p.add("seal", T.seals(loops[name], normals, half=half, high=3.2, deep=9))
        p.lines += lines_of(T.whole(loops[name]), sigma=1.2)
    for name in ("door-glass", "quarter-glass"):
        p = Part("glass", face=RIGHT, top=UP)
        p.add("glass", glass[name].offset(-5))
        p.add("seal", T.seals(loops[name], normals, half=5.0, high=1.8, deep=8))
        if name == "quarter-glass":
            for loop in loops[name]:
                p.add("trim", T.strip_on(loop[0], loop[1], normals, 12.0, lift=0.6, high=3.2))
        p.lines += lines_of(loops[name], sigma=1.2)
        parts[f"{name}_R"] = p
        parts[f"{name}_L"] = p.mirrored()

    # grille on the engine lid
    parts["engine-lid"].take(T.grille(surface, loops["grille"], normals))
    parts["engine-lid"].lines += lines_of(T.whole(loops["grille"]))

    # lamps
    groups, rim = T.headlamp()
    _, normal = B.lamp_frame()
    lamp = Part("lamps", face=normal, top=UP)
    lamp.take(groups)
    lamp.lines.append((rim, True))
    parts["headlamp_R"] = lamp
    parts["headlamp_L"] = lamp.mirrored()

    tail = parts["tail-lamps"] = Part("lamps", face=REAR, top=UP)
    tail.take(T.tail_lamps())
    path = T.plan_path(T.TAIL_FACE, T.TAIL_Y, rear=True, step=24)
    tail.lines += [(path + [0, 44, 0], False), (path + [0, -44, 0], False)]

    # bumpers
    front = parts["front-bumper"] = Part("bumpers")
    front.take(T.front_end(surface))
    # a dark wall under the front edge of the lid and wings, behind the rubber strip
    edge = shell["surface"][0, sum(D.SAMPLES[:4]):]
    wall = T.facing(G.grid(np.stack([edge, np.column_stack([edge[:, 0], np.full(len(edge), 522.0), edge[:, 2]])])),
                    (0, 0, -1))
    front.add("seal", T.both(wall))
    rear = parts["rear-bumper"] = Part("bumpers")
    rear.take(T.rear_end(surface))
    for part, face, y, is_rear in ((front, T.FRONT_FACE, 480, False), (rear, T.REAR_FACE, 427, True)):
        run = T.plan_path(face, y, rear=is_rear, step=24)
        out = T.outward(run)
        part.creases += [(run + out * -6 + [0, 58, 0], False), (run + out * -6 + [0, -60, 0], False)]

    # mirrors and wipers
    mirror = Part("details", face=UP, top=RIGHT)
    mirror.take(T.mirror(surface))
    parts["mirror_R"] = mirror
    parts["mirror_L"] = mirror.mirrored()
    wipers = parts["wipers"] = Part("details", face=UP, top=RIGHT)
    wipers.add("trim", T.wipers(surface))
    return shell


def build_chassis(parts):
    def one(name, group, groups, face=UP, top=RIGHT):
        p = parts[name] = Part(group, face, top)
        p.take(groups)
        return p

    one("gearbox", "drive", C.gearbox())
    one("engine-mounts", "drive", C.engine_mounts())
    one("torsion-tube", "chassis", C.torsion_tube())
    one("rear-antiroll", "chassis", C.rear_antiroll())
    one("front-crossmember", "chassis", C.front_crossmember())
    one("front-antiroll", "chassis", C.front_antiroll())
    one("steering-column", "chassis", C.steering_column(), face=RIGHT, top=UP)
    one("fuel-tank", "front", C.fuel_tank())
    one("spare-wheel", "front", C.spare_wheel(), face=np.array([0, 0.93, -0.36]))
    one("floor", "floor", {**C.floor_pan()})
    one("strut-mounts", "chassis", C.front_towers())
    for s, tag, out in ((1, "R", RIGHT), (-1, "L", LEFT)):
        one(f"trailing-arm_{tag}", "chassis", C.trailing_arm(s))
        one(f"spring-plate_{tag}", "chassis", C.spring_plate(s), face=out, top=UP)
        one(f"rear-damper_{tag}", "chassis", C.rear_damper(s), face=out, top=UP)
        one(f"front-strut_{tag}", "chassis", C.front_strut(s), face=REAR * -1, top=UP)
        one(f"control-arm_{tag}", "chassis", C.control_arm(s))
        one(f"torsion-bar_{tag}", "chassis", C.front_torsion_bar(s))
        one(f"seat_{tag}", "cabin", C.seat(s), face=RIGHT, top=UP)
    one("rear-seats", "cabin", C.rear_seats(), face=REAR * -1, top=UP)
    one("dashboard", "cabin", C.dashboard(), face=REAR, top=UP)
    one("steering-wheel", "cabin", C.steering_wheel(), face=np.array([0, 0.32, 0.95]), top=UP)
    one("shifter", "cabin", C.shifter(), face=RIGHT, top=UP)


def write(parts, path):
    w = glb.Writer()
    total = 0

    def extras(group, face, top, **more):
        return {"group": group, "face": [round(float(v), 4) for v in face],
                "top": [round(float(v), 4) for v in top], **more}

    for name, p in parts.items():
        mesh = w.mesh(name, p.prims, p.lines, p.creases)
        total += sum(len(m.t) for _, m in p.prims)
        w.node(name, mesh, extras=extras(p.group, p.face, p.top))

    # spinning things share one mesh per end and sit on the axle
    turn = np.diag([-1.0, 1.0, -1.0])
    for end, tag, s, track in (("front", "F", D.S_FRONT, D.TRACK_F), ("rear", "R", D.S_REAR, D.TRACK_R)):
        meshes = {}
        for name, groups in (("wheel", W.wheel(end)), ("disc", W.disc(end))):
            prims = [(mat, m) for mat, ms in groups.items() for m in ms]
            meshes[name] = (w.mesh(f"{name}-{end}", prims), sum(len(m.t) for _, m in prims))
        for side, lr in ((1, "R"), (-1, "L")):
            centre = np.array([side * track / 2, D.WHEEL_Y, D.z(s)])
            m = np.eye(4)
            m[:3, :3] = np.eye(3) if side > 0 else turn
            m[:3, 3] = centre
            for name, (mesh, count) in meshes.items():
                group = "wheel" if name == "wheel" else "brake"
                w.node(f"{name}_{tag}{lr}", mesh, matrix=m,
                       extras=extras(group, (side, 0, 0), UP, pivot=list(centre / 100)))
                total += count
            prims = [(mat, x) for mat, ms in W.caliper(end, side).items() for x in ms]
            w.node(f"caliper_{tag}{lr}", w.mesh(f"caliper_{tag}{lr}", prims), translation=centre,
                   extras=extras("brake", (side, 0, 0), UP))
            total += sum(len(m.t) for _, m in prims)

    # drive shafts turn about the axle line
    axle = np.array([0, C.AXLE_Y, C.Z_REAR])
    for side, lr in ((1, "R"), (-1, "L")):
        prims = [(mat, x.move(-axle)) for mat, ms in C.driveshaft(side).items() for x in ms]
        w.node(f"driveshaft_{lr}", w.mesh(f"driveshaft_{lr}", prims), translation=axle,
               extras=extras("drive", UP, RIGHT, pivot=list(axle / 100)))
        total += sum(len(m.t) for _, m in prims)
    w.write(path)
    return total


def main():
    t0 = time.time()
    parts = {}
    surface = B.Surface(build_body(parts)["surface"])
    build_chassis(parts)
    out = HERE / "out"
    out.mkdir(exist_ok=True)
    total = write(parts, out / "car.glb")
    (HERE.parent.parent / "src" / "car" / "generated").mkdir(parents=True, exist_ok=True)
    (HERE.parent.parent / "src" / "car" / "generated" / "car.json").write_text(json.dumps({
        "engine": [0, D.ENGINE_Y / 100, D.ENGINE_Z / 100],
        "wheelY": D.WHEEL_Y / 100,
        "frontAxle": D.z(D.S_FRONT) / 100,
        "rearAxle": D.z(D.S_REAR) / 100,
        "tyreRadius": D.TYRE["front"]["r"] / 100,
        "lidHinge": [0, round(float(surface.top(0, D.LID_HINGE_S)[0][1] - 28) / 100, 3), D.z(D.LID_HINGE_S) / 100],
        "length": D.LENGTH / 100, "width": D.WIDTH / 100, "height": D.HEIGHT / 100,
        "nose": D.z(0) / 100, "tail": D.z(D.LENGTH) / 100,
    }, indent=1))
    print(f"{total:,} triangles drawn, {(out / 'car.glb').stat().st_size / 1e6:.1f} MB raw, {time.time() - t0:.1f}s")


if __name__ == "__main__":
    main()
