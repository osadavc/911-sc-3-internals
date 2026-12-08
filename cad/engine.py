"""Assemble the COMPLETE engine (see cad/ENGINE.md).

    cad/.venv/bin/python cad/engine.py                    # everything -> cad/out/engine/full.glb
    cad/.venv/bin/python cad/engine.py --only crank       # one module -> cad/out/engine/crank.glb
    cad/.venv/bin/python cad/engine.py --only cylinders   # the six replicated cylinders
    cad/.venv/bin/python cad/engine.py --only crank --check
    cad/.venv/bin/python cad/engine.py --only crank --check --against cylinders,case
    cad/.venv/bin/python cad/engine.py --posed            # moving parts at crank angle 0 (for renders)
    cad/.venv/bin/python cad/engine.py --publish          # everything -> public/models/engine.glb

Node ids: per cylinder "<id>_c<n>", per bank "<id>_L" / "<id>_R", engine
modules use their ids as they are.
"""

import argparse
import importlib
import json
import math
import sys
import time
import traceback
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))

import build123d as bd  # noqa: E402

import layout  # noqa: E402
import spec  # noqa: E402
from export import write_glb  # noqa: E402
from lib import Placed  # noqa: E402

# One-cylinder modules, and which of their nodes repeat for every cylinder.
CYLINDER_SOURCES = {
    "bottom_end": ["connecting-rod", "rod-cap", "rod-bolt_a", "rod-bolt_b", "rod-nut_a", "rod-nut_b",
                   "small-end-bush", "rod-bearing_rod", "rod-bearing_cap"],
    "piston_cylinder": None,   # all of it
    "head": None,
    "valvetrain": [f"{stem}_{s}" for stem in ("valve", "spring-seat", "retainer", "rocker", "rocker-shaft",
                                              "adjuster", "locknut") for s in ("in", "ex")]
                  + [f"keeper_{s}-{k}" for s in ("in", "ex") for k in "ab"],
}
BANK_MODULES = ["cambank"]     # build(bank) -> bank-local items, ids without suffix
ENGINE_MODULES = ["case", "crank", "camdrive", "intake", "exhaust", "cooling", "ignition"]
ALL = ["cylinders", *BANK_MODULES, *ENGINE_MODULES]

_ROD = ("connecting-rod", "rod-cap", "rod-bolt", "rod-nut", "rod-bearing", "small-end-bush")
_PISTON = ("piston", "ring-", "wrist-")


def _z(angle, x=0.0, y=0.0):
    """Rotation by `angle` degrees about an axis parallel to Z through (x, y)."""
    return bd.Location((x, y, 0)) * bd.Location((0, 0, 0), (0, 0, angle)) * bd.Location((-x, -y, 0))


def pose(node, n, phi=0.0):
    """Cylinder-local transform of a moving part at global crank angle phi."""
    p = layout.local_phi(n, phi)
    theta = math.radians(layout.crank_dir(n) * p)
    cx, cy = spec.CRANK_R * math.cos(theta), spec.CRANK_R * math.sin(theta)
    pin_x = cx + math.sqrt(spec.ROD_L ** 2 - cy ** 2)
    if node.startswith(_ROD):
        beta = math.degrees(math.atan2(-cy, pin_x - cx))
        return bd.Location((cx, cy, 0)) * bd.Location((0, 0, 0), (0, 0, beta)) * bd.Location((-spec.CRANK_R, 0, 0))
    if node.startswith(_PISTON):
        return bd.Location((pin_x - spec.PIN_X_TDC, 0, 0))
    side = "in" if "_in" in node else "ex" if "_ex" in node else None
    if side:
        lift = spec.valve_lift(side, p)
        v = spec.SIDES[side]
        if node.startswith(("valve_", "retainer_", "keeper_")):
            return bd.Location(tuple(-lift * d for d in v["dir"]))
        if node.startswith(("rocker_", "adjuster_", "locknut_")):
            sign = 1 if side == "in" else -1
            return _z(math.degrees(sign * lift / spec.rocker_arms(side)[0]), *v["pivot"])
    return bd.Location()


def cylinders(posed):
    source = []
    for module, wanted in CYLINDER_SOURCES.items():
        items = importlib.import_module(f"parts.{module}").build()
        source += [i for i in items if wanted is None or i.node in wanted]
    out = []
    for n in layout.CYLINDERS:
        base = layout.cyl_location(n)
        for item in source:
            loc = base * pose(item.node, n) if posed else base
            if item.location is not None:
                loc = loc * item.location
            # Same Body objects every time, so each mesh is stored once.
            out.append(Placed(f"{item.node}_c{n}", item.bodies, loc))
    return out


def bank_module(name):
    module = importlib.import_module(f"parts.{name}")
    out = []
    for bank in ("L", "R"):
        base = layout.bank_location(bank)
        for item in module.build(bank):
            loc = base if item.location is None else base * item.location
            out.append(Placed(f"{item.node}_{bank}", item.bodies, loc))
    return out


def build_group(name, posed):
    t = time.time()
    if name == "cylinders":
        items = cylinders(posed)
    elif name in BANK_MODULES:
        items = bank_module(name)
    else:
        items = importlib.import_module(f"parts.{name}").build()
    seen = set()
    for item in items:
        for body in item.bodies:
            if id(body.shape) in seen:
                continue
            seen.add(id(body.shape))
            if not body.shape.is_valid:
                print(f"!! {item.node}: invalid solid ({body.material})")
            elif sum(x.volume for x in body.shape.solids()) < 1.0:
                print(f"!! {item.node}: EMPTY solid ({body.material}) - a boolean failed")
    nodes = [i.node for i in items]
    for dupe in sorted({n for n in nodes if nodes.count(n) > 1}):
        print(f"!! duplicated node id: {dupe}")
    print(f"{name}: {len(items)} nodes in {time.time() - t:.1f}s")
    return items


def interference(groups, focus=None, min_volume=8.0):
    """Overlapping pairs of different nodes. With `focus`, only pairs touching it."""
    solids = []
    for name, items in groups.items():
        for item in items:
            for body in item.bodies:
                shape = body.shape if item.location is None else body.shape.moved(item.location)
                solids.append((name, item.node, shape, shape.bounding_box()))
    found = {}
    for i, (ga, na, a, ba) in enumerate(solids):
        for gb, nb, b, bb in solids[i + 1:]:
            if na == nb or (focus and focus not in (ga, gb)):
                continue
            # The one-cylinder sources are checked on their own: skip repeats within a cylinder.
            if ga == gb == "cylinders" and na.rsplit("_", 1)[1] == nb.rsplit("_", 1)[1]:
                continue
            if (ba.max.X <= bb.min.X or bb.max.X <= ba.min.X or ba.max.Y <= bb.min.Y or
                    bb.max.Y <= ba.min.Y or ba.max.Z <= bb.min.Z or bb.max.Z <= ba.min.Z):
                continue
            try:
                common = a.intersect(b)
                if common is None:
                    continue
                shapes = common if isinstance(common, (list, tuple)) else [common]
                volume = sum(s.volume for s in shapes)
            except Exception as exc:  # report, never hide
                print(f"   interference check failed for {na} / {nb}: {exc}")
                continue
            if volume > min_volume:
                found[(na, nb)] = found.get((na, nb), 0) + volume
    print(f"interference: {len(found)} overlapping pairs above {min_volume} mm^3")
    for (na, nb), v in sorted(found.items(), key=lambda kv: -kv[1])[:60]:
        print(f"   {v:10.1f} mm^3  {na} <> {nb}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", choices=ALL)
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--against", default="", help="comma list of other groups to clash-check --only against")
    ap.add_argument("--posed", action="store_true")
    ap.add_argument("--publish", action="store_true")
    args = ap.parse_args()
    spec.export_json()
    layout.export_json()

    names = [args.only] if args.only else ALL
    # Clash checks must be on the posed engine, so that is what they build.
    posed = args.posed or args.check
    groups, failed = {}, []
    for name in names:
        module = HERE / "parts" / f"{name}.py"
        if name != "cylinders" and not module.exists():
            print(f"-- {name}: not written yet")
            continue
        try:
            groups[name] = build_group(name, posed)
        except Exception:
            traceback.print_exc()
            failed.append(name)
    if not groups:
        sys.exit("nothing built")

    out_dir = HERE / "out" / "engine"
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = args.only or "full"
    out = out_dir / f"{stem}.glb"
    items = [i for g in groups.values() for i in g]
    if args.publish:
        if args.only or args.posed or args.check or failed:
            sys.exit("--publish builds the whole engine at rest, with no failures, on its own")
        out = ROOT / "public" / "models" / "engine.glb"
    report = write_glb(items, out)
    (out_dir / f"{stem}.json").write_text(json.dumps(report, indent=1))
    if args.publish:
        (ROOT / "src" / "generated" / "geometry.json").write_text(json.dumps(report, indent=1))
    unique = {}
    for item in items:
        unique[tuple(id(b.shape) for b in item.bodies)] = report[item.node]["triangles"]
    print(f"wrote {out} ({out.stat().st_size / 1e6:.2f} MB, {len(items)} nodes, "
          f"{sum(r['triangles'] for r in report.values()):,} triangles drawn, "
          f"{sum(unique.values()):,} stored)")

    if args.check:
        for other in [x for x in args.against.split(",") if x and x not in groups]:
            groups[other] = build_group(other, True)
        interference(groups, focus=args.only)
    if failed:
        sys.exit(f"FAILED: {failed}")


if __name__ == "__main__":
    main()
