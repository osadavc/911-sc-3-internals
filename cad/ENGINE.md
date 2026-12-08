# The complete engine: contract for part authors

1983 911 SC 3.0 flat-six (US, K-Jetronic). The cylinder, piston, head and valve gear are modelled
once and reused six times. One module per author.

## You deliver exactly two files

1. `cad/parts/<module>.py` with `build() -> list[Placed]` in the ENGINE frame, final node ids.
   (`cambank` only: `build(bank)` in bank-local coordinates, ids without the `_L`/`_R` suffix; return
   the same shape objects for both banks wherever they are identical, so the mesh is stored once.)
2. `src/data/engine/<module>.ts` with `export const data: ModuleData` (see `types.ts`; `cylinders.ts`
   is a worked example): parts with short, plain, accurate descriptions; one instance per node
   (all offsets in the ENGINE frame); teardown steps.

Do not edit `spec.py`, `layout.py`, `lib.py`, `export.py`, `engine.py`, `types.ts`, `cylinders.ts` or
another author's files. If one of them is wrong, say so in your report.

## Frames

Engine frame, mm: **+X car's right, +Y up, +Z towards the pulley end** (rear of car). Origin on the
crank axis, midway along the cylinders. `cad/layout.py` holds every shared position; import it.
Left bank = cylinders 1-3 (-X), right = 4-6 (+X). `layout.to_engine(n, point)` converts a point from
cylinder n's own frame (`spec.py`: +X outward), `layout.cyl_location(n)` places geometry.
Existing cylinders: `cad/out/engine/cylinders.glb` (rebuild with `engine.py --only cylinders`).

## Space each module owns

Stay inside your space; where you must meet a neighbour, meet it exactly at the interface given.

**Cylinders (built).** Barrels |x| 112..198, fins |y| <= 68. Heads |x| 198..262, fins |y| <= 82. Each
within its cylinder z +/- 58. Port flanges: `layout.port(n, "in"|"ex")` (flat faces at y = +/-84,
two M8 studs 18 mm proud, flange outline as `flange_outline` in `cad/parts/head.py`). Spark plugs are
being re-aimed to exit upward between heads: `spec.PLUG_TIP`, `PLUG_DIR`, `PLUG_BOOT_END` (cylinder
frame). Pistons travel into the case to |x| = 64 (keep r >= 49 clear about each cylinder axis from
|x| = 60). Rods sweep to 83 mm radius about the crank axis within +/-14 of their cylinder z.

**case** (crankcase and oil): |x| <= 112, y -165..110 (y <= 55 where z >= 188), z -205..260. Two
halves split on x = 0: `case_L` (the base, `fixed`) and `case_R` (lifts off). Barrel deck faces at
|x| = 112 with 51.5 mm bores; head studs screw in from |x| = 80. Main saddles at `MAIN_Z` (shell
outer r 32.8), intermediate-shaft bearings on `IS_AXIS`, bore for the distributor drive along
`DIST_ORIGIN`/`DIST_DIR`. Also: through-studs and nuts, oil strainer + plate + drain plug underneath,
four oil return tubes (`RETURN_TUBE_*`, with O-rings), breather cover on top (|x| <= 60, y 95..150,
z -40..60), oil thermostat, pressure sender, engine oil cooler (x 50..165, y 95..230, z -215..-152).

**crank** (crankshaft and flywheel end): within r 60 of the crank axis between z -190 and 188.
Mains r `spec.MAIN_JOURNAL_R` at `MAIN_Z`; crankpins r `spec.CRANKPIN_R`, half width `PIN_HALF_Z`,
at `CYLINDERS[n].z` pointing `THROW_DEG[n]`. 14 main shells (thrust pair at main 1), nose bearing,
both oil seals, timing gear (`CRANK_GEAR_Z`, pitch r = `GEAR_MODULE`*28/2), distributor drive gear
(`DIST_GEAR_Z`), flywheel with ring gear and 9 bolts, clutch disc, pressure plate, crank pulley
(`PULLEY_Z`, groove at `BELT_Z`) and its bolt. Rods and rod bearings are NOT yours (cylinders).

**camdrive**: intermediate shaft on `IS_AXIS` with its 48T gear (meshing at `CRANK_GEAR_Z`) and two
24T double-row sprockets at `CHAIN_Z`, its bearing shells, the oil pump at `OIL_PUMP_Z` with drive;
per bank: chain, 28T cam sprocket with flange and nut, idler sprocket on its arm, tensioner, chain
ramps, chain housing, chain cover, gaskets, nuts. Chain housing: |x| <= 345, y -145..58, z
`CHAIN_Z` +/- 21; cover to `CHAIN_Z` + 30. Each housing bolts to the pulley-end face of its cam
housing (engine z 149.6 left, 204.4 right).

**cambank** (per bank, bank-local): cam housing x 262..338, |y| <= 80, z `CAM_HOUSING_Z`, identical
flange on both end faces (the chain housing meets +z on the right bank, -z on the left, bank-local);
upper and lower valve covers to |y| 101 with gaskets and nuts; housing-to-head nuts at
`spec.CAM_NUT_POS` per cylinder (cylinder z positions: `BANK_CYL_Z`); oil return bosses at x 246..264,
y -106..-83, z 86.4 and -31.6; end plug on the non-chain end; and the camshaft: six lobes made as the
exact mate of the rocker shoe (as in `cad/parts/valvetrain.py`), where the cam turns
`-layout.crank_dir(n) * phi / 2` in bank-local and the lift is `spec.valve_lift(side,
layout.local_phi(n, phi))`. Cam nose: r 16, from the housing to 12 mm past the chain plane
(`CHAIN_Z[bank]`; bank-local z = +225.4 right, -170.6 left). The sprocket and its nut are camdrive's.
Rockers, shafts, valves are NOT yours (cylinders).

**intake**: from the intake port flanges up to an air box occupying |x| <= 200, y 200..345 (y >= 265
where z > 100, above the alternator), z -140..175. Runners (with rubber couplers and gaskets), nuts
on the head studs, injectors and steel lines, air-flow sensor with fuel distributor on top right of
centre, filter element and lid on the left, rubber boot, throttle body on the flywheel side, warm-up
regulator, cold-start valve, auxiliary air and decel valves, main hoses. The upper air shroud
(cooling) lies at y 86..195; runners pass through it.

**exhaust**: from the exhaust port flanges (y = -84) down to a heat exchanger under each bank (axis
x = +/-245, y = -170, r <= 50, z -200..148) with three header pipes each; heater-air inlet stub on
each at (+/-285, -150, 120), r 30, pointing up and out; crossover pipe round the flywheel end (z
-258..-200, y -200..-140); catalytic converter on the left (x = -262, y = -168, r <= 55, z 155..298)
with oxygen sensor; transverse muffler (y = -115, z = 375, r <= 78, |x| <= 300) with straps and one
tailpipe on the left to z 485; gaskets, flanges, nuts.

**cooling** (second wave): 245 mm 11-blade fan on `FAN_AXIS` in its housing (r <= 140, z
`FAN_HOUSING_Z`) with the alternator inside (r <= 65, z 105..262), fan pulley, V-belt in the
`BELT_Z` plane, housing strap, upper air shroud (|x| <= 200, y 86..195, z -200..188, openings for
runners, plug leads, breather, oil cooler), engine tin, cylinder deflectors below the barrels,
heater ducts to the exchanger stubs. Keep clear of cam covers (|x| 262..345, |y| <= 101).

**ignition** (second wave): distributor on `DIST_ORIGIN` + s * `DIST_DIR`, s in `DIST_BODY_S` (body
r <= 32, cap r <= 44), its pinion at s = 0, vacuum unit, clamp, rotor, cap; coil on the fan housing
near (-165, 235, 200), r 30; six plug leads with connectors from the cap to each `PLUG_BOOT_END`,
and the coil lead.

## Ids other modules rely on (use these exactly)

- exhaust: `muffler`, `catalytic-converter`, `crossover-pipe`, `heat-exchanger_L`, `heat-exchanger_R`
- ignition: `plug-lead_c1`..`plug-lead_c6`, `distributor`, `distributor-cap`, `ignition-coil`
- intake: `runner_c1`..`runner_c6`, `air-filter-lid`, `air-filter`, `airbox`
- cooling: `fan-belt`, `fan`, `fan-housing`, `alternator`, `air-shroud`
- crank: `crankshaft`, `flywheel`, `clutch-disc`, `pressure-plate`, `crank-pulley`
- camdrive: `intermediate-shaft`, `oil-pump`, `chain_L/R`, `cam-sprocket_L/R`, `chain-housing_L/R`, `chain-cover_L/R`
- case: `case_L`, `case_R`, `oil-cooler`, `strainer-plate`, `return-tube_L1/L2/R1/R2`
- cambank: `cam-housing`, `camshaft`, `valve-cover_up`, `valve-cover_lo` (become `..._L` / `..._R`)
- cylinders: `<id>_c<n>`, e.g. `cylinder-head_c3` (full list in `cylinders.ts`)

`cylinders.ts` already declares: heads wait for `runner_cN`, `heat-exchanger_L/R`, `air-shroud`; spark
plugs for `plug-lead_cN`; head nuts for `cam-housing_L/R`; rocker shafts for the valve cover; rod nuts
for `case_R`; rods and rod caps are `carriedBy: 'crankshaft'`.

## Moving parts

`motion: 'spin'` on the part plus `spin: {center, axis, ratio}` on each instance (angle = ratio x
crank angle, right-handed about axis). Crank, flywheel, pulley: centre origin, axis +Z, ratio -1.
Camshafts and cam sprockets: centre (+/-292, 0, 0), +Z, 0.5. Intermediate shaft: (0, -100, 0), +Z,
28/48. Fan, fan pulley, alternator rotor: (0, 195, 0), +Z, `FAN_RATIO`. Distributor rotor:
`DIST_ORIGIN`, `DIST_DIR`, 0.5. Gears must be phased to mesh at crank angle 0. Author everything at
crank angle 0 (cylinder parts are posed by the app; `engine.py --check` poses them for you).

## Teardown order (`Step.order`)

| order | stage | owner |
|---|---|---|
| 100-199 | exhaust | exhaust |
| 200-299 | ignition (202 = spark plugs, already in cylinders) | ignition |
| 300-399 | intake | intake |
| 400-499 | cooling and tin | cooling |
| 500-599 | clutch, flywheel, crank pulley | crank |
| 600-609 | valve covers | cambank |
| 610-619 | chain covers, tensioners, chains, sprockets | camdrive |
| 620-629 | rockers | cylinders |
| 630-631 / 632-633 | camshafts / chain housings | cambank / camdrive |
| 640-649 | cam housings | cambank |
| 650-749 | head nuts, return tubes (655, case), heads, valves, barrels, pistons, studs | cylinders, case |
| 800-809 / 810 | case externals / split the case | case |
| 820-829 | intermediate shaft, oil pump | camdrive |
| 830-839 | crankshaft | crank |
| 840-849 | rod caps and rods | cylinders |
| 850-899 | main bearings, crank gears, seals | crank, case |

Group repeated hardware into one step ("the six runner nuts"), roughly 3-8 steps per module. Every
non-`fixed` instance must be removed by some step. `blockedBy` lists what physically stops removal.

## Exploded view

`offset` is both the removal destination and the exploded position, so the full explode must read
clearly. Zones: cylinder parts spread along +/-X (rod 130, piston 190, barrel 360, head 470); cam
housings +/-640 outward, covers a further +/-250 in Y; case halves +/-60; crankshaft stays; intermediate
shaft down 170; flywheel group towards -Z (160..320); pulley +Z 200; chain covers / chains / housings
+Z 260 / 180 / 90; exhaust down about 300 (muffler also back 120); intake up about 330; fan assembly
+Z 260 and up 120; air shroud up 230; distributor +Z 170 and outward. Use `via` so a part slides out
the way it really would before swinging away, not through its neighbours.

## Quality and budgets

These must look like the real castings, tubes and
fasteners (draft, bosses, ribs, flanges, hose clamps), not boxes and cylinders. Materials only from
`lib.MATERIALS`. Stored-triangle budgets: case 220k, crank 130k, camdrive 200k, cambank 150k, intake
220k, exhaust 140k, cooling 220k, ignition 70k. Use `lib.premesh` on threads, nuts, springs, fins.
Share one shape object between identical items (`placed(node, bodies, location)`).

OpenCascade: make spheres with `lib.sphere`; watch for "EMPTY solid" warnings (a silent boolean
failure); filleting busy interiors can crash it, so fillet early; check swept tubes are valid.

## Commands (from the project root)

```
cad/.venv/bin/python cad/engine.py --only <module> [--check --against cylinders,case]
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P tools/render.py -- \
    --glb cad/out/engine/<module>.glb,cad/out/engine/cylinders.glb --out <scratch>/name \
    --views iso,back,under,front,side,top [--section z:0] [--hide nodeA]
bun tools/check-engine.ts <module>
bunx tsc --noEmit
```
Render and look at your work often; judge it as a picture, not only as passing checks.
