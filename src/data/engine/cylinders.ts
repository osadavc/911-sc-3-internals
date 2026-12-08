// Everything that exists once per cylinder, for all six.
import layout from '../../generated/layout.json';
import spec from '../../generated/spec.json';
import type { Instance, ModuleData, Part, Side, Step, Vec3 } from './types';

const part = (
  id: string, name: string, group: Part['group'], motion: Part['motion'], material: string,
  summary: string, detail: string, facts?: [string, string][],
): Part => ({ id, name, group, motion, material, summary, detail, facts });

const parts: Part[] = [
  part('connecting-rod', 'Connecting rod', 'rotating', 'rod', 'Forged steel', 'Links the piston to the crankshaft.',
    'An I-section rod: stiff against the loads along it without carrying needless weight. The big end is split so it can go around the crankpin.', [['Centre distance', '≈127.8 mm']]),
  part('rod-cap', 'Rod cap', 'rotating', 'rod', 'Forged steel', 'The removable half of the big end.',
    'Rod and cap are machined as a pair, so they must stay together and go back the same way round.'),
  part('rod-bolt', 'Rod bolt', 'rotating', 'rod', 'High-tensile steel', 'Clamps the cap to the rod.',
    'It takes the load that stops the piston at the top of every exhaust stroke. Rebuilders normally replace these.'),
  part('rod-nut', 'Rod nut', 'rotating', 'rod', 'Steel', 'Tightened onto the rod bolt.', 'Torqued carefully, because the bearing clearance depends on it.'),
  part('rod-bearing', 'Rod bearing shell', 'rotating', 'rod', 'Plain bearing alloy', 'The bearing between rod and crankpin.', 'Two half shells, held round by the rod and its cap.'),
  part('small-end-bush', 'Small-end bush', 'rotating', 'rod', 'Bronze', 'Bearing for the wrist pin.', 'A sleeve pressed into the top of the rod.'),
  part('piston', 'Piston', 'piston', 'piston', 'Aluminium alloy', 'Takes the pressure of combustion.',
    'The domed crown fills part of the hemispherical chamber; pockets in it give the valves room.', [['Bore', '95 mm'], ['Compression ratio (US 1983)', '9.3 : 1']]),
  part('ring-top', 'Top compression ring', 'piston', 'piston', 'Coated iron or steel', 'The first seal against combustion pressure.', 'It also passes much of the piston crown heat into the barrel.'),
  part('ring-second', 'Second compression ring', 'piston', 'piston', 'Iron', 'Backs up the top ring.', 'It catches what gets past the first ring and helps scrape oil downwards.'),
  part('ring-oil', 'Oil control ring', 'piston', 'piston', 'Steel', 'Wipes surplus oil off the bore.', 'Oil it scrapes off drains back through holes behind the groove.'),
  part('wrist-pin', 'Wrist pin', 'piston', 'piston', 'Hardened steel', 'The hinge between piston and rod.', 'Hollow to save weight, and fully floating: it is free to turn in both the rod and the piston.'),
  part('wrist-clip', 'Pin circlip', 'piston', 'piston', 'Spring steel', 'Stops the wrist pin sliding out.', 'If one lets go, the pin scores the cylinder wall.'),
  part('base-gasket', 'Cylinder base gasket', 'cylinder', 'static', 'Gasket', 'Seals the barrel to the case.', 'A thin ring under the barrel flange.'),
  part('cylinder-barrel', 'Cylinder barrel', 'cylinder', 'static', 'Aluminium', 'A separate, air-cooled barrel for each cylinder.',
    'The fins hand heat to air pushed through by the engine fan. The bore has a hard surface: Nikasil or Alusil, depending on the supplier.', [['Bore', '95 mm'], ['Swept volume', '499 cc'], ['Whole engine', '2,994 cc']]),
  part('head-gasket', 'Head sealing ring', 'cylinder', 'static', 'Metal ring', 'Seals the combustion pressure in.', 'It sits in a groove in the top of the barrel; there is no full-face head gasket.'),
  part('head-stud', 'Head stud', 'cylinder', 'static', 'Steel', 'Four long studs clamp head and barrel to the case.', 'The Dilavar studs fitted to SC engines are known for breaking with age: a classic rebuild item.'),
  part('head-washer', 'Head stud washer', 'cylinder', 'static', 'Steel', 'Spreads the clamping load.', 'Sits between the nut and the aluminium head.'),
  part('head-nut', 'Head stud nut', 'cylinder', 'static', 'Steel', 'Tightens the head down.', 'A long barrel nut, reached from inside the cam housing.'),
  part('cylinder-head', 'Cylinder head', 'head', 'static', 'Cast aluminium', 'One head per cylinder, finned like the barrel.', 'It holds the hemispherical chamber, with the intake port above and the exhaust port below.'),
  part('valve-guide', 'Valve guide', 'head', 'static', 'Bronze', 'Keeps the valve stem running true.', 'Pressed into the head. Worn guides are a common cause of oil smoke.'),
  part('valve-seat', 'Valve seat', 'head', 'static', 'Hard alloy', 'The ring the valve closes against.', 'Pressed into the soft aluminium head so the seal lasts.'),
  part('spark-plug', 'Spark plug', 'head', 'static', 'Steel and ceramic', 'Lights the mixture just before top dead centre.', 'The 3.0 SC uses one plug per cylinder.', [['Firing order', '1-6-2-4-3-5']]),
  part('port-stud', 'Manifold stud', 'head', 'static', 'Steel', 'Holds the intake runner or exhaust to the head.', 'Two per port.'),
  part('valve', 'Valve', 'valve-gear', 'valve', 'Alloy steel', 'Opens and closes the port.', 'The intake valve is the larger one. The exhaust valve runs far hotter.'),
  part('spring-seat', 'Spring seat', 'valve-gear', 'static', 'Steel', 'The washer under the valve springs.', 'Protects the head and sets the installed spring height.'),
  part('spring-outer', 'Outer valve spring', 'valve-gear', 'spring', 'Spring steel', 'Snaps the valve shut again.', 'Each valve has two nested springs, which resist valve bounce at high revs.'),
  part('spring-inner', 'Inner valve spring', 'valve-gear', 'spring', 'Spring steel', 'The second, nested spring.', 'A different natural frequency from the outer spring helps damp surge.'),
  part('retainer', 'Spring retainer', 'valve-gear', 'valve', 'Steel', 'Ties the springs to the valve stem.', 'The cap on top of the springs.'),
  part('keeper', 'Valve keeper', 'valve-gear', 'valve', 'Hardened steel', 'A half-cone that locks the retainer on.', 'Two tiny wedges per valve. If they let go, the valve drops into the cylinder.'),
  part('rocker', 'Rocker arm', 'valve-gear', 'rocker', 'Steel', 'Passes the cam lobe on to the valve.', 'It pivots on its own shaft and multiplies the cam lift at the valve.', [['Ratio in this model', '≈1.4 : 1']]),
  part('adjuster', 'Valve adjuster', 'valve-gear', 'rocker', 'Hardened steel', 'Sets the valve clearance.', 'Adjusting these is a routine service job on an air-cooled 911.', [['Clearance, cold', '0.10 mm']]),
  part('locknut', 'Adjuster locknut', 'valve-gear', 'rocker', 'Steel', 'Locks the adjuster once set.', 'Loosen, set the gap with a feeler gauge, tighten.'),
  part('rocker-shaft', 'Rocker shaft', 'valve-gear', 'static', 'Steel', 'The rocker pivots on this.', 'Each of the twelve rockers has its own short shaft in the cam housing.'),
];

const NAME = new Map(parts.map((p) => [p.id, p.name]));
const instances: Instance[] = [];
const SIDES: Side[] = ['in', 'ex'];
const sideName = { in: 'intake', ex: 'exhaust' } as const;
const CYLS = [1, 2, 3, 4, 5, 6] as const;
const bankOf = (n: number) => layout.CYLINDERS[String(n) as keyof typeof layout.CYLINDERS].bank as 'L' | 'R';

interface Extra { via?: Vec3; side?: Side; carriedBy?: string; fixed?: boolean; procedural?: boolean }

/** Rocker shaft by cylinder: distance to draw it clear, stacking rank, cylinders whose shafts go first. */
const SHAFT: Record<number, [number, number, number[]]> = {
  1: [357, 2, [2, 3]], 2: [239, 1, [3]], 3: [121, 0, []],
  4: [357, 2, [5, 6]], 5: [239, 1, [6]], 6: [121, 0, []],
};

/** Offsets and blockers below are written in the CYLINDER frame (+X outward). */
function cylinder(n: number) {
  const bank = bankOf(n);
  const turn = (v: Vec3): Vec3 => (bank === 'L' ? [-v[0], v[1], -v[2]] : v);
  const my = (id: string) => `${id}_c${n}`;
  const inst = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Extra = {}) => {
    const which = extra.side ? `${sideName[extra.side]}, ` : '';
    instances.push({
      id: my(id), partId, cyl: n, offset: turn(offset), blockedBy,
      label: `${NAME.get(partId)} (${which}cylinder ${n})`,
      ...extra,
      via: extra.via && turn(extra.via),
      carriedBy: extra.carriedBy,
    });
  };

  // rod: stays on the crankpin until the case is split, and lifts out with the crank
  inst('connecting-rod', 'connecting-rod', [130, 0, 0], [my('rod-cap'), my('piston')], { carriedBy: 'crankshaft' });
  inst('rod-cap', 'rod-cap', [-45, -150, 0], [my('rod-bolt_a'), my('rod-bolt_b')], { via: [-45, 0, 0], carriedBy: 'crankshaft' });
  for (const k of ['a', 'b']) {
    inst(`rod-nut_${k}`, 'rod-nut', [22, 0, 75], ['case_R', my('piston')], { via: [22, 0, 0], carriedBy: 'crankshaft' });
    inst(`rod-bolt_${k}`, 'rod-bolt', [-75, k === 'a' ? -190 : -225, 0], [my(`rod-nut_${k}`)], { via: [-75, 0, 0], carriedBy: 'crankshaft' });
  }
  inst('small-end-bush', 'small-end-bush', [0, 0, 55], [], { carriedBy: my('connecting-rod'), fixed: true });
  inst('rod-bearing_rod', 'rod-bearing', [-22, 0, 0], [my('connecting-rod')], { carriedBy: my('connecting-rod') });
  inst('rod-bearing_cap', 'rod-bearing', [22, 0, 0], [my('rod-cap')], { carriedBy: my('rod-cap') });

  // piston
  const piston = my('piston');
  inst('piston', 'piston', [190, 0, 0], [my('wrist-pin')]);
  inst('ring-top', 'ring-top', [55, 0, 0], [piston], { carriedBy: piston });
  inst('ring-second', 'ring-second', [40, 0, 0], [my('ring-top')], { carriedBy: piston });
  inst('ring-oil', 'ring-oil', [25, 0, 0], [my('ring-second')], { carriedBy: piston });
  inst('wrist-clip_1', 'wrist-clip', [0, 125, 20], [my('cylinder-barrel')], { via: [0, 0, 30], carriedBy: piston });
  inst('wrist-clip_2', 'wrist-clip', [0, 125, -20], [my('cylinder-barrel')], { via: [0, 0, -30], carriedBy: piston });
  inst('wrist-pin', 'wrist-pin', [0, 95, 0], [my('wrist-clip_1')], { via: [0, 0, 56], carriedBy: piston });

  // barrel, studs
  inst('base-gasket', 'base-gasket', [330, 0, 0], [my('cylinder-barrel')]);
  inst('cylinder-barrel', 'cylinder-barrel', [360, 0, 0], [my('cylinder-head'), my('head-gasket')]);
  inst('head-gasket', 'head-gasket', [385, 0, 0], [my('cylinder-head')]);
  const STUDS = [[1, 1], [1, -1], [-1, 1], [-1, -1]] as const;
  STUDS.forEach(([sy, sz], i) => {
    const k = i + 1;
    inst(`head-stud_${k}`, 'head-stud', [40, sy * 75, 0], [my('cylinder-barrel')]);
    inst(`head-nut_${k}`, 'head-nut', [600, sy * 20, sz * 10], [`cam-housing_${bank}`]);
    inst(`head-washer_${k}`, 'head-washer', [575, sy * 20, sz * 10], [my(`head-nut_${k}`)]);
  });

  // head
  const head = my('cylinder-head');
  inst('cylinder-head', 'cylinder-head', [470, 0, 0], [
    ...STUDS.flatMap((_, i) => [my(`head-nut_${i + 1}`), my(`head-washer_${i + 1}`)]),
    `runner_c${n}`, `heat-exchanger_${bank}`, 'air-shroud',
  ]);
  const [px, py, pz] = spec.PLUG_DIR;
  inst('spark-plug', 'spark-plug', [px * 95, py * 95, pz * 95], [`plug-lead_c${n}`], { carriedBy: head });
  for (const s of SIDES) {
    const up = s === 'in' ? 1 : -1;
    const [dx, dy] = spec.SIDES[s].dir;
    const along = (mm: number): Vec3 => [dx * mm, dy * mm, 0];
    const onHead = { side: s, carriedBy: head };
    inst(`valve-guide_${s}`, 'valve-guide', along(14), [], { ...onHead, fixed: true });
    inst(`valve-seat_${s}`, 'valve-seat', along(-42), [], { ...onHead, fixed: true });
    for (const k of ['a', 'b']) inst(`port-stud_${s}-${k}`, 'port-stud', [0, up * 45, 0], [], { ...onHead, fixed: true });
    inst(`spring-seat_${s}`, 'spring-seat', along(28), [my(`spring-outer_${s}`), my(`spring-inner_${s}`)], onHead);
    inst(`spring-inner_${s}`, 'spring-inner', along(48), [my(`retainer_${s}`)], { ...onHead, procedural: true });
    inst(`spring-outer_${s}`, 'spring-outer', along(66), [my(`retainer_${s}`)], { ...onHead, procedural: true });
    inst(`retainer_${s}`, 'retainer', along(88), [my(`keeper_${s}-a`), my(`keeper_${s}-b`)], onHead);
    for (const k of ['a', 'b']) {
      inst(`keeper_${s}-${k}`, 'keeper', [along(108)[0], along(108)[1], k === 'a' ? 16 : -16], [head, my(`rocker_${s}`)], onHead);
    }
    inst(`valve_${s}`, 'valve', along(-110), [my(`retainer_${s}`)], onHead);

    const cover = `valve-cover_${s === 'in' ? 'up' : 'lo'}_${bank}`;
    const housing = `cam-housing_${bank}`;
    // The shafts on one side of a bank are in line, so each draws out towards the flywheel end
    // (engine -Z) after the ones between it and that end.
    const [draw, rank, inTheWay] = SHAFT[n];
    const towardsFlywheel = bank === 'L' ? draw : -draw; // cylinder frame; turned back to engine -Z
    inst(`rocker-shaft_${s}`, 'rocker-shaft', [0, up * (140 + rank * 28), towardsFlywheel],
      [cover, ...inTheWay.map((m) => `rocker-shaft_${s}_c${m}`)], { side: s, via: [0, 0, towardsFlywheel], carriedBy: housing });
    inst(`rocker_${s}`, 'rocker', [10, up * 90, 0], [my(`rocker-shaft_${s}`)], { side: s, via: [10, 0, 0], carriedBy: housing });
    inst(`adjuster_${s}`, 'adjuster', along(34), [my(`rocker_${s}`)], { side: s, carriedBy: my(`rocker_${s}`) });
    inst(`locknut_${s}`, 'locknut', along(52), [my(`rocker_${s}`)], { side: s, carriedBy: my(`rocker_${s}`) });
  }
}
CYLS.forEach(cylinder);

const steps: Step[] = [];
const BANKS = [['L', 'left', [1, 2, 3]], ['R', 'right', [4, 5, 6]]] as const;
const each = (cyls: readonly number[], stems: string[]) => stems.flatMap((s) => cyls.map((n) => `${s}_c${n}`));
const sides = (stem: string, suffix = '') => SIDES.map((s) => `${stem}_${s}${suffix}`);
const four = (stem: string) => [1, 2, 3, 4].map((k) => `${stem}_${k}`);
const step = (id: string, order: number, title: string, text: string, ids: string[]) => steps.push({ id, order, title, text, instances: ids });

step('plugs', 202, 'Spark plugs', 'With the leads off, unscrew all six before anything gets knocked into them.', each(CYLS, ['spark-plug']));
BANKS.forEach(([b, side, cyls], i) => {
  step(`rockers-${b}`, 620 + i, `Rockers, ${side} bank`, 'Slide out each rocker shaft and lift away its rocker.',
    each(cyls, [...sides('rocker-shaft'), ...sides('rocker'), ...sides('adjuster'), ...sides('locknut')]));
  step(`head-nuts-${b}`, 650 + i, `Head nuts, ${side} bank`, 'Twelve long nuts, reached from inside the cam housing line.', each(cyls, [...four('head-nut'), ...four('head-washer')]));
  step(`heads-${b}`, 660 + i, `Cylinder heads, ${side} bank`, 'Each head pulls straight off its four studs, valves and all.', each(cyls, ['cylinder-head']));
  step(`barrels-${b}`, 700 + i, `Barrels, ${side} bank`, 'Lift out each sealing ring, then slide the barrels off the pistons.', each(cyls, ['head-gasket', 'cylinder-barrel', 'base-gasket']));
  step(`studs-${b}`, 740 + i, `Head studs, ${side} bank`, 'Unscrew the studs from the case.', each(cyls, four('head-stud')));
});
step('keepers', 670, 'Keepers and retainers', 'Compress the springs, pick out the tiny keepers, and the retainers come free.', each(CYLS, [...sides('keeper', '-a'), ...sides('keeper', '-b'), ...sides('retainer')]));
step('springs', 672, 'Valve springs', 'Two nested springs per valve, then the seat washer beneath.', each(CYLS, [...sides('spring-outer'), ...sides('spring-inner'), ...sides('spring-seat')]));
step('valves', 674, 'Valves', 'Each valve now slides out into its combustion chamber.', each(CYLS, sides('valve')));
step('wrist-pins', 710, 'Wrist pins', 'Pop the circlips and push each pin out sideways.', each(CYLS, ['wrist-clip_1', 'wrist-clip_2', 'wrist-pin']));
step('pistons', 720, 'Pistons', 'All six pistons are free of their rods.', each(CYLS, ['piston']));
step('rings', 730, 'Piston rings', 'Spread each ring just enough to walk it off the crown.', each(CYLS, ['ring-top', 'ring-second', 'ring-oil']));
step('rod-caps', 840, 'Rod caps', 'Two nuts and two bolts each, then tap the caps off. Keep every cap with its rod.', each(CYLS, ['rod-nut_a', 'rod-nut_b', 'rod-bolt_a', 'rod-bolt_b', 'rod-cap', 'rod-bearing_cap']));
step('rods', 842, 'Connecting rods', 'The rods come off the crankpins with their bearing shells.', each(CYLS, ['connecting-rod', 'rod-bearing_rod']));

export const data: ModuleData = { parts, instances, steps };
