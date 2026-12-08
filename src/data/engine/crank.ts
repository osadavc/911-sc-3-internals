// The crankshaft and everything on its two ends: bearings, seals, gears,
// flywheel, clutch and pulley. Geometry: cad/parts/crank.py.
import layout from '../../generated/layout.json';
import type { Instance, ModuleData, Part, Spin, Step, Vec3 } from './types';

const part = (
  id: string, name: string, group: Part['group'], motion: Part['motion'], material: string,
  summary: string, detail: string, facts?: [string, string][],
): Part => ({ id, name, group, motion, material, summary, detail, facts });

const parts: Part[] = [
  part('crankshaft', 'Crankshaft', 'rotating', 'spin', 'Forged steel', 'Turns the push of six pistons into rotation.',
    'Every rod has its own crankpin. Opposite cylinders use pins half a turn apart, so their pistons move outwards together and balance each other. Oil fed to the main journals passes through drillings to the crankpins.',
    [['Stroke', '70.4 mm'], ['Main bearings', '7, plus 1 at the nose'], ['Firing order', '1-6-2-4-3-5']]),
  part('main-bearing', 'Main bearing shell', 'rotating', 'static', 'Bearing alloy on steel', 'Half of the plain bearing round a main journal.',
    'The journal does not touch it while the engine runs: it rides on a film of oil fed through the hole and groove. A tab on one edge stops the shell turning in its saddle.'),
  part('thrust-bearing', 'Thrust bearing shell', 'rotating', 'static', 'Bearing alloy on steel', 'Main bearing 1, with flanges that locate the crank.',
    'It sits at the flywheel end. Besides carrying the journal, its side flanges stop the crankshaft sliding fore and aft, for instance when the clutch is operated.'),
  part('nose-bearing', 'Nose bearing', 'rotating', 'static', 'Aluminium and bearing alloy', 'The eighth bearing, at the pulley end.',
    'A one-piece sleeve that slides over the nose of the crankshaft instead of being split like the other mains. It supports the end that carries the gears and the pulley.'),
  part('nose-bearing-oring', 'Nose bearing O-ring', 'rotating', 'static', 'Rubber', 'Seals the nose bearing to the crankcase.',
    'It sits in a groove round the outside of the bearing. A cheap part that is renewed whenever the case is apart.'),
  part('nose-bearing-dowel', 'Nose bearing dowel', 'rotating', 'static', 'Steel', 'Locates the nose bearing.',
    'A small pin that keeps the sleeve from turning in the case.'),
  part('flywheel-seal', 'Flywheel-end oil seal', 'rotating', 'static', 'Rubber', 'Keeps engine oil away from the clutch.',
    'A spring-loaded lip runs on the crankshaft flange. A leak here puts oil on the clutch, so it is renewed whenever the flywheel is off for major work.',
    [['Size', '90 × 110 × 12 mm']]),
  part('pulley-seal', 'Pulley-end oil seal', 'rotating', 'static', 'Rubber', 'Seals the nose of the crank where it leaves the case.',
    'A small lip seal behind the pulley. The garter spring behind the lip keeps it pressed on the shaft.'),
  part('timing-gear', 'Crankshaft timing gear', 'cam-drive', 'spin', 'Steel', 'Drives the intermediate shaft, and through it the cams.',
    'It is keyed to the crank nose and meshes with a larger gear on the shaft underneath. The slanted teeth engage gradually, which keeps the drive quiet.',
    [['Teeth', '28, driving 48']]),
  part('gear-spacer', 'Gear spacer', 'rotating', 'spin', 'Steel', 'Sets the gap between the two gears.',
    'A plain ring between the timing gear and the distributor drive gear.'),
  part('distributor-drive-gear', 'Distributor drive gear', 'rotating', 'spin', 'Bronze', 'Turns the distributor.',
    'Its steeply angled teeth drive a shaft set at right angles to the crankshaft. The distributor turns once for every two turns of the engine.'),
  part('gear-circlip', 'Gear circlip', 'rotating', 'spin', 'Spring steel', 'Holds the gears on the crank nose.',
    'It snaps into a groove just beyond the distributor drive gear.'),
  part('woodruff-key', 'Woodruff key', 'rotating', 'spin', 'Steel', 'A half-moon key that locks the gears to the shaft.',
    'It sits in a curved slot in the crank nose, so the gears can only go on in one position.'),
  part('flywheel', 'Flywheel', 'flywheel', 'spin', 'Steel', 'Smooths the firing pulses and carries the clutch.',
    'Its momentum carries the crank between power strokes. The starter motor turns the toothed ring round the rim, and the flat face is one side of the clutch.',
    [['Fixing', '9 bolts']]),
  part('flywheel-bolt', 'Flywheel bolt', 'flywheel', 'spin', 'High-tensile steel', 'Nine of these clamp the flywheel to the crank.',
    'The whole output of the engine passes through this joint. Rebuilders fit new bolts and tighten them to a set torque.'),
  part('pilot-bearing', 'Pilot bearing', 'flywheel', 'spin', 'Needle bearing', 'Supports the tip of the gearbox input shaft.',
    'A small bearing in the centre of the flywheel. The shaft only turns inside it while the clutch is disengaged.'),
  part('clutch-disc', 'Clutch disc', 'flywheel', 'spin', 'Friction lining, steel and rubber', 'The friction plate between engine and gearbox.',
    'It slides on the splined gearbox input shaft and is squeezed between flywheel and pressure plate. The SC’s rubber-damped centre is known for breaking up with age, and many have been replaced with spring-centred discs.',
    [['Diameter', '225 mm']]),
  part('pressure-plate', 'Pressure plate', 'flywheel', 'spin', 'Steel and cast iron', 'Clamps the clutch disc to the flywheel.',
    'A slotted, dished diaphragm spring supplies the clamping force. Working the centre of the spring lifts the plate and frees the disc.'),
  part('pressure-plate-bolt', 'Clutch cover screw', 'flywheel', 'spin', 'Steel', 'Holds the pressure plate to the flywheel.',
    'The screws are slackened evenly, a little at a time, so that the spring does not distort the cover.'),
  part('crank-pulley', 'Crankshaft pulley', 'rotating', 'spin', 'Light alloy', 'Drives the fan belt and carries the timing marks.',
    'One V-belt from here turns the cooling fan and the alternator. Three notches, a third of a turn apart, mark top dead centre for the three pairs of opposite cylinders and are used when adjusting the valves.'),
  part('pulley-washer', 'Pulley washer', 'rotating', 'spin', 'Steel', 'Spreads the load of the pulley bolt.',
    'It sits in the recess in the middle of the pulley.'),
  part('pulley-bolt', 'Pulley bolt', 'rotating', 'spin', 'Steel', 'One central bolt holds the pulley on.',
    'It screws into the end of the crankshaft. It is also the handle for turning the engine over by hand.'),
  part('pulley-pin', 'Pulley dowel pin', 'rotating', 'spin', 'Steel', 'Fixes the pulley in one position.',
    'It keeps the timing notches true to the crankshaft.'),
];

const NAME = new Map(parts.map((p) => [p.id, p.name]));
const MOTION = new Map(parts.map((p) => [p.id, p.motion]));
const SPIN: Spin = { center: [0, 0, 0], axis: [0, 0, 1], ratio: layout.CRANK_RATIO };

const instances: Instance[] = [];
const inst = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Partial<Instance> = {}) =>
  instances.push({ id, partId, offset, blockedBy, ...(MOTION.get(partId) === 'spin' ? { spin: SPIN } : {}), ...extra });
const nine = (stem: string) => Array.from({ length: 9 }, (_, i) => `${stem}_${i + 1}`);
const flywheelBolts = nine('flywheel-bolt');
const coverScrews = nine('pressure-plate-bolt');

// In the exploded view the crank stays put and the case halves move away from it. Taken out, it
// draws clear of the left half (its three rods slide out of the bores) and lifts, rods and all.
inst('crankshaft', 'crankshaft', [200, 240, 0], ['case_R', 'flywheel', 'crank-pulley'], { via: [200, 0, 0], explodeTo: [0, 0, 0] });

// Main shells travel with their case half. The left ones stay seated in it.
const mainShells: string[] = [];
for (const [side, sx] of [['L', -1], ['R', 1]] as const) {
  const half = side === 'L' ? 'left' : 'right';
  for (let n = 1; n <= layout.MAIN_Z.length; n++) {
    const thrust = n === 1;
    const id = thrust ? `thrust-bearing_${side}` : `main-bearing_${n}${side}`;
    const partId = thrust ? 'thrust-bearing' : 'main-bearing';
    inst(id, partId, [-28 * sx, 0, 0], side === 'L' ? ['crankshaft'] : ['case_R'], {
      carriedBy: `case_${side}`,
      label: `${NAME.get(partId)} (main ${n}, ${half})`,
      ...(side === 'L' ? { fixed: true } : {}),
    });
    if (side === 'R') mainShells.push(id);
  }
}

// Pulley end, from the inside out. Everything slides off the nose towards +Z.
inst('timing-gear', 'timing-gear', [0, 0, 112], ['gear-spacer', 'intermediate-shaft'], { carriedBy: 'crankshaft' });
inst('gear-spacer', 'gear-spacer', [0, 0, 128], ['distributor-drive-gear'], { carriedBy: 'crankshaft' });
inst('distributor-drive-gear', 'distributor-drive-gear', [0, 0, 140], ['gear-circlip', 'distributor'], { carriedBy: 'crankshaft' });
inst('gear-circlip', 'gear-circlip', [0, 0, 150], ['nose-bearing'], { carriedBy: 'crankshaft' });
inst('woodruff-key', 'woodruff-key', [0, 62, 0], ['timing-gear'], { carriedBy: 'crankshaft' });
inst('nose-bearing', 'nose-bearing', [0, 0, 155], ['case_R', 'pulley-seal'], { carriedBy: 'crankshaft' });
inst('nose-bearing-oring', 'nose-bearing-oring', [0, 0, 13], ['case_R'], { carriedBy: 'nose-bearing' });
inst('nose-bearing-dowel', 'nose-bearing-dowel', [-30, 0, 0], ['case_R'], { carriedBy: 'nose-bearing' });
inst('pulley-seal', 'pulley-seal', [0, 0, 170], ['case_R', 'crank-pulley'], { carriedBy: 'crankshaft' });

// Flywheel end.
inst('flywheel-seal', 'flywheel-seal', [0, 0, -95], ['case_R', 'flywheel']);
inst('flywheel', 'flywheel', [0, 0, -160], [...flywheelBolts, 'clutch-disc']);
inst('pilot-bearing', 'pilot-bearing', [0, 0, -38], ['flywheel'], { carriedBy: 'flywheel', fixed: true });
flywheelBolts.forEach((id, i) => inst(id, 'flywheel-bolt', [0, 0, -218], ['clutch-disc'], { label: `Flywheel bolt ${i + 1}` }));
inst('clutch-disc', 'clutch-disc', [0, 0, -242], ['pressure-plate']);
inst('pressure-plate', 'pressure-plate', [0, 0, -320], coverScrews);
coverScrews.forEach((id, i) => inst(id, 'pressure-plate-bolt', [0, 0, -360], [], { label: `Clutch cover screw ${i + 1}` }));

// Pulley.
inst('crank-pulley', 'crank-pulley', [0, 0, 200], ['pulley-bolt', 'pulley-washer', 'fan-belt']);
inst('pulley-washer', 'pulley-washer', [0, 0, 232], ['pulley-bolt']);
inst('pulley-bolt', 'pulley-bolt', [0, 0, 262]);
inst('pulley-pin', 'pulley-pin', [0, 0, 178], ['crank-pulley'], { carriedBy: 'crankshaft' });

const steps: Step[] = [];
const step = (id: string, order: number, title: string, text: string, ids: string[]) =>
  steps.push({ id, order, title, text, instances: ids });

step('clutch-screws', 500, 'Clutch cover screws', 'With the engine out and the gearbox off, slacken the nine screws a little at a time.', coverScrews);
step('clutch', 510, 'Pressure plate and clutch disc', 'Lift off the pressure plate and catch the disc behind it. Note which way round the disc sits.',
  ['pressure-plate', 'clutch-disc']);
step('flywheel', 520, 'Flywheel', 'Lock the flywheel, undo its nine bolts and pull it off the crankshaft.', [...flywheelBolts, 'flywheel']);
step('pulley', 540, 'Crankshaft pulley', 'Undo the centre bolt and draw the pulley off the nose, keeping track of the little dowel.',
  ['pulley-bolt', 'pulley-washer', 'crank-pulley', 'pulley-pin']);
step('crankshaft', 830, 'Free the crankshaft', 'With the right half and the intermediate shaft gone, the crankshaft lifts out of the left half with all six rods on it.',
  ['crankshaft']);
step('main-shells', 850, 'Main bearing shells', 'Take the shells out of their saddles and keep them in order: their wear tells the story of the engine. The left set is shown still in its half.',
  mainShells);
step('crank-seals', 860, 'Seals and nose bearing', 'Slide off both oil seals and the one-piece nose bearing with its O-ring and dowel.',
  ['flywheel-seal', 'pulley-seal', 'nose-bearing', 'nose-bearing-oring', 'nose-bearing-dowel']);
step('crank-gears', 870, 'Gears on the crank nose', 'Spread the circlip, then press off the distributor drive gear, spacer and timing gear, and lift out the key.',
  ['gear-circlip', 'distributor-drive-gear', 'gear-spacer', 'timing-gear', 'woodruff-key']);

export const data: ModuleData = { parts, instances, steps };
