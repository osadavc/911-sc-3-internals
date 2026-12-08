// Cooling: fan, housing, alternator, belt drive, air shroud, engine tin and heater hoses.
// Geometry: cad/parts/cooling.py.
import layout from '../../generated/layout.json';
import type { Instance, ModuleData, Part, Spin, Step, Vec3 } from './types';

const part = (
  id: string, name: string, motion: Part['motion'], material: string, summary: string, detail: string,
  facts?: [string, string][],
): Part => ({ id, name, group: 'cooling', motion, material, summary, detail, facts });

const parts: Part[] = [
  part('fan', 'Cooling fan', 'spin', 'Cast light alloy', 'Eleven blades blow the cooling air over an engine with no water jacket.',
    'It rides on the alternator shaft and turns faster than the crankshaft. The air it moves goes into the shroud over the cylinders and then down between the cooling fins.',
    [['Blades', '11'], ['Diameter', '245 mm'], ['Speed', '≈1.7 × crankshaft']]),
  part('fan-housing', 'Fan housing', 'static', 'Cast light alloy', 'The ring the fan runs in, with fixed vanes behind it.',
    'The vanes take the swirl out of the air before it enters the shroud, and carry the inner ring that holds the alternator. A notch at the bottom is the pointer for the timing marks on the crankshaft pulley.'),
  part('fan-strap', 'Fan housing strap', 'static', 'Steel band', 'Clamps the fan housing down on the engine.',
    'One screw draws its two ends together. Slackened, it lets the housing come away with the alternator inside.'),
  part('fan-strap-bolt', 'Fan strap screw', 'static', 'Steel', 'Tightens the fan housing strap.',
    'A socket-head screw through the two turned-out ends of the band.'),
  part('alternator', 'Alternator', 'static', 'Aluminium, steel and copper', 'Charges the battery, from the middle of the fan housing.',
    'It shares its shaft with the fan, so one belt drives both. Fins and slots in its end covers let air through to carry heat away from the windings.'),
  part('alternator-rotor', 'Alternator rotor', 'spin', 'Steel and copper', 'The spinning electromagnet inside the alternator.',
    'A coil sits inside two sets of interlocking claws and is fed through slip rings. Turning inside the fixed windings, it generates alternating current, which diodes turn into direct current.'),
  part('alternator-nut', 'Alternator mounting nut', 'static', 'Steel', 'Holds the alternator in the fan housing.',
    'Each sits with its washer on a stud, behind the inner ring of the housing.'),
  part('fan-belt', 'Fan belt', 'static', 'Reinforced rubber', 'Drives the fan and alternator from the crankshaft.',
    'A narrow V-belt that grips on the sloping sides of its pulleys. If it breaks, cooling and charging both stop, so the warning light on the dashboard means switch off at once.'),
  part('fan-pulley-half', 'Fan pulley half', 'spin', 'Steel', 'The removable side of the fan pulley.',
    'The other side of the V-groove is part of the fan hub.'),
  part('belt-shim', 'Belt tension shims', 'spin', 'Steel', 'Thin washers that set how tight the fan belt is.',
    'Taking shims from between the pulley halves lets them close up, so the belt rides higher and gets tighter. The spares are kept under the nut, ready for next time.'),
  part('fan-pulley-washer', 'Fan pulley washer', 'spin', 'Steel', 'The dished washer under the fan pulley nut.',
    'It spreads the load of the nut over the pulley and the spare shims.'),
  part('fan-pulley-nut', 'Fan pulley nut', 'spin', 'Steel', 'Clamps pulley and fan to the alternator shaft.',
    'The pulley has to be held still through its holes while this nut is turned.'),
  part('air-shroud', 'Upper air shroud', 'static', 'Moulded glass fibre', 'Ducts the fan air down over cylinders, heads and oil cooler.',
    'It lids the top of the engine, so the air can only leave downwards between the fins. The intake runners and plug leads pass through openings in it, and the oil cooler stands in a well of its own.'),
  part('tin-side', 'Side engine tin', 'static', 'Painted sheet steel', 'Covers a cam box and seals against the body.',
    'The tin keeps the cool air above the engine apart from the hot air around the exhaust below. Without that, the fan would draw its own warm air back in.'),
  part('tin-rear', 'Rear engine tin', 'static', 'Painted sheet steel', 'Closes the corner beside the fan, at the tail of the car.',
    'One sheet each side of the fan housing, with a rubber strip that seals against the bodywork.'),
  part('tin-front', 'Front engine tin', 'static', 'Painted sheet steel', 'Arches over the flywheel at the gearbox end.',
    'It finishes the barrier between the cool and hot sides of the engine compartment.'),
  part('tin-screw', 'Engine tin screw', 'static', 'Zinc-plated steel', 'Fixes the sheets and shroud edges together.',
    'A small flanged screw. Missing ones leave rattles and air leaks.'),
  part('cylinder-deflector', 'Cylinder air deflector', 'static', 'Painted sheet steel', 'Turns cooling air around the underside of the barrels.',
    'Air coming from above would otherwise blow past the lower fins. These sheets sit under the joins between the barrels, so a missing one leaves a hot spot.'),
  part('heater-duct', 'Heater air hose', 'static', 'Flexible corrugated duct', 'Feeds fan air to a heat exchanger for cabin heat.',
    'Some of the cooling air is led down to the jacket around the exhaust pipes. Warmed there, it goes forward to heat the cabin and clear the windscreen.'),
  part('heater-clamp', 'Heater hose clamp', 'static', 'Steel', 'Holds a heater hose on its spigot.',
    'A worm screw draws the band tight.'),
];

const NAME = new Map(parts.map((p) => [p.id, p.name]));
const instances: Instance[] = [];
const inst = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Partial<Instance> = {}) =>
  instances.push({ id, partId, offset, blockedBy, ...extra });

const [fx, fy] = layout.FAN_AXIS;
const fanSpin: Spin = { center: [fx, fy, 0], axis: [0, 0, 1], ratio: layout.FAN_RATIO };
const spin = { spin: fanSpin };
const BANKS = [['L', -1, 'left'], ['R', 1, 'right']] as const;
const CYLS = [1, 2, 3, 4, 5, 6] as const;
const bankCyls = (b: 'L' | 'R') => (b === 'L' ? [1, 2, 3] : [4, 5, 6]);
const leads = (cyls: readonly number[]) => cyls.map((n) => `plug-lead_c${n}`);

// --- belt drive: strung out along the fan axis -------------------------------
inst('fan-pulley-nut', 'fan-pulley-nut', [0, 120, 598], [], { ...spin, via: [0, 0, 50] });
inst('fan-pulley-washer', 'fan-pulley-washer', [0, 120, 572], ['fan-pulley-nut'], { ...spin, via: [0, 0, 55] });
inst('belt-shim_2', 'belt-shim', [0, 120, 550], ['fan-pulley-washer'], { ...spin, via: [0, 0, 60], label: 'Spare belt shims' });
inst('fan-pulley-half', 'fan-pulley-half', [0, 120, 525], ['belt-shim_2'], { ...spin, via: [0, 0, 65] });
inst('belt-shim_1', 'belt-shim', [0, 120, 500], ['fan-pulley-half'], { ...spin, via: [0, 0, 70] });
inst('fan-belt', 'fan-belt', [0, 40, 345], ['fan-pulley-half'], { via: [0, 0, 40] });
inst('fan', 'fan', [0, 120, 470], ['fan-pulley-half', 'belt-shim_1', 'fan-belt'], { ...spin, via: [0, 0, 80] });

// --- strap, housing, alternator ----------------------------------------------
inst('fan-strap-bolt', 'fan-strap-bolt', [120, 160, 130], [], { via: [22, 38, 0] });
inst('fan-strap', 'fan-strap', [0, 120, 130], ['fan-strap-bolt'], { via: [0, 290, 0] });
inst('fan-housing', 'fan-housing', [0, 120, 260], ['fan', 'fan-strap', 'ignition-coil'], { via: [0, 12, 0] });
const altNuts = CYLS.map((i) => `alternator-nut_${i}`);
altNuts.forEach((id, i) => {
  const a = ((20 + 60 * i) * Math.PI) / 180;
  inst(id, 'alternator-nut', [Math.round(24 * Math.cos(a)), Math.round(24 * Math.sin(a)), -62], ['fan-housing'],
    { carriedBy: 'fan-housing', label: `Alternator mounting nut ${i + 1}` });
});
inst('alternator', 'alternator', [0, 0, 150], [...altNuts, 'fan'], { carriedBy: 'fan-housing' });
inst('alternator-rotor', 'alternator-rotor', [0, 0, 0], [], { ...spin, carriedBy: 'alternator', fixed: true });

// --- heater hoses -------------------------------------------------------------
for (const [b, s, side] of BANKS) {
  const duct = `heater-duct_${b}`;
  const clamps = [`heater-clamp_${b}1`, `heater-clamp_${b}2`];
  inst(duct, 'heater-duct', [s * 200, 330, 120], clamps, { via: [s * 30, 45, 0], label: `${NAME.get('heater-duct')}, ${side}` });
  inst(clamps[0], 'heater-clamp', [-s * 34, -34, 0], [], { carriedBy: duct, label: `Hose clamp, ${side} exchanger end` });
  inst(clamps[1], 'heater-clamp', [-s * 46, -18, 0], [], { carriedBy: duct, label: `Hose clamp, ${side} shroud end` });
}

// --- tin and shroud -----------------------------------------------------------
// Screws 1-7 hold the side sheets to the shroud, 8-15 hold the end sheets to the side sheets.
const SCREW_BANK = ['R', 'R', 'R', 'L', 'L', 'L', 'L', 'R', 'R', 'L', 'L', 'R', 'R', 'L', 'L'] as const;
const screws = SCREW_BANK.map((_, i) => `tin-screw_${i + 1}`);
screws.forEach((id, i) => {
  const s = SCREW_BANK[i] === 'R' ? 1 : -1;
  inst(id, 'tin-screw', [s * 270, 215, 0], [], { via: [0, 30, 0], label: `Engine tin screw ${i + 1}` });
});
const screwsOn = (b: 'L' | 'R') => screws.filter((_, i) => SCREW_BANK[i] === b);

for (const [b, s, side] of BANKS) {
  inst(`tin-side_${b}`, 'tin-side', [s * 270, 150, 0], [...screwsOn(b), `heater-duct_${b}`, ...leads(bankCyls(b))],
    { via: [0, 30, 0], label: `${NAME.get('tin-side')}, ${side}` });
}
for (const [b, s, side] of BANKS) {
  inst(`tin-rear_${b}`, 'tin-rear', [s * 200, 150, 150], [`tin-side_${b}`, ...screwsOn(b)],
    { via: [0, 30, 0], label: `${NAME.get('tin-rear')}, ${side}` });
}
inst('tin-front', 'tin-front', [0, 230, -100], ['tin-side_L', 'tin-side_R', ...screws.slice(7, 11)], { via: [0, 30, 0] });
inst('air-shroud', 'air-shroud', [0, 230, 0], [
  ...CYLS.map((n) => `runner_c${n}`), ...leads(CYLS), 'airbox', 'fan-housing',
  'heater-duct_L', 'heater-duct_R', ...screws.slice(0, 7),
]);

// --- deflectors under the barrels ----------------------------------------------
const deflectors: string[] = [];
for (const [b, s, side] of BANKS) {
  [1, 2, 3, 4].forEach((k) => {
    const id = `cylinder-deflector_${b}${k}`;
    deflectors.push(id);
    inst(id, 'cylinder-deflector', [s * 180, -215, 0], [`heat-exchanger_${b}`],
      { via: [0, -28, 0], label: `${NAME.get('cylinder-deflector')} (${side} bank, ${k} of 4)` });
  });
}

const steps: Step[] = [];
const step = (id: string, order: number, title: string, text: string, ids: string[]) => steps.push({ id, order, title, text, instances: ids });

// The hoses sit on the heat exchangers, which come off at step 160.
step('heater-hoses', 155, 'Heater air hoses', 'Slacken the clamps and pull both hoses off the heat exchangers and the shroud.',
  ['heater-clamp_L1', 'heater-clamp_L2', 'heater-clamp_R1', 'heater-clamp_R2', 'heater-duct_L', 'heater-duct_R']);
step('fan-belt', 400, 'Fan belt', 'Hold the pulley and undo the nut. The washer, shims and outer pulley half come off and the belt lifts away.',
  ['fan-pulley-nut', 'fan-pulley-washer', 'belt-shim_2', 'fan-pulley-half', 'belt-shim_1', 'fan-belt']);
step('fan', 410, 'Cooling fan', 'Slide the fan off the alternator shaft.', ['fan']);
step('fan-housing', 420, 'Fan housing', 'Slacken the strap screw, open the strap and lift the housing off the engine with the alternator inside.',
  ['fan-strap-bolt', 'fan-strap', 'fan-housing']);
step('alternator', 430, 'Alternator', 'Undo the six nuts behind the inner ring and draw the alternator out of the housing.',
  [...altNuts, 'alternator']);
step('engine-tin', 440, 'Engine tin', 'Take out the screws and lift off the side sheets, then the sheets at each end.',
  [...screws, 'tin-side_L', 'tin-side_R', 'tin-rear_L', 'tin-rear_R', 'tin-front']);
step('air-shroud', 450, 'Upper air shroud', 'Lift the shroud straight up. Barrels, heads and the oil cooler come into full view.', ['air-shroud']);
step('deflectors', 460, 'Cylinder deflectors', 'Unhook the eight sheets from under the barrels.', deflectors);

export const data: ModuleData = { parts, instances, steps };
