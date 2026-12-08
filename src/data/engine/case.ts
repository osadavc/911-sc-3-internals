// Crankcase and the oil parts that hang on it. Geometry: cad/parts/case.py.
import type { Instance, ModuleData, Part, Step, Vec3 } from './types';

const part = (
  id: string, name: string, material: string, summary: string, detail: string, facts?: [string, string][],
): Part => ({ id, name, group: 'case', motion: 'static', material, summary, detail, facts });

const parts: Part[] = [
  part('case-half', 'Crankcase half', 'Cast aluminium', 'The backbone of the engine, split down the middle.',
    'The two halves meet on a vertical face along the crankshaft and clamp the main bearings between them. Barrels spigot into the flat deck on each side, and small jets inside spray oil at the underside of the pistons.',
    [['Main bearings', '7 in the case webs, plus one at the nose'], ['Lubrication', 'Dry sump']]),
  part('through-bolt', 'Through-bolt', 'Steel', 'Clamps the case halves together at the main bearings.',
    'It reaches right across the case, close to a main bearing. A washer and a rubber ring under the head keep oil from creeping out along it.'),
  part('through-nut', 'Through-bolt cap nut', 'Steel', 'The closed nut on the other end of a through-bolt.',
    'The cap covers the thread, and it has its own washer and rubber ring.'),
  part('case-nut', 'Case perimeter nut', 'Steel', 'Pulls the outer flanges of the case together.',
    'These small nuts seal the seam around the edge; the through-bolts carry the heavy loads.'),
  part('return-tube', 'Oil return tube', 'Metal tube with rubber seals', 'Drains oil from a cam housing back to the case.',
    'An O-ring seals each end. These seals harden with heat and age, and are a well-known source of drips.'),
  part('oil-cooler', 'Engine oil cooler', 'Aluminium', 'Passes heat from the oil to the cooling air.',
    'It stands on top of the case in the air stream from the engine fan. Oil goes through the flat tubes while air passes between the fins.'),
  part('oil-cooler-seal', 'Oil cooler seal', 'Rubber', 'Seals an oil passage between the cooler and the case.',
    'One for the oil going in and one for the oil coming back.'),
  part('oil-cooler-nut', 'Oil cooler nut', 'Steel', 'Holds the cooler down on its studs.', 'There are three, tucked under the cooler.'),
  part('breather-cover', 'Crankcase breather', 'Light alloy casting', 'Lets gas out of the crankcase.',
    'Combustion gas that slips past the piston rings has to go somewhere. It leaves through this cover and a hose to the oil tank, and the cover also carries an oil temperature sensor.'),
  part('breather-gasket', 'Breather gasket', 'Gasket', 'Seals the breather cover to the case.', 'It bridges the seam between the two halves.'),
  part('breather-nut', 'Breather cover nut', 'Steel', 'Holds the breather cover down.', 'Four small nuts on studs in the case.'),
  part('oil-thermostat', 'Oil thermostat', 'Metal body', 'Decides whether the oil goes through the cooler.',
    'While the oil is cold it takes a short cut past the cooler, so it warms up sooner. As it heats up, the thermostat sends it through the cooler.'),
  part('thermostat-nut', 'Thermostat nut', 'Steel', 'Holds the oil thermostat in the case.', 'Two small nuts.'),
  part('oil-pressure-sender', 'Oil pressure sender', 'Plated steel and brass', 'Feeds the oil pressure gauge.',
    'It turns oil pressure into an electrical signal for the dashboard.'),
  part('oil-pressure-switch', 'Oil pressure switch', 'Plated steel and brass', 'Lights the low oil pressure warning.',
    'A simple on-off switch, separate from the sender that drives the gauge.'),
  part('drain-plug', 'Sump drain plug', 'Steel with a sealing washer', 'Drains the oil left in the case.',
    'This is a dry-sump engine: most of the oil lives in a separate tank, which has a drain of its own.'),
  part('strainer-plate', 'Strainer cover plate', 'Metal plate', 'Closes the opening under the case.', 'It holds the strainer in place and carries the drain plug.'),
  part('oil-strainer', 'Oil strainer', 'Steel mesh', 'A coarse screen in the bottom of the case.',
    'It catches debris before oil is picked up and returned to the tank. Anything found on it is a clue to the health of the engine.'),
  part('strainer-gasket', 'Strainer gasket', 'Gasket', 'Seals around the strainer.', 'One goes above the strainer flange and one below it.'),
  part('strainer-nut', 'Strainer plate nut', 'Steel', 'Holds the strainer plate on.', 'Eight small nuts around the plate.'),
  part('relief-plug', 'Relief valve plug', 'Steel with a sealing washer', 'Caps a relief valve bore.', 'Unscrewing it releases the spring and piston behind it.'),
  part('relief-spring', 'Relief valve spring', 'Spring steel', 'Holds the relief piston shut.', 'Its strength sets the pressure at which the valve opens.'),
  part('relief-piston', 'Relief valve piston', 'Hardened steel', 'Opens when oil pressure gets too high.',
    'Thick cold oil can build far more pressure than the engine needs. The piston moves against its spring and lets the surplus escape.'),
  part('is-cover', 'Intermediate shaft cover', 'Metal cover with a gasket', 'Closes the flywheel end of the intermediate shaft.',
    'The shaft sits below the crankshaft and drives the cam chains and the oil pump.'),
  part('is-cover-nut', 'Shaft cover nut', 'Steel', 'Holds the intermediate shaft cover on.', 'Three small nuts.'),
];

const NAME = new Map(parts.map((p) => [p.id, p.name]));
const instances: Instance[] = [];
const inst = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Partial<Instance> = {}) =>
  instances.push({ id, partId, offset, blockedBy, ...extra });
/** `stem_1` .. `stem_n`. */
const numbered = (stem: string, n: number) => Array.from({ length: n }, (_, i) => `${stem}_${i + 1}`);
const series = (partId: string, n: number, make: (i: number) => { offset: Vec3; via?: Vec3; blockedBy?: string[] }) =>
  numbered(partId, n).forEach((id, i) => {
    const { offset, via, blockedBy = [] } = make(i);
    inst(id, partId, offset, blockedBy, { via, label: `${NAME.get(partId)} ${i + 1}` });
  });

// --- the case itself -------------------------------------------------------
const throughBolts = numbered('through-bolt', 13);
const caseNuts = numbered('case-nut', 17);

inst('case_L', 'case-half', [-60, 0, 0], [], { fixed: true, label: 'Crankcase, left half' });
inst('case_R', 'case-half', [520, 0, 0], [
  ...throughBolts, ...caseNuts, 'breather-cover', 'strainer-plate', 'oil-strainer', 'is-cover',
  'chain-housing_R', 'cylinder-barrel_c4', 'cylinder-barrel_c5', 'cylinder-barrel_c6',
], { label: 'Crankcase, right half', explodeTo: [60, 0, 0] });

series('through-nut', 13, () => ({ offset: [-180, 0, 0] }));
series('through-bolt', 13, (i) => ({ offset: [280, 0, 0], blockedBy: [`through-nut_${i + 1}`] }));
// 1-7 along the top, 8-15 along the bottom, 16-17 on the pulley-end face
series('case-nut', 17, (i) => ({ via: [16, 0, 0], offset: i < 7 ? [130, 60, 0] : i < 15 ? [130, -60, 0] : [130, 0, 45] }));

// --- oil return tubes ------------------------------------------------------
for (const [side, s] of [['L', -1], ['R', 1]] as const) {
  for (const k of [1, 2]) {
    inst(`return-tube_${side}${k}`, 'return-tube', [s * 300, -130, 0], [`cam-housing_${side}`], {
      via: [s * 14, 0, 0], label: `Oil return tube, ${side === 'L' ? 'left' : 'right'} ${k}`,
    });
  }
}

// --- breather --------------------------------------------------------------
series('breather-nut', 4, () => ({ via: [0, 12, 0], offset: [0, 200, 0] }));
inst('breather-cover', 'breather-cover', [0, 150, 0], numbered('breather-nut', 4), { via: [0, 18, 0] });
inst('breather-gasket', 'breather-gasket', [0, 120, 0], ['breather-cover']);

// --- oil cooler ------------------------------------------------------------
// the nuts slide out sideways from under the cooler before they rise
series('oil-cooler-nut', 3, (i) => {
  const x = i < 2 ? -38 : 32;
  return { via: [x, 10, 0], offset: [x, 190, 0], blockedBy: ['air-shroud'] };
});
inst('oil-cooler', 'oil-cooler', [100, 130, -160], [...numbered('oil-cooler-nut', 3), 'air-shroud'], { via: [0, 45, 0] });
series('oil-cooler-seal', 2, () => ({ via: [0, 14, 0], offset: [100, 75, -160], blockedBy: ['oil-cooler'] }));

// --- thermostat and pressure units ------------------------------------------
series('thermostat-nut', 2, () => ({ via: [0, 14, 0], offset: [90, 205, -60], blockedBy: ['air-shroud'] }));
inst('oil-thermostat', 'oil-thermostat', [90, 150, -60], numbered('thermostat-nut', 2), { via: [0, 36, 0] });
inst('oil-pressure-sender', 'oil-pressure-sender', [-120, 150, 60], ['air-shroud'], { via: [0, 40, 0] });
inst('oil-pressure-switch', 'oil-pressure-switch', [120, 140, 40], ['air-shroud'], { via: [0, 24, 0] });

// --- sump ------------------------------------------------------------------
inst('drain-plug', 'drain-plug', [0, -320, 0]);
series('strainer-nut', 8, () => ({ via: [0, -12, 0], offset: [0, -285, 0] }));
inst('strainer-plate', 'strainer-plate', [0, -245, 0], numbered('strainer-nut', 8));
inst('strainer-gasket_2', 'strainer-gasket', [0, -215, 0], ['strainer-plate'], { label: 'Strainer gasket, lower' });
inst('oil-strainer', 'oil-strainer', [0, -180, 0], ['strainer-plate', 'strainer-gasket_2']);
inst('strainer-gasket_1', 'strainer-gasket', [0, -145, 0], ['oil-strainer'], { label: 'Strainer gasket, upper' });

// --- relief valves: one in each half ---------------------------------------
for (const [k, s, side] of [[1, -1, 'left'], [2, 1, 'right']] as const) {
  const label = (id: string) => ({ label: `${NAME.get(id)}, ${side}` });
  inst(`relief-plug_${k}`, 'relief-plug', [s * 60, -150, 0], [], label('relief-plug'));
  inst(`relief-spring_${k}`, 'relief-spring', [s * 60, -110, 0], [`relief-plug_${k}`], label('relief-spring'));
  inst(`relief-piston_${k}`, 'relief-piston', [s * 60, -72, 0], [`relief-spring_${k}`], label('relief-piston'));
}

// --- intermediate shaft end cover -------------------------------------------
series('is-cover-nut', 3, () => ({ via: [0, 0, -14], offset: [0, -60, -175], blockedBy: ['flywheel'] }));
inst('is-cover', 'is-cover', [0, -60, -140], [...numbered('is-cover-nut', 3), 'flywheel'], { via: [0, 0, -18] });

// --- teardown --------------------------------------------------------------
const steps: Step[] = [];
const step = (id: string, order: number, title: string, text: string, ids: string[]) => steps.push({ id, order, title, text, instances: ids });

step('return-tubes', 655, 'Oil return tubes', 'With the cam housings gone, work the four drain tubes out of the case.',
  ['return-tube_L1', 'return-tube_L2', 'return-tube_R1', 'return-tube_R2']);
step('breather', 800, 'Crankcase breather', 'Four nuts, then lift off the breather cover and its gasket.',
  [...numbered('breather-nut', 4), 'breather-cover', 'breather-gasket']);
step('oil-cooler', 801, 'Oil cooler', 'Undo the three nuts under the cooler, lift it off its studs and pick out the two seals.',
  [...numbered('oil-cooler-nut', 3), 'oil-cooler', ...numbered('oil-cooler-seal', 2)]);
step('thermostat-senders', 802, 'Thermostat and pressure units', 'Take the oil thermostat, pressure sender and warning switch off the top of the case.',
  [...numbered('thermostat-nut', 2), 'oil-thermostat', 'oil-pressure-sender', 'oil-pressure-switch']);
step('sump', 803, 'Drain plug and strainer', 'Drain what is left, remove the plate and look at what the strainer has caught.',
  ['drain-plug', ...numbered('strainer-nut', 8), 'strainer-plate', 'strainer-gasket_2', 'oil-strainer', 'strainer-gasket_1']);
step('relief-and-cover', 804, 'Relief valves and shaft cover', 'Unscrew both relief valves, keeping each spring and piston with its bore, then remove the cover over the end of the intermediate shaft.',
  [1, 2].flatMap((k) => [`relief-plug_${k}`, `relief-spring_${k}`, `relief-piston_${k}`]).concat(numbered('is-cover-nut', 3), 'is-cover'));
step('through-bolts', 806, 'Through-bolts', 'Remove the thirteen cap nuts, then draw the through-bolts out of the other side.',
  [...numbered('through-nut', 13), ...throughBolts]);
step('case-nuts', 808, 'Perimeter nuts', 'Take off the small nuts around the seam. Nothing should be left holding the halves together.',
  caseNuts);
step('split-case', 810, 'Split the case', 'Lift the right half straight off. The crankshaft, intermediate shaft and bearings stay in the left half.',
  ['case_R']);

export const data: ModuleData = { parts, instances, steps };
