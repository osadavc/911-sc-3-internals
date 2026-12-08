// Ignition: distributor and its drive, coil, high-tension leads and their
// connectors. Geometry: cad/parts/ignition.py.
import layout from '../../generated/layout.json';
import spec from '../../generated/spec.json';
import type { Instance, ModuleData, Part, Spin, Step, Vec3 } from './types';

const part = (
  id: string, name: string, material: string, summary: string, detail: string,
  extra: { motion?: Part['motion']; facts?: [string, string][] } = {},
): Part => ({ id, name, group: 'ignition', material, summary, detail, motion: extra.motion ?? 'static', facts: extra.facts });

const spin = { motion: 'spin' as const };

const parts: Part[] = [
  part('distributor', 'Distributor', 'Cast aluminium', 'Sends each spark to the right cylinder at the right moment.',
    'It is driven from the crankshaft at half engine speed. This body carries the shaft and pickup; the cap on top has one terminal for each cylinder.',
    { facts: [['Firing order', '1-6-2-4-3-5'], ['Speed', 'Half crankshaft speed']] }),
  part('distributor-pickup', 'Magnetic pickup', 'Steel and copper winding', 'Times each spark without any contact points.',
    'A winding and a six-pointed stator surround the toothed wheel on the shaft. Each time the points line up it sends a pulse to the ignition unit, so there is nothing to wear or adjust.'),
  part('distributor-shaft', 'Distributor shaft', 'Steel', 'Turns the trigger wheel and rotor at half crank speed.',
    'The drive pinion is pinned to its lower end; the six-pointed trigger wheel and the rotor seat are at the top. The mechanism that advances the spark as revs rise is not shown.', spin),
  part('distributor-pinion', 'Distributor drive pinion', 'Steel', 'Takes the drive from the gear on the crankshaft.',
    'Its helical teeth mesh at right angles with the drive gear on the crank nose, turning the distributor once for every two turns of the engine.', spin),
  part('distributor-pinion-pin', 'Pinion drive pin', 'Steel', 'Locks the pinion to the distributor shaft.',
    'A small pin through pinion and shaft, driven out to take the pinion off.', spin),
  part('distributor-seal', 'Distributor O-ring', 'Rubber', 'Keeps oil in where the distributor enters the case.',
    'It sits in a groove round the neck. A cheap part, renewed whenever the distributor comes out.'),
  part('distributor-clamp', 'Distributor clamp', 'Steel', 'Holds the distributor down and sets its position.',
    'It grips the neck and has a curved slot over a stud on the crankcase. Turning the body within that slot sets the ignition timing.'),
  part('distributor-clamp-nut', 'Clamp nut and washers', 'Steel', 'Tightens the distributor clamp on its stud.',
    'Slackened while the timing is set with a strobe lamp, then tightened again.'),
  part('vacuum-unit', 'Vacuum unit', 'Plated steel', 'Shifts the ignition timing with manifold vacuum.',
    'A diaphragm in a small can, linked to the pickup by a rod. Vacuum from the throttle body moves it to alter the timing at idle and part throttle.'),
  part('dust-shield', 'Dust shield', 'Plastic', 'Covers the pickup under the rotor.',
    'A thin disc that keeps carbon dust and moisture from the cap away from the pickup.'),
  part('distributor-rotor', 'Distributor rotor', 'Plastic and brass', 'Hands the high voltage to each plug terminal in turn.',
    'Its brass tip sweeps past the six terminals inside the cap in firing order. The 911 rotor also holds a centrifugal rev limiter, which cuts the spark if the engine is over-revved.',
    { ...spin, facts: [['Firing order', '1-6-2-4-3-5']] }),
  part('distributor-cap', 'Distributor cap', 'Moulded insulator', 'One terminal for the coil and six for the spark plugs.',
    'The coil feeds the centre terminal and the rotor passes each pulse to one of the six outer ones. Cracks or damp inside it are a classic cause of misfires.'),
  part('cap-clip', 'Cap spring clip', 'Spring steel', 'Snaps the cap down onto the distributor.',
    'Two hinged clips, so the cap comes off without tools.'),
  part('distributor-signal-lead', 'Pickup signal lead', 'Screened cable', 'Carries the pickup pulses to the ignition unit.',
    'It ends in a plug for the car’s wiring. The capacitor discharge ignition unit it feeds is mounted in the engine bay, not on the engine.'),
  part('suppressor', 'Cap suppression connector', 'Shielded moulding', 'Joins a lead to the cap and curbs radio interference.',
    'A screened socket that fits over a cap terminal. There are seven: six plug leads and the coil lead.'),
  part('plug-lead', 'Spark plug lead', 'Screened high-tension cable', 'Carries the spark from the cap to one cylinder.',
    'The sheath screens the radio from ignition noise. Each lead has its own route and must go on the right cap terminal, or the cylinders fire out of order.',
    { facts: [['Firing order', '1-6-2-4-3-5']] }),
  part('plug-connector', 'Spark plug connector', 'Insulator, metal screen and rubber', 'A long socket that reaches down to the spark plug.',
    'It passes through the cooling tin to clip onto the plug terminal. Its rubber collar seals the opening so that cooling air cannot escape, and the elbow turns the lead along the engine.'),
  part('lead-holder', 'Lead holder', 'Plastic', 'Keeps neighbouring leads tidy and apart.',
    'A moulded comb that stops the leads chafing on each other and on hot parts.'),
  part('ignition-coil', 'Ignition coil', 'Aluminium can and insulator', 'Raises the ignition pulse to spark-plug voltage.',
    'Two windings round an iron core in a sealed can. The capacitor discharge unit fires a sharp pulse into one, and the other delivers the far higher voltage that jumps the plug gap.'),
  part('coil-clamp', 'Coil clamp', 'Painted steel', 'Straps the coil to the fan housing.',
    'A band round the can with a pinch screw, and a foot that bolts to a flat on the housing.'),
  part('coil-stud', 'Coil mounting stud', 'Steel', 'Takes the coil clamp on the fan housing.',
    'Two studs screwed into the housing.'),
  part('coil-nut', 'Coil nut and washers', 'Steel', 'Holds the coil clamp on its stud.',
    'A flat washer, a spring washer and a nut on each stud.'),
  part('coil-lead', 'Coil high-tension lead', 'Screened high-tension cable', 'Takes the high voltage from the coil to the cap.',
    'Every spark passes through this one cable. The rubber boot at the coil end keeps moisture off the terminal.'),
];

const NAME = new Map(parts.map((p) => [p.id, p.name]));
const MOTION = new Map(parts.map((p) => [p.id, p.motion]));
const SPIN: Spin = { center: layout.DIST_ORIGIN as Vec3, axis: layout.DIST_DIR as Vec3, ratio: layout.DIST_RATIO };

const instances: Instance[] = [];
const inst = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Partial<Instance> = {}) =>
  instances.push({ id, partId, offset, blockedBy, ...(MOTION.get(partId) === 'spin' ? { spin: SPIN } : {}), ...extra });

const [dx, dy] = layout.DIST_DIR;
/** `mm` out along the distributor axis, towards the cap. */
const along = (mm: number, z = 0): Vec3 => [Math.round(dx * mm), Math.round(dy * mm), z];
/** `mm` square to the axis, at `deg` in the distributor's own frame (0 = pulley end). */
const across = (deg: number, mm: number): Vec3 => {
  const a = (deg * Math.PI) / 180;
  return [Math.round(dy * Math.sin(a) * mm), Math.round(-dx * Math.sin(a) * mm), Math.round(Math.cos(a) * mm)];
};

const CYLS = [1, 2, 3, 4, 5, 6] as const;
const HOLDERS: Record<number, number[]> = { 1: [1, 2, 3], 2: [2, 3], 3: [4, 5, 6], 4: [4, 5, 6] };
const holderIds = Object.keys(HOLDERS).map((k) => `lead-holder_${k}`);
const leadIds = CYLS.map((n) => `plug-lead_c${n}`);
const connectorIds = CYLS.map((n) => `plug-connector_c${n}`);
const suppressorIds = [...CYLS.map((n) => `suppressor_c${n}`), 'suppressor_coil'];
const clipIds = ['cap-clip_1', 'cap-clip_2'];

// Distributor: it draws out of its boss along its own axis, then clears towards the pulley end.
inst('distributor', 'distributor', along(110, 170), ['distributor-clamp-nut', 'distributor-cap'], { via: along(100) });
const onDist = { carriedBy: 'distributor' };
inst('distributor-pinion', 'distributor-pinion', along(-55), ['distributor-pinion-pin'], onDist);
inst('distributor-pinion-pin', 'distributor-pinion-pin', along(-55, 45), [], onDist);
inst('distributor-seal', 'distributor-seal', along(-28), [], onDist);
inst('distributor-shaft', 'distributor-shaft', across(90, 72), ['distributor-pinion', 'dust-shield'], onDist);
inst('distributor-pickup', 'distributor-pickup', along(62), ['dust-shield'], onDist);
inst('vacuum-unit', 'vacuum-unit', across(-35, 70), ['dust-shield'], onDist);
inst('distributor-signal-lead', 'distributor-signal-lead', [-20, -75, 30], [], onDist);
inst('distributor-clamp', 'distributor-clamp', [0, 0, 48], ['distributor-clamp-nut'], onDist);
inst('distributor-clamp-nut', 'distributor-clamp-nut', along(40, 80), [], onDist);
inst('dust-shield', 'dust-shield', along(95), ['distributor-rotor'], onDist);
inst('distributor-rotor', 'distributor-rotor', along(125), ['distributor-cap'], onDist);
inst('distributor-cap', 'distributor-cap', along(175), [...clipIds, 'coil-lead', ...leadIds], onDist);
[30, 210].forEach((deg, i) => inst(clipIds[i], 'cap-clip', across(deg, 62), [], {
  ...onDist, label: `${NAME.get('cap-clip')} ${i + 1}`,
}));

// Leads: each connector pulls straight off its plug, then the harness lifts clear above the engine.
const [px, py, pz] = spec.PLUG_DIR;
for (const n of CYLS) {
  const bank = layout.CYLINDERS[String(n) as keyof typeof layout.CYLINDERS].bank;
  const turn = bank === 'L' ? -1 : 1;
  inst(`plug-lead_c${n}`, 'plug-lead', [0, 560, 0], holderIds.filter((_, i) => HOLDERS[i + 1].includes(n)), {
    via: [Math.round(turn * px * 80), Math.round(py * 80), Math.round(turn * pz * 80)],
    label: `${NAME.get('plug-lead')} (cylinder ${n})`,
  });
  // Cylinder 6 is entered from the pulley end of its elbow, the others from the flywheel end.
  const elbow: Vec3 = n === 6 ? [-16, -34, -32] : bank === 'L' ? [16, -34, -32] : [-16, -34, 32];
  inst(`plug-connector_c${n}`, 'plug-connector', elbow, [], {
    carriedBy: `plug-lead_c${n}`, label: `${NAME.get('plug-connector')} (cylinder ${n})`,
  });
  inst(`suppressor_c${n}`, 'suppressor', along(-34), [], {
    carriedBy: `plug-lead_c${n}`, label: `${NAME.get('suppressor')} (cylinder ${n})`,
  });
}
holderIds.forEach((id, i) => inst(id, 'lead-holder', [0, 615, 0], [], { label: `${NAME.get('lead-holder')} ${i + 1}` }));
inst('coil-lead', 'coil-lead', [-60, 600, 70]);
inst('suppressor_coil', 'suppressor', along(-34), [], { carriedBy: 'coil-lead', label: `${NAME.get('suppressor')} (coil lead)` });

// Coil, on the flat at the left of the fan housing. In the exploded view the fan assembly moves up
// and back, so the coil follows it and stands off to the side.
inst('ignition-coil', 'ignition-coil', [-175, 165, 260], ['coil-lead', 'coil-nut_1', 'coil-nut_2'], { via: [-50, 12, 0] });
inst('coil-clamp', 'coil-clamp', [10, -3, -105], [], { carriedBy: 'ignition-coil' });
for (const k of [1, 2]) {
  inst(`coil-nut_${k}`, 'coil-nut', [-105, 140, 260], [], { via: [-40, 10, 0], label: `${NAME.get('coil-nut')} ${k}` });
  inst(`coil-stud_${k}`, 'coil-stud', [-30, 7, 0], [], {
    carriedBy: 'fan-housing', fixed: true, label: `${NAME.get('coil-stud')} ${k}`,
  });
}

const steps: Step[] = [];
const step = (id: string, order: number, title: string, text: string, ids: string[]) =>
  steps.push({ id, order, title, text, instances: ids });

step('ignition-leads', 200, 'Plug leads and coil lead', 'Note which lead goes where, unclip the holders and pull each connector off its plug and cap terminal.',
  [...holderIds, ...leadIds, ...connectorIds, 'coil-lead', ...suppressorIds]);
step('distributor-cap', 210, 'Distributor cap and rotor', 'Flip back the two clips, lift off the cap, then the rotor and the dust shield.',
  [...clipIds, 'distributor-cap', 'distributor-rotor', 'dust-shield']);
step('distributor', 220, 'Distributor', 'Mark its position, undo the clamp nut and draw the distributor out of the crankcase.',
  ['distributor-clamp-nut', 'distributor', 'distributor-signal-lead']);
step('distributor-parts', 230, 'Inside the distributor', 'Take off the clamp, vacuum unit and pickup, then drive out the pin to free pinion and shaft.',
  ['distributor-clamp', 'vacuum-unit', 'distributor-pickup', 'distributor-pinion-pin', 'distributor-pinion', 'distributor-seal', 'distributor-shaft']);
step('ignition-coil', 240, 'Ignition coil', 'Two nuts free the clamp from the fan housing.',
  ['coil-nut_1', 'coil-nut_2', 'ignition-coil', 'coil-clamp']);

export const data: ModuleData = { parts, instances, steps };
