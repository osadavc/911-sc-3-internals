// Exhaust: heat exchangers with their header pipes, crossover, catalytic converter and muffler.
import type { Instance, ModuleData, Part, Step, Vec3 } from './types';

const part = (
  id: string, name: string, material: string, summary: string, detail: string, facts?: [string, string][],
): Part => ({ id, name, group: 'exhaust', motion: 'static', material, summary, detail, facts });

const parts: Part[] = [
  part('heat-exchanger', 'Heat exchanger', 'Stamped and welded steel', 'Collects one bank of exhaust and warms air for the cabin.',
    'Header pipes from three ports run into a pressed steel jacket. Air passed through the jacket picks up their heat and is ducted to the heater: with no hot coolant, this is where an air-cooled 911 gets cabin heat.', [['Ports served', '3']]),
  part('exhaust-port-gasket', 'Exhaust port gasket', 'Metal gasket', 'Seals a header pipe to its head.',
    'One at each of the six exhaust ports. It is replaced whenever the exhaust has been off.'),
  part('exhaust-nut', 'Exhaust nut', 'Steel', 'Holds a header flange to the head.',
    'Each port has two studs. Years of heat and road salt make these nuts a classic source of broken studs.', [['Thread', 'M8']]),
  part('exhaust-barrel-nut', 'Exhaust barrel nut', 'Steel', 'A long nut with a hex socket in its end.',
    'It is turned with a hex key from below, where an ordinary spanner has no room.', [['Thread', 'M8']]),
  part('exhaust-joint-gasket', 'Exhaust flange gasket', 'Metal gasket', 'Seals a three-bolt joint.',
    'It sits between two flat flanges and is crushed as they are drawn together.'),
  part('exhaust-bolt', 'Exhaust flange bolt', 'Steel', 'Clamps a three-bolt joint.', 'Used with a self-locking nut.'),
  part('exhaust-lock-nut', 'Exhaust lock nut', 'Steel', 'Locks a flange bolt or stud.',
    'An all-metal locking nut: a plastic insert would not survive exhaust heat.'),
  part('crossover-pipe', 'Crossover pipe', 'Steel tube', 'Carries the right bank of exhaust across to the left.',
    'It runs round the flywheel end of the engine so that both banks reach one converter. A sliding joint at one end lets it grow as it heats up.'),
  part('crossover-socket', 'Slip joint socket', 'Steel', 'The cup the end of the crossover pipe slides into.',
    'The sliding fit takes up expansion that a rigid pipe would turn into strain on the flanges.'),
  part('crossover-seal', 'Slip joint seal ring', 'Heat-resistant seal', 'Keeps the sliding joint gas-tight.',
    'It sits between the pipe and the socket.'),
  part('crossover-support-ring', 'Support ring', 'Steel', 'Holds the seal ring in its socket.',
    'The clamp bears on it.'),
  part('crossover-clamp', 'Slip joint clamp half', 'Steel', 'One half of the clamp round the sliding joint.',
    'Two identical halves, bolted together around the socket.'),
  part('crossover-clamp-bolt', 'Clamp bolt', 'Steel', 'Draws the clamp halves together.', 'One of a pair.', [['Thread', 'M6']]),
  part('crossover-clamp-nut', 'Clamp lock nut', 'Steel', 'Locks a clamp bolt.', 'A self-locking nut.', [['Thread', 'M6']]),
  part('catalytic-converter', 'Catalytic converter', 'Steel shell around a coated core', 'Cleans the exhaust before it reaches the muffler.',
    'A three-way converter works on carbon monoxide, unburnt fuel and nitrogen oxides together. That needs a mixture held very close to ideal, which is the job of the oxygen sensor.'),
  part('oxygen-sensor', 'Oxygen sensor', 'Steel with a ceramic element', 'Tells the fuel injection whether the mixture is rich or lean.',
    'It reads the oxygen left in the exhaust ahead of the catalyst. The injection system trims the fuel from that signal while the engine runs.'),
  part('exhaust-test-plug', 'Test port plug', 'Steel with a copper washer', 'Closes a tapping used to sample the exhaust.',
    'It is removed to measure the gas ahead of the catalyst when the mixture is being set.'),
  part('converter-shield', 'Converter heat shield', 'Pressed sheet metal', 'Keeps the heat of the converter off what is below it.',
    'A catalyst runs very hot. The shield is a thin pressing held clear of the shell.'),
  part('converter-shield-screw', 'Heat shield screw', 'Steel', 'Holds the shield to the converter.',
    'The one nearer the muffler also holds the foot of the converter support.'),
  part('converter-bracket', 'Converter support', 'Painted steel', 'Steadies the outlet end of the converter.',
    'It is clamped under the bolts of the converter outlet flange.'),
  part('muffler', 'Muffler', 'Stamped and welded steel', 'Quietens the exhaust before it leaves the car.',
    'It lies across the back of the engine. Inside, the gas passes through chambers and tubes that damp the pressure pulses.'),
  part('tailpipe-tip', 'Tailpipe tip', 'Polished steel', 'The bright trim on the end of the tailpipe.',
    'A single outlet on the left: about the only part of the exhaust seen from behind the car.'),
  part('muffler-strap', 'Muffler strap', 'Steel band', 'Holds the muffler to its support.',
    'Two bands wrap the body, each drawn tight by one screw.'),
  part('muffler-strap-screw', 'Muffler strap screw', 'Steel', 'Tightens a muffler strap.', 'A screw with a rounded head and a hex socket.', [['Thread', 'M10']]),
  part('muffler-bracket', 'Muffler support', 'Painted steel', 'Carries the muffler from the engine.',
    'The straps hold the muffler against its two curved seats.'),
  part('muffler-bracket-bolt', 'Muffler support bolt', 'Steel', 'Fixes the muffler support to the engine.', 'One of a pair.', [['Thread', 'M8']]),
];

const instances: Instance[] = [];
const add = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Partial<Instance> = {}) =>
  instances.push({ id, partId, offset, blockedBy, ...extra });
const trio = (prefix: string) => [1, 2, 3].map((k) => `${prefix}${k}`);

// Port joints and the two heat exchangers.
const BANKS = [
  { bank: 'L', name: 'left', sx: -1, cyls: [1, 2, 3] },
  { bank: 'R', name: 'right', sx: 1, cyls: [4, 5, 6] },
] as const;
const portNuts: string[] = [];
const portGaskets: string[] = [];
for (const { bank, name, sx, cyls } of BANKS) {
  const nuts: string[] = [];
  for (const n of cyls) {
    for (const [id, label] of [['exhaust-nut', 'Exhaust nut'], ['exhaust-barrel-nut', 'Exhaust barrel nut']]) {
      add(`${id}_c${n}`, id, [sx * 95, -60, 0], [], { via: [0, -14, 0], label: `${label}, cylinder ${n}` });
      nuts.push(`${id}_c${n}`);
    }
    add(`exhaust-port-gasket_c${n}`, 'exhaust-port-gasket', [sx * 30, -150, 0], [`heat-exchanger_${bank}`],
      { via: [0, -20, 0], label: `Exhaust port gasket, cylinder ${n}` });
    portGaskets.push(`exhaust-port-gasket_c${n}`);
  }
  portNuts.push(...nuts);
  const joints = bank === 'L' ? [...trio('exhaust-bolt_xl'), 'catalytic-converter'] : trio('exhaust-bolt_xr');
  add(`heat-exchanger_${bank}`, 'heat-exchanger', [sx * 60, -300, 0], [...nuts, ...joints],
    { via: [0, -25, 0], label: `Heat exchanger, ${name}` });
}

// Three-bolt joints: xr and xl at the crossover, ci and co at either end of the converter.
const joint = (key: 'xr' | 'xl' | 'co', bolt: Vec3, boltVia: Vec3, nut: Vec3, nutVia: Vec3) => {
  for (const k of [1, 2, 3]) {
    add(`exhaust-lock-nut_${key}${k}`, 'exhaust-lock-nut', nut, [], { via: nutVia });
    add(`exhaust-bolt_${key}${k}`, 'exhaust-bolt', bolt, [`exhaust-lock-nut_${key}${k}`], { via: boltVia });
  }
};
joint('xr', [60, -370, -20], [16, 0, 19], [30, -370, -90], [-16, 0, -19]);
joint('xl', [-60, -370, -20], [-16, 0, 19], [-30, -370, -90], [16, 0, -19]);
joint('co', [-60, -380, 60], [0, 0, -25], [-20, -380, 110], [0, 0, 25]);
// The converter inlet bolts onto studs fixed in the left heat exchanger.
for (const k of [1, 2, 3]) add(`exhaust-lock-nut_ci${k}`, 'exhaust-lock-nut', [-90, -370, 50], [], { via: [0, 0, 22] });

add('exhaust-joint-gasket_xr', 'exhaust-joint-gasket', [30, -300, -50], ['crossover-pipe'], { via: [-13, 0, -15] });
add('exhaust-joint-gasket_xl', 'exhaust-joint-gasket', [-30, -300, -50], ['crossover-socket'], { via: [13, 0, -15] });
add('exhaust-joint-gasket_ci', 'exhaust-joint-gasket', [-75, -300, 20], ['catalytic-converter'], { via: [0, 0, 24] });
add('exhaust-joint-gasket_co', 'exhaust-joint-gasket', [-45, -300, 80], ['muffler'], { via: [0, 0, 12] });

// Crossover pipe and its sliding joint.
for (const k of [1, 2]) {
  add(`crossover-clamp-nut_${k}`, 'crossover-clamp-nut', [-30, -390, -80], [], { via: [0, -14, 0] });
  add(`crossover-clamp-bolt_${k}`, 'crossover-clamp-bolt', [-110, -210, -80], [`crossover-clamp-nut_${k}`], { via: [0, 24, 0] });
}
const clampBolts = ['crossover-clamp-bolt_1', 'crossover-clamp-bolt_2'];
add('crossover-clamp_up', 'crossover-clamp', [-30, -250, -80], clampBolts, { label: 'Clamp half, upper' });
add('crossover-clamp_lo', 'crossover-clamp', [-30, -360, -80], clampBolts, { label: 'Clamp half, lower' });
add('crossover-pipe', 'crossover-pipe', [0, -300, -110], ['crossover-clamp_up', 'crossover-clamp_lo', ...trio('exhaust-bolt_xr')],
  { via: [0, 0, -30] });
add('crossover-support-ring', 'crossover-support-ring', [-15, -300, -95], ['crossover-pipe']);
add('crossover-seal', 'crossover-seal', [-25, -300, -80], ['crossover-support-ring']);
add('crossover-socket', 'crossover-socket', [-40, -300, -60], ['crossover-pipe', ...trio('exhaust-bolt_xl')], { via: [13, 0, -15] });

// Catalytic converter and what is screwed to it.
add('oxygen-sensor', 'oxygen-sensor', [-170, -260, 40], [], { via: [-26, 15, 0] });
add('exhaust-test-plug', 'exhaust-test-plug', [-120, -380, 40], [], { via: [0, -26, 0] });
for (const k of [1, 2]) add(`converter-shield-screw_${k}`, 'converter-shield-screw', [-90, -440, 40], [], { via: [0, -18, 0] });
add('converter-bracket', 'converter-bracket', [-90, -350, 75], ['converter-shield-screw_2', ...trio('exhaust-bolt_co')]);
add('converter-shield', 'converter-shield', [-90, -390, 40], ['converter-shield-screw_1', 'converter-shield-screw_2', 'converter-bracket']);
add('catalytic-converter', 'catalytic-converter', [-90, -300, 40], [...trio('exhaust-lock-nut_ci'), 'muffler'], { via: [0, 0, 26] });

// Muffler, straps and support.
for (const k of [1, 2]) {
  add(`muffler-strap-screw_${k}`, 'muffler-strap-screw', [0, -130, 60], [], { via: [0, 26, -4] });
  add(`muffler-strap_${k}`, 'muffler-strap', [0, -130, 130], [`muffler-strap-screw_${k}`]);
}
add('muffler', 'muffler', [0, -300, 120], [...trio('exhaust-bolt_co'), 'muffler-strap_1', 'muffler-strap_2'], { via: [0, 0, 25] });
add('tailpipe-tip', 'tailpipe-tip', [0, -10, 70], [], { carriedBy: 'muffler' });
for (const k of [1, 2]) add(`muffler-bracket-bolt_${k}`, 'muffler-bracket-bolt', [0, -190, 90], ['muffler'], { via: [0, 0, 30] });
add('muffler-bracket', 'muffler-bracket', [0, -190, 40], ['muffler', 'muffler-bracket-bolt_1', 'muffler-bracket-bolt_2']);

const steps: Step[] = [];
const step = (id: string, order: number, title: string, text: string, ids: string[]) => steps.push({ id, order, title, text, instances: ids });

step('exhaust-muffler', 100, 'Muffler',
  'Slacken the two straps, undo the joint behind the converter and lower the muffler away.',
  ['muffler-strap-screw_1', 'muffler-strap-screw_2', 'muffler-strap_1', 'muffler-strap_2', ...trio('exhaust-lock-nut_co'),
    ...trio('exhaust-bolt_co'), 'tailpipe-tip', 'muffler', 'exhaust-joint-gasket_co']);
step('exhaust-muffler-support', 110, 'Muffler support',
  'With the muffler gone, the bolts holding its support are in reach.',
  ['muffler-bracket-bolt_1', 'muffler-bracket-bolt_2', 'muffler-bracket']);
step('exhaust-sensor-shield', 120, 'Oxygen sensor and heat shield',
  'Unscrew the sensor and the test plug, handling the sensor gently, then take the support and heat shield off the converter.',
  ['oxygen-sensor', 'exhaust-test-plug', 'converter-shield-screw_1', 'converter-shield-screw_2', 'converter-bracket', 'converter-shield']);
step('exhaust-converter', 130, 'Catalytic converter',
  'Take the nuts off the three studs and slide the converter back off the left heat exchanger.',
  [...trio('exhaust-lock-nut_ci'), 'catalytic-converter', 'exhaust-joint-gasket_ci']);
step('exhaust-crossover', 140, 'Crossover pipe',
  'Open the clamp on the sliding joint, unbolt both flanges and draw the pipe off the flywheel end.',
  ['crossover-clamp-nut_1', 'crossover-clamp-nut_2', ...clampBolts, 'crossover-clamp_up', 'crossover-clamp_lo',
    ...trio('exhaust-lock-nut_xr'), ...trio('exhaust-bolt_xr'), ...trio('exhaust-lock-nut_xl'), ...trio('exhaust-bolt_xl'),
    'crossover-pipe', 'crossover-support-ring', 'crossover-seal', 'crossover-socket',
    'exhaust-joint-gasket_xr', 'exhaust-joint-gasket_xl']);
step('exhaust-port-nuts', 150, 'Exhaust port nuts',
  'Two nuts at each of the six ports. Let penetrating oil work first: forcing a seized one can snap the stud in the head.',
  portNuts);
step('exhaust-heat-exchangers', 160, 'Heat exchangers',
  'Lower each heat exchanger off its studs and peel the old gaskets from the ports. The heads are now open from below.',
  ['heat-exchanger_L', 'heat-exchanger_R', ...portGaskets]);

export const data: ModuleData = { parts, instances, steps };
