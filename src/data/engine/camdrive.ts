// Intermediate shaft, oil pump and both cam chain drives (cad/parts/camdrive.py).
import layout from '../../generated/layout.json';
import type { Instance, ModuleData, Part, Spin, Step, Vec3 } from './types';

const part = (
  id: string, name: string, group: Part['group'], motion: Part['motion'], material: string,
  summary: string, detail: string, facts?: [string, string][],
): Part => ({ id, name, group, motion, material, summary, detail, facts });

const drive = 'cam-drive' as const;

const parts: Part[] = [
  // intermediate shaft
  part('intermediate-shaft', 'Intermediate shaft', drive, 'spin', 'Forged steel', 'Takes the drive off the crankshaft and passes it to both cam chains.',
    'It runs underneath the crankshaft, turned by a pair of helical gears. Its two chain sprockets sit one behind the other because the two cylinder banks are staggered, and its far end drives the oil pump.',
    [['Gears', '28 on the crank, 48 on the shaft'], ['Speed', '7/12 of the crank']]),
  part('is-sprocket', 'Drive sprocket, right bank', drive, 'spin', 'Steel', 'A double-row sprocket keyed to the end of the shaft.',
    'It drives the right bank’s chain. The left bank’s sprocket sits on the other side of the big gear.', [['Teeth', '24']]),
  part('is-key', 'Drive sprocket key', drive, 'spin', 'Steel', 'Stops the sprocket turning on the shaft.', 'A small key half sunk in the shaft and half in the sprocket.'),
  part('is-circlip', 'Shaft circlip', drive, 'spin', 'Spring steel', 'Keeps the drive sprocket on the shaft.', 'A sprung ring seated in a groove.'),
  part('is-bearing', 'Shaft bearing shell', drive, 'static', 'Plain bearing alloy', 'The intermediate shaft runs in these.',
    'Two half shells at each of two places, held by the two halves of the crankcase.'),

  // oil pump
  part('oil-pump', 'Oil pump body', 'case', 'static', 'Aluminium', 'Two gear pumps in one housing, driven by the intermediate shaft.',
    'This is a dry-sump engine. A larger scavenge stage empties the bottom of the crankcase back to a separate oil tank, and the pressure stage draws from the tank to feed the bearings.',
    [['Stages', 'scavenge and pressure']]),
  part('pump-cover', 'Oil pump cover', 'case', 'static', 'Aluminium', 'Closes one gear chamber of the pump.',
    'The gears run with very little end clearance against it.'),
  part('pump-gear-drive', 'Pump drive shaft and gears', 'case', 'spin', 'Hardened steel', 'The driven pair of pump gears.',
    'Oil is carried round the outside of the meshing gears, in the spaces between the teeth. The scavenge gear is the wider of the two.'),
  part('pump-gear-idler', 'Pump idler shaft and gears', 'case', 'spin', 'Hardened steel', 'The partner gears, turned by the driven ones.',
    'The meshing teeth stop oil slipping back through the middle.'),
  part('oil-pump-drive', 'Pump coupling shaft', 'case', 'spin', 'Steel', 'A splined link from the intermediate shaft to the pump.',
    'It lets the pump be fitted separately and takes up any slight misalignment.'),
  part('pump-bolt', 'Pump body bolt', 'case', 'static', 'Steel', 'Holds the pump together.', 'Long enough to pass through the body and both covers.'),
  part('pump-nut', 'Pump mounting nut and stud', 'case', 'static', 'Steel', 'Holds the pump in the crankcase.', 'The pump hangs inside the case at the flywheel end.'),

  // chain drive
  part('timing-chain', 'Timing chain', drive, 'static', 'Hardened steel', 'A double-row roller chain from the intermediate shaft to one camshaft.',
    'Both banks use the same chain. All the sprockets turn the same way, so the slack side is underneath on the right bank and on top on the left, and the two tensioner layouts differ.',
    [['Pitch', '9.525 mm (3/8 in)'], ['Rows', '2']]),
  part('cam-sprocket', 'Camshaft sprocket', drive, 'spin', 'Steel', 'The chain turns the camshaft through this.',
    'Its 28 teeth against 24 on the intermediate shaft finish the job the gears began: the cam turns at half crank speed. The ring of holes is for setting the cam timing in small steps.',
    [['Teeth', '28']]),
  part('sprocket-flange', 'Sprocket flange', drive, 'spin', 'Steel', 'The hub on the camshaft that the sprocket is pinned to.',
    'It is keyed to the camshaft. A pin through one of the sprocket holes fixes the angle between the two.'),
  part('sprocket-key', 'Woodruff key', drive, 'spin', 'Steel', 'A half-moon key that locates the flange on the camshaft.', 'It sits in a curved seat in the nose of the camshaft.'),
  part('sprocket-pin', 'Cam timing pin', drive, 'spin', 'Steel', 'Locks the sprocket to its flange.',
    'Moving it to another hole changes the cam timing by a small amount. This is how each camshaft is timed on assembly.'),
  part('lock-washer', 'Cam nut lock washer', drive, 'spin', 'Spring steel', 'Sits under the big nut.', 'It holds the timing pin in and helps stop the nut backing off.'),
  part('cam-nut', 'Camshaft nut', drive, 'spin', 'Steel', 'Clamps sprocket and flange onto the camshaft.',
    'It is done up very tight, with the sprocket held still by a special tool.'),
  part('thrust-shim', 'Alignment shim', drive, 'spin', 'Steel', 'Sets how far out the sprocket sits.',
    'Shims behind the flange are chosen so that the cam sprocket runs in line with its drive sprocket.'),
  part('thrust-flange', 'Camshaft retaining flange', drive, 'static', 'Aluminium', 'Locates the camshaft lengthways at the chain end.',
    'Bolted to the end of the cam housing, with a seal ring round its rim that meets the chain housing.'),
  part('thrust-gasket', 'Retaining flange gasket', drive, 'static', 'Gasket', 'Seals the flange to the cam housing.', 'A thin ring with three bolt ears.'),
  part('thrust-bolt', 'Retaining flange bolt', drive, 'static', 'Steel', 'Holds the retaining flange.', 'Three small bolts, seated in recesses in the flange.'),
  part('idler-arm', 'Tensioner arm', drive, 'static', 'Aluminium', 'A lever carrying the idler sprocket.',
    'It swings on a pin in the chain housing while the tensioner pushes up under its free end.'),
  part('idler-sprocket', 'Tensioner sprocket', drive, 'spin', 'Steel', 'Presses into the slack side of the chain.',
    'It runs on a bush on a pin in the arm and drives nothing: its only job is to take up slack.'),
  part('arm-clip', 'Arm pivot circlip', drive, 'static', 'Spring steel', 'Keeps the tensioner arm on its pin.', 'A sprung ring in a groove.'),
  part('chain-tensioner', 'Chain tensioner', drive, 'static', 'Steel', 'A hydraulic strut that keeps the chain tight.',
    'The sealed tensioners of this era are a well known weak point: if one collapses the chain can jump and bend valves. The oil-fed type from the later 3.2 Carrera is a popular replacement.'),
  part('tensioner-nut', 'Tensioner nut', drive, 'static', 'Steel', 'Holds the tensioner in the chain housing.', 'Two per tensioner.'),
  part('chain-ramp', 'Chain guide ramp', drive, 'static', 'Plastic', 'A rail that steadies the chain.',
    'It stops the long driving run from whipping. The ramps wear and are normally renewed when the engine is apart.'),
  part('ramp-bolt', 'Ramp bolt', drive, 'static', 'Steel', 'Holds a guide ramp.', 'Screwed into the back of the chain housing.'),
  part('chain-housing', 'Chain housing', drive, 'static', 'Cast aluminium', 'Encloses one chain between the crankcase and the cam housing.',
    'Oil from the cam drive drains back through it into the crankcase. The left and right castings are different, each shaped round its own tensioner.'),
  part('chaincase-gasket', 'Chain housing gasket', drive, 'static', 'Gasket', 'Seals the chain housing to the crankcase.', 'A slim frame round the opening the chain passes through.'),
  part('chaincase-nut', 'Chain housing nut', drive, 'static', 'Steel', 'Holds the chain housing to the crankcase.', 'Four on studs in the case for each side.'),
  part('chaincase-bolt', 'Chain housing bolt', drive, 'static', 'Steel', 'Holds the chain housing to the cam housing.', 'It passes through a lug into the end face of the cam housing.'),
  part('chain-cover', 'Chain cover', drive, 'static', 'Cast aluminium', 'Closes the back of the chain housing.',
    'The raised bulge makes room for the tensioner. Taking the covers off is the first step in checking cam timing.'),
  part('chaincover-gasket', 'Chain cover gasket', drive, 'static', 'Gasket', 'Seals the cover to the housing.', 'A common source of small oil leaks as it ages.'),
  part('chaincover-nut', 'Chain cover nut', drive, 'static', 'Steel', 'Holds the chain cover.', 'Small nuts and washers on studs around the edge.'),
];

const NAME = new Map(parts.map((p) => [p.id, p.name]));
const instances: Instance[] = [];
const steps: Step[] = [];

type Extra = Partial<Omit<Instance, 'id' | 'partId' | 'offset' | 'blockedBy'>>;
const add = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Extra = {}) => {
  instances.push({ id, partId, offset, blockedBy, label: NAME.get(partId), ...extra });
};
const step = (id: string, order: number, title: string, text: string, ids: string[]) => steps.push({ id, order, title, text, instances: ids });
const count = (n: number) => Array.from({ length: n }, (_, i) => i + 1);

type Bank = 'L' | 'R';
const BANKS: [Bank, string, number][] = [['L', 'left', -1], ['R', 'right', 1]];

// Must match camdrive.py.
const IDLER: Record<Bank, [number, number]> = { L: [-185, -10], R: [170, -69] };
const IDLER_TEETH = 17;
const PUMP_IDLER: [number, number] = [20.673, -107.524];
const COVER_NUTS = 10;

const IS_AXIS: Vec3 = [layout.IS_AXIS[0], layout.IS_AXIS[1], 0];
const spin = (center: Vec3, ratio: number): Spin => ({ center, axis: [0, 0, 1], ratio });
const shaftSpin = spin(IS_AXIS, layout.IS_RATIO);

// ---------------------------------------------------------------------------
// both chain drives
// ---------------------------------------------------------------------------
const OUT = 70; // each bank's layers move outwards, clear of the split case

for (const [b, side, sx] of BANKS) {
  const id = (stem: string) => `${stem}_${b}`;
  const nth = (stem: string, n: number) => count(n).map((i) => `${stem}_${b}${i}`);
  const label = (partId: string) => ({ label: `${NAME.get(partId)} (${side})` });
  const layer = (z: number, y = 0): Vec3 => [sx * OUT, y, z];
  const camSpin = spin([layout.CAM_AXIS[b][0], layout.CAM_AXIS[b][1], 0], layout.CAM_RATIO);
  const ratio = (layout.IS_RATIO * layout.IS_SPROCKET_TEETH) / IDLER_TEETH;
  const idlerSpin = spin([IDLER[b][0], IDLER[b][1], 0], b === 'L' ? ratio : -ratio);
  const cover = id('chain-cover');

  // cover
  for (const n of nth('chaincover-nut', COVER_NUTS)) add(n, 'chaincover-nut', layer(330), [], { ...label('chaincover-nut'), via: [0, 0, 30] });
  add(cover, 'chain-cover', layer(260), [...nth('chaincover-nut', COVER_NUTS), 'muffler'], { ...label('chain-cover'), via: [0, 0, 45] });
  add(id('chaincover-gasket'), 'chaincover-gasket', layer(225), [cover], { ...label('chaincover-gasket'), via: [0, 0, 35] });

  // tensioner
  for (const n of nth('tensioner-nut', 2)) add(n, 'tensioner-nut', layer(205), [cover], { ...label('tensioner-nut'), via: [0, 0, 40] });
  add(id('tensioner'), 'chain-tensioner', layer(160), nth('tensioner-nut', 2), { ...label('chain-tensioner'), via: [0, 0, 40] });

  // cam sprocket stack
  add(id('cam-nut'), 'cam-nut', layer(228), [cover], { ...label('cam-nut'), spin: camSpin, via: [0, 0, 55] });
  add(id('lock-washer'), 'lock-washer', layer(214), [id('cam-nut')], { ...label('lock-washer'), spin: camSpin, via: [0, 0, 48] });
  add(id('sprocket-pin'), 'sprocket-pin', layer(205), [id('lock-washer')], { ...label('sprocket-pin'), spin: camSpin, via: [0, 0, 35] });
  add(id('cam-sprocket'), 'cam-sprocket', layer(180), [id('sprocket-pin'), id('tensioner')], { ...label('cam-sprocket'), spin: camSpin, via: [0, 0, 30] });
  add(id('chain'), 'timing-chain', layer(180), [id('cam-sprocket'), id('tensioner')], { ...label('timing-chain'), via: [0, 0, 42] });

  // idler and ramps
  add(id('arm-clip'), 'arm-clip', layer(200), [cover], { ...label('arm-clip'), via: [0, 0, 40] });
  add(id('idler-arm'), 'idler-arm', layer(150), [id('arm-clip'), id('chain'), id('tensioner')], { ...label('idler-arm'), via: [0, 0, 35] });
  add(id('idler-sprocket'), 'idler-sprocket', [0, 0, 30], [], { ...label('idler-sprocket'), spin: idlerSpin, carriedBy: id('idler-arm'), fixed: true });
  for (const n of nth('ramp-bolt', 4)) add(n, 'ramp-bolt', layer(200), [id('chain')], { ...label('ramp-bolt'), via: [0, 0, 40] });
  count(2).forEach((k) => add(`chain-ramp_${b}${k}`, 'chain-ramp', layer(140), nth('ramp-bolt', 4).slice(2 * k - 2, 2 * k), { ...label('chain-ramp'), via: [0, 0, 30] }));

  // on the end of the camshaft
  add(id('sprocket-flange'), 'sprocket-flange', layer(155), [id('cam-sprocket')], { ...label('sprocket-flange'), spin: camSpin, via: [0, 0, 40] });
  add(id('sprocket-key'), 'sprocket-key', layer(150, 40), [id('sprocket-flange')], { ...label('sprocket-key'), spin: camSpin, via: [0, 12, 0] });
  add(id('thrust-shim'), 'thrust-shim', layer(138), [id('sprocket-flange')], { ...label('thrust-shim'), spin: camSpin, via: [0, 0, 40] });
  for (const n of nth('thrust-bolt', 3)) add(n, 'thrust-bolt', layer(142), [id('sprocket-flange')], { ...label('thrust-bolt'), via: [0, 0, 28] });
  add(id('thrust-flange'), 'thrust-flange', layer(124), [...nth('thrust-bolt', 3), id('thrust-shim'), id('sprocket-key')], { ...label('thrust-flange'), via: [0, 0, 40] });
  add(id('thrust-gasket'), 'thrust-gasket', layer(110), [id('thrust-flange')], { ...label('thrust-gasket'), via: [0, 0, 36] });

  // the housing: slides outwards off its studs in the crankcase
  // The second bolt (below the camshaft, inboard) is inside the case, behind the chain.
  nth('chaincase-bolt', 4).forEach((n, i) => add(n, 'chaincase-bolt', layer(135), i === 1 ? [cover, id('chain')] : [], { ...label('chaincase-bolt'), via: [0, 0, 35] }));
  nth('chaincase-nut', 4).forEach((n, i) => add(n, 'chaincase-nut', [sx * OUT, i < 2 ? -45 : 45, 90], [cover], { ...label('chaincase-nut'), via: [sx * 18, 0, 0] }));
  add(id('chain-housing'), 'chain-housing', layer(90), [
    ...nth('chaincase-bolt', 4), ...nth('chaincase-nut', 4), id('chain'), id('tensioner'), id('idler-arm'),
    `chain-ramp_${b}1`, `chain-ramp_${b}2`, id('thrust-flange'), `camshaft_${b}`,
  ], { ...label('chain-housing'), via: [sx * 30, 0, 0] });
  add(id('chaincase-gasket'), 'chaincase-gasket', layer(48), [id('chain-housing')], { ...label('chaincase-gasket'), via: [sx * 24, 0, 0] });
}

// ---------------------------------------------------------------------------
// intermediate shaft
// ---------------------------------------------------------------------------
add('intermediate-shaft', 'intermediate-shaft', [0, -170, 0], ['case_R', 'chain_L', 'chain_R'], { spin: shaftSpin, via: [75, 0, 0] });
const onShaft = { carriedBy: 'intermediate-shaft' };
add('is-circlip', 'is-circlip', [0, 0, 105], [], { ...onShaft, spin: shaftSpin });
add('is-sprocket', 'is-sprocket', [0, 0, 75], ['is-circlip'], { ...onShaft, spin: shaftSpin });
add('is-key', 'is-key', [0, 40, 75], ['is-sprocket'], { ...onShaft, spin: shaftSpin, via: [0, 10, 0] });
const SHELLS = ['is-bearing_1L', 'is-bearing_1R', 'is-bearing_2L', 'is-bearing_2R'];
for (const shell of SHELLS) {
  const sx = shell.endsWith('L') ? -1 : 1;
  const where = shell.includes('_1') ? 'flywheel end' : 'pulley end';
  add(shell, 'is-bearing', [sx * 55, 0, 0], ['intermediate-shaft'], { ...onShaft, label: `Shaft bearing shell (${where})` });
}

// ---------------------------------------------------------------------------
// oil pump
// ---------------------------------------------------------------------------
const PUMP_NUTS = ['pump-nut_1', 'pump-nut_2'];
const PUMP_BOLTS = count(4).map((i) => `pump-bolt_${i}`);
const onPump = { carriedBy: 'oil-pump' };
for (const n of PUMP_NUTS) add(n, 'pump-nut', [0, -190, 20], ['case_R'], { via: [75, 0, 30] });
add('oil-pump', 'oil-pump', [0, -190, -90], ['case_R', ...PUMP_NUTS], { via: [75, 0, 0] });
add('oil-pump-drive', 'oil-pump-drive', [0, 0, 80], [], { ...onPump, spin: shaftSpin });
for (const n of PUMP_BOLTS) add(n, 'pump-bolt', [0, 0, -105], [], onPump);
add('pump-cover_front', 'pump-cover', [0, 0, 45], PUMP_BOLTS, { ...onPump, label: 'Oil pump cover (pressure side)' });
add('pump-cover_rear', 'pump-cover', [0, 0, -48], PUMP_BOLTS, { ...onPump, label: 'Oil pump cover (scavenge side)' });
const pumpOpen = ['pump-cover_front', 'pump-cover_rear'];
add('pump-gear_drive', 'pump-gear-drive', [-55, 0, 0], [...pumpOpen, 'oil-pump-drive'], { ...onPump, spin: shaftSpin });
add('pump-gear_idler', 'pump-gear-idler', [55, 0, 0], pumpOpen,
  { ...onPump, spin: spin([PUMP_IDLER[0], PUMP_IDLER[1], 0], -layout.IS_RATIO) });

// ---------------------------------------------------------------------------
// teardown
// ---------------------------------------------------------------------------
const both = (...stems: string[]) => BANKS.flatMap(([b]) => stems.map((s) => `${s}_${b}`));
const bothN = (stem: string, n: number) => BANKS.flatMap(([b]) => count(n).map((i) => `${stem}_${b}${i}`));

step('chain-covers', 610, 'Chain covers', 'Undo the nuts round each cover and draw both covers straight back off their studs.',
  [...bothN('chaincover-nut', COVER_NUTS), ...both('chain-cover', 'chaincover-gasket')]);
step('chain-tensioners', 612, 'Chain tensioners', 'Two nuts each. With the tensioners out, the chains hang slack.',
  [...bothN('tensioner-nut', 2), ...both('tensioner')]);
step('cam-sprockets', 614, 'Cam sprockets and chains',
  'Hold each sprocket, undo the big nut, pull the timing pin and slide the sprocket off. Then open each chain at its joining link and draw it out.',
  both('cam-nut', 'lock-washer', 'sprocket-pin', 'cam-sprocket', 'chain'));
step('cam-flanges', 618, 'Tensioner arms, ramps and cam retainers',
  'Spring off the circlips and slide each arm off its pin, unbolt the guide ramps, draw off the sprocket flanges, keys and shims, then unbolt the plate that holds each camshaft in.',
  [...both('arm-clip', 'idler-arm'), ...bothN('ramp-bolt', 4), ...bothN('chain-ramp', 2),
    ...both('sprocket-flange', 'sprocket-key', 'thrust-shim'), ...bothN('thrust-bolt', 3), ...both('thrust-flange', 'thrust-gasket')]);
step('chain-housings', 632, 'Chain housings', 'On each side, remove the bolts into the cam housing and the four nuts at the crankcase, then pull the housing off its studs.',
  [...bothN('chaincase-bolt', 4), ...bothN('chaincase-nut', 4), ...both('chain-housing', 'chaincase-gasket')]);
step('intermediate-shaft', 820, 'Intermediate shaft', 'With the case open, lift the shaft out of the left half. Take the circlip, sprocket and key off its end and collect the bearing shells, marking each one’s place.',
  ['intermediate-shaft', 'is-circlip', 'is-sprocket', 'is-key', ...SHELLS]);
step('oil-pump', 824, 'Oil pump', 'Undo the two nuts and lift the pump out with its coupling shaft. Draw out its bolts, and the covers and both pairs of gears come apart.',
  [...PUMP_NUTS, 'oil-pump', 'oil-pump-drive', ...PUMP_BOLTS, ...pumpOpen, 'pump-gear_drive', 'pump-gear_idler']);

export const data: ModuleData = { parts, instances, steps };
