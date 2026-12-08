// Cam housing, camshaft and valve covers: one set per bank of three.
import layout from '../../generated/layout.json';
import type { Instance, ModuleData, Part, Step, Vec3 } from './types';

const part = (
  id: string, name: string, group: Part['group'], motion: Part['motion'], material: string,
  summary: string, detail: string, facts?: [string, string][],
): Part => ({ id, name, group, motion, material, summary, detail, facts });

const parts: Part[] = [
  part('cam-housing', 'Cam housing', 'cam-box', 'static', 'Cast aluminium', 'One long casting per bank that carries the camshaft and rockers.',
    'It sits across all three heads of a bank. The camshaft runs through bearings in it, and the rocker shafts are held in the walls between.', [['Per engine', '2']]),
  part('camshaft', 'Camshaft', 'valve-gear', 'spin', 'Hardened iron or steel', 'Opens the valves, turning at half crank speed.',
    'One overhead camshaft serves each bank, chain driven from the crank by way of an intermediate shaft. Left and right are different parts, each timed for its own three cylinders.', [['Lobes', '6'], ['Speed', 'half the crank']]),
  part('cam-end-plug', 'Cam bore plug', 'cam-box', 'static', 'Aluminium', 'Closes the end of the cam bore away from the chain.',
    'The other end of the housing is covered by the chain housing.'),
  part('valve-cover', 'Valve cover', 'cam-box', 'static', 'Cast light alloy', 'Closes the cam housing and keeps the oil in.',
    'There is an upper and a lower cover on each bank. Taking them off gives access to the rockers and valve adjusters.'),
  part('valve-cover-gasket', 'Valve cover gasket', 'cam-box', 'static', 'Gasket', 'Seals the cover to the cam housing.',
    'Normally replaced whenever the cover comes off, for instance at a valve adjustment.'),
  part('valve-cover-nut', 'Valve cover nut', 'cam-box', 'static', 'Steel', 'Holds a valve cover down.',
    'Tightened gently: over-tightening can distort the cover and make it leak.'),
  part('cam-housing-nut', 'Cam housing nut', 'cam-box', 'static', 'Steel', 'Holds the cam housing to a head.',
    'Reached from inside the housing, once the camshaft is out of the way.'),
  part('cam-housing-stud', 'Cam housing stud', 'cam-box', 'static', 'Steel', 'Screwed into the head to take the cam housing.',
    'It stays in the head when the housing comes off.'),
];

type Bank = 'L' | 'R';
const BANKS = [['L', 'left', -1], ['R', 'right', 1]] as const;
const COVERS = [['up', 'upper', 1], ['lo', 'lower', -1]] as const;
const COVER_NUTS = 10;
const NUTS = 12; // four per cylinder, numbered along the bank (see cad/parts/cambank.py)
// Bank-local z of the three cylinders, and of the four nuts at each (spec.CAM_NUT_POS).
const CYL_Z = layout.BANK_CYL_Z;
const NUT_YZ = [[1, 1], [1, -1], [-1, 1], [-1, -1]] as const;

const cylinderAt = (bank: Bank, localZ: number) => {
  const z = bank === 'L' ? -localZ : localZ;
  const hit = Object.entries(layout.CYLINDERS).find(([, c]) => c.bank === bank && Math.abs(c.z - z) < 0.01);
  return Number(hit![0]);
};

const instances: Instance[] = [];
const steps: Step[] = [];
const step = (id: string, order: number, title: string, text: string, ids: string[]) => steps.push({ id, order, title, text, instances: ids });

const rockers = (bank: Bank) => CYL_Z.flatMap((z) => ['in', 'ex'].map((s) => `rocker_${s}_c${cylinderAt(bank, z)}`));
const coverNuts = (bank: Bank, v: 'up' | 'lo') => Array.from({ length: COVER_NUTS }, (_, i) => `cover-nut_${v}-${i + 1}_${bank}`);
const housingNuts = (bank: Bank) => Array.from({ length: NUTS }, (_, i) => `cambox-nut_${i + 1}_${bank}`);

for (const [bank, side, sx] of BANKS) {
  const housing = `cam-housing_${bank}`;
  const camshaft = `camshaft_${bank}`;
  const add = (id: string, partId: string, offset: Vec3, blockedBy: string[] = [], extra: Partial<Instance> = {}) => {
    instances.push({ id, partId, offset, blockedBy, ...extra });
  };
  const onHousing = { carriedBy: housing };

  add(housing, 'cam-housing', [sx * 640, 0, 0], [...housingNuts(bank), camshaft, `chain-housing_${bank}`],
    { label: `Cam housing (${side})` });

  // Drawn out lengthways through the chain end, once the drive is off it.
  add(camshaft, 'camshaft', [0, 0, 430], [...rockers(bank), `sprocket-key_${bank}`, `thrust-flange_${bank}`], {
    ...onHousing,
    label: `Camshaft (${side})`,
    spin: { center: [layout.CAM_AXIS[bank][0], 0, 0], axis: [0, 0, 1], ratio: layout.CAM_RATIO },
  });
  add(`cam-end-plug_${bank}`, 'cam-end-plug', [0, 0, -80], [], { ...onHousing, label: `Cam bore plug (${side})` });

  for (let i = 0; i < NUTS; i++) {
    const z = CYL_Z[Math.floor(i / 4)];
    const [sy, sz] = NUT_YZ[i % 4];
    const n = cylinderAt(bank, z);
    // Back off along the stud, then lift out through the open cover face.
    add(`cambox-nut_${i + 1}_${bank}`, 'cam-housing-nut', [sx * 14, sy * 115, sx * sz * 10], [camshaft],
      { ...onHousing, via: [sx * 14, 0, 0], label: `Cam housing nut (cylinder ${n})` });
    add(`cambox-stud_${i + 1}_${bank}`, 'cam-housing-stud', [sx * 36, 0, 0], [],
      { carriedBy: `cylinder-head_c${n}`, fixed: true, label: `Cam housing stud (cylinder ${n})` });
  }

  for (const [v, name, sy] of COVERS) {
    // The heat exchanger sits right under the lower cover.
    const under = v === 'lo' ? [`heat-exchanger_${bank}`] : [];
    coverNuts(bank, v).forEach((id) =>
      add(id, 'valve-cover-nut', [0, sy * 300, 0], under, { ...onHousing, label: `Valve cover nut (${name} ${side})` }));
    add(`valve-cover_${v}_${bank}`, 'valve-cover', [0, sy * 250, 0], coverNuts(bank, v), { ...onHousing, label: `Valve cover (${name} ${side})` });
    add(`cover-gasket_${v}_${bank}`, 'valve-cover-gasket', [0, sy * 195, 0], [`valve-cover_${v}_${bank}`],
      { ...onHousing, label: `Valve cover gasket (${name} ${side})` });
  }
}

const covers = (v: 'up' | 'lo') => BANKS.flatMap(([b]) => [...coverNuts(b, v), `valve-cover_${v}_${b}`, `cover-gasket_${v}_${b}`]);
step('covers-up', 600, 'Upper valve covers', 'Ten nuts each side, then lift off the covers and peel away their gaskets. The intake rockers are underneath.', covers('up'));
step('covers-lo', 602, 'Lower valve covers', 'The same underneath. Expect oil: it collects in the bottom of the cam housings.', covers('lo'));
BANKS.forEach(([b, side], i) => {
  step(`camshaft-${b}`, 630 + i, `Camshaft, ${side} bank`, 'With the sprocket and rockers off, draw the camshaft out lengthways. Its bearings are larger than its lobes, so it slides straight through.',
    [`camshaft_${b}`, `cam-end-plug_${b}`]);
  step(`cam-housing-${b}`, 640 + i, `Cam housing, ${side} bank`, 'Undo the twelve small nuts inside, then draw the housing straight off the three heads.',
    [...housingNuts(b), `cam-housing_${b}`]);
});

export const data: ModuleData = { parts, instances, steps };
