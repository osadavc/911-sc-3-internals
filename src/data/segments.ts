// The engine's main pieces: what the list on the left offers, and what glides
// out of the engine as one unit with its own layout intact.
import { CYLINDER } from '../engine/kinematics';
import { INSTANCES, PART, PARTS, type GroupId, type Instance, type Part, type Vec3 } from './parts';

export type SegmentId =
  | 'intake' | 'exhaust' | 'cooling' | 'ignition' | 'bank-left' | 'bank-right' | 'cam-drive' | 'crank' | 'case';

export interface Segment {
  id: SegmentId;
  name: string;
  /** What it does, for the card. */
  about: string;
  /** Where the whole piece goes when taken out, millimetres. */
  offset: Vec3;
  /** Camera [azimuth, polar] that shows it well once it is out. */
  view: [number, number];
  ids: string[];
  /** One entry for each kind of part in it. */
  parts: { part: Part; ids: string[] }[];
}

// Each goes the way that parts it cleanly from the rest, and far enough that
// any two can be out at once without running into each other.
const DEFINED: Omit<Segment, 'ids' | 'parts'>[] = [
  {
    id: 'intake', name: 'Intake and fuel', offset: [0, 340, 0], view: [-0.62, 1.2],
    about: 'Filters and meters the air, and feeds each cylinder its fuel through Bosch K-Jetronic injection.',
  },
  {
    id: 'exhaust', name: 'Exhaust', offset: [0, -270, 0], view: [-0.72, 1.34],
    about: 'Carries the burnt gas back to the muffler. Its heat exchangers also warm the cabin.',
  },
  {
    id: 'cooling', name: 'Fan and cooling', offset: [0, 330, 640], view: [-1.12, 1.16],
    about: 'There is no water: a belt-driven fan blows air down over the finned cylinders and heads.',
  },
  {
    id: 'ignition', name: 'Ignition', offset: [0, 380, -520], view: [-1.05, 1.12],
    about: 'Fires the spark plugs one after another, in the order 1-6-2-4-3-5.',
  },
  {
    id: 'bank-left', name: 'Left cylinder bank', offset: [-400, 0, 0], view: [-0.3, 1.1],
    about: 'Cylinders 1 to 3: barrels, pistons and heads, with the valves and camshaft that let them breathe.',
  },
  {
    id: 'bank-right', name: 'Right cylinder bank', offset: [400, 0, 0], view: [0.3, 1.1],
    about: 'Cylinders 4 to 6: barrels, pistons and heads, with the valves and camshaft that let them breathe.',
  },
  {
    id: 'cam-drive', name: 'Cam drive', offset: [0, 0, 600], view: [-1.2, 1.2],
    about: 'Two chains from the intermediate shaft turn the camshafts at half the speed of the crank.',
  },
  {
    id: 'crank', name: 'Crank, rods and flywheel', offset: [0, 0, -640], view: [-1.15, 1.12],
    about: 'Turns the push of six pistons into rotation, and hands it to the clutch.',
  },
  {
    id: 'case', name: 'Crankcase and oil', offset: [0, -440, -560], view: [-1.1, 1.18],
    about: 'Two halves that hold the crankshaft, with the pump, cooler and strainer of the dry-sump oil system.',
  },
];

const BANKED: GroupId[] = ['cylinder', 'piston', 'head', 'valve-gear', 'cam-box'];
const BY_GROUP: Partial<Record<GroupId, SegmentId>> = {
  intake: 'intake', exhaust: 'exhaust', cooling: 'cooling', ignition: 'ignition',
  'cam-drive': 'cam-drive', rotating: 'crank', flywheel: 'crank', case: 'case',
};

function bankOf(i: Instance): SegmentId {
  const side = i.cyl ? CYLINDER[i.cyl].bank : /_([LR])(?![a-z])/.exec(i.id)?.[1];
  return side === 'L' ? 'bank-left' : 'bank-right';
}

function segmentFor(i: Instance): SegmentId {
  // The plugs are screwed into the heads but belong to the ignition.
  if (i.partId === 'spark-plug') return 'ignition';
  const { group } = PART.get(i.partId)!;
  return BANKED.includes(group) ? bankOf(i) : BY_GROUP[group]!;
}

/** The segment each instance belongs to. */
export const SEGMENT_OF: ReadonlyMap<string, SegmentId> = new Map(INSTANCES.map((i) => [i.id, segmentFor(i)]));

/** Parts of another segment that are mounted on a bank ride out with it. */
const MOUNTED = ['spark-plug', 'return-tube', 'cylinder-deflector'];
export const HOST_OF: ReadonlyMap<string, SegmentId> = new Map(
  INSTANCES.filter((i) => MOUNTED.includes(i.partId)).map((i) => [i.id, bankOf(i)]),
);

/** Only the segments that have something in them. */
export const SEGMENTS: Segment[] = DEFINED.map((def) => {
  const ids = INSTANCES.filter((i) => SEGMENT_OF.get(i.id) === def.id).map((i) => i.id);
  const mine = new Set(ids);
  const parts = PARTS
    .map((part) => ({ part, ids: INSTANCES.filter((i) => i.partId === part.id && mine.has(i.id)).map((i) => i.id) }))
    .filter((p) => p.ids.length);
  return { ...def, ids, parts };
}).filter((s) => s.ids.length);

export const SEGMENT = new Map(SEGMENTS.map((s) => [s.id, s]));
