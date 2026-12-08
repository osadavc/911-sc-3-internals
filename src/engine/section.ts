// Where the cutaway slices. store.cut is in millimetres along the crank: what
// lies beyond it is taken away. The cut is stepped, because the banks are
// staggered: `cut` is the right bank's plane and the left bank's sits one
// stagger further back, so an opposed pair is sectioned together.
import layout from '../generated/layout.json';
import { CYLINDER } from './kinematics';

export const CUT_RANGE: [number, number] = [-100, 500];
/** Through cylinders 1 and 4. */
export const CUT_START = CYLINDER[4].z;
/** How far the left bank's plane lies behind the right's, mm. */
export const CUT_STEP = layout.STAGGER;

export const planeOf = (bank: 'L' | 'R', cut: number) => (bank === 'L' ? cut - CUT_STEP : cut);

/** True when the cut passes through a cylinder's bore, so its insides show. */
export const sectioned = (cyl: number, cut: number) => Math.abs(planeOf(CYLINDER[cyl].bank, cut) - CYLINDER[cyl].z) < 46;
