// Motion of the mechanism. phi = crank angle in degrees; one cycle is 0..720,
// with 0 = TDC at the start of the intake stroke of the cylinder in question.
// Cylinder geometry is authored in that pose, so motionMatrix(..., 0) is the
// identity. In the engine each cylinder runs at its own localPhi().
import { Matrix4, Vector3 } from 'three';
import type { Instance, Motion, Side } from '../data/parts';
import layout from '../generated/layout.json';
import spec from '../generated/spec.json';

export { spec };
/** Scene units per millimetre (the GLB is exported at this scale). */
export const SCALE = 0.01;

const D = Math.PI / 180;
const R = spec.CRANK_R;
const L = spec.ROD_L;

export const wrap = (phi: number) => ((phi % 720) + 720) % 720;

export const pinX = (phi: number) => R * Math.cos(phi * D) + Math.sqrt(L * L - (R * Math.sin(phi * D)) ** 2);

export function valveLift(side: Side, phi: number): number {
  const s = spec.SIDES[side];
  const p = wrap(phi - s.open);
  const duration = s.close - s.open;
  return p < duration ? s.lift * Math.sin((Math.PI * p) / duration) ** 2 : 0;
}

/** Rocker rotation about +Z in radians. */
export const rockerAngle = (side: Side, phi: number) =>
  ((side === 'in' ? 1 : -1) * valveLift(side, phi)) / spec.derived[side].armValve;

export type Stroke = 'intake' | 'compression' | 'power' | 'exhaust';
export const strokeAt = (phi: number): Stroke =>
  (['intake', 'compression', 'power', 'exhaust'] as const)[Math.floor(wrap(phi) / 180)];

const scratch = new Matrix4();

function rotateAbout(out: Matrix4, x: number, y: number, angle: number) {
  out.makeTranslation(x * SCALE, y * SCALE, 0);
  out.multiply(scratch.makeRotationZ(angle));
  out.multiply(scratch.makeTranslation(-x * SCALE, -y * SCALE, 0));
  return out;
}

/**
 * Transform (scene units, one cylinder's own frame) taking rest-pose geometry
 * to its pose at phi. `sense` is which way the crankpin goes round in that
 * frame. Springs are not handled here: use springCompression().
 */
export function motionMatrix(motion: Motion, side: Side | undefined, phi: number, out = new Matrix4(), sense = 1): Matrix4 {
  switch (motion) {
    case 'rod': {
      const cx = R * Math.cos(phi * D);
      const cy = sense * R * Math.sin(phi * D);
      const beta = Math.atan2(-cy, pinX(phi) - cx);
      out.makeTranslation(cx * SCALE, cy * SCALE, 0);
      out.multiply(scratch.makeRotationZ(beta));
      return out.multiply(scratch.makeTranslation(-R * SCALE, 0, 0));
    }
    case 'piston':
      return out.makeTranslation((pinX(phi) - spec.PIN_X_TDC) * SCALE, 0, 0);
    case 'rocker': {
      if (!side) return out.identity();
      const [px, py] = spec.SIDES[side].pivot;
      return rotateAbout(out, px, py, rockerAngle(side, phi));
    }
    case 'valve': {
      if (!side) return out.identity();
      const lift = valveLift(side, phi) * SCALE;
      const [dx, dy, dz] = spec.SIDES[side].dir;
      return out.makeTranslation(-dx * lift, -dy * lift, -dz * lift);
    }
    default:
      return out.identity();
  }
}

/** 0 = closed (rest length), 1 = fully open (shortest). */
export const springCompression = (side: Side, phi: number) => valveLift(side, phi) / spec.SIDES[side].lift;

export const valveAxis = (side: Side) => new Vector3(...(spec.SIDES[side].dir as [number, number, number]));

// --- the six cylinders -------------------------------------------------------

export interface Cylinder { bank: 'L' | 'R'; z: number; fire: number }
/** Where the six sit and when they fire (cad/layout.py). */
export const CYLINDER = layout.CYLINDERS as unknown as Record<number, Cylinder>;

/** A cylinder's own cycle angle at crank angle phi; without one, phi itself. */
export const localPhi = (cyl: number | undefined, phi: number) =>
  (cyl === undefined ? wrap(phi) : wrap(phi - CYLINDER[cyl].fire + 360));

/** Cylinder frame -> engine frame, scene units: the left bank is turned round. */
export function cylinderMatrix(cyl: number, out = new Matrix4()): Matrix4 {
  const { bank, z } = CYLINDER[cyl];
  if (bank === 'L') out.makeRotationY(Math.PI);
  else out.identity();
  return out.setPosition(0, 0, z * SCALE);
}

const to = new Matrix4();
const from = new Matrix4();
const axis = new Vector3();

/**
 * Where a catalogue instance is at crank angle phi: the transform from its
 * modelled position to its posed one, in the model's frame. For parts that
 * live in a cylinder this mirrors pose() in cad/engine.py.
 */
export function poseMatrix(motion: Motion, inst: Pick<Instance, 'side' | 'cyl' | 'spin'>, phi: number, out = new Matrix4()): Matrix4 {
  if (motion === 'spin') {
    if (!inst.spin) return out.identity();
    const [x, y, z] = inst.spin.center;
    out.makeRotationAxis(axis.fromArray(inst.spin.axis).normalize(), inst.spin.ratio * phi * D);
    out.premultiply(to.makeTranslation(x * SCALE, y * SCALE, z * SCALE));
    return out.multiply(from.makeTranslation(-x * SCALE, -y * SCALE, -z * SCALE));
  }
  const n = inst.cyl;
  if (n === undefined) return motionMatrix(motion, inst.side, phi, out);
  if (motion === 'static' || motion === 'spring') return out.identity();
  motionMatrix(motion, inst.side, localPhi(n, phi), out, CYLINDER[n].bank === 'L' ? 1 : -1);
  cylinderMatrix(n, to);
  return out.premultiply(to).multiply(from.copy(to).invert());
}
