// Valve springs: helical wire with closed, ground ends. The morph target is the
// same wire wound over a shorter length, so its thickness never changes.
import { BufferAttribute, BufferGeometry, CylinderGeometry, Matrix4, Quaternion, Vector3 } from 'three';
import type { Side } from '../data/parts';
import { SCALE, spec } from '../engine/kinematics';

const RADIAL = 12;
const PER_TURN = 44;
/** Turns at each end where the coils close up against the seat. */
const END_TURNS = 0.85;

/** Axial position of the wire centre after `turn` turns, for a spring `length` long. */
function axial(turn: number, total: number, length: number, wire: number) {
  const first = wire * 0.45;
  const last = length - wire * 0.45;
  const closed = wire * 2.02;
  // Pitch ramps smoothly from the closed value to the open value and back.
  const ramp = (t: number) => {
    const edge = Math.min(t, total - t);
    const k = Math.min(1, Math.max(0, (edge - END_TURNS * 0.6) / (END_TURNS * 0.8)));
    return k * k * (3 - 2 * k);
  };
  const steps = 240;
  let openIntegral = 0;
  let partial = 0;
  const h = total / steps;
  for (let i = 0; i < steps; i++) {
    const mid = (i + 0.5) * h;
    const r = ramp(mid);
    openIntegral += r * h;
    if (mid < turn) partial += r * Math.min(h, turn - i * h);
  }
  const open = (last - first - closed * total) / openIntegral + closed;
  return first + closed * turn + (open - closed) * partial;
}

function wirePositions(length: number, mean: number, wire: number, coils: number, handed: number) {
  const total = coils + END_TURNS;
  const rings = Math.ceil(total * PER_TURN) + 1;
  const count = rings * (RADIAL + 1) + 2 * (RADIAL + 2);
  const positions = new Float32Array(count * 3);
  const normals = new Float32Array(count * 3);

  const centres: Vector3[] = [];
  for (let i = 0; i < rings; i++) {
    const turn = (i / (rings - 1)) * total;
    const a = turn * Math.PI * 2 * handed;
    centres.push(new Vector3(axial(turn, total, length, wire), mean * Math.cos(a), mean * Math.sin(a)));
  }

  const tangent = new Vector3();
  const radial = new Vector3();
  const binormal = new Vector3();
  const normal = new Vector3();
  const dir = new Vector3();
  let v = 0;
  const push = (p: Vector3, n: Vector3) => {
    positions.set([p.x * SCALE, p.y * SCALE, p.z * SCALE], v * 3);
    normals.set([n.x, n.y, n.z], v * 3);
    v++;
  };
  const frame = (i: number) => {
    tangent.subVectors(centres[Math.min(rings - 1, i + 1)], centres[Math.max(0, i - 1)]).normalize();
    radial.set(0, centres[i].y, centres[i].z).normalize();
    binormal.crossVectors(tangent, radial).normalize();
    normal.crossVectors(binormal, tangent).normalize();
  };

  const p = new Vector3();
  const n = new Vector3();
  // Ground ends: whatever pokes past either face is flattened onto it.
  const grind = () => {
    if (p.x < 0) { p.x = 0; n.set(-1, 0, 0); }
    if (p.x > length) { p.x = length; n.set(1, 0, 0); }
  };
  for (let i = 0; i < rings; i++) {
    frame(i);
    for (let j = 0; j <= RADIAL; j++) {
      const a = (j / RADIAL) * Math.PI * 2;
      n.copy(normal).multiplyScalar(Math.cos(a)).addScaledVector(binormal, Math.sin(a));
      p.copy(centres[i]).addScaledVector(n, wire);
      grind();
      push(p, n);
    }
  }
  for (const [i, sign] of [[0, -1], [rings - 1, 1]] as const) {
    frame(i);
    dir.copy(tangent).multiplyScalar(sign);
    n.copy(dir);
    p.copy(centres[i]);
    p.x = Math.min(length, Math.max(0, p.x));
    push(p, n);
    for (let j = 0; j <= RADIAL; j++) {
      const a = (j / RADIAL) * Math.PI * 2;
      p.copy(centres[i])
        .addScaledVector(normal, Math.cos(a) * wire)
        .addScaledVector(binormal, Math.sin(a) * wire);
      p.x = Math.min(length, Math.max(0, p.x));
      n.copy(dir);
      push(p, n);
    }
  }
  return { positions, normals, rings };
}

function indices(rings: number) {
  const out: number[] = [];
  const row = RADIAL + 1;
  for (let i = 0; i < rings - 1; i++) {
    for (let j = 0; j < RADIAL; j++) {
      const a = i * row + j;
      const b = a + row;
      out.push(a, a + 1, b, b, a + 1, b + 1);
    }
  }
  const caps = rings * row;
  for (let c = 0; c < 2; c++) {
    const centre = caps + c * (RADIAL + 2);
    for (let j = 0; j < RADIAL; j++) {
      const a = centre + 1 + j;
      if (c === 0) out.push(centre, a + 1, a);
      else out.push(centre, a, a + 1);
    }
  }
  return out;
}

/** Placement of the spring's local frame (axis = +X) in the engine. */
function placement(side: Side) {
  const { face, dir } = spec.SIDES[side];
  const [dx, dy] = dir;
  const s0 = spec.SPRING_S[0];
  return new Matrix4()
    .makeBasis(new Vector3(dx, dy, 0), new Vector3(-dy, dx, 0), new Vector3(0, 0, 1))
    .setPosition((face[0] + dx * s0) * SCALE, (face[1] + dy * s0) * SCALE, face[2] * SCALE);
}

const made = new Map<string, BufferGeometry>();
const once = (key: string, make: () => BufferGeometry) => made.get(key) ?? made.set(key, make()).get(key)!;

/** The four springs of a head, shared by every cylinder. */
export const springGeometry = (kind: 'outer' | 'inner', side: Side) => once(`coil ${kind} ${side}`, () => coil(kind, side));
export const springProxy = (kind: 'outer' | 'inner', side: Side) => once(`proxy ${kind} ${side}`, () => proxy(kind, side));

function coil(kind: 'outer' | 'inner', side: Side): BufferGeometry {
  const { mean_r, wire_r, coils } = spec.SPRINGS[kind];
  const length = spec.SPRING_S[1] - spec.SPRING_S[0];
  const handed = kind === 'outer' ? 1 : -1; // the pair is counter-wound
  const rest = wirePositions(length, mean_r, wire_r, coils, handed);
  const open = wirePositions(length - spec.SIDES[side].lift, mean_r, wire_r, coils, handed);

  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(rest.positions, 3));
  geometry.setAttribute('normal', new BufferAttribute(rest.normals, 3));
  geometry.setIndex(indices(rest.rings));
  const m = placement(side);
  geometry.applyMatrix4(m);

  const target = new BufferGeometry();
  target.setAttribute('position', new BufferAttribute(open.positions, 3));
  target.setAttribute('normal', new BufferAttribute(open.normals, 3));
  target.applyMatrix4(m);
  geometry.morphAttributes.position = [target.getAttribute('position') as BufferAttribute];
  geometry.morphAttributes.normal = [target.getAttribute('normal') as BufferAttribute];
  geometry.morphTargetsRelative = false;
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}

/** A plain cylinder standing in for the coil when picking: gaps would be fiddly. */
function proxy(kind: 'outer' | 'inner', side: Side): BufferGeometry {
  const { mean_r, wire_r } = spec.SPRINGS[kind];
  const length = spec.SPRING_S[1] - spec.SPRING_S[0];
  const r = (mean_r + wire_r) * SCALE;
  const geometry = new CylinderGeometry(r, r, length * SCALE, 20, 1, false);
  geometry.applyQuaternion(new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), new Vector3(1, 0, 0)));
  geometry.translate((length / 2) * SCALE, 0, 0);
  geometry.applyMatrix4(placement(side));
  geometry.computeBoundingBox();
  geometry.computeBoundingSphere();
  return geometry;
}
