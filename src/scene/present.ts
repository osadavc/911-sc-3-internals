// Where parts go when they are taken out on their own: clear of the engine, to
// the side you are looking from, against the plain page, and large enough to see.
import { Box3, Matrix4, Vector3 } from 'three';
import type { Model, Rig } from './model';

/** The view a part was asked for from, which decides where it goes. */
export interface Eye { right: Vector3; up: Vector3; back: Vector3; distance: number }

/** Written on the rig that was taken out; whatever is mounted on it comes along. */
export interface Present {
  /** Rest-pose middle and size of all that travels together. */
  anchor: Vector3;
  size: Vector3;
  /** Where that middle is headed, and where it is aimed on the way there. */
  goal: Vector3;
  dest: Vector3;
  /** How many times larger than life it is shown. */
  scale: number;
}

export interface Surroundings {
  /** Width over height of the clear part of the screen. */
  aspect: number;
  floor: number;
  /** How far a part is from where it is assembled, once everything has arrived, scene units. */
  offset(rig: Rig, out: Vector3): Vector3;
  hidden(rig: Rig): boolean;
}

/** One click's worth of parts. */
export interface Batch {
  rigs: Rig[];
  /** The view it is placed for, and the middle of the engine it is placed round. */
  eye: Eye;
  centre: Vector3;
  /** How far the view has turned since, radians, and for how long it has been still. */
  turned: number;
  still: number;
}

interface Rect { x0: number; y0: number; x1: number; y1: number }
const overlaps = (a: Rect, b: Rect) => a.x0 < b.x1 && a.x1 > b.x0 && a.y0 < b.y1 && a.y1 > b.y0;
const within = (v: number, lo: number, hi: number) => (lo > hi ? (lo + hi) / 2 : Math.min(hi, Math.max(lo, v)));
const halfAlong = (size: Vector3, axis: Vector3) => (Math.abs(axis.x) * size.x + Math.abs(axis.y) * size.y + Math.abs(axis.z) * size.z) / 2;

const basis = (eye: Eye) => new Matrix4().makeBasis(eye.right, eye.up, eye.back);
/** Once the view has turned this far, what is out settles again beside the engine. */
const SETTLE_ANGLE = 0.2;

/** The least a part measures on screen, in scene units at the engine's distance. */
const LEGIBLE = 1.5;
const MOST_ENLARGED = 12;

// Every direction out of a cube: faces, edges and corners.
const DIRECTIONS = [-1, 0, 1].flatMap((x) => [-1, 0, 1].flatMap((y) => [-1, 0, 1].map((z) => new Vector3(x, y, z)))).filter((d) => d.lengthSq() > 0);
const extremes = new WeakMap<Rig, Vector3[]>();

/** A few points that reach as far as the part does, which its box overstates. */
function reachOf(rig: Rig): Vector3[] {
  let points = extremes.get(rig);
  if (points) return points;
  const best = DIRECTIONS.map(() => ({ far: -Infinity, at: new Vector3() }));
  const v = new Vector3();
  for (const { geometry, rest } of rig.shapes) {
    const position = geometry.getAttribute('position');
    const stride = Math.max(1, Math.floor(position.count / 200));
    for (let i = 0; i < position.count; i += stride) {
      v.fromBufferAttribute(position, i).applyMatrix4(rest);
      DIRECTIONS.forEach((direction, k) => {
        const far = v.dot(direction);
        if (far > best[k].far) {
          best[k].far = far;
          best[k].at.copy(v);
        }
      });
    }
  }
  const seen = new Set<string>();
  points = best.map((b) => b.at).filter((p) => {
    const key = p.toArray().join();
    return !seen.has(key) && !!seen.add(key);
  });
  extremes.set(rig, points);
  return points;
}

/** Works these out while little else is going on, so the first part comes out without a pause. */
export function prepareReach(model: Model): () => void {
  let next = 0;
  let handle = 0;
  const work = () => {
    const until = performance.now() + 5;
    while (next < model.rigs.length && performance.now() < until) reachOf(model.rigs[next++]);
    if (next < model.rigs.length) handle = window.setTimeout(work, 40);
  };
  handle = window.setTimeout(work, 40);
  return () => window.clearTimeout(handle);
}

export class Presenter {
  batches: Batch[] = [];
  /** Goes up whenever what was already out is given new places. */
  version = 0;
  private context = '';

  constructor(private readonly model: Model) {}

  /** The leads of a batch: those not already riding on another in it. */
  leads(batch: Batch) {
    return batch.rigs.filter((r) => !r.carriers.slice(1).some((c) => batch.rigs.includes(c)));
  }

  /**
   * Places what has just been taken out, and keeps all that is out beside the
   * engine as the view turns. `context` names whatever else could be in the way;
   * when it changes, everything is placed again.
   */
  update(dt: number, pulled: ReadonlySet<string>, context: string, eye: () => Eye, around: Surroundings) {
    for (const batch of this.batches) batch.rigs = batch.rigs.filter((r) => pulled.has(r.id));
    this.batches = this.batches.filter((b) => b.rigs.length);
    const known = new Set(this.batches.flatMap((b) => b.rigs.map((r) => r.id)));
    const added = [...pulled].flatMap((id) => (known.has(id) ? [] : (this.model.byId.get(id) ?? [])));
    let changed = context !== this.context && this.batches.length > 0;
    this.context = context;
    if (!added.length && !this.batches.length) return;

    const now = eye();
    for (const batch of this.batches) {
      this.follow(batch, now, dt);
      // Soon after the view comes to rest, or now and then while it keeps turning.
      if (batch.turned > SETTLE_ANGLE && (batch.still > 0.2 || batch.turned > 4 * SETTLE_ANGLE)) changed = true;
    }
    if (!added.length && !changed) return;

    const points = this.engine(pulled, around);
    if (changed) {
      this.version++;
      this.batches.forEach((batch, i) => {
        batch.eye = now;
        this.place(batch, this.batches.slice(0, i), points, around);
      });
    }
    if (added.length) {
      const batch: Batch = { rigs: added, eye: now, centre: new Vector3(), turned: 0, still: 0 };
      this.place(batch, this.batches, points, around);
      this.batches.push(batch);
    }
  }

  /** Turns a batch with the view, so that it never ends up behind the engine. */
  private follow(batch: Batch, now: Eye, dt: number) {
    const angle = Math.max(batch.eye.back.angleTo(now.back), batch.eye.right.angleTo(now.right));
    if (angle < 5e-4) {
      batch.still += dt;
      return;
    }
    const turn = basis(now).multiply(basis(batch.eye).transpose());
    for (const { present } of this.leads(batch)) {
      if (!present) continue;
      for (const p of [present.goal, present.dest]) p.sub(batch.centre).applyMatrix4(turn).add(batch.centre);
    }
    batch.eye = now;
    batch.turned += angle;
    batch.still = 0;
  }

  /** The outermost points of everything that is staying where it is. */
  private engine(pulled: ReadonlySet<string>, around: Surroundings): Vector3[] {
    const points: Vector3[] = [];
    const at = new Vector3();
    for (const rig of this.model.rigs) {
      if (around.hidden(rig) || rig.carriers.some((c) => pulled.has(c.id))) continue;
      around.offset(rig, at);
      for (const p of reachOf(rig)) points.push(p.clone().add(at));
    }
    return points;
  }

  private place(batch: Batch, others: Batch[], points: Vector3[], around: Surroundings) {
    const { right, up, back, distance } = batch.eye;
    const centre = new Box3().setFromPoints(points).getCenter(batch.centre);
    batch.turned = batch.still = 0;
    const rel = new Vector3();
    /** How much nearer things look at a depth `z` towards the eye. */
    const nearness = (z: number) => distance / Math.max(distance - z, distance * 0.25);
    /** A point as it appears, measured on the plane through the engine's middle. */
    const seen = (p: Vector3) => {
      rel.subVectors(p, centre);
      const z = rel.dot(back);
      const k = nearness(z);
      return { x: rel.dot(right) * k, y: rel.dot(up) * k, z };
    };
    const grow = (r: Rect, x: number, y: number) => {
      r.x0 = Math.min(r.x0, x);
      r.x1 = Math.max(r.x1, x);
      r.y0 = Math.min(r.y0, y);
      r.y1 = Math.max(r.y1, y);
    };
    const nothing = (): Rect => ({ x0: Infinity, y0: Infinity, x1: -Infinity, y1: -Infinity });

    const engine = nothing();
    let front = 0;
    for (const p of points) {
      const s = seen(p);
      grow(engine, s.x, s.y);
      front = Math.max(front, s.z);
    }
    // What is already out has its place.
    const taken = others.map((other) => {
      const rect = nothing();
      const corner = new Vector3();
      for (const { present } of this.leads(other)) {
        if (!present) continue;
        for (let i = 0; i < 8; i++) {
          const { goal, size, scale } = present;
          corner.set(i & 1 ? 1 : -1, i & 2 ? 1 : -1, i & 4 ? 1 : -1).multiply(size).multiplyScalar(scale / 2).add(goal);
          const s = seen(corner);
          grow(rect, s.x, s.y);
        }
      }
      return rect;
    });

    const items = this.leads(batch).map((lead) => {
      const box = new Box3();
      for (const rig of this.model.rigs) if (rig.carriers.includes(lead)) box.union(rig.box);
      const anchor = box.getCenter(new Vector3());
      return { lead, anchor, size: box.getSize(new Vector3()), socket: around.offset(lead, new Vector3()).add(anchor) };
    });

    // Several copies stand in a small block of their own.
    const w = 2 * Math.max(...items.map((i) => halfAlong(i.size, right)));
    const h = 2 * Math.max(...items.map((i) => halfAlong(i.size, up)));
    const gap = Math.max(w, h) * 0.22;
    const cols = Math.max(1, Math.min(items.length, Math.round(Math.sqrt((items.length * (h + gap)) / (w + gap)))));
    const rows = Math.ceil(items.length / cols);
    const blockW = cols * w + (cols - 1) * gap;
    const blockH = rows * h + (rows - 1) * gap;

    // Forward, to the side the viewer is on.
    const depth = front * 0.75 + 0.3;
    const near = nearness(depth);
    // Small things are shown larger, but never as big as the engine.
    const scale = Math.max(1, Math.min(
      MOST_ENLARGED,
      LEGIBLE / (Math.max(w, h) * near),
      (0.4 * (engine.x1 - engine.x0)) / (blockW * near),
      (0.9 * (engine.y1 - engine.y0)) / (blockH * near),
    ));
    const halfW = (blockW * scale * near) / 2;
    const halfH = (blockH * scale * near) / 2;

    // Beside the engine, or above it: wherever the camera has to give up least,
    // and on the side its socket is.
    const socket = items.reduce((sum, item) => sum.add(item.socket), new Vector3()).divideScalar(items.length);
    const from = seen(socket);
    // One that is out already moves no further than it has to.
    const here = items.every((item) => item.lead.present && item.lead.pull.x > 0.5)
      ? seen(items.reduce((sum, item) => sum.add(item.lead.present!.goal), new Vector3()).divideScalar(items.length))
      : null;
    const clear = 0.03 * (engine.x1 - engine.x0) + 0.25;
    const need = (r: Rect) => Math.max((r.x1 - r.x0) / around.aspect, r.y1 - r.y0);
    const whole = need(engine);
    let best = { x: engine.x1 + clear + halfW, y: from.y, cost: Infinity };
    const consider = (x: number, y: number, penalty: number) => {
      const rect = { x0: x - halfW, x1: x + halfW, y0: y - halfH, y1: y + halfH };
      if (taken.some((t) => overlaps(rect, t))) return;
      const frame = { ...engine };
      grow(frame, rect.x0, rect.y0);
      grow(frame, rect.x1, rect.y1);
      const stray = here ? 0.4 * Math.hypot(x - here.x, y - here.y) : 0.05 * Math.hypot(x - from.x, y - from.y);
      const cost = need(frame) / whole + stray / whole + penalty;
      if (cost < best.cost) best = { x, y, cost };
    };
    for (const step of [0, 1, -1, 2, -2, 3, -3, 4, -4]) {
      const y = within(from.y, engine.y0 + halfH, engine.y1 - halfH) + step * (2 * halfH + 0.2);
      const x = within(from.x, engine.x0 + halfW, engine.x1 - halfW) + step * (2 * halfW + 0.2);
      const far = Math.abs(step) * 0.01;
      consider(engine.x1 + clear + halfW, y, far);
      consider(engine.x0 - clear - halfW, y, far);
      consider(x, engine.y1 + clear + halfH, far);
      // Below is where the floor is.
      consider(x, engine.y0 - clear - halfH, far + 0.25);
    }
    if (!Number.isFinite(best.cost)) best.x = Math.max(engine.x1, ...taken.map((t) => t.x1)) + clear + halfW;

    const middle = centre.clone().addScaledVector(right, best.x / near).addScaledVector(up, best.y / near).addScaledVector(back, depth);
    const goals = items.map((_, i) => {
      const col = i % cols;
      const row = Math.floor(i / cols);
      return middle.clone()
        .addScaledVector(right, (col - (cols - 1) / 2) * (w + gap) * scale)
        .addScaledVector(up, ((rows - 1) / 2 - row) * (h + gap) * scale);
    });
    const lowest = Math.min(...goals.map((goal, i) => goal.y - (items[i].size.y * scale) / 2));
    const lift = Math.max(0, around.floor + 0.06 - lowest);
    items.forEach(({ lead, anchor, size }, i) => {
      const goal = goals[i];
      goal.y += lift;
      // One already on its way glides to its new place.
      const dest = lead.present && lead.pull.x > 0.05 ? lead.present.dest : goal.clone();
      lead.present = { anchor, size, goal, dest, scale };
    });
  }
}
