// The per-frame heart of the scene. Reads the store, advances the crank, and
// writes every part's pose, highlight, ghosting and cut. No React state here.
import { Box3, Color, Matrix4, Quaternion, Vector3, Vector4, type Intersection, type Raycaster } from 'three';
import type { Vec3 } from '../data/parts';
import { Presenter, type Eye } from './present';
import { SEGMENT, SEGMENTS, type SegmentId } from '../data/segments';
import { CYLINDER, localPhi, poseMatrix, SCALE, springCompression, wrap } from '../engine/kinematics';
import { planeOf } from '../engine/section';
import { offsetOf } from '../engine/travel';
import { clock, type AppState } from '../state/store';
import { computeLayout, type Layout } from './layout';
import { NO_CUT } from './materials';
import { bodyMaterial, type Draw, type Model, type Rig } from './model';
import { BACKGROUND, forDisplay, HOVER, LAYER_OUTLINE, LAYER_PART, SELECT } from './theme';
import { clamp, damp, easeInOut, reducedMotion, smoothstep, stepSpring, type SpringState } from './util';

/** What a frame's styling depends on, worked out once for every rig. */
interface Mood {
  only: SegmentId | null;
  /** The segment that is out and selected, to be outlined. */
  segment: SegmentId | null;
}

const LAYOUT_SECONDS = 1.15;
/** How far the engine is washed into the page behind a part just taken out of it. */
const DIM = 0.62;
/** Past this many parts, whole systems change at once and fade in as one. */
const BIG = 160;
const colors = { select: new Color(SELECT), hover: new Color(HOVER) };
const page = forDisplay(BACKGROUND);
/** Glass tints as [edge, body]. Behind a segment shown alone, only a faint drawing. */
const glass = {
  xray: [new Color('#5d6475'), forDisplay('#e6e8ee')],
  behind: [new Color('#a8a7b1'), page],
  /** The same for a big engine, where hundreds of drawings lie over each other. */
  faint: [new Color('#c3c2cc'), page],
  /** Fainter still, behind a part just taken out. */
  hushed: [new Color('#d4d3da'), page],
  hover: [new Color('#2a2d36'), forDisplay('#dcdee6')],
  select: [new Color(SELECT), forDisplay('#f3d3d1')],
} as const;

/** The size in pixels of the view the interface leaves clear. */
export interface Area { w: number; h: number }

/** A group of parts out on their own: where they came from and where they are now. */
export interface Tether {
  sockets: Vector3[];
  at: Vector3;
  radius: number;
  scale: number;
  amount: number;
  selected: boolean;
}

export class Stage {
  layout: Layout | null = null;
  /** Set whenever something that casts a shadow has moved. */
  shadowsDirty = true;
  /** Set when the outline of what stands over the floor may have changed. */
  floorDirty = true;
  /** True while parts are travelling. */
  moving = true;
  readonly big: boolean;
  /** 0..1: the engine stepping back behind a part just taken out. */
  dim = 0;
  private readonly presenter: Presenter;
  /** The ids on the flat lay when it is of one segment. */
  private table: ReadonlySet<string> | null = null;
  /** Seconds since the table was last set out. */
  private laid = 0;
  private time = 0;
  /** Crank angle without the wrap at 720, so odd gear ratios never jump. */
  private angle = clock.phi;
  /** The cut plane (right bank), scene units. */
  private sweep: number;
  private pulled: ReadonlySet<string> = new Set();
  private wasLayout = false;
  private layoutOf: SegmentId | null = null;
  private layoutAspect = 0;
  /** How far out each segment is, 0..1. */
  private readonly segments = new Map<SegmentId, SpringState>(SEGMENTS.map((s) => [s.id, { x: 0, v: 0 }]));

  private readonly pose = new Matrix4();
  private readonly work = new Matrix4();
  private readonly point = new Vector3();
  private readonly turn = new Quaternion();
  private readonly one = new Vector3(1, 1, 1);
  private readonly mm: Vec3 = [0, 0, 0];
  private readonly from = new Vector3();
  private readonly bend = new Vector3();
  private readonly grow = new Vector3();
  private readonly middle = new Vector3();
  private readonly tint: [Color, Color] = [new Color(), new Color()];
  private readonly motion = new Matrix4();
  private readonly pin = new Vector3();
  /** Where the middle of the part last located by `where` is, if it is out. */
  private readonly carried = new Vector3();
  private readonly spot = new Vector3();

  private state!: AppState;
  private readonly now = {
    explode: (id: string) => this.model.byId.get(id)?.amount.x ?? 0,
    spread: (id: string) => this.model.byId.get(id)?.spread.x ?? 0,
    segment: (id: SegmentId) => this.segments.get(id)!.x,
    pull: (rig: Rig) => rig.pull.x,
  };
  /** The same, once everything has arrived. */
  private readonly goal = {
    explode: (id: string) => {
      const rig = this.model.byId.get(id);
      return rig ? this.goalOf(rig, this.state) : 0;
    },
    spread: (id: string) => {
      const rig = this.model.byId.get(id);
      return rig ? this.explodedBy(rig, this.state) : 0;
    },
    segment: (id: SegmentId) => (this.state.out.has(id) ? 1 : 0),
    pull: (rig: Rig) => (this.state.pulled.has(rig.id) ? 1 : 0),
  };

  constructor(readonly model: Model, state: AppState) {
    this.state = state;
    this.pulled = state.pulled;
    this.big = model.rigs.length > BIG;
    this.presenter = new Presenter(model);
    this.sweep = model.farCut;
    for (const [id, spring] of this.segments) spring.x = this.goal.segment(id);
    for (const rig of model.rigs) {
      rig.amount.x = this.goalOf(rig, state);
      rig.spread.x = this.explodedBy(rig, state);
      // Opening flourish: the parts settle into place, innermost first.
      if (!reducedMotion()) {
        if (rig.inst.explodeTo) rig.spread.x = Math.max(rig.spread.x, 0.24);
        else rig.amount.x = Math.max(rig.amount.x, 0.24);
        rig.hold = 0.45 + (1 - rig.order) * 0.5;
      }
    }
  }

  /** The explode slider as it moves a part along its own travel. */
  private goalOf(rig: Rig, state: AppState): number {
    // With its own exploded position, its travel stays unused (see offsetOf).
    return rig.inst.explodeTo ? 0 : this.explodedBy(rig, state);
  }

  /** The explode slider as this part feels it: later parts start later. */
  private explodedBy(rig: Rig, state: AppState): number {
    const lead = rig.order * 0.3;
    return smoothstep(lead, lead + 0.7, state.explode);
  }

  /** How far the explode slider and its segment have carried a part, mm, into `this.mm`. */
  /** The hover came from a name in the interface. */
  private byName = false;

  private shift(rig: Rig, at: Stage['now']) {
    const { mm } = this;
    offsetOf(rig.id, at.explode, mm, at.spread);
    // Its segment carries it bodily, so the segment keeps its own layout.
    const own = at.segment(rig.seg);
    const { offset } = SEGMENT.get(rig.seg)!;
    for (let k = 0; k < 3; k++) mm[k] += offset[k] * own;
    if (rig.host) {
      const ride = at.segment(rig.host) * (1 - clamp(own));
      const host = SEGMENT.get(rig.host)!.offset;
      for (let k = 0; k < 3; k++) mm[k] += host[k] * ride;
    }
    return mm;
  }

  /** Where a part is: enlarged about the origin by the result, then moved by `out`. */
  private where(rig: Rig, at: Stage['now'], out: Vector3): number {
    const mm = this.shift(rig, at);
    out.set(mm[0] * SCALE, mm[1] * SCALE, mm[2] * SCALE);
    let scale = 1;
    // Taken out by itself, or riding on something that was: outermost first.
    for (let i = rig.carriers.length - 1; i >= 0; i--) {
      const carrier = rig.carriers[i];
      const { present, inst } = carrier;
      const a = at.pull(carrier);
      if (!present || Math.abs(a) < 1e-4) continue;
      const from = this.from.copy(present.anchor).multiplyScalar(scale).add(out);
      // It leaves the way it really comes off, then swings out to its place.
      const bend = this.bend.set(...(inst.via ?? inst.offset)).multiplyScalar(inst.via ? SCALE * 2 : SCALE).clampLength(0, 3).add(from);
      const b = 1 - a;
      from.multiplyScalar(b * b).addScaledVector(bend, 2 * a * b).addScaledVector(at === this.goal ? present.goal : present.dest, a * a);
      scale += (present.scale - scale) * smoothstep(0.2, 1, a);
      this.carried.copy(from);
      // Out here its middle stays put: the crank may turn it, but its travel is not enlarged.
      let { anchor } = present;
      if (carrier.part.motion !== 'static') {
        const posed = this.pin.copy(anchor).applyMatrix4(poseMatrix(carrier.part.motion, inst, this.angle, this.motion));
        anchor = posed.sub(anchor).multiplyScalar(smoothstep(0, 0.4, a)).add(anchor);
      }
      out.copy(from).addScaledVector(anchor, -scale);
    }
    return scale;
  }

  private watch(dt: number, state: AppState, area: Area, eye: () => Eye) {
    if (!state.layout) {
      const context = `${[...state.out].join()}|${[...state.hidden].join()}|${Math.round(state.explode * 50)}`;
      this.presenter.update(dt, state.pulled, context, eye, {
        aspect: area.w / area.h,
        floor: this.model.floorY,
        offset: (rig, out) => {
          const mm = this.shift(rig, this.goal);
          return out.set(mm[0] * SCALE, mm[1] * SCALE, mm[2] * SCALE);
        },
        hidden: (rig) => state.hidden.has(rig.seg) || (!!rig.host && state.hidden.has(rig.host)),
      });
    }
    if (state.pulled !== this.pulled) {
      const changed = this.model.rigs.filter((r) => state.pulled.has(r.id) !== this.pulled.has(r.id));
      // A row of copies leaves one after another.
      const step = reducedMotion() ? 0 : Math.min(0.05, 0.5 / Math.max(1, changed.length - 1));
      changed.sort((a, b) => a.order - b.order).forEach((rig, i) => { rig.hold = i * step; });
      this.pulled = state.pulled;
    }
    const aspect = area.w / area.h;
    const entering = state.layout && !this.wasLayout;
    const reshaped = state.layout && Math.abs(Math.log(aspect / this.layoutAspect)) > 0.18;
    if (state.layout && (entering || reshaped || state.layoutOf !== this.layoutOf)) {
      this.layoutAspect = aspect;
      this.layoutOf = state.layoutOf;
      this.table = state.layoutOf ? new Set(SEGMENT.get(state.layoutOf)!.ids) : null;
      this.layout = computeLayout(this.model, area, this.table);
      this.laid = 0;
    }
    if (state.layout !== this.wasLayout) {
      for (const rig of this.model.rigs) {
        const queue = state.layout ? rig.order : 1 - rig.order;
        rig.layHold = reducedMotion() ? 0 : queue * 0.45;
      }
      this.wasLayout = state.layout;
    }
  }

  update(dt: number, state: AppState, area: Area, eye: () => Eye) {
    this.state = state;
    this.time += dt;
    this.laid += dt;
    this.watch(dt, state, area, eye);
    if (state.running && !state.layout) clock.phi = wrap(clock.phi + 6 * state.speed * dt);
    // Follow the clock the short way round; the interface may scrub it too.
    this.angle = !state.running && clock.phi === 0 ? 0 : this.angle + wrap(clock.phi - this.angle + 360) - 360;
    this.advance(dt, state);
    this.place(dt, state);
    this.style(dt, state);
  }

  private advance(dt: number, state: AppState) {
    const calm = reducedMotion();
    for (const [id, spring] of this.segments) stepSpring(spring, this.goal.segment(id), dt, calm ? 45 : 6.4, 1);
    for (const rig of this.model.rigs) {
      if (rig.hold > 0) {
        rig.hold -= dt;
        continue;
      }
      stepSpring(rig.pull, this.goal.pull(rig), dt, calm ? 45 : 5.6, calm ? 1 : 0.92);
      rig.present?.dest.lerp(rig.present.goal, calm ? 1 : 1 - Math.exp(-7 * dt));
      stepSpring(rig.amount, this.goalOf(rig, state), dt, calm ? 45 : 9.5, calm ? 1 : 0.82);
      if (rig.inst.explodeTo) stepSpring(rig.spread, this.explodedBy(rig, state), dt, calm ? 45 : 9.5, calm ? 1 : 0.82);
    }
  }

  private place(dt: number, state: AppState) {
    const phi = state.layout ? 0 : this.angle;
    let moved = false;
    for (const rig of this.model.rigs) {
      const size = this.where(rig, this.now, this.point);
      const slid = this.point.distanceToSquared(rig.offset) > 1e-8 || size !== rig.size || rig.lay > 0;
      rig.offset.copy(this.point);
      rig.size = size;
      poseMatrix(rig.part.motion, rig.inst, phi, this.pose);
      if (size !== 1) for (const k of [0, 1, 2, 4, 5, 6, 8, 9, 10, 12, 13, 14]) this.pose.elements[k] *= size;
      this.pose.elements[12] += rig.offset.x;
      this.pose.elements[13] += rig.offset.y;
      this.pose.elements[14] += rig.offset.z;

      const goal = state.layout && (!this.table || this.table.has(rig.id)) ? 1 : 0;
      if (rig.layHold > 0) rig.layHold -= dt;
      else if (rig.lay !== goal) {
        const step = reducedMotion() ? 1 : dt / LAYOUT_SECONDS;
        rig.lay = goal > rig.lay ? Math.min(goal, rig.lay + step) : Math.max(goal, rig.lay - step);
      }
      if (rig.lay > 0) {
        // A table set out afresh slides to its new places.
        rig.layShown.lerp(rig.layPos, reducedMotion() ? 1 : 1 - Math.exp(-8 * dt));
        const e = easeInOut(rig.lay);
        this.middle.copy(rig.center).applyMatrix4(this.pose);
        this.pose.decompose(this.point, this.turn, this.grow);
        this.turn.slerp(rig.layQuat, e);
        this.grow.lerp(this.one, e);
        this.middle.lerp(rig.layShown, e);
        this.middle.y += Math.sin(Math.PI * e) * 0.7 * (0.35 + rig.order);
        this.pose.compose(this.middle, this.turn, this.grow);
        this.pose.multiply(this.work.makeTranslation(-rig.center.x, -rig.center.y, -rig.center.z));
      } else rig.layShown.copy(rig.layPos);

      const now = this.pose.elements;
      const was = rig.group.matrix.elements;
      let delta = 0;
      for (let i = 0; i < 16; i++) delta += Math.abs(now[i] - was[i]);
      if (delta > 1e-4) {
        rig.group.matrix.copy(this.pose);
        rig.group.matrixWorldNeedsUpdate = true;
        rig.world.copy(rig.box).applyMatrix4(this.pose);
        this.model.batches.move(rig);
        moved = true;
        // A running mechanism is inside the engine: the floor need not care.
        if (slid || !this.big) this.floorDirty = true;
      }

      if (rig.chain && rig.draw !== 'hidden' && rig.chain.travel(phi)) moved = true;

      if (rig.part.motion === 'spring') {
        const squeeze = springCompression(rig.inst.side!, localPhi(rig.inst.cyl, phi)) * (1 - rig.lay);
        const influences = rig.bodies[0].mesh.morphTargetInfluences!;
        if (Math.abs(influences[0] - squeeze) > 1e-4) {
          influences[0] = squeeze;
          moved = true;
        }
      }
    }
    this.moving = moved;
    if (moved) this.shadowsDirty = true;
  }

  private style(dt: number, state: AppState) {
    this.byName = state.hoverNamed;
    const calm = reducedMotion();
    const cutting = state.look === 'cutaway' && !state.layout;
    // A part just taken out has the engine step back behind it.
    const focus = !state.layout && [...state.selected].some((id) => state.pulled.has(id));
    this.dim = calm ? Number(focus) : damp(this.dim, Number(focus), 6, dt);
    if (Math.abs(this.dim - Number(focus)) < 0.004) this.dim = Number(focus);
    const dim = this.dim * DIM;
    const mood: Mood = {
      only: state.layout ? null : state.only,
      segment: !state.layout && state.segment && state.out.has(state.segment) ? state.segment : null,
    };
    // One plane sweeps through everything.
    const goal = cutting ? state.cut * SCALE + 0.0006 : this.model.farCut;
    this.sweep = calm ? goal : damp(this.sweep, goal, 7, dt);
    if (Math.abs(this.sweep - goal) < 0.002) this.sweep = goal;
    const slicing = cutting || this.sweep < this.model.farCut - 0.002;
    const left = planeOf('L', this.sweep / SCALE) * SCALE;
    const right = planeOf('R', this.sweep / SCALE) * SCALE;

    for (const rig of this.model.rigs) {
      // What rides out on a chosen part is chosen with it.
      const own = rig.carriers.some((c) => state.pulled.has(c.id) || c.pull.x > 0.03);
      const picked = state.selected.has(rig.id) || (focus && rig.carriers.some((c) => state.selected.has(c.id)));
      const selected = picked || mood.segment === rig.seg;
      const hovered = state.hovered.has(rig.id);

      let glow = 0;
      let color: Color | null = null;
      // Taken out, or outlined as a whole segment, a part keeps its own surface.
      if (picked && !focus) { color = colors.select; glow = hovered ? 0.64 : 0.56; }
      else if (hovered && !selected) { color = colors.hover; glow = 0.12; }
      if (color) rig.uniforms.uGlowColor.value.copy(color);
      rig.glow = damp(rig.glow, glow, 16, dt);
      rig.uniforms.uGlow.value = rig.glow < 0.002 ? 0 : rig.glow;
      rig.uniforms.uDim.value = own ? 0 : dim * (hovered ? 0.4 : 1);

      const offTable = state.layout && !!this.table && !this.table.has(rig.id);
      const hidden = !state.layout && (state.hidden.has(rig.seg) || (!!rig.host && state.hidden.has(rig.host)));
      const ghostGoal = state.layout ? (offTable ? 1 : 0)
        : own ? 0
          : mood.only ? (rig.seg === mood.only || rig.host === mood.only ? 0 : 1)
            : state.look === 'xray' && rig.casing ? 1 : 0;
      const atOnce = calm || (this.big && !selected && !hovered);
      rig.ghost = atOnce ? ghostGoal : damp(rig.ghost, ghostGoal, 9, dt);
      if (Math.abs(rig.ghost - ghostGoal) < 0.004) rig.ghost = ghostGoal;

      // Cutaway. What has been taken out is there to be looked at, so it stays whole.
      let sliced = false;
      let gone = hidden || (offTable && (calm || this.laid > 0.4));
      const cut = rig.uniforms.uCut.value;
      const low = rig.bank === 'R' ? right : left;
      const high = rig.bank === 'L' ? left : right;
      if (slicing && !gone && !this.isOut(rig)) {
        if (rig.clippable) {
          gone = rig.box.min.z >= high;
          sliced = !gone && rig.box.max.z > low;
        } else if (rig.inst.cyl) {
          // The valve gear of a cylinder that has been cut away goes with it.
          gone = CYLINDER[rig.inst.cyl].z * SCALE > (rig.bank === 'L' ? left : right) + 0.01;
        }
      }
      cut.set(sliced ? low : NO_CUT, sliced ? high : NO_CUT);

      const outline = selected || hovered;
      const draw: Draw = gone ? 'hidden'
        : !rig.batchable || sliced || outline || rig.uniforms.uGlow.value > 0 || (own && dim > 0) ? 'self'
          : rig.ghost === 0 ? 'solid'
            : rig.ghost === 1 ? 'glass' : 'self';
      if (draw !== rig.draw) {
        this.model.batches.show(rig, draw);
        rig.group.visible = draw === 'self';
        rig.draw = draw;
        this.shadowsDirty = this.floorDirty = true;
      }
      if (draw === 'self') this.dress(rig, mood, sliced, outline, selected, hovered);
    }
    const tint = this.tintFor(mood);
    this.model.batches.update(dt, tint[0], tint[1], this.big && !calm, dim);
  }

  private isOut(rig: Rig): boolean {
    return this.segments.get(rig.seg)!.x > 0.5
      || (!!rig.host && this.segments.get(rig.host)!.x > 0.5)
      || rig.carriers.some((c) => c.pull.x > 0.5);
  }

  private tintFor(mood: Mood): readonly [Color, Color] {
    const tint = !mood.only ? glass.xray : this.big ? glass.faint : glass.behind;
    if (!this.dim) return tint;
    this.tint[0].copy(tint[0]).lerp(glass.hushed[0], this.dim);
    this.tint[1].copy(tint[1]).lerp(glass.hushed[1], this.dim);
    return this.tint;
  }

  /** Materials, shadows and outline of a rig that is drawing itself. */
  private dress(rig: Rig, mood: Mood, sliced: boolean, outline: boolean, selected: boolean, hovered: boolean) {
    rig.uniforms.uShiftZ.value = rig.offset.z;
    rig.uniforms.uFade.value = 1 - rig.ghost;
    const variant = sliced ? 'cut' : rig.ghost > 0 ? 'fade' : 'base';
    const solid = rig.ghost < 0.999;
    const casts = solid && !sliced && !rig.tiny && rig.ghost < 0.5;
    const grounded = rig.ghost < 0.5;
    for (const body of rig.bodies) {
      const material = bodyMaterial(rig, body, variant);
      if (body.mesh.material !== material) body.mesh.material = material;
      material.visible = solid;
      // Glass parts leave the floor shadow too.
      if (body.mesh.layers.isEnabled(LAYER_PART) !== grounded) {
        body.mesh.layers.toggle(LAYER_PART);
        this.shadowsDirty = this.floorDirty = true;
      }
      if (body.mesh.castShadow !== casts) {
        body.mesh.castShadow = casts;
        this.shadowsDirty = true;
      }
      body.ghost.visible = rig.ghost > 0.001;
      if (body.ghost.visible) {
        const u = body.ghostMaterial.uniforms;
        const [edge, fill] = selected ? glass.select : hovered ? glass.hover : this.tintFor(mood);
        u.uAlpha.value = rig.ghost;
        u.uCut.value.copy(rig.uniforms.uCut.value);
        (u.uEdge.value as Color).copy(edge);
        (u.uBody.value as Color).copy(fill);
      }
      const carrier = solid ? body.mesh : body.ghost;
      const other = solid ? body.ghost : body.mesh;
      other.layers.disable(LAYER_OUTLINE);
      if (outline) {
        carrier.layers.enable(LAYER_OUTLINE);
        const channel = (carrier.userData.channel ??= new Vector4()) as Vector4;
        // Pointing at a row of the list has to show through to inner parts.
        const named = hovered && !selected && this.byName;
        channel.set(selected ? 1 : 0, hovered && !selected && !named ? 1 : 0, named ? 1 : 0, 0);
        carrier.userData.cut = rig.uniforms.uCut.value;
        carrier.userData.rest = body.rest;
      } else carrier.layers.disable(LAYER_OUTLINE);
    }
  }

  /** Every surface along a ray, nearest first. */
  raycast(ray: Raycaster, hits: Intersection[]): Intersection[] {
    hits.length = 0;
    for (const rig of this.model.rigs) {
      if (rig.draw === 'hidden' || !ray.ray.intersectsBox(rig.world)) continue;
      for (const pick of rig.picks) pick.raycast(ray, hits);
    }
    return hits.sort((a, b) => a.distance - b.distance);
  }

  /** True if a point on a rig lies in the part the cutaway has taken away. */
  clipped(rig: Rig, point: Vector3): boolean {
    const cut = rig.uniforms.uCut.value;
    return point.z - rig.offset.z > (point.x - rig.offset.x > 0 ? cut.y : cut.x) + 1e-4;
  }

  /** Corners of every part where it is heading, for framing the camera. */
  framingPoints(state: AppState, ids?: readonly string[]): Vector3[] {
    this.state = state;
    const wanted = ids ? new Set(ids) : null;
    const points: Vector3[] = [];
    const push = (box: Box3, scale = 1, offset?: Vector3) => {
      for (let i = 0; i < 8; i++) {
        const p = new Vector3(i & 1 ? box.max.x : box.min.x, i & 2 ? box.max.y : box.min.y, i & 4 ? box.max.z : box.min.z);
        if (offset) p.multiplyScalar(scale).add(offset);
        points.push(p);
      }
    };
    for (const rig of this.model.rigs) {
      if (wanted && !wanted.has(rig.id)) continue;
      if (state.layout && this.layout) {
        if (!this.table || this.table.has(rig.id)) push(rig.layBox);
      } else if (wanted || !(state.hidden.has(rig.seg) || (rig.host && state.hidden.has(rig.host)))) {
        const scale = this.where(rig, this.goal, this.point);
        push(rig.box, scale, this.point);
      }
    }
    // Never nothing: the camera cannot frame an empty set.
    if (ids && !points.length) return this.framingPoints(state);
    if (state.layout && this.layout && !ids) {
      for (const title of this.layout.titles) points.push(title.anchor.clone().setZ(title.anchor.z - 0.1));
      for (const cluster of this.layout.clusters) points.push(cluster.foot);
    }
    return points;
  }

  /** Counts the times what is out has moved to new places. */
  get settled() {
    return this.presenter.version;
  }

  /** What is out on its own, for drawing the way back to where each came from. */
  tethers(state: AppState): Tether[] {
    return this.presenter.batches.flatMap((batch) => {
      const leads = this.presenter.leads(batch).filter((r) => r.present);
      if (!leads.length) return [];
      const sockets: Vector3[] = [];
      const places = leads.map((rig) => {
        const mm = this.shift(rig, this.now);
        const socket = new Vector3(mm[0] * SCALE, mm[1] * SCALE, mm[2] * SCALE).add(rig.present!.anchor);
        sockets.push(socket);
        this.carried.copy(socket);
        const scale = this.where(rig, this.now, this.spot);
        return { at: this.carried.clone(), reach: (rig.present!.size.length() * scale) / 2 };
      });
      const at = places.reduce((sum, p) => sum.add(p.at), new Vector3()).divideScalar(places.length);
      return [{
        sockets,
        at,
        radius: Math.max(...places.map((p) => p.at.distanceTo(at) + p.reach * 0.72)),
        scale: leads[0].present!.scale,
        amount: Math.max(...leads.map((r) => r.pull.x)),
        selected: batch.rigs.some((r) => state.selected.has(r.id)),
      }];
    });
  }

  /** Bounds of the parts as they are right now. */
  currentBounds(out: Box3): Box3 {
    out.makeEmpty();
    for (const rig of this.model.rigs) if (rig.draw !== 'hidden') out.union(rig.world);
    return out;
  }

  /** Where the floor should be: under the lowest part, or the knolling table. */
  floorFor(bounds: Box3, state: AppState) {
    return state.layout ? this.model.floorY : Math.min(this.model.floorY, bounds.min.y - 0.1);
  }

  /** World position of a part's centre right now. */
  centreOf(id: string, out: Vector3): Vector3 | null {
    const rig = this.model.byId.get(id);
    return rig ? out.copy(rig.center).applyMatrix4(rig.group.matrix) : null;
  }
}
