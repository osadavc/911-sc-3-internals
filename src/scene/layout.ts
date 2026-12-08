// Flat lay ("knolling"): every instance on one horizontal plane, clustered by
// group, each lying so that its identifying profile faces up, with room under
// each cluster for its name.
import { Box3, Matrix4, Quaternion, Vector3 } from 'three';
import { GROUPS, PARTS, type GroupId } from '../data/parts';
import { spec } from '../engine/kinematics';
import type { Model, Rig } from './model';

type Axis = 'x' | '-x' | 'y' | '-y' | 'z' | '-z';
const AXES: Record<Axis, [number, number, number]> = {
  x: [1, 0, 0], '-x': [-1, 0, 0], y: [0, 1, 0], '-y': [0, -1, 0], z: [0, 0, 1], '-z': [0, 0, -1],
};

/** [axis that faces up, axis that points away from the viewer] per part. */
const LIE: Record<string, [Axis, Axis]> = {
  'cam-housing': ['z', 'x'], 'valve-cover': ['y', 'x'], 'cover-gasket': ['y', 'x'], 'cover-nut': ['y', 'x'],
  'cam-nut': ['z', 'x'], camshaft: ['y', 'z'], rocker: ['z', 'x'], 'rocker-shaft': ['y', 'z'],
  adjuster: ['z', 'x'], locknut: ['x', 'y'], valve: ['z', 'x'], 'spring-outer': ['z', 'x'], 'spring-inner': ['z', 'x'],
  'spring-seat': ['x', 'y'], retainer: ['x', 'y'], keeper: ['z', 'x'],
  'cylinder-head': ['-x', 'y'], 'valve-guide': ['z', 'x'], 'valve-seat': ['x', 'y'], 'spark-plug': ['z', 'x'],
  'port-stud': ['z', 'y'],
  'cylinder-barrel': ['y', 'x'], 'head-gasket': ['x', 'y'], 'base-gasket': ['x', 'y'], 'head-stud': ['z', 'x'],
  'head-washer': ['x', 'y'], 'head-nut': ['z', 'x'],
  piston: ['z', 'x'], 'ring-top': ['x', 'y'], 'ring-second': ['x', 'y'], 'ring-oil': ['x', 'y'],
  'wrist-pin': ['y', 'z'], 'wrist-clip': ['z', 'x'],
  crankshaft: ['y', 'z'], 'main-bearing': ['z', 'y'], 'connecting-rod': ['z', 'x'], 'rod-cap': ['z', 'x'],
  'rod-bolt': ['z', 'x'], 'rod-nut': ['x', 'y'], 'rod-bearing': ['z', 'y'], 'small-end-bush': ['z', 'x'],
  crankcase: ['z', 'x'],
  // Whole-engine parts: discs lie flat, shafts lie lengthways.
  flywheel: ['z', 'x'], 'clutch-disc': ['z', 'x'], 'pressure-plate': ['z', 'x'], 'crank-pulley': ['z', 'x'],
  fan: ['z', 'x'], 'fan-housing': ['z', 'x'], 'fan-pulley': ['z', 'x'], 'cam-sprocket': ['z', 'x'], chain: ['z', 'x'],
  'chain-housing': ['z', 'x'], 'chain-cover': ['z', 'x'], 'intermediate-shaft': ['y', 'z'],
  // Cam drive wheels, washers and joints face along the crank; one gasket faces sideways.
  'timing-chain': ['z', 'x'], 'is-sprocket': ['z', 'x'], 'idler-sprocket': ['z', 'x'], 'sprocket-flange': ['z', 'x'],
  'thrust-shim': ['z', 'x'], 'thrust-flange': ['z', 'x'], 'thrust-gasket': ['z', 'x'], 'lock-washer': ['z', 'x'],
  'is-circlip': ['z', 'x'], 'chaincover-gasket': ['z', 'x'], 'chaincase-gasket': ['x', 'y'],
};

const HALF_TURN = new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), Math.PI);

/** Turns tilted parts so their own axis is +X before they are laid down. */
function straighten(rig: Rig): Quaternion {
  const q = alongX(rig);
  // The table above is written for a cylinder's own frame: turn the left bank back.
  return rig.bank === 'L' && (rig.inst.cyl || rig.id.endsWith('_L')) ? q.multiply(HALF_TURN) : q;
}

function alongX(rig: Rig): Quaternion {
  const q = new Quaternion();
  if (rig.part.id === 'spark-plug') {
    return q.setFromUnitVectors(new Vector3(...(spec.PLUG_DIR as [number, number, number])).normalize(), new Vector3(1, 0, 0));
  }
  const alongValve = /^(valve|valve-guide|valve-seat|spring-seat|spring-outer|spring-inner|retainer|keeper|adjuster|locknut)$/;
  if (rig.inst.side && alongValve.test(rig.part.id)) {
    const [dx, dy] = spec.SIDES[rig.inst.side].dir;
    return q.setFromAxisAngle(new Vector3(0, 0, 1), -Math.atan2(dy, dx));
  }
  return q;
}

function lieDown(rig: Rig): Quaternion {
  let [up, fwd] = LIE[rig.part.id] ?? ['y', 'x'];
  // Mirrored parts turn the other way so both show their outer face.
  if ((rig.id.startsWith('valve-cover_lo') || rig.id.startsWith('cover-nut_lo')) && up === 'y') up = '-y';
  if (rig.id.startsWith('keeper') && /-b(_c\d)?$/.test(rig.id)) up = '-z';
  const u = new Vector3(...AXES[up]);
  const f = new Vector3(...AXES[fwd]);
  const right = new Vector3().crossVectors(f, u);
  const m = new Matrix4().makeBasis(right, u, f.clone().negate()).transpose();
  return new Quaternion().setFromRotationMatrix(m).multiply(straighten(rig));
}

interface Footprint { quat: Quaternion; box: Box3; size: Vector3 }
const footprints = new WeakMap<Rig, Footprint>();
/** Copies of a part lying the same way share one measurement. */
const measured = new Map<string, Box3>();

/** Bounds of the part once laid down, measured from the real vertices. */
function footprint(rig: Rig): Footprint {
  const hit = footprints.get(rig);
  if (hit) return hit;
  const quat = lieDown(rig);
  const p = new Vector3();
  const m = new Matrix4();
  const matrices = rig.shapes.map((shape) => new Matrix4().makeRotationFromQuaternion(quat)
    .multiply(m.makeTranslation(-rig.center.x, -rig.center.y, -rig.center.z))
    .multiply(shape.rest));
  const key = rig.shapes.map((shape, i) => `${shape.geometry.id}:${matrices[i].elements.map((e) => e.toFixed(3))}`).join();
  let box = measured.get(key);
  if (!box) {
    box = new Box3();
    for (const [n, shape] of rig.shapes.entries()) {
      const position = shape.geometry.getAttribute('position');
      for (let i = 0; i < position.count; i++) box.expandByPoint(p.fromBufferAttribute(position, i).applyMatrix4(matrices[n]));
    }
    measured.set(key, box);
  }
  const result = { quat, box, size: box.getSize(new Vector3()) };
  footprints.set(rig, result);
  return result;
}

/** Measures every part ahead of time, in idle slices, so the first flat lay does not hitch. */
export function prepareLayout(model: Model): () => void {
  let next = 0;
  let handle = 0;
  const idle = typeof requestIdleCallback === 'function';
  const work = () => {
    const until = performance.now() + 6;
    while (next < model.rigs.length && performance.now() < until) footprint(model.rigs[next++]);
    if (next < model.rigs.length) schedule();
  };
  const schedule = () => { handle = idle ? requestIdleCallback(work, { timeout: 500 }) : window.setTimeout(work, 60); };
  schedule();
  return () => (idle ? cancelIdleCallback(handle) : clearTimeout(handle));
}

const GAP = 0.13;
const SET_GAP = 0.26;
const MIN_SET_WIDTH = 0.62;
const CAPTION = 0.2;
const TITLE = 0.42;
const BLOCK_GAP = 0.55;
/** Pixels per scene unit at which every name on the whole-engine table has room:
 *  about two and a half times closer than the view of all of it. */
const WHOLE_PPU = 135;

/** The names under the clusters are set in this (see .fx-caption). */
const CAPTION_FONT = '11px -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif';
export const CAPTION_LINE = 13;
const CAPTION_WIDEST = 108;

export interface Text { lines: string[]; w: number; h: number }

let pen: CanvasRenderingContext2D | null = null;
function textWidth(text: string, font: string) {
  pen ??= document.createElement('canvas').getContext('2d')!;
  pen.font = font;
  return pen.measureText(text).width;
}

/** Breaks a name into short lines, keeping the count with the last word. */
function setText(name: string, count: number): Text {
  const words = name.split(' ');
  if (count > 1) words[words.length - 1] += `\u00a0\u00d7${count}`;
  const lines: string[] = [];
  for (const word of words) {
    const joined = lines.length ? `${lines[lines.length - 1]} ${word}` : word;
    if (lines.length && textWidth(joined, CAPTION_FONT) <= CAPTION_WIDEST) lines[lines.length - 1] = joined;
    else lines.push(word);
  }
  const w = Math.ceil(Math.max(...lines.map((line) => textWidth(line, CAPTION_FONT)))) + 2;
  return { lines, w, h: lines.length * CAPTION_LINE };
}

interface Cluster { rigs: Rig[]; text: Text; cols: number; cell: [number, number]; h: number; w: number; d: number; x: number; z: number }
interface Block {
  name: string;
  color: string;
  clusters: Cluster[];
  /** Depth kept for the heading, and the least width it needs. */
  head: number;
  min: number;
  w: number;
  d: number;
  x: number;
  z: number;
}

export interface Layout {
  titles: { name: string; anchor: Vector3; width: number }[];
  clusters: {
    ids: string[];
    text: Text;
    /** The parts as they lie, and where their name hangs below them. */
    box: Box3;
    foot: Vector3;
  }[];
  bounds: Box3;
}

function cluster(rigs: Rig[], text: Text, ppu: number): Cluster {
  const cell: [number, number] = [0, 0];
  let h = 0;
  for (const rig of rigs) {
    const { size } = footprint(rig);
    h = Math.max(h, size.y);
    cell[0] = Math.max(cell[0], size.x);
    cell[1] = Math.max(cell[1], size.z);
  }
  // A few in a row, a dozen in two, dozens in a tidy block about twice as wide as deep.
  const block = Math.ceil(Math.sqrt((2.2 * rigs.length * (cell[1] + GAP)) / (cell[0] + GAP)));
  const cols = rigs.length <= 6 ? rigs.length : rigs.length <= 12 ? Math.ceil(rigs.length / 2) : Math.min(rigs.length, Math.max(2, block));
  const rows = Math.ceil(rigs.length / cols);
  const w = Math.max(MIN_SET_WIDTH, cols * cell[0] + (cols - 1) * GAP, (text.w + 6) / ppu);
  const d = rows * cell[1] + (rows - 1) * GAP + Math.max(CAPTION, (text.h + 6) / ppu);
  return { rigs, text, cols, cell, h, w, d, x: 0, z: 0 };
}

/** Rows ("shelves") of clusters, deepest first, each row centred. */
function packBlock(block: Block, stretch: number) {
  const items = [...block.clusters].sort((a, b) => b.d - a.d);
  const area = items.reduce((sum, c) => sum + (c.w + SET_GAP) * (c.d + SET_GAP), 0);
  const width = Math.max(...items.map((c) => c.w), Math.sqrt(area) * stretch);
  const shelves: { items: Cluster[]; w: number; d: number }[] = [];
  for (const item of items) {
    let shelf = shelves.find((s) => s.w + SET_GAP + item.w <= width + 1e-6);
    if (!shelf) shelves.push((shelf = { items: [], w: -SET_GAP, d: 0 }));
    shelf.items.push(item);
    shelf.w += SET_GAP + item.w;
    shelf.d = Math.max(shelf.d, item.d);
  }
  block.w = Math.max(...shelves.map((s) => s.w), block.min);
  // Tall parts lean back over the title when seen from just in front.
  let z = Math.max(0, Math.max(...shelves[0].items.map((c) => c.h)) * 0.45 - 0.12);
  for (const [n, shelf] of shelves.entries()) {
    // Seen from just in front, a tall part also leans back over the names of
    // the row behind it.
    if (n) z += Math.max(0, Math.max(...shelf.items.map((c) => c.h)) * 0.3 - SET_GAP / 2);
    let x = (block.w - shelf.w) / 2;
    for (const item of shelf.items) {
      item.x = x;
      item.z = z + (shelf.d - item.d) / 2;
      x += item.w + SET_GAP;
    }
    z += shelf.d + SET_GAP;
  }
  block.d = z - SET_GAP + block.head;
}

/** Flows blocks into rows no wider than `limit`; returns the overall size. */
function arrange(blocks: Block[], limit: number, rowGap: number): [number, number] {
  const rows: Block[][] = [[]];
  let w = 0;
  for (const block of blocks) {
    const row = rows[rows.length - 1];
    if (row.length && w + BLOCK_GAP + block.w > limit + 1e-6) {
      rows.push([block]);
      w = block.w;
    } else {
      w += (row.length ? BLOCK_GAP : 0) + block.w;
      row.push(block);
    }
  }
  const widths = rows.map((r) => r.reduce((s, b) => s + b.w + BLOCK_GAP, -BLOCK_GAP));
  const total = Math.max(...widths);
  let z = 0;
  rows.forEach((row, i) => {
    let x = (total - widths[i]) / 2;
    for (const block of row) {
      block.x = x;
      block.z = z;
      x += block.w + BLOCK_GAP;
    }
    z += Math.max(...row.map((b) => b.d)) + rowGap;
  });
  return [total, z - rowGap];
}

/** The plugs are catalogued with the heads but lie with the ignition. */
const blockOf = (rig: Rig): GroupId => (rig.part.id === 'spark-plug' ? 'ignition' : rig.part.group);

/**
 * Packs the rigs for names that read at `ppu` pixels per scene unit, and group
 * headings that have room at `headingPpu`.
 */
function pack(rigs: Rig[], aspect: number, ppu: number, headingPpu = ppu) {
  const byPart = new Map<string, Rig[]>();
  for (const rig of rigs) {
    const set = byPart.get(rig.part.id);
    if (set) set.push(rig);
    else byPart.set(rig.part.id, [rig]);
  }
  // A heading is a fixed number of pixels tall: on a small screen it needs more table.
  const head = Math.max(TITLE, 20 / headingPpu);
  const rowGap = Math.max(BLOCK_GAP, 28 / headingPpu);
  const blocks: Block[] = GROUPS.map((group) => ({
    name: group.name, color: group.color, head, w: 0, d: 0, x: 0, z: 0,
    min: Math.max(1.5, (textWidth(group.name, `600 ${CAPTION_FONT}`) * 1.1 + 22) / headingPpu),
    clusters: PARTS
      .map((p) => byPart.get(p.id))
      .filter((set): set is Rig[] => !!set && blockOf(set[0]) === group.id)
      .map((set) => cluster(set, setText(set[0].part.name, set.length), ppu)),
  })).filter((b) => b.clusters.length);

  // Search block shapes and row widths for the arrangement that renders largest.
  let best = { score: -1, stretch: 1.3, limit: 10 };
  for (const stretch of [0.85, 1.05, 1.3, 1.6, 2, 2.6]) {
    for (const block of blocks) packBlock(block, stretch);
    const limits = new Set<number>();
    for (let a = 0; a < blocks.length; a++) {
      let w = -BLOCK_GAP;
      for (let b = a; b < blocks.length; b++) limits.add((w += blocks[b].w + BLOCK_GAP));
    }
    for (const limit of limits) {
      if (limit < Math.max(...blocks.map((b) => b.w))) continue;
      const [w, d] = arrange(blocks, limit, rowGap);
      const score = Math.min(aspect / w, 1 / d) * (1 + 0.04 * ((w * d) ** -0.5));
      if (score > best.score) best = { score, stretch, limit };
    }
  }
  for (const block of blocks) packBlock(block, best.stretch);
  const [width, depth] = arrange(blocks, best.limit, rowGap);
  return { blocks, width, depth };
}

/**
 * Writes `layPos`, `layQuat` and `layBox` on the rigs to be laid out: all of
 * them, or those in `only`. A single segment is set out so that every name has
 * room in the view of it as a whole.
 */
export function computeLayout(model: Model, area: { w: number; h: number }, only: ReadonlySet<string> | null): Layout {
  const rigs = only ? model.rigs.filter((r) => only.has(r.id)) : model.rigs;
  const aspect = area.w / area.h;
  let ppu = WHOLE_PPU;
  let packed = pack(rigs, aspect, ppu);
  // Pixels per unit when the whole of the packed table is in view.
  const fits = () => 0.9 * Math.min(area.w / (packed.width + 0.3), area.h / (packed.depth + 0.3));
  // The headings are read from that view, so give them their width there.
  if (!only) packed = pack(rigs, aspect, ppu, fits());
  else {
    // The names are sized in pixels, so how big they are on the table depends
    // on how big the table turns out: close in on the answer.
    for (let i = 0; i < 7; i++) {
      const next = fits();
      if (next >= ppu * 0.97 && next <= ppu * 1.12) break;
      ppu = Math.max(34, Math.min(520, next < ppu ? (ppu + next * 2) / 3 : (ppu + next) / 2));
      packed = pack(rigs, aspect, ppu);
    }
  }
  const { blocks, width, depth } = packed;

  const layout: Layout = { titles: [], clusters: [], bounds: new Box3() };
  const originX = -width / 2;
  const floor = model.floorY;
  const originZ = -depth / 2;
  for (const block of blocks) {
    const bx = originX + block.x;
    const bz = originZ + block.z;
    layout.titles.push({ name: block.name, anchor: new Vector3(bx, floor, bz + 0.08), width: block.w });
    for (const c of block.clusters) {
      const used = c.cols * c.cell[0] + (c.cols - 1) * GAP;
      const box = new Box3();
      c.rigs.forEach((rig, i) => {
        const col = i % c.cols;
        const row = Math.floor(i / c.cols);
        const f = footprint(rig);
        const x = bx + c.x + (c.w - used) / 2 + col * (c.cell[0] + GAP) + c.cell[0] / 2;
        const z = bz + block.head + c.z + row * (c.cell[1] + GAP) + c.cell[1] / 2;
        const middle = f.box.getCenter(new Vector3());
        rig.layQuat.copy(f.quat);
        rig.layPos.set(x - middle.x, floor - f.box.min.y + 0.006, z - middle.z);
        rig.layBox.copy(f.box).translate(rig.layPos);
        box.union(rig.layBox);
        layout.bounds.union(rig.layBox);
      });
      layout.clusters.push({
        ids: c.rigs.map((r) => r.id),
        text: c.text,
        box,
        foot: new Vector3(bx + c.x + c.w / 2, floor, box.max.z),
      });
    }
    layout.bounds.expandByPoint(new Vector3(bx, floor, bz));
  }
  return layout;
}
