// Crisp DOM drawn over the canvas: the hover name tag, the leader-line labels,
// the way back from a part that is out to its socket, and the flat-lay titles and
// names. Updated directly, never by React.
import { Box3, Matrix4, Vector3, type PerspectiveCamera } from 'three';
import { GROUPS, INSTANCE, partOf } from '../data/parts';
import { SEGMENT } from '../data/segments';
import { useStore, type AppState } from '../state/store';
import { Anchors } from './anchors';
import type { Interaction } from './interaction';
import { CAPTION_LINE, type Layout } from './layout';
import type { Stage } from './stage';
import { ACCENT, BACKGROUND, INK } from './theme';
import { damp, reducedMotion } from './util';

/** Parts worth naming, most important first. */
const MAJOR = [
  'fan', 'air-filter-lid', 'valve-cover_up_R', 'cylinder-head_c4', 'muffler', 'distributor-cap', 'cam-housing_L',
  'cylinder-barrel_c1', 'crankshaft', 'piston_c4', 'case_R', 'flywheel', 'alternator', 'heat-exchanger_L',
  'chain-housing_R', 'crank-pulley', 'camshaft_R', 'connecting-rod_c1', 'oil-cooler', 'valve_in_c1',
  'spark-plug_c3', 'rocker_in_c4', 'valve-cover_lo_L', 'head-stud_1_c2',
];
/** Most names on screen at once, wide and narrow. */
const MOST = [12, 6];
/** Candidates considered while only some parts are to be named. */
const POOL = 22;

interface Rect { x0: number; y0: number; x1: number; y1: number }
const hits = (a: Rect, b: Rect) => a.x0 < b.x1 && a.x1 > b.x0 && a.y0 < b.y1 && a.y1 > b.y0;
const holds = (r: Rect, x: number, y: number) => x >= r.x0 && x <= r.x1 && y >= r.y0 && y <= r.y1;
/** Whether the line from a to b passes through a rectangle. */
function crosses(r: Rect, ax: number, ay: number, bx: number, by: number): boolean {
  let enter = 0;
  let leave = 1;
  for (const [step, room] of [[ax - bx, ax - r.x0], [bx - ax, r.x1 - ax], [ay - by, ay - r.y0], [by - ay, r.y1 - ay]]) {
    if (step === 0) {
      if (room < 0) return false;
      continue;
    }
    if (step < 0) enter = Math.max(enter, room / step);
    else leave = Math.min(leave, room / step);
  }
  return enter < leave;
}

const SVG = 'http://www.w3.org/2000/svg';

/** Hairline from a socket (or several) to what came out of it. */
interface Tie {
  line: SVGPathElement;
  rings: SVGPathElement;
  note: HTMLDivElement;
}

interface Label {
  id: string;
  /** Equal copies of the same part: if one is out of sight, another may not be. */
  ids: string[];
  text: HTMLDivElement;
  line: SVGPathElement;
  dot: SVGCircleElement;
  x: number;
  y: number;
  side: -1 | 1;
  width: number;
  fresh: boolean;
  ax: number;
  ay: number;
}

const svg = <K extends keyof SVGElementTagNameMap>(tag: K, parent: Element, attrs: Record<string, string> = {}) => {
  const node = document.createElementNS(SVG, tag);
  for (const [k, v] of Object.entries(attrs)) node.setAttribute(k, v);
  parent.appendChild(node);
  return node;
};
const div = (className: string, parent: Element) => {
  const node = document.createElement('div');
  node.className = className;
  parent.appendChild(node);
  return node;
};

/** Swaps label slots until no two leader lines cross. */
function uncross(column: Label[], slots: number[], elbow: number) {
  const turn = (ax: number, ay: number, bx: number, by: number, cx: number, cy: number) =>
    Math.sign((bx - ax) * (cy - ay) - (by - ay) * (cx - ax));
  for (let pass = 0; pass < 4; pass++) {
    let swapped = false;
    for (let i = 0; i < column.length; i++) {
      for (let j = i + 1; j < column.length; j++) {
        const a = column[i];
        const b = column[j];
        if (turn(elbow, slots[i], a.ax, a.ay, elbow, slots[j]) !== turn(elbow, slots[i], a.ax, a.ay, b.ax, b.ay)
          && turn(elbow, slots[j], b.ax, b.ay, elbow, slots[i]) !== turn(elbow, slots[j], b.ax, b.ay, a.ax, a.ay)) {
          column[i] = b;
          column[j] = a;
          swapped = true;
        }
      }
    }
    if (!swapped) return;
  }
}

export class Overlay {
  private readonly root: HTMLDivElement;
  private readonly lines: SVGSVGElement;
  private readonly tag: HTMLDivElement;
  private readonly tagName: Text;
  private readonly tagHint: HTMLSpanElement;
  private readonly ties: Tie[] = [];
  private labels: Label[] = [];
  /** What the labels were chosen for. */
  private labelled = '';
  private chosenFor: { only: unknown; selected: unknown; pulled: unknown } = { only: 0, selected: 0, pulled: 0 };
  private readonly flat: HTMLDivElement;
  private flatFor: Layout | null = null;
  private titles: { node: HTMLDivElement; width: number }[] = [];
  private names: { node: HTMLDivElement; shown: boolean }[] = [];
  /** What the names on the flat lay were last placed against. */
  private flatSeen = '';
  private readonly v = new Vector3();
  private readonly w = new Vector3();
  private readonly bounds = new Box3();
  private tagKey = '';
  private readonly anchors: Anchors;
  private turn = 0;
  /** What the anchors were last tested against, and the tests still owed. */
  private readonly eye = new Matrix4();
  private owed = 0;
  private seen = '';

  constructor(host: HTMLElement, private readonly stage: Stage, private readonly camera: PerspectiveCamera, private readonly interaction: Interaction) {
    this.anchors = new Anchors(stage, camera);
    this.root = div('fx-overlay', host);
    this.root.setAttribute('aria-hidden', 'true');
    this.lines = svg('svg', this.root);
    this.flat = div('fx-flat', this.root);
    this.tag = div('fx-tag', this.root);
    this.tagName = document.createTextNode('');
    this.tag.appendChild(this.tagName);
    this.tagHint = document.createElement('span');
    this.tag.appendChild(this.tagHint);
  }

  destroy() {
    this.root.remove();
  }

  /** The names to offer: the key parts, or one of each part being looked at. */
  private candidates(state: AppState): string[][] {
    const { byId } = this.stage.model;
    const size = (id: string) => byId.get(id)!.box.getSize(this.w).length();
    const onePerPart = (ids: Iterable<string>) => {
      const copies = new Map<string, string[]>();
      for (const id of ids) {
        if (!byId.has(id)) continue;
        const part = byId.get(id)!.part.id;
        copies.set(part, [...(copies.get(part) ?? []), id]);
      }
      return [...copies.values()]
        .map((all) => {
          const largest = Math.max(...all.map(size));
          return all.filter((id) => size(id) > largest * 0.95);
        })
        .sort((a, b) => size(b[0]) - size(a[0]))
        .slice(0, POOL)
        // Start each name on a different copy, so they spread over the engine.
        .map((all, k) => [...all.slice((k * 7) % all.length), ...all.slice(0, (k * 7) % all.length)]);
    };
    const focus = [...state.selected].filter((id) => state.pulled.has(id));
    if (focus.length) return onePerPart(focus);
    if (state.only) return onePerPart(SEGMENT.get(state.only)!.ids);
    // A set that is out as a whole is left clean: its card and hover names do.
    const home = (id: string) => !state.out.has(byId.get(id)!.seg);
    const major = MAJOR.filter((id) => byId.has(id) && home(id)).map((id) => [id]);
    // Every system gets at least its biggest part named, outermost first.
    const named = new Set(major.map(([id]) => byId.get(id)!.part.group));
    const rest = GROUPS.filter((g) => !named.has(g.id)).flatMap((g) => {
      const ids = this.stage.model.rigs.filter((r) => r.part.group === g.id && !state.out.has(r.seg)).map((r) => r.id);
      return ids.length ? [[ids.reduce((a, b) => (size(b) > size(a) ? b : a))]] : [];
    });
    // What has been taken out comes first.
    return [...onePerPart([...state.pulled].filter(home)), ...rest, ...major.filter(([id]) => !state.pulled.has(id))];
  }

  private nameOf(id: string): string {
    const inst = INSTANCE.get(id)!;
    const { name } = partOf(id);
    if (inst.cyl) return `${name} ${inst.cyl}`;
    const bank = /_([LR])$/.exec(id)?.[1];
    return bank ? `${name}, ${bank === 'L' ? 'left' : 'right'}` : name;
  }

  private relabel(state: AppState) {
    this.chosenFor = { only: state.only, selected: state.selected, pulled: state.pulled };
    const candidates = this.candidates(state);
    const key = candidates.map((ids) => ids[0]).join();
    if (key === this.labelled && this.labels.length) return;
    this.labelled = key;
    for (const label of this.labels) {
      label.text.remove();
      label.line.remove();
      label.dot.remove();
    }
    this.anchors.forget();
    this.owed = 0;
    this.seen = '';
    this.labels = candidates.map((ids) => {
      const [id] = ids;
      const text = div('fx-label', this.root);
      // A name offered for several copies is the part's, not one copy's.
      text.textContent = ids.length > 1 ? this.stage.model.byId.get(id)!.part.name : this.nameOf(id);
      text.style.opacity = '0';
      const line = svg('path', this.lines, { fill: 'none', stroke: 'rgba(22,22,24,0.3)', 'stroke-width': '1', opacity: '0' });
      const dot = svg('circle', this.lines, { r: '2.4', fill: INK, stroke: BACKGROUND, 'stroke-width': '2', 'paint-order': 'stroke', opacity: '0' });
      return { id, ids, text, line, dot, x: 0, y: 0, side: 1 as const, width: 0, fresh: true, ax: 0, ay: 0 };
    });
  }

  private project(world: Vector3, width: number, height: number) {
    world.project(this.camera);
    world.x = (world.x * 0.5 + 0.5) * width;
    world.y = (0.5 - world.y * 0.5) * height;
    return world;
  }

  update(dt: number, state: AppState, width: number, height: number) {
    this.camera.updateMatrixWorld();
    this.updateTies(state, width, height);
    this.updateTag(state, width, height);
    this.updateLabels(dt, state, width, height);
    this.updateFlat(state, width, height);
  }

  /**
   * Where each set that is out lies on screen: nothing about the rest of the
   * engine should be drawn across it. `home` is given what is left in place.
   */
  private away(state: AppState, width: number, height: number, home?: Box3): Map<string, Rect> {
    const sets = new Map<string, Box3>();
    home?.makeEmpty();
    for (const rig of this.stage.model.rigs) {
      if (rig.draw === 'hidden') continue;
      const key = state.out.has(rig.seg) ? rig.seg : rig.carriers.find((c) => state.pulled.has(c.id))?.part.id;
      if (!key) {
        home?.union(rig.world);
        continue;
      }
      const set = sets.get(key);
      if (set) set.union(rig.world);
      else sets.set(key, rig.world.clone());
    }
    return new Map([...sets].map(([key, box]) => {
      const rect = { x0: Infinity, y0: Infinity, x1: -Infinity, y1: -Infinity };
      for (let i = 0; i < 8; i++) {
        this.w.set(i & 1 ? box.max.x : box.min.x, i & 2 ? box.max.y : box.min.y, i & 4 ? box.max.z : box.min.z);
        this.project(this.w, width, height);
        rect.x0 = Math.min(rect.x0, this.w.x);
        rect.x1 = Math.max(rect.x1, this.w.x);
        rect.y0 = Math.min(rect.y0, this.w.y);
        rect.y1 = Math.max(rect.y1, this.w.y);
      }
      // The corners of the box stand well clear of the shape in it.
      const x = (rect.x1 - rect.x0) * 0.07, y = (rect.y1 - rect.y0) * 0.07;
      return [key, { x0: rect.x0 + x, y0: rect.y0 + y, x1: rect.x1 - x, y1: rect.y1 - y }];
    }));
  }

  private updateTies(state: AppState, width: number, height: number) {
    const tethers = state.layout ? [] : this.stage.tethers(state);
    while (this.ties.length < tethers.length) {
      const line = svg('path', this.lines, { fill: 'none', 'stroke-width': '1' });
      const rings = svg('path', this.lines, { fill: 'none', 'stroke-width': '1.25' });
      this.ties.push({ line, rings, note: div('fx-note', this.root) });
    }
    this.ties.forEach((tie, i) => {
      const tether = tethers[i];
      const shown = tether ? Math.min(1, Math.max(0, tether.amount * 1.6 - 0.2)) : 0;
      tie.line.setAttribute('opacity', String(shown));
      tie.rings.setAttribute('opacity', String(shown));
      if (!tether) {
        tie.note.style.opacity = '0';
        return;
      }
      const { x, y } = this.project(this.v.copy(tether.at), width, height);
      // The size on screen of the part, to stop the line short of it.
      this.w.setFromMatrixColumn(this.camera.matrixWorld, 0).multiplyScalar(tether.radius).add(tether.at);
      const radius = Math.abs(this.project(this.w, width, height).x - x);
      const sockets = tether.sockets.slice(0, 24).map((socket) => {
        this.project(this.w.copy(socket), width, height);
        return [this.w.x, this.w.y] as const;
      });
      const sx = sockets.reduce((sum, s) => sum + s[0], 0) / sockets.length;
      const sy = sockets.reduce((sum, s) => sum + s[1], 0) / sockets.length;
      const length = Math.hypot(x - sx, y - sy);
      const stop = Math.max(0, length - radius - 6) / (length || 1);
      const colour = tether.selected ? ACCENT : INK;
      tie.line.setAttribute('d', stop > 0 ? `M${sx.toFixed(1)} ${sy.toFixed(1)} L${(sx + (x - sx) * stop).toFixed(1)} ${(sy + (y - sy) * stop).toFixed(1)}` : '');
      tie.line.setAttribute('stroke', colour);
      tie.line.setAttribute('stroke-opacity', tether.selected ? '0.6' : '0.2');
      tie.rings.setAttribute('d', sockets.map(([cx, cy]) => `M${(cx - 3.5).toFixed(1)} ${cy.toFixed(1)}a3.5 3.5 0 1 0 7 0a3.5 3.5 0 1 0 -7 0`).join(''));
      tie.rings.setAttribute('stroke', colour);
      tie.rings.setAttribute('stroke-opacity', tether.selected ? '0.85' : '0.3');
      const enlarged = tether.scale >= 1.5 && tether.selected;
      tie.note.style.opacity = enlarged ? String(shown) : '0';
      if (enlarged) {
        tie.note.textContent = `Shown ${Math.round(tether.scale)}\u00d7 size`;
        const w = tie.note.offsetWidth;
        const h = tie.note.offsetHeight;
        const others = [...this.away(state, width, height).values()].filter((r) => !holds(r, x, y));
        const covers = [...document.querySelectorAll('[data-covers]')].map((el) => {
          const r = el.getBoundingClientRect();
          return { x0: r.left, y0: r.top, x1: r.right, y1: r.bottom };
        });
        const below = [x - w / 2, y + radius + 6];
        const above = [x - w / 2, y - radius - h - 6];
        const sides = [[x + radius + 8, y - h / 2], [x - radius - w - 8, y - h / 2]];
        // Under the part, unless that is the way the line goes or something is there.
        const places = sy - y > Math.abs(sx - x) ? [above, ...sides, below] : [below, above, ...sides];
        const [left, top] = places.find(([px, py]) => {
          const rect = { x0: px, y0: py, x1: px + w, y1: py + h };
          return px >= 4 && py >= 4 && px + w <= width - 4 && py + h <= height - 4
            && ![...others, ...covers].some((r) => hits(rect, r));
        }) ?? places[0];
        tie.note.style.transform = `translate(${left.toFixed(1)}px, ${top.toFixed(1)}px)`;
      }
    });
  }

  private updateTag(state: AppState, width: number, height: number) {
    const { pointer } = this.interaction;
    const [id] = state.hovered;
    const rig = pointer.inside && state.hovered.size === 1 ? this.stage.model.byId.get(id) : null;
    if (!rig) {
      this.tag.style.opacity = '0';
      return;
    }
    const hint = state.layout ? '' : rig.carriers.some((c) => state.pulled.has(c.id)) ? 'Put back' : 'Take out';
    const key = `${rig.id}|${hint}`;
    if (key !== this.tagKey) {
      this.tagKey = key;
      this.tagName.data = rig.inst.label;
      this.tagHint.textContent = hint;
    }
    const w = this.tag.offsetWidth;
    const h = this.tag.offsetHeight;
    let x = pointer.x + 16;
    let y = pointer.y + 18;
    if (pointer.touch) {
      x = pointer.x - w / 2;
      y = pointer.y - h - 56;
    } else if (x + w > width - 8) x = pointer.x - w - 14;
    x = Math.max(8, Math.min(width - w - 8, x));
    y = Math.max(8, Math.min(height - h - 8, y));
    this.tag.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
    this.tag.style.opacity = '1';
  }

  /** Checks visibility a part or two per frame, so labels also arrive in a quick
   *  cascade; once the view has settled and all have been checked, it stops. */
  private test(state: AppState) {
    const seen = `${state.look}${state.cut}${state.pulled.size}${state.out.size}${state.hidden.size}${state.only}`;
    if (this.stage.moving || seen !== this.seen || !this.eye.equals(this.camera.matrixWorld)) {
      this.seen = seen;
      this.eye.copy(this.camera.matrixWorld);
      this.owed = this.labels.length * 2;
    }
    for (let i = this.stage.big ? 1 : 2; i > 0 && this.owed > 0; i--, this.owed--) {
      const label = this.labels[this.turn++ % this.labels.length];
      const rig = this.stage.model.byId.get(label.id);
      if (rig && !this.anchors.refresh(rig) && label.ids.length > 1) {
        label.id = label.ids[(label.ids.indexOf(label.id) + 1) % label.ids.length];
      }
    }
  }

  private hide(label: Label) {
    if (label.fresh) return;
    label.fresh = true;
    label.text.style.opacity = '0';
    label.line.setAttribute('opacity', '0');
    label.dot.setAttribute('opacity', '0');
  }

  private updateLabels(dt: number, state: AppState, width: number, height: number) {
    const on = state.labels && !state.layout;
    const small = width < 700;
    const shown: Label[] = [];
    const stale = this.chosenFor.only !== state.only || this.chosenFor.selected !== state.selected || this.chosenFor.pulled !== state.pulled;
    if (on && (stale || !this.labels.length)) this.relabel(state);
    if (!on) {
      this.anchors.forget();
      this.seen = '';
    } else if (this.labels.length) this.test(state);
    const most = MOST[small ? 1 : 0];
    for (const label of this.labels) {
      const rig = this.stage.model.byId.get(label.id);
      let anchor: Vector3 | null = null;
      if (on && rig && rig.lay === 0 && shown.length < most) {
        anchor = this.anchors.get(rig, this.v);
        // While running, follow the part's centre so the line does not orbit.
        if (anchor && state.running) this.stage.centreOf(label.id, this.v);
      }
      if (anchor) {
        this.project(this.v, width, height);
        label.ax = this.v.x;
        label.ay = this.v.y;
        shown.push(label);
      } else this.hide(label);
    }
    if (!shown.length) return;

    // Columns just outside the model, kept inside the uncovered area.
    const away = this.away(state, width, height, this.bounds);
    if (this.bounds.isEmpty()) this.stage.currentBounds(this.bounds);
    let minX = Infinity, maxX = -Infinity;
    for (const label of shown) {
      minX = Math.min(minX, label.ax);
      maxX = Math.max(maxX, label.ax);
    }
    for (let i = 0; i < 8; i++) {
      this.w.set(i & 1 ? this.bounds.max.x : this.bounds.min.x, i & 2 ? this.bounds.max.y : this.bounds.min.y, i & 4 ? this.bounds.max.z : this.bounds.min.z);
      const x = this.project(this.w, width, height).x;
      minX = Math.min(minX, x + 30);
      maxX = Math.max(maxX, x - 30);
    }
    const { insets } = state;
    for (const label of shown) label.width ||= label.text.offsetWidth;
    const widest = Math.max(...shown.map((l) => l.width));
    const left = Math.max(insets.left + widest + 14, minX - 34);
    const right = Math.min(width - insets.right - widest - 14, maxX + 34);
    const centre = insets.left + (width - insets.left - insets.right) / 2;
    // Whether a name in a column, and the line to it, would run over what is out.
    const clear = (label: Label, side: -1 | 1, y: number) => {
      if (!away.size) return true;
      const x = side < 0 ? left : right;
      const text = { x0: side < 0 ? x - label.width : x, y0: y - 9, x1: side < 0 ? x : x + label.width, y1: y + 9 };
      const elbow = x - side * 16;
      const rig = this.stage.model.byId.get(label.id)!;
      const own = rig.carriers.find((c) => state.pulled.has(c.id))?.part.id;
      for (const [key, rect] of away) {
        if (hits(text, rect)) return false;
        // Its own set may be crossed: that is where the line is going.
        if (key !== own && (crosses(rect, x, y, elbow, y) || crosses(rect, elbow, y, label.ax, label.ay))) return false;
      }
      return true;
    };
    const sorted = [...shown].sort((a, b) => a.ax - b.ax);
    // Split by position, keeping the two columns reasonably even.
    let split = sorted.filter((l) => l.ax < centre).length;
    split = Math.max(Math.floor(sorted.length * 0.4), Math.min(Math.ceil(sorted.length * 0.6), split));
    sorted.forEach((l, i) => {
      l.side = i < split ? -1 : 1;
      if (!clear(l, l.side, l.ay) && clear(l, -l.side as -1 | 1, l.ay)) l.side = -l.side as -1 | 1;
    });

    const top = insets.top + 18;
    const bottom = height - insets.bottom - 18;
    const gap = small ? 19 : 24;
    for (const side of [-1, 1] as const) {
      const column = shown.filter((l) => l.side === side).sort((a, b) => a.ay - b.ay);
      const goals = column.map((l) => l.ay);
      for (let i = 0; i < goals.length; i++) goals[i] = Math.max(goals[i], i ? goals[i - 1] + gap : top);
      for (let i = goals.length - 1; i >= 0; i--) goals[i] = Math.min(goals[i], i < goals.length - 1 ? goals[i + 1] - gap : bottom);
      uncross(column, goals, (side < 0 ? left : right) - side * 16);
      column.forEach((label, i) => {
        if (!clear(label, side, goals[i])) {
          this.hide(label);
          return;
        }
        const x = side < 0 ? left : right;
        const snap = label.fresh || reducedMotion();
        label.x = snap ? x : damp(label.x, x, 12, dt);
        label.y = snap ? goals[i] : damp(label.y, goals[i], 12, dt);
        label.fresh = false;
        const textX = side < 0 ? label.x - label.width : label.x;
        label.text.style.transform = `translate(${textX.toFixed(1)}px, ${(label.y - 9).toFixed(1)}px)`;
        label.text.style.opacity = '1';
        const elbow = label.x - side * 16;
        label.line.setAttribute('d', `M${label.x - side * 6} ${label.y.toFixed(1)} L${elbow} ${label.y.toFixed(1)} L${label.ax.toFixed(1)} ${label.ay.toFixed(1)}`);
        label.line.setAttribute('opacity', '1');
        label.dot.setAttribute('cx', label.ax.toFixed(1));
        label.dot.setAttribute('cy', label.ay.toFixed(1));
        label.dot.setAttribute('opacity', '1');
      });
    }
  }

  private buildFlat(layout: Layout) {
    this.flatFor = layout;
    this.flatSeen = '';
    this.flat.replaceChildren();
    this.titles = layout.titles.map((t) => {
      const node = div('fx-title', this.flat);
      node.textContent = t.name;
      return { node, width: 0 };
    });
    this.names = layout.clusters.map((c) => {
      const node = div('fx-caption', this.flat);
      node.textContent = c.text.lines.join('\n');
      node.style.width = `${c.text.w}px`;
      node.style.visibility = 'hidden';
      return { node, shown: false };
    });
  }

  private updateFlat(state: AppState, width: number, height: number) {
    const layout = this.stage.layout;
    let settled = 1;
    if (state.layout && layout) {
      for (const cluster of layout.clusters) settled = Math.min(settled, this.stage.model.byId.get(cluster.ids[0])!.lay);
    } else settled = 0;
    const alpha = Math.max(0, (settled - 0.7) / 0.3);
    this.flat.style.opacity = String(alpha);
    this.flat.style.display = alpha > 0 ? '' : 'none';
    if (!layout || alpha <= 0) return;
    if (this.flatFor !== layout) this.buildFlat(layout);

    const { camera } = this;
    const seen = `${camera.matrixWorld.elements.map((e) => e.toFixed(4))}|${camera.view?.offsetX},${camera.view?.offsetY}|${width}x${height}|${state.labels}|${[...state.selected][0]}|${[...state.hovered][0]}|${state.segment}`;
    if (seen === this.flatSeen) return;
    this.flatSeen = seen;

    // Whatever the interface covers is no place for a name.
    const taken: Rect[] = [...document.querySelectorAll('[data-covers]')].map((el) => {
      const r = el.getBoundingClientRect();
      return { x0: r.left, y0: r.top, x1: r.right, y1: r.bottom };
    });
    layout.titles.forEach((title, i) => {
      const entry = this.titles[i];
      this.project(this.v.copy(title.anchor), width, height);
      this.w.copy(title.anchor);
      this.w.x += title.width;
      const span = this.project(this.w, width, height).x - this.v.x;
      const x = this.v.x;
      const y = this.v.y - 14;
      entry.node.style.transform = `translate(${x.toFixed(1)}px, ${y.toFixed(1)}px)`;
      entry.node.style.minWidth = `${Math.max(0, span).toFixed(0)}px`;
      entry.width ||= entry.node.scrollWidth;
      taken.push({ x0: x, y0: y, x1: x + Math.max(span, entry.width), y1: y + 20 });
    });

    // Where the parts of each cluster are on screen: no name may cover any.
    const footprints = layout.clusters.map(({ box, foot }) => {
      const rect = { x0: Infinity, y0: Infinity, x1: -Infinity, y1: -Infinity, at: 0 };
      for (let i = 0; i < 8; i++) {
        this.w.set(i & 1 ? box.max.x : box.min.x, i & 2 ? box.max.y : box.min.y, i & 4 ? box.max.z : box.min.z);
        this.project(this.w, width, height);
        rect.x0 = Math.min(rect.x0, this.w.x);
        rect.x1 = Math.max(rect.x1, this.w.x);
        rect.y0 = Math.min(rect.y0, this.w.y);
        rect.y1 = Math.max(rect.y1, this.w.y);
      }
      rect.at = this.project(this.v.copy(foot), width, height).x;
      return rect;
    });

    // Names are placed in order of importance: what is chosen, then the biggest.
    // Zooming in makes room for more of them.
    const wanted = (i: number) => layout.clusters[i].ids.some((id) => state.selected.has(id) || state.hovered.has(id));
    const area = (i: number) => (footprints[i].x1 - footprints[i].x0) * (footprints[i].y1 - footprints[i].y0);
    const order = layout.clusters.map((_, i) => i).sort((a, b) => Number(wanted(b)) - Number(wanted(a)) || area(b) - area(a));
    // The boxes round parts are generous. One segment on the table must have
    // all its names, so it may use their margins when there is no other room.
    const inner = footprints.map((f) => {
      const x = (f.x1 - f.x0) * 0.12, y = (f.y1 - f.y0) * 0.16;
      return { x0: f.x0 + x, y0: f.y0 + y, x1: f.x1 - x, y1: f.y1 - y };
    });
    const rounds = state.layoutOf ? [footprints, inner] : [footprints];
    const placed: Rect[] = [];
    for (const i of order) {
      const { text } = layout.clusters[i];
      const entry = this.names[i];
      const f = footprints[i];
      const inView = f.x1 > 0 && f.x0 < width && f.y1 > 0 && f.y0 < height;
      const free = (rect: Rect, parts: Rect[]) => inView && rect.y0 >= 0 && rect.y1 <= height - 2
        && !taken.some((t) => hits(rect, t))
        && !placed.some((t) => hits(rect, t))
        && !parts.some((f, k) => k !== i && hits(rect, f));
      let spot: Rect | undefined;
      for (const parts of state.labels ? rounds : []) {
        // Under the middle of its parts, or a little to one side.
        for (const shift of [0, -0.34, 0.34]) {
          const x = Math.max(4, Math.min(width - text.w - 4, footprints[i].at - text.w * (0.5 - shift)));
          const y = footprints[i].y1 + 2;
          const rect = { x0: x, y0: y, x1: x + text.w, y1: y + text.lines.length * CAPTION_LINE };
          if (!free(rect, parts)) continue;
          spot = rect;
          break;
        }
        if (spot) break;
      }
      const show = !!spot;
      if (spot) {
        placed.push(spot);
        entry.node.style.transform = `translate(${spot.x0.toFixed(1)}px, ${spot.y0.toFixed(1)}px)`;
        entry.node.classList.toggle('on', wanted(i));
      }
      if (show !== entry.shown) {
        entry.shown = show;
        entry.node.style.visibility = show ? '' : 'hidden';
      }
    }
  }
}
