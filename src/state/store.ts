// Shared app state. The 3D scene and the UI only talk through this store.
import { create } from 'zustand';
import { SEGMENT, SEGMENT_OF, type SegmentId } from '../data/segments';
import { CUT_RANGE, CUT_START } from '../engine/section';

export type Look = 'solid' | 'xray' | 'cutaway';
/**
 * 'home' and the six directions turn and fit; 'all' fits without turning;
 * 'segment' turns to show a segment that is out; 'parts' goes to some parts.
 * Directions are the car's: 'front' is the flywheel end, 'rear' the fan end.
 */
export type CameraKind = 'home' | 'all' | 'segment' | 'parts' | 'front' | 'rear' | 'left' | 'right' | 'top' | 'under';

/**
 * Crank angle lives outside React: it changes every frame. The scene advances
 * it while `running`; UI reads it in its own rAF loop and may write it to scrub.
 */
export const clock = { phi: 0 };

export interface CameraCommand { kind: CameraKind; segment?: SegmentId; ids?: readonly string[]; snap?: boolean; nonce: number }
export interface Insets { top: number; right: number; bottom: number; left: number }

export interface AppState {
  ready: boolean;
  progress: number;
  look: Look;
  /** Exploded view amount, 0..1. */
  explode: number;
  /** Flat lay ("knolling"), of the whole engine or of one segment. */
  layout: boolean;
  layoutOf: SegmentId | null;
  /** The engine is being run: crank controls and strokes are showing. */
  run: boolean;
  /** The look to give back when running stops, unless another is chosen meanwhile. */
  lookBefore: Look | null;
  running: boolean;
  /** Displayed crank speed in slow motion, revolutions per minute. */
  speed: number;
  /** Cutaway plane: parts with z > cut (mm) are sliced away. See engine/section. */
  cut: number;
  cutRange: [number, number];

  /** Segments taken out of the engine. */
  out: ReadonlySet<SegmentId>;
  /** Single instances taken out. */
  pulled: ReadonlySet<string>;
  hidden: ReadonlySet<SegmentId>;
  /** This segment stays solid and everything else turns to glass. */
  only: SegmentId | null;
  /** What the card is about: one segment, or some copies of one part. */
  segment: SegmentId | null;
  selected: ReadonlySet<string>;
  hovered: ReadonlySet<string>;
  /** Hovered from the interface by name, not by pointing at the engine. */
  hoverNamed: boolean;

  labels: boolean;
  /** The view turns slowly by itself. */
  autoRotate: boolean;
  camera: CameraCommand;
  /** Screen pixels covered by UI, so the scene can centre in what is left. */
  insets: Insets;

  setReady(ready: boolean): void;
  setProgress(progress: number): void;
  /** Takes a segment out, or puts it back. */
  toggleSegment(id: SegmentId): void;
  /** Takes parts out, or puts them back if any of them are out. */
  toggleParts(ids: readonly string[]): void;
  /** Takes parts out and chooses them; on the flat lay, goes to them. */
  takeParts(ids: readonly string[]): void;
  /** Brings up a segment's card without moving anything. */
  chooseSegment(id: SegmentId): void;
  clearSelection(): void;
  putAllBack(): void;
  setOnly(id: SegmentId | null): void;
  hide(id: SegmentId): void;
  setLayout(on: boolean, of?: SegmentId | null): void;
  setLook(look: Look): void;
  setExplode(v: number): void;
  setRun(on: boolean): void;
  setRunning(on: boolean): void;
  setSpeed(v: number): void;
  setCut(v: number): void;
  setLabels(v: boolean): void;
  setAutoRotate(v: boolean): void;
  hover(ids: readonly string[] | null, named?: boolean): void;
  frame(kind: CameraKind, about?: { segment?: SegmentId; ids?: readonly string[]; snap?: boolean }): void;
  setInsets(insets: Insets): void;
  /** Everything back and looked at from home; `snap` without moving there. */
  reset(snap?: boolean): void;
}

let nonce = 0;
const clamp = (v: number, lo: number, hi: number) => Math.min(hi, Math.max(lo, v));
const none: ReadonlySet<never> = new Set<never>();
const plus = <T>(set: ReadonlySet<T>, ...items: T[]) => new Set([...set, ...items]);
const minus = <T>(set: ReadonlySet<T>, items: Iterable<T>): ReadonlySet<T> => {
  const next = new Set(set);
  for (const item of items) next.delete(item);
  return next.size === set.size ? set : next;
};
const same = (set: ReadonlySet<string>, ids: readonly string[]) => set.size === ids.length && ids.every((id) => set.has(id));
const unselected = { segment: null, selected: none as ReadonlySet<string> };

const initial = {
  look: 'solid' as Look,
  explode: 0,
  layout: false,
  layoutOf: null,
  run: false,
  lookBefore: null as Look | null,
  running: false,
  speed: 30,
  cut: CUT_START,
  cutRange: CUT_RANGE,
  out: none as ReadonlySet<SegmentId>,
  pulled: none as ReadonlySet<string>,
  hidden: none as ReadonlySet<SegmentId>,
  only: null,
  ...unselected,
  hovered: none as ReadonlySet<string>,
  hoverNamed: false,
  labels: false,
  autoRotate: false,
};

export const useStore = create<AppState>()((set, get) => ({
  ...initial,
  ready: false,
  progress: 0,
  camera: { kind: 'home', nonce: 0 },
  insets: { top: 0, right: 0, bottom: 0, left: 0 },

  setReady: (ready) => set({ ready }),
  setProgress: (progress) => set({ progress }),

  toggleSegment: (id) => {
    const s = get();
    // On the flat lay the list chooses what is on the table.
    if (s.layout) return s.setLayout(true, s.layoutOf === id ? null : id);
    if (s.hidden.has(id)) return set({ hidden: minus(s.hidden, [id]) });
    if (s.out.has(id)) {
      const { ids } = SEGMENT.get(id)!;
      set({
        out: minus(s.out, [id]),
        pulled: minus(s.pulled, ids),
        segment: s.segment === id ? null : s.segment,
        selected: minus(s.selected, ids),
        only: s.only === id ? null : s.only,
      });
      s.frame('all');
    } else {
      set({ out: plus(s.out, id), segment: id, selected: none, only: s.only === id ? id : null });
      s.frame('segment', { segment: id });
    }
  },

  toggleParts: (ids) => {
    const s = get();
    if (s.layout) return set(same(s.selected, ids) ? unselected : { segment: null, selected: new Set(ids) });
    if (!ids.some((id) => s.pulled.has(id))) return s.takeParts(ids);
    const selected = minus(s.selected, ids);
    set({ pulled: minus(s.pulled, ids), selected, only: selected.size || s.segment ? s.only : null });
    s.frame('all');
  },
  takeParts: (ids) => {
    const segments = ids.map((id) => SEGMENT_OF.get(id)!);
    // A table of one segment may not hold them.
    const { layout, layoutOf } = get();
    if (layout && layoutOf && segments.some((g) => g !== layoutOf)) get().setLayout(true);
    const s = get();
    if (s.layout) set({ segment: null, selected: new Set(ids) });
    else {
      set({
        pulled: plus(s.pulled, ...ids),
        segment: null,
        selected: new Set(ids),
        hidden: minus(s.hidden, segments),
        only: s.only && segments.every((g) => g === s.only) ? s.only : null,
      });
    }
    s.frame('parts', { ids });
  },

  chooseSegment: (segment) => set((s) => ({ segment, selected: none, only: s.only === segment ? segment : null })),
  // Closing the card also ends "only this": the card is where it shows.
  clearSelection: () => {
    const { segment, selected, only } = get();
    if (!segment && !selected.size && !only) return;
    set({ ...unselected, only: null });
    if (only) get().frame('all');
  },
  putAllBack: () => {
    set({ out: none, pulled: none, hidden: none, only: null, explode: 0, ...unselected });
    get().frame('all');
  },
  setOnly: (only) => {
    set({ only });
    get().frame('all');
  },
  // What is hidden goes back in its place, so showing it again assembles it.
  hide: (id) => {
    const s = get();
    set({ hidden: plus(s.hidden, id), out: minus(s.out, [id]), pulled: minus(s.pulled, SEGMENT.get(id)!.ids), only: null, ...unselected });
    s.frame('all');
  },

  setLayout: (layout, of = null) => {
    const layoutOf = layout ? of : null;
    set({
      layout,
      layoutOf,
      segment: layoutOf,
      selected: none,
      hovered: none,
      hoverNamed: false,
      ...(layout ? { run: false, running: false, look: 'solid' as Look, lookBefore: null } : { segment: null }),
    });
    if (layout) clock.phi = 0;
    get().frame(layout ? 'top' : 'home');
  },
  setLook: (look) => set({ look, lookBefore: null }),
  setExplode: (v) => set({ explode: clamp(v, 0, 1), layout: false, layoutOf: null }),
  setRun: (run) => {
    if (get().layout) get().setLayout(false);
    const { look, lookBefore } = get();
    set({
      run,
      running: run,
      look: run ? 'cutaway' : (lookBefore ?? look),
      lookBefore: run ? look : null,
      ...unselected,
      only: null,
    });
    if (!run) clock.phi = 0;
  },
  setRunning: (running) => set({ running }),
  setSpeed: (v) => set({ speed: clamp(v, 2, 600) }),
  setCut: (v) => set((s) => ({ cut: clamp(v, ...s.cutRange) })),
  setLabels: (labels) => set({ labels }),
  setAutoRotate: (autoRotate) => set({ autoRotate }),
  hover: (ids, named = false) => {
    const { hovered, hoverNamed } = get();
    if (!ids?.length) {
      if (hovered.size) set({ hovered: none, hoverNamed: false });
    } else if (!same(hovered, ids) || named !== hoverNamed) set({ hovered: new Set(ids), hoverNamed: named });
  },
  frame: (kind, about) => set({ camera: { kind, ...about, nonce: ++nonce } }),
  setInsets: (insets) => set({ insets }),
  reset: (snap) => {
    clock.phi = 0;
    // The cut range belongs to the model, not to this visit.
    set({ ...initial, cutRange: get().cutRange });
    get().frame('home', { snap });
  },
}));
