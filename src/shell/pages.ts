// The car and the engine explorer are two pages of one document, so that going
// from one to the other is a single move with nothing reloading. This holds
// which page is wanted, the addresses, and the clock of the move between them.
import { invalidate } from '@react-three/fiber';
import type { Vector3 } from 'three';
import { create } from 'zustand';

export type Page = 'car' | 'engine';

/** A camera in the engine's own coordinates: enough to set another up the same. */
export interface Pose {
  position: Vector3;
  target: Vector3;
  fov: number;
  offsetX: number;
  offsetY: number;
}

const base = import.meta.env.BASE_URL;
export const CAR_URL = base;
export const ENGINE_URL = `${base}engine.html`;
export const pageAt = (path: string): Page => (/\/engine(\.html)?\/?$/.test(path) ? 'engine' : 'car');
const TITLES: Record<Page, string> = {
  car: 'Flat Six · 1983 911 SC 3.0',
  engine: 'Flat Six · 911 SC 3.0 engine explorer',
};

const landing = pageAt(location.pathname);

interface Pages {
  /** The page being shown, or being moved to. */
  page: Page;
  moving: boolean;
  /** Pages that have been mounted. The other one is readied once this one is up. */
  car: boolean;
  engine: boolean;
  /** The car and its engine are in and drawn. */
  carReady: boolean;
}

export const usePages = create<Pages>()(() => ({
  page: landing,
  moving: false,
  car: landing === 'car',
  engine: landing === 'engine',
  carReady: false,
}));

/** True when this page is the one in front of the person, and still. */
export const isActive = (page: Page) => {
  const s = usePages.getState();
  return s.page === page && !s.moving;
};

/**
 * How far along the way from car (all 0) to explorer (all 1) things are: the
 * engine out of the car, the camera on its way to the explorer's view of it,
 * and the explorer faded in over the car.
 */
const there = landing === 'engine' ? 1 : 0;
export const move = {
  /** Whether the move, not the hand, is driving the car and its camera. */
  on: false,
  drop: there,
  aim: there,
  fade: there,
  /** Time scale, for looking at it slowly. */
  rate: 1,
};

/** What the explorer offers once it is up. */
export const explorer = {
  /** Where it is looking from; null until it has framed the engine. */
  pose: null as null | (() => Pose | null),
  /** Puts everything back and looks from home. */
  settle: null as null | ((smooth: boolean) => void),
  /** The element the explorer is drawn in, faded by the move. */
  layer: null as HTMLElement | null,
};

const calm = () => matchMedia('(prefers-reduced-motion: reduce)').matches;
const towards = (from: number, to: number, step: number) => (from < to ? Math.min(to, from + step) : Math.max(to, from - step));
export const ease = (t: number) => t * t * (3 - 2 * t);

let frame = 0;
let last = 0;
let waited = 0;
let settled = false;

function paint() {
  if (explorer.layer) explorer.layer.style.opacity = String(ease(move.fade));
}

function finish() {
  frame = 0;
  const { page } = usePages.getState();
  // Back at the car, it takes itself over again; at the engine it waits, hidden.
  if (page === 'car') move.on = false;
  usePages.setState({ moving: false });
  paint();
  invalidate();
}

function tick(now: number) {
  const dt = Math.min(0.05, Math.max(0, (now - last) / 1000)) * move.rate;
  last = now;
  const { page, carReady } = usePages.getState();
  const pose = explorer.pose?.() ?? null;
  let done: boolean;
  if (page === 'engine') {
    if (pose && !settled) {
      explorer.settle?.(false);
      settled = true;
    }
    if (!calm()) {
      move.on = true;
      move.drop = towards(move.drop, 1, dt / 1.35);
      if (pose && move.drop > 0.15) move.aim = towards(move.aim, 1, dt / 1.25);
    }
    if (pose && (calm() || move.aim >= 1)) move.fade = towards(move.fade, 1, dt / (calm() ? 0.35 : 0.55));
    done = move.fade >= 1;
  } else {
    // First the explorer puts itself in order, and the car gets ready behind it.
    if (pose && !settled) {
      if (move.fade >= 1) explorer.settle?.(true);
      settled = true;
    }
    if (carReady) waited += dt;
    if (!calm() && move.fade > 0) move.on = true;
    if (carReady && waited > 0.35) {
      move.fade = towards(move.fade, 0, dt / (calm() ? 0.35 : 0.4));
      if (calm()) move.drop = move.aim = 0;
      else {
        // The car moves only once the explorer is gone, or there would be two.
        if (move.fade < 0.08) move.aim = towards(move.aim, 0, dt / 1.2);
        if (move.aim < 0.9) move.drop = towards(move.drop, 0, dt / 1.3);
      }
    }
    done = move.fade <= 0 && move.aim <= 0 && move.drop <= 0;
  }
  paint();
  invalidate();
  if (done) finish();
  else frame = requestAnimationFrame(tick);
}

/** Starts, or turns round, the move to a page. */
function go(page: Page) {
  if (usePages.getState().page === page) return;
  document.title = TITLES[page];
  // Turned round mid-way there is nothing to wait for.
  waited = move.fade >= 1 ? 0 : 1;
  settled = false;
  usePages.setState({ page, moving: true, [page]: true });
  cancelAnimationFrame(frame);
  last = performance.now();
  frame = requestAnimationFrame(tick);
}

/** A click during the move goes straight to the end of it. */
export function skip() {
  const { page, moving, carReady } = usePages.getState();
  if (!moving) return;
  if (page === 'engine' && explorer.pose?.()) move.drop = move.aim = move.fade = 1;
  else if (page === 'car' && carReady) move.drop = move.aim = move.fade = 0;
}

/** Mounts the other page ahead of being asked for it. */
export const ready = (page: Page) => {
  if (!usePages.getState()[page]) usePages.setState({ [page]: true });
};

export function inspect() {
  if (usePages.getState().page === 'engine') return;
  history.pushState({ from: 'car' }, '', ENGINE_URL);
  go('engine');
}

export function backToCar() {
  if (usePages.getState().page === 'car') return;
  // If we came from the car, going back is the browser's Back.
  if ((history.state as { from?: string } | null)?.from === 'car') history.back();
  else {
    history.pushState(null, '', CAR_URL);
    go('car');
  }
}

addEventListener('popstate', () => go(pageAt(location.pathname)));
document.title = TITLES[landing];
if (import.meta.env.DEV) Object.assign(window, { __pages: { usePages, move, explorer, inspect, backToCar } });
