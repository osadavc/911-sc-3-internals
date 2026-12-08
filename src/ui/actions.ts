// What buttons and keys do, in one place.
import { animate } from 'motion';
import { wrap } from '../engine/kinematics';
import { clock, useStore, type Look, type CameraKind } from '../state/store';
import { reducedMotion } from './hooks';

/* ------------------------------------------------------------------ exploded view */

let glide: { stop(): void } | null = null;
let heading: number | null = null;

export function stopGlide() {
  glide?.stop();
  glide = null;
  heading = null;
}

/** Out if it is in or on its way in, and the other way about. */
export function toggleExplode() {
  glideExplode((heading ?? useStore.getState().explode) > 0.5 ? 0 : 1);
}

/** Springs the exploded view to a value, starting from wherever it is now. */
export function glideExplode(to: number) {
  stopGlide();
  const { explode, setExplode } = useStore.getState();
  if (reducedMotion()) return setExplode(to);
  heading = to;
  glide = animate(explode, to, {
    type: 'spring',
    duration: 0.65,
    bounce: 0,
    onUpdate: (v) => {
      // Going to the flat lay or starting over takes the slider back.
      if (useStore.getState().layout) return stopGlide();
      setExplode(Math.abs(v - to) < 0.002 ? to : v);
    },
    onComplete: () => {
      setExplode(to);
      glide = null;
      heading = null;
    },
  });
}

/* ------------------------------------------------------------------ views */

export function toggleLook(look: Look) {
  const s = useStore.getState();
  if (s.layout) s.setLayout(false);
  s.setLook(useStore.getState().look === look ? 'solid' : look);
}

export function toggleFlatLay() {
  stopGlide();
  const s = useStore.getState();
  if (s.layout) return s.setLayout(false);
  // With a segment chosen, it is the whole engine that is asked for here; the
  // card has "Flat lay this" for the segment.
  s.setExplode(0);
  s.setLayout(true);
}

export function toggleRun() {
  stopGlide();
  const s = useStore.getState();
  s.setRun(!s.run);
}

export function resetAll() {
  stopGlide();
  useStore.getState().reset();
}

/** Stop the engine and put the crank at `phi`. */
export function scrubTo(phi: number) {
  const s = useStore.getState();
  if (s.running) s.setRunning(false);
  clock.phi = wrap(phi);
}

/** A fixed view stays fixed: it also stops the turning. */
export function lookFrom(kind: CameraKind) {
  const s = useStore.getState();
  s.setAutoRotate(false);
  // On the flat lay, home and top re-centre the table; the rest are views of the engine.
  if (s.layout && kind !== 'home' && kind !== 'top') s.setLayout(false);
  s.frame(kind);
}
