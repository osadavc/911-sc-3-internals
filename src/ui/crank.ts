// Reading the crank angle, which changes every frame outside React.
import { useEffect, useRef, useState } from 'react';
import { localPhi, strokeAt, wrap, type Stroke } from '../engine/kinematics';
import { clock } from '../state/store';
import { CYLINDERS } from './catalog';

export const STROKES: { id: Stroke; name: string; text: string }[] = [
  { id: 'intake', name: 'Intake', text: 'The intake valve opens and the piston moves down, drawing in fresh mixture.' },
  { id: 'compression', name: 'Compression', text: 'The intake valve closes and the rising piston squeezes the mixture.' },
  { id: 'power', name: 'Power', text: 'Lit just before the top, the burning mixture drives the piston down.' },
  { id: 'exhaust', name: 'Exhaust', text: 'The exhaust valve opens and the rising piston pushes the spent gas out.' },
];

const fireOf = (cyl: number) => CYLINDERS.find((c) => c.n === cyl)!.fire;

/** Where one cylinder is in its own cycle. Without a cylinder, the crank angle is the cycle. */
export const toLocal = (phi: number, cyl?: number) => localPhi(cyl, phi);
export const toCrank = (local: number, cyl?: number) => (cyl === undefined ? wrap(local) : wrap(local + fireOf(cyl) - 360));

/** Runs `fn` with the crank angle on every frame in which it has changed. */
export function useCrank(fn: (phi: number) => void) {
  const latest = useRef(fn);
  latest.current = fn;
  useEffect(() => {
    let frame = 0;
    let last = -1;
    const tick = () => {
      const phi = wrap(clock.phi);
      if (phi !== last) {
        latest.current(phi);
        last = phi;
      }
      frame = requestAnimationFrame(tick);
    };
    tick();
    return () => cancelAnimationFrame(frame);
  }, []);
}

export function useStroke(cyl?: number) {
  const [stroke, setStroke] = useState<Stroke>(() => strokeAt(toLocal(clock.phi, cyl)));
  useCrank((phi) => setStroke(strokeAt(toLocal(phi, cyl))));
  // The crank may be standing still when the cylinder changes.
  useEffect(() => setStroke(strokeAt(toLocal(clock.phi, cyl))), [cyl]);
  return stroke;
}
