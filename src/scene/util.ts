// Small maths helpers shared by the scene. Nothing here allocates per frame.

export const clamp = (v: number, lo = 0, hi = 1) => Math.min(hi, Math.max(lo, v));

/** Frame-rate independent exponential approach. */
export const damp = (from: number, to: number, rate: number, dt: number) => to + (from - to) * Math.exp(-rate * dt);

export const smoothstep = (a: number, b: number, x: number) => {
  const t = clamp((x - a) / (b - a));
  return t * t * (3 - 2 * t);
};

export const easeInOut = (t: number) => (t < 0.5 ? 4 * t * t * t : 1 - (-2 * t + 2) ** 3 / 2);

export interface SpringState { x: number; v: number }

/** Damped spring, integrated in small steps so a slow frame cannot blow it up. */
export function stepSpring(s: SpringState, target: number, dt: number, omega: number, zeta: number) {
  const n = Math.max(1, Math.ceil(dt * 120));
  const h = dt / n;
  for (let i = 0; i < n; i++) {
    s.v += (omega * omega * (target - s.x) - 2 * zeta * omega * s.v) * h;
    s.x += s.v * h;
  }
  if (Math.abs(target - s.x) < 2e-4 && Math.abs(s.v) < 2e-3) {
    s.x = target;
    s.v = 0;
  }
}

let reduced = false;
if (typeof matchMedia === 'function') {
  const query = matchMedia('(prefers-reduced-motion: reduce)');
  reduced = query.matches;
  query.addEventListener('change', (e) => { reduced = e.matches; });
}
export const reducedMotion = () => reduced;
