// The six cylinders as they sit in the car, front at the top: each piston moves
// with the crank and its chamber lights on the power stroke. Click one to follow it.
import { useRef } from 'react';
import { pinX, spec, wrap } from '../engine/kinematics';
import { clock } from '../state/store';
import { bankName, CYLINDERS } from './catalog';
import { toLocal, useCrank } from './crank';
import { useUi } from './hooks';

/** Piston travel in the little bore, in pixels. */
const HEAD = 6;
const TRAVEL = 30;

const ORDER = [...CYLINDERS].sort((a, b) => a.fire - b.fire).map((c) => c.n);

export function Firing() {
  const chosen = useUi((s) => s.cyl);
  const bores = useRef(new Map<number, HTMLElement>());

  const place = (phi: number) => {
    for (const [n, bore] of bores.current) {
      const a = toLocal(phi, n);
      const down = (spec.PIN_X_TDC - pinX(a)) / spec.STROKE;
      bore.style.setProperty('--x', `${HEAD + down * TRAVEL}px`);
      bore.style.setProperty('--fire', a >= 360 && a < 540 ? String(1 - (a - 360) / 240) : '0');
    }
  };
  useCrank(place);

  return (
    <div className="firing" role="group" aria-label="Cylinders, by bank">
      {(['L', 'R'] as const).map((bank) => (
        <div key={bank} className={`bank ${bank}`}>
          <span>{bank === 'L' ? 'Left' : 'Right'}</span>
          {CYLINDERS.filter((c) => c.bank === bank)
            .sort((a, b) => a.z - b.z)
            .map((c) => (
              <button
                key={c.n}
                type="button"
                className="cyl"
                aria-pressed={chosen === c.n}
                aria-label={`Follow cylinder ${c.n}, ${bankName(bank)}`}
                onClick={() => useUi.getState().setCyl(c.n)}
              >
                {c.n}
                <i
                  className="bore"
                  ref={(el) => {
                    if (!el) return;
                    bores.current.set(c.n, el);
                    place(wrap(clock.phi));
                    return () => void bores.current.delete(c.n);
                  }}
                >
                  <i />
                </i>
              </button>
            ))}
        </div>
      ))}
      <p>Firing order {ORDER.join('-')}</p>
    </div>
  );
}
