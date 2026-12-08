// While the engine runs: which stroke the followed cylinder is on, and the six
// side by side.
import { useStore } from '../state/store';
import { scrubTo } from './actions';
import { STROKES, toCrank, useStroke } from './crank';
import { Firing } from './Firing';
import { useUi } from './hooks';

export function RunPanel() {
  const cyl = useUi((s) => s.cyl);
  const timing = useUi((s) => s.timing);
  const stroke = useStroke(cyl);
  const busy = useStore((s) => !!s.segment || s.selected.size > 0);
  const now = STROKES.find((s) => s.id === stroke)!;
  // The card has the corner while something is chosen.
  if (busy) return null;
  return (
    <section className="card run" aria-label="Stroke" data-covers>
      <p className="over">Cylinder {cyl}</p>
      <h2>{now.name}</h2>
      <p className="text">{now.text}</p>
      <div className="strokes">
        {STROKES.map((s, i) => (
          <button
            key={s.id}
            type="button"
            className="quiet"
            aria-current={s.id === stroke ? 'step' : undefined}
            onClick={() => scrubTo(toCrank(i * 180 + 90, cyl))}
          >
            {s.name}
          </button>
        ))}
      </div>
      <Firing />
      <div className="actions">
        <button type="button" className="quiet" aria-pressed={timing} title="Valve timing is approximate" onClick={() => useUi.getState().setTiming(!timing)}>
          Valve timing
        </button>
      </div>
    </section>
  );
}
