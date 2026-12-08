// The engine's pieces, down the left edge. One click takes one out; another puts
// it back. A row opens to show what the piece is made of.
import { useEffect } from 'react';
import { SEGMENTS, type Segment } from '../data/segments';
import { useStore } from '../state/store';
import { stopGlide } from './actions';
import { hoverProps, useUi } from './hooks';
import { Icon } from './Icon';

function PartRow({ name, ids }: { name: string; ids: string[] }) {
  const out = useStore((s) => ids.filter((id) => s.pulled.has(id)).length);
  const chosen = useStore((s) => ids.some((id) => s.selected.has(id)));
  return (
    <li>
      <button
        type="button"
        className={`row part${out ? ' out' : ''}${chosen ? ' chosen' : ''}`}
        aria-pressed={out > 0}
        {...hoverProps(ids)}
        onClick={() => {
          useUi.getState().setSheet(false);
          useStore.getState().toggleParts(ids);
        }}
      >
        <span>{name}</span>
        {ids.length > 1 && <small>×{ids.length}</small>}
      </button>
    </li>
  );
}

function SegmentRow({ segment }: { segment: Segment }) {
  const { id, name, ids, parts } = segment;
  const out = useStore((s) => s.out.has(id) || (s.layout && s.layoutOf === id));
  const hidden = useStore((s) => !s.layout && s.hidden.has(id));
  const chosen = useStore((s) => s.segment === id);
  const some = useStore((s) => !s.layout && !s.out.has(id) && ids.some((i) => s.pulled.has(i)));
  const open = useUi((s) => s.open === id);
  return (
    <li>
      <div className={`segment${out ? ' out' : ''}${some ? ' some' : ''}${chosen ? ' chosen' : ''}${hidden ? ' hidden' : ''}`}>
        <button
          type="button"
          className="row"
          aria-pressed={out}
          title={hidden ? `Show the ${name.toLowerCase()}` : some ? 'Some of its parts are out' : undefined}
          {...hoverProps(ids)}
          onClick={() => {
            stopGlide();
            useUi.getState().setSheet(false);
            useStore.getState().toggleSegment(id);
          }}
        >
          <span>{name}</span>
          {hidden && <small>hidden</small>}
          {some && <span className="sr-only">, some parts out</span>}
        </button>
        <button type="button" className="round" aria-expanded={open} aria-label={`Parts of the ${name.toLowerCase()}`} onClick={() => useUi.getState().setOpen(open ? null : id)}>
          <Icon name="next" />
        </button>
      </div>
      {open && (
        <ul>
          {parts.map((p) => (
            <PartRow key={p.part.id} name={p.part.name} ids={p.ids} />
          ))}
        </ul>
      )}
    </li>
  );
}

export function Explorer() {
  const changed = useStore((s) => s.out.size > 0 || s.pulled.size > 0 || s.hidden.size > 0 || s.only !== null);
  const layout = useStore((s) => s.layout);
  const shown = useUi((s) => s.sheet);
  // On a narrow screen a touch anywhere else puts the list away.
  useEffect(() => {
    if (!shown) return;
    const away = (e: PointerEvent) => {
      const target = e.target as Element;
      if (target.closest('.explorer, .pieces')) return;
      useUi.getState().setSheet(false);
      // A touch on the engine only closes the list; it doesn't also pick a part.
      if (target instanceof HTMLCanvasElement) e.stopPropagation();
    };
    window.addEventListener('pointerdown', away, true);
    return () => window.removeEventListener('pointerdown', away, true);
  }, [shown]);
  return (
    <nav className={shown ? 'explorer open' : 'explorer'} aria-label="Pieces of the engine" data-covers>
      <ul className="segments">
        {SEGMENTS.map((segment) => (
          <SegmentRow key={segment.id} segment={segment} />
        ))}
      </ul>
      {changed && !layout && (
        <button type="button" className="quiet back" title="Put all back (Backspace)" onClick={() => useStore.getState().putAllBack()}>
          Put all back
        </button>
      )}
    </nav>
  );
}
