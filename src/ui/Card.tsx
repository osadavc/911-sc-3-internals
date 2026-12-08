// A small card for whatever is chosen: its name, what it does, and what can be
// done with it.
import { useState } from 'react';
import { INSTANCE, partOf } from '../data/parts';
import { SEGMENT, SEGMENT_OF, type SegmentId } from '../data/segments';
import { useStore } from '../state/store';
import { stopGlide } from './actions';
import { Icon } from './Icon';

function Close() {
  return (
    <button type="button" className="round close" aria-label="Close" title="Close (Esc)" onClick={() => useStore.getState().clearSelection()}>
      <Icon name="close" />
    </button>
  );
}

function SegmentCard({ id }: { id: SegmentId }) {
  const out = useStore((s) => s.out.has(id));
  const only = useStore((s) => s.only === id);
  const hidden = useStore((s) => s.hidden.has(id));
  const layout = useStore((s) => s.layout);
  const segment = SEGMENT.get(id)!;
  const s = useStore.getState;
  return (
    <>
      <p className="over">{segment.ids.length} pieces</p>
      <h2>{segment.name}</h2>
      <Close />
      <p>{segment.about}</p>
      <div className="actions">
        {layout ? (
          <>
            <button type="button" className="quiet main" onClick={() => s().setLayout(true)}>
              Lay out everything
            </button>
            <button type="button" className="quiet" onClick={() => s().setLayout(false)}>
              Assemble
            </button>
          </>
        ) : (
          <>
            <button
              type="button"
              className="quiet main"
              onClick={() => {
                stopGlide();
                s().toggleSegment(id);
              }}
            >
              {hidden ? 'Show' : out ? 'Put back' : 'Take out'}
            </button>
            <button type="button" className="quiet" aria-pressed={only} title="Turn everything else to glass" onClick={() => s().setOnly(only ? null : id)}>
              Only this
            </button>
            <button
              type="button"
              className="quiet"
              onClick={() => {
                stopGlide();
                s().setLayout(true, id);
              }}
            >
              Flat lay this
            </button>
            {!hidden && (
              <button type="button" className="quiet" onClick={() => s().hide(id)}>
                Hide
              </button>
            )}
          </>
        )}
      </div>
    </>
  );
}

function PartCard({ ids }: { ids: string[] }) {
  const out = useStore((s) => ids.some((id) => s.pulled.has(id)));
  const layout = useStore((s) => s.layout);
  const [more, setMore] = useState(false);
  const part = partOf(ids[0]);
  const segment = SEGMENT.get(SEGMENT_OF.get(ids[0])!)!;
  const { cyl } = INSTANCE.get(ids[0])!;
  const s = useStore.getState;
  return (
    <>
      <p className="over">
        <button type="button" title={`About the whole ${segment.name.toLowerCase()}`} onClick={() => s().chooseSegment(segment.id)}>
          {segment.name}
        </button>
        {ids.length === 1 && cyl ? ` · cylinder ${cyl}` : ''}
      </p>
      <h2>
        {part.name}
        {ids.length > 1 && <small> ×{ids.length}</small>}
      </h2>
      <Close />
      <div className="body">
        <p>{part.summary}</p>
        {more && (
          <div className="more">
            {part.detail && <p>{part.detail}</p>}
            <dl>
              {[['Material', part.material] as const, ...(part.facts ?? [])].map(
                ([term, value]) =>
                  value && (
                    <div key={term}>
                      <dt>{term}</dt>
                      <dd>{value}</dd>
                    </div>
                  ),
              )}
            </dl>
          </div>
        )}
      </div>
      <div className="actions">
        {!layout && (
          <button type="button" className="quiet main" onClick={() => s().toggleParts(ids)}>
            {out ? 'Put back' : 'Take out'}
          </button>
        )}
        <button type="button" className="quiet" aria-expanded={more} onClick={() => setMore(!more)}>
          {more ? 'Less' : 'More'}
        </button>
      </div>
    </>
  );
}

export function Card() {
  const segment = useStore((s) => s.segment);
  const selected = useStore((s) => s.selected);
  if (!segment && !selected.size) return null;
  const ids = [...selected];
  return (
    <section className="card" aria-label="Selection" aria-live="polite" data-covers>
      {ids.length ? <PartCard key={ids.join()} ids={ids} /> : <SegmentCard key={segment} id={segment!} />}
    </section>
  );
}
