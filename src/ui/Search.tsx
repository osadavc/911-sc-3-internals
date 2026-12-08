// Find a part by name. Choosing one takes it out of the engine, or goes to it on
// the flat lay.
import { useState } from 'react';
import { INSTANCE } from '../data/parts';
import { SEGMENTS } from '../data/segments';
import { useStore } from '../state/store';
import { stopGlide } from './actions';
import { hoverProps, useUi } from './hooks';
import { Icon } from './Icon';
import { Popover } from './Popover';

const INDEX = SEGMENTS.flatMap((segment) => segment.parts.map(({ part, ids }) => ({ segment, part, ids })));
const MOST = 40;

/** Every word has to be there; names count for more than where a part is or what it does. */
function find(query: string) {
  const words = query.toLowerCase().split(/\s+/).filter(Boolean);
  if (!words.length) return [];
  // A bare cylinder number narrows to that cylinder: "piston 4".
  const cyl = words.find((w) => /^[1-6]$/.test(w));
  const text = words.filter((w) => w !== cyl);
  return INDEX.flatMap(({ segment, part, ids }) => {
    const mine = cyl ? ids.filter((id) => INSTANCE.get(id)!.cyl === Number(cyl)) : ids;
    if (!mine.length) return [];
    const name = part.name.toLowerCase();
    const where = `${name} ${segment.name.toLowerCase()}`;
    const rank = [name, where, `${where} ${part.summary.toLowerCase()}`].findIndex((hay) => text.every((w) => hay.includes(w)));
    if (rank < 0) return [];
    // A match at the start of a word beats one inside it.
    const whole = text.every((w) => ` ${where}`.includes(` ${w}`));
    return [{ segment, part, ids: mine, rank: rank + (whole ? 0 : 0.5) }];
  })
    // Among equals the shorter name is usually the part itself, not a fitting of it.
    .sort((a, b) => a.rank - b.rank || a.part.name.length - b.part.name.length)
    .slice(0, MOST);
}

function take(ids: string[]) {
  stopGlide();
  useUi.getState().setPopover(null);
  useStore.getState().takeParts(ids);
}

function Finder() {
  const [query, setQuery] = useState('');
  const [at, setAt] = useState(0);
  const found = find(query);

  const move = (to: number) => {
    const next = Math.max(0, Math.min(found.length - 1, to));
    setAt(next);
    document.getElementById(`found-${next}`)?.scrollIntoView({ block: 'nearest' });
  };

  return (
    <>
      <input
        type="search"
        autoFocus
        value={query}
        placeholder="Find a part"
        aria-label="Find a part"
        aria-controls="found"
        aria-activedescendant={found.length ? `found-${at}` : undefined}
        autoComplete="off"
        spellCheck={false}
        onChange={(e) => {
          setQuery(e.target.value);
          setAt(0);
        }}
        onKeyDown={(e) => {
          if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
            e.preventDefault();
            move(at + (e.key === 'ArrowDown' ? 1 : -1));
          } else if (e.key === 'Enter' && found[at]) take(found[at].ids);
          // Escape empties the field first; the next one closes the panel.
          else if (e.key === 'Escape' && query) {
            e.preventDefault();
            setQuery('');
          }
        }}
      />
      {query.trim() && (
        <ul id="found" role="listbox" aria-label="Parts found">
          {found.map(({ segment, part, ids }, i) => (
            <li key={`${segment.id}/${part.id}`} role="presentation">
              <button
                type="button"
                id={`found-${i}`}
                role="option"
                aria-selected={i === at}
                tabIndex={-1}
                {...hoverProps(ids)}
                onClick={() => {
                  useStore.getState().hover(null);
                  take(ids);
                }}
              >
                <span>
                  {part.name}
                  {ids.length > 1 && <small> ×{ids.length}</small>}
                </span>
                <small>{segment.name}</small>
              </button>
            </li>
          ))}
          {!found.length && <li className="none">No part by that name</li>}
        </ul>
      )}
    </>
  );
}

export function Search() {
  return (
    <Popover id="find" label="Find a part" title="Find a part (/)" className="round" button={<Icon name="search" />}>
      <Finder />
    </Popover>
  );
}
