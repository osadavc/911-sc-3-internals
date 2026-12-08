// The interface that sits over the 3D view. It talks to the scene only through
// the store. The root ignores the pointer; controls take it back.
import type { CSSProperties } from 'react';
import { useStore } from '../state/store';
import { Card } from './Card';
import { Legal, Loading, Top } from './Chrome';
import { Explorer } from './Explorer';
import { COMPACT, LOW, PHONE, useInsets, useMediaQuery } from './hooks';
import { RunPanel } from './RunPanel';
import { useShortcuts } from './shortcuts';
import { Toolbar } from './Toolbar';

export default function Interface() {
  const ready = useStore((s) => s.ready);
  const run = useStore((s) => s.run);
  const cutting = useStore((s) => s.look === 'cutaway');
  const chosen = useStore((s) => !!s.segment || s.selected.size > 0);
  const flat = useStore((s) => s.layout);
  const compact = useMediaQuery(COMPACT);
  // Low and wide: the controls fit in one row, which leaves the engine more height.
  const low = useMediaQuery(LOW);
  const phone = useMediaQuery(PHONE);

  useShortcuts();
  // On a wide screen there is always room for the list and the card at the
  // sides, so nothing moves as they come and go. A small one makes room for the
  // card only while there is one.
  const deck = (run ? 64 : 0) + (cutting ? 28 : 0);
  const dock = (low ? 84 : 118) + deck;
  // The table's headings must clear the title bar.
  const head = flat ? 76 : 56;
  useInsets(!compact
    ? { top: 40, right: 256, bottom: 84 + deck, left: 232 }
    : phone
      ? { top: run && !chosen ? 200 : head, right: 0, bottom: dock + (chosen ? 166 : 0), left: 0 }
      : { top: head, right: chosen || run ? 262 : 0, bottom: dock, left: 0 });

  return (
    <>
      {/* --dock is the height of the controls along the bottom. */}
      <main className="ui" inert={!ready} style={{ '--dock': `${compact ? dock : 118 + deck}px` } as CSSProperties}>
        <Top />
        <Explorer />
        <Card />
        {run && <RunPanel />}
        <Toolbar />
        <Legal />
      </main>
      <Loading />
    </>
  );
}
