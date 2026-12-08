// The name with search, views and the way to the car, the footnote and the
// loading cover.
import { ArrowLeft } from 'lucide-react';
import { useEffect, useState } from 'react';
import { backToCar, CAR_URL } from '../shell/pages';
import { useStore } from '../state/store';
import { useUi } from './hooks';
import { Search } from './Search';
import { ViewMenu } from './ViewMenu';

export function Top() {
  const sheet = useUi((s) => s.sheet);
  return (
    <header className="top">
      <div className="title" data-covers>
        <div>
          <h1>Flat Six</h1>
          <p>1983 911 SC 3.0</p>
        </div>
        <Search />
      </div>
      <nav data-covers>
        <button
          type="button"
          className="quiet pieces"
          aria-expanded={sheet}
          onClick={() => {
            useUi.getState().setPopover(null);
            useUi.getState().setSheet(!sheet);
          }}
        >
          Pieces
        </button>
        <ViewMenu />
        <a
          className="quiet back"
          href={CAR_URL}
          aria-label="Back to the car"
          onClick={(e) => {
            // A plain click moves there; a modified one opens it as usual.
            if (e.button || e.metaKey || e.ctrlKey || e.shiftKey) return;
            e.preventDefault();
            backToCar();
          }}
        >
          <ArrowLeft size={14} strokeWidth={1.75} aria-hidden />
          <span>
            <i>Back to the </i>
            <b>car</b>
          </span>
        </a>
      </nav>
    </header>
  );
}

export function Legal() {
  return (
    <p className="legal">
      Unofficial study, not affiliated with Porsche. <span>Geometry is approximate, not a workshop reference.</span>
    </p>
  );
}

/** The loader may report 0..1 or 0..100. */
const fraction = (progress: number) => Math.min(1, Math.max(0, progress > 1 ? progress / 100 : progress));

export function Loading() {
  const ready = useStore((s) => s.ready);
  const progress = useStore((s) => s.progress);
  const [slow, setSlow] = useState(false);
  const [skipped, setSkipped] = useState(false);
  const p = fraction(progress);

  // If the model stalls, don't leave anyone staring at a curtain (it would also hide any error).
  useEffect(() => {
    if (ready) return;
    const t = setTimeout(() => setSlow(true), 12000);
    return () => clearTimeout(t);
  }, [ready, progress]);

  return (
    <div className={ready || skipped ? 'loading done' : 'loading'}>
      <span role="progressbar" aria-label="Loading the model" aria-valuemin={0} aria-valuemax={100} aria-valuenow={Math.round(p * 100)}>
        Loading {Math.round(p * 100)}%
      </span>
      {slow && !ready && !skipped && (
        <button type="button" className="quiet" onClick={() => setSkipped(true)}>
          This is slow. Show the page anyway
        </button>
      )}
    </div>
  );
}
