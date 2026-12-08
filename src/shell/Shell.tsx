// Both pages, one over the other, and the pane that takes clicks while one is
// turning into the other.
import { lazy, Suspense, useCallback, useEffect } from 'react';
import { explorer, move, ready, skip, usePages, ease } from './pages';
import './shell.css';

const Car = lazy(() => import('../car/App'));
const Engine = lazy(() => import('../App'));

/** Readies the other page once this one is up and the browser has a moment. */
function useAhead(page: 'car' | 'engine', when: boolean) {
  useEffect(() => {
    if (!when) return;
    let idle = 0;
    const timer = setTimeout(() => {
      idle = requestIdleCallback(() => ready(page), { timeout: 2000 });
    }, 900);
    return () => {
      clearTimeout(timer);
      cancelIdleCallback(idle);
    };
  }, [page, when]);
}

export default function Shell() {
  const page = usePages((s) => s.page);
  const moving = usePages((s) => s.moving);
  const car = usePages((s) => s.car);
  const engine = usePages((s) => s.engine);
  const carReady = usePages((s) => s.carReady);
  const engineStill = page === 'engine' && !moving;
  const carStill = page === 'car' && !moving;

  useAhead('engine', carStill && carReady);

  const layer = useCallback((el: HTMLDivElement | null) => {
    explorer.layer = el;
    if (el) el.style.opacity = String(ease(move.fade));
  }, []);

  return (
    <>
      {car && (
        <div className={`page car-page${carStill ? '' : ' bare'}${engineStill ? ' away' : ''}`} inert={!carStill}>
          <Suspense fallback={null}>
            <Car />
          </Suspense>
        </div>
      )}
      {engine && (
        <div ref={layer} className={`page engine-page${engineStill ? '' : ' bare'}${carStill ? ' away' : ''}`} inert={!engineStill}>
          <Suspense fallback={null}>
            <Engine />
          </Suspense>
        </div>
      )}
      {moving && <div className="shield" aria-hidden onPointerDown={skip} />}
    </>
  );
}
