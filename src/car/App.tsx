// The car page, the main one: the studio, a name, the engine to be inspected,
// and one quiet bar.
import { ArrowRight } from 'lucide-react';
import { Component, useEffect, useRef, type ChangeEvent, type CSSProperties, type ReactNode } from 'react';
import { focusedByPointer } from '../shell/focus';
import { isActive, ready } from '../shell/pages';
import './car.css';
import CarScene from './scene/CarScene';
import { enter } from './scene/entry';
import { pieceName } from './scene/flatlay';
import { PAINTS, useCar, type View } from './store';

if (import.meta.env.DEV) Object.assign(window, { __car: useCar });

const VIEWS: [View, string][] = [
  ['rear', 'Rear quarter'],
  ['quarter', 'Front quarter'],
  ['side', 'Side'],
  ['front', 'Front'],
  ['top', 'Top'],
  ['bay', 'Engine bay'],
];

class Fallback extends Component<{ children: ReactNode }, { failed: boolean }> {
  state = { failed: false };
  static getDerivedStateFromError() {
    return { failed: true };
  }
  render() {
    if (!this.state.failed) return this.props.children;
    return (
      <div className="loading">
        <span>The model could not be loaded.</span>
        <button type="button" className="quiet" onClick={() => location.reload()}>
          Try again
        </button>
      </div>
    );
  }
}

function Top() {
  return (
    <header className="top">
      <div>
        <h1>Flat Six</h1>
        <p>1983 911 SC 3.0 coupe</p>
      </div>
    </header>
  );
}

/** The way into the engine: a card with its picture, which stays put. */
function Inspect() {
  const there = useCar((s) => s.engine && !s.flat);
  const lit = useCar((s) => s.engineHover);
  const light = (on: boolean) => () => {
    if (on) ready('engine');
    useCar.getState().setEngineHover(on);
  };
  return (
    <button
      type="button"
      className={`inspect${there ? ' there' : ''}${lit ? ' lit' : ''}`}
      title="Inspect engine (I)"
      inert={!there}
      onClick={enter}
      onPointerEnter={light(true)}
      onPointerLeave={light(false)}
      onFocus={() => {
        if (!focusedByPointer()) light(true)();
      }}
      onBlur={light(false)}
    >
      <span className="art">
        <img src={`${import.meta.env.BASE_URL}engine-card.webp`} alt="" width={448} height={312} draggable={false} />
      </span>
      <span className="words">
        <b>Inspect the engine</b>
        <small>3.0 litre flat six</small>
      </span>
      <ArrowRight size={16} strokeWidth={1.75} aria-hidden />
    </button>
  );
}

function Views() {
  const view = useCar((s) => s.view);
  const flat = useCar((s) => s.flat);
  return (
    <div className="views" role="group" aria-label="View">
      {VIEWS.map(([id, name], i) => (
        <button
          key={id}
          type="button"
          className="quiet"
          title={`${name} (${i + 1})`}
          aria-pressed={!flat && view === id}
          onClick={() => useCar.getState().setView(id)}
        >
          {name}
        </button>
      ))}
    </div>
  );
}

function Looks() {
  const look = useCar((s) => s.look);
  const flat = useCar((s) => s.flat);
  const paint = useCar((s) => s.paint);
  const painted = flat || look === 'paint';
  return (
    <div className="group">
      <button type="button" className="quiet" title="Glass body (G)" aria-pressed={!painted} onClick={() => useCar.getState().setLook('glass')}>
        Glass
      </button>
      <button
        type="button"
        className="quiet"
        title="Painted body (G)"
        aria-pressed={painted}
        onClick={() => (flat ? undefined : useCar.getState().setLook('paint'))}
      >
        Paint
      </button>
      <div className={painted ? 'swatches open' : 'swatches'} role="group" aria-label="Paint colour" inert={!painted}>
        <div>
          {PAINTS.map((p) => (
            <button
              key={p.id}
              type="button"
              className="swatch"
              aria-label={p.name}
              title={p.name}
              aria-pressed={paint === p.id}
              style={{ '--paint': p.hex } as CSSProperties}
              onClick={() => useCar.getState().setPaint(p.id)}
            />
          ))}
        </div>
      </div>
    </div>
  );
}

function Toggles() {
  const lid = useCar((s) => s.lid);
  const run = useCar((s) => s.run);
  const flat = useCar((s) => s.flat);
  return (
    <div className="group">
      <button type="button" className="quiet" title="Engine lid (L)" aria-pressed={lid} onClick={() => useCar.getState().toggleLid()}>
        Lid
      </button>
      <button type="button" className="quiet" title="Run (Space)" aria-pressed={run} onClick={() => useCar.getState().toggleRun()}>
        Run
      </button>
      <button type="button" className="quiet" title="Flat lay (F)" aria-pressed={flat} onClick={() => useCar.getState().setFlat(!flat)}>
        Flat lay
      </button>
    </div>
  );
}

function Drop() {
  const drop = useCar((s) => s.drop);
  const value = Math.round(drop * 1000);
  return (
    <div className="group drop">
      <button type="button" className="quiet" title="Take the engine out (E)" aria-pressed={drop > 0.5} onClick={() => useCar.getState().toggleDrop()}>
        Engine out
      </button>
      <input
        type="range"
        aria-label="Engine and gearbox removal"
        aria-valuetext={`${Math.round(drop * 100)} percent out`}
        min={0}
        max={1000}
        step={1}
        value={value}
        style={{ '--at': `${value / 10}%` } as CSSProperties}
        onChange={(e: ChangeEvent<HTMLInputElement>) => {
          const v = Number(e.target.value);
          useCar.getState().scrub(v <= 12 ? 0 : v >= 988 ? 1 : v / 1000);
        }}
      />
    </div>
  );
}

/** The name of the piece under the pointer, in the flat lay. */
function Label() {
  const hovered = useCar((s) => s.hovered);
  const flat = useCar((s) => s.flat);
  const ref = useRef<HTMLDivElement>(null);
  const at = useRef<[number, number]>([0, 0]);
  const place = () => {
    const el = ref.current;
    if (!el) return;
    const [x, y] = at.current;
    const half = el.offsetWidth / 2;
    el.style.translate = `${Math.min(innerWidth - half - 8, Math.max(half + 8, x)) - half}px ${y - 34}px`;
  };
  useEffect(() => {
    const move = (e: PointerEvent) => {
      at.current = [e.clientX, e.clientY];
      place();
    };
    addEventListener('pointermove', move);
    addEventListener('pointerdown', move);
    return () => {
      removeEventListener('pointermove', move);
      removeEventListener('pointerdown', move);
    };
  }, []);
  useEffect(place, [hovered]);
  return (
    <div ref={ref} className={flat && hovered ? 'label on' : 'label'} aria-live="polite">
      {hovered ? pieceName(hovered) : ''}
    </div>
  );
}

function useShortcuts() {
  useEffect(() => {
    const down = (e: KeyboardEvent) => {
      if (e.metaKey || e.ctrlKey || e.altKey || e.repeat || !isActive('car')) return;
      const target = e.target as HTMLElement;
      const key = e.key.toLowerCase();
      const control = target instanceof HTMLElement && target.matches('button, a, input');
      // A control reached by keyboard keeps its own keys. One that was clicked
      // lets go at the next key, so Space runs the engine and no ring appears.
      if (control && !focusedByPointer() && (key === ' ' || key === 'enter')) return;
      if (control && focusedByPointer() && key !== 'tab' && key !== 'shift' && !(key.startsWith('arrow') && target.matches('input'))) target.blur();
      const s = useCar.getState();
      const view = VIEWS[Number(key) - 1];
      if (view) s.setView(view[0]);
      else if (key === 'g') s.setLook(s.look === 'glass' && !s.flat ? 'paint' : 'glass');
      else if (key === 'f') s.setFlat(!s.flat);
      else if (key === 'l') s.toggleLid();
      else if (key === 'e') s.toggleDrop();
      else if (key === ' ') s.toggleRun();
      else if (key === 'i') enter();
      else if (key === 'escape') s.setView('rear');
      else return;
      e.preventDefault();
    };
    addEventListener('keydown', down);
    return () => removeEventListener('keydown', down);
  }, []);
}

export default function App() {
  useShortcuts();
  return (
    <>
      <main aria-label="A 911 SC in 3D, with its engine and gearbox in place">
        <Fallback>
          <CarScene />
        </Fallback>
      </main>
      <div className="ui">
        <Top />
        <div className="dock">
          <Inspect />
          <Views />
          <div className="bar">
            <Looks />
            <Toggles />
            <Drop />
          </div>
        </div>
        <p className="legal">
          Unofficial study, not affiliated with Porsche. <span>Geometry is approximate, not a workshop reference.</span>
        </p>
        <Label />
      </div>
    </>
  );
}
