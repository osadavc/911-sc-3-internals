// Along the bottom: the ways of looking, the exploded view, and the crank while
// the engine runs.
import { useRef, type ChangeEvent, type CSSProperties } from 'react';
import { wrap } from '../engine/kinematics';
import { clock, useStore } from '../state/store';
import { resetAll, scrubTo, stopGlide, toggleExplode, toggleFlatLay, toggleLook, toggleRun } from './actions';
import { useCrank } from './crank';
import { useUi } from './hooks';
import { Icon } from './Icon';
import { Timing } from './Timing';

const fill = (value: number, min: number, max: number) => `${((value - min) / (max - min)) * 100}%`;

function Range({
  label,
  value,
  min = 0,
  max,
  step = 1,
  text,
  onChange,
  onGrab,
}: {
  label: string;
  value: number;
  min?: number;
  max: number;
  step?: number;
  text: string;
  onChange(v: number): void;
  onGrab?(): void;
}) {
  return (
    <input
      type="range"
      aria-label={label}
      aria-valuetext={text}
      min={min}
      max={max}
      step={step}
      value={value}
      style={{ '--at': fill(value, min, max) } as CSSProperties}
      onPointerDown={onGrab}
      onKeyDown={onGrab}
      onChange={(e: ChangeEvent<HTMLInputElement>) => onChange(Number(e.target.value))}
    />
  );
}

function Explode() {
  const explode = useStore((s) => s.explode);
  const pct = Math.round(explode * 100);
  return (
    <div className="explode">
      <button type="button" className="quiet" title="Explode (E)" onClick={toggleExplode}>
        Explode
      </button>
      <Range
        label="Exploded view"
        value={Math.round(explode * 1000)}
        max={1000}
        step={5}
        text={`${pct} percent exploded`}
        onGrab={stopGlide}
        // A small catch at either end, so "assembled" is easy to land on.
        onChange={(v) => useStore.getState().setExplode(v <= 20 ? 0 : v >= 980 ? 1 : v / 1000)}
      />
    </div>
  );
}

/** The crank turns every frame, so its slider and number are written straight to the DOM. */
function Crank() {
  const running = useStore((s) => s.running);
  const input = useRef<HTMLInputElement>(null);
  const value = useRef<HTMLSpanElement>(null);

  useCrank((phi) => {
    const el = input.current;
    if (!el) return;
    el.value = String(phi);
    el.style.setProperty('--at', fill(phi, 0, 720));
    el.setAttribute('aria-valuetext', `${Math.round(phi)} degrees`);
    if (value.current) value.current.textContent = `${Math.floor(phi)}°`;
  });

  return (
    <>
      <button type="button" className="play" aria-label={running ? 'Pause' : 'Run'} title={running ? 'Pause (Space)' : 'Run (Space)'} onClick={() => useStore.getState().setRunning(!running)}>
        <Icon name={running ? 'pause' : 'play'} />
      </button>
      <input
        ref={input}
        type="range"
        aria-label="Crank angle"
        min={0}
        max={720}
        step={1}
        defaultValue={wrap(clock.phi)}
        // 720 is 0 again, so stop just short of it.
        onChange={(e) => scrubTo(Math.min(719.9, Number(e.target.value)))}
      />
      <span ref={value} className="value" />
    </>
  );
}

// Speed runs 2..600 rpm; the slider is logarithmic so the slow end has room.
const RANGE = Math.log(600 / 2);
const toSlider = (rpm: number) => Math.round((Math.log(rpm / 2) / RANGE) * 1000);
const toRpm = (t: number) => 2 * Math.exp((t / 1000) * RANGE);

function Speed() {
  const speed = useStore((s) => s.speed);
  const rpm = speed < 10 ? speed.toFixed(1) : String(Math.round(speed));
  return (
    <>
      <span className="label">Slow motion</span>
      <Range
        label="Slow-motion speed"
        value={toSlider(speed)}
        max={1000}
        step={10}
        text={`${rpm} revolutions per minute`}
        onChange={(t) => useStore.getState().setSpeed(toRpm(t))}
      />
      <span className="value">{rpm} rpm</span>
    </>
  );
}

/** How far the cutaway has eaten in. store.cut runs the other way. */
function Cut() {
  const [min, max] = useStore((s) => s.cutRange);
  const depth = Math.round(max - useStore((s) => s.cut));
  return (
    <>
      <span className="label">Cut depth</span>
      <Range label="Cutaway depth" value={depth} max={max - min} text={`${depth} millimetres`} onChange={(v) => useStore.getState().setCut(max - v)} />
      <span className="value">{depth} mm</span>
    </>
  );
}

export function Toolbar() {
  const look = useStore((s) => s.look);
  const layout = useStore((s) => s.layout);
  const labels = useStore((s) => s.labels);
  const run = useStore((s) => s.run);
  const timing = useUi((s) => s.timing);
  const cyl = useUi((s) => s.cyl);

  const switches = [
    { label: 'X-ray', key: 'X', on: look === 'xray', press: () => toggleLook('xray') },
    { label: 'Cutaway', key: 'C', on: look === 'cutaway', press: () => toggleLook('cutaway') },
    { label: 'Flat lay', key: 'F', on: layout, press: toggleFlatLay },
    { label: 'Labels', key: 'L', on: labels, press: () => useStore.getState().setLabels(!labels) },
    { label: 'Run', key: 'Space', on: run, press: toggleRun },
  ];

  return (
    <div className="toolbar">
      {(run || look === 'cutaway') && (
        <div className="deck" role="group" aria-label="Controls" data-covers>
          {run && timing && <Timing cyl={cyl} />}
          {look === 'cutaway' && <Cut />}
          {run && <Speed />}
          {run && <Crank />}
        </div>
      )}
      <div className="bar" data-covers>
        <div className="switches" role="group" aria-label="View">
          {switches.map((w) => (
            <button key={w.label} type="button" className="quiet" aria-pressed={w.on} title={`${w.label} (${w.key})`} onClick={w.press}>
              {w.label}
            </button>
          ))}
        </div>
        <Explode />
        <button type="button" className="quiet" title="Put everything as it was (R)" onClick={resetAll}>
          Reset
        </button>
      </div>
    </div>
  );
}
