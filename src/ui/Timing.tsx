// Piston position and valve lift over one 720 degree cycle. Drag across it to turn the crank.
import { useEffect, useMemo, useRef, useState, type PointerEvent } from 'react';
import { pinX, spec, valveLift } from '../engine/kinematics';
import { clock } from '../state/store';
import { scrubTo } from './actions';
import { toCrank, toLocal, useCrank } from './crank';

const HEIGHT = 86;
const IGNITION = spec.IGNITION_PHI;
const MAX_LIFT = Math.max(spec.SIDES.in.lift, spec.SIDES.ex.lift);
const travel = (phi: number) => spec.PIN_X_TDC - pinX(phi);

// Two lanes on one angle axis: the piston on top, the valves underneath.
const P_TOP = 4;
const P_BOTTOM = 36;
const V_TOP = 48;
const V_BASE = HEIGHT - 4;
const yPiston = (phi: number) => P_TOP + (travel(phi) / spec.STROKE) * (P_BOTTOM - P_TOP);
const yLift = (lift: number) => V_BASE - (lift / MAX_LIFT) * (V_BASE - V_TOP);

export function Timing({ cyl }: { cyl?: number }) {
  const svg = useRef<SVGSVGElement>(null);
  const [width, setWidth] = useState(0);
  const head = useRef<SVGLineElement>(null);
  const dot = useRef<SVGCircleElement>(null);
  const inText = useRef<HTMLElement>(null);
  const exText = useRef<HTMLElement>(null);
  const pistonText = useRef<HTMLElement>(null);

  useEffect(() => {
    const el = svg.current!;
    const ro = new ResizeObserver(() => setWidth(el.getBoundingClientRect().width));
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const g = useMemo(() => {
    const w = Math.max(2, width);
    const x = (phi: number) => (phi / 720) * w;
    const line = (y: (phi: number) => number) =>
      Array.from({ length: 241 }, (_, i) => `${i ? 'L' : 'M'}${x(i * 3).toFixed(1)} ${y(i * 3).toFixed(1)}`).join('');
    // Drawn only while the valve is open, so a shut valve leaves the baseline alone.
    const open = (side: 'in' | 'ex') => {
      let d = '';
      let drawing = false;
      for (let a = 0; a <= 720; a += 2) {
        const lift = valveLift(side, a);
        if (lift > 0.02) {
          d += `${drawing ? 'L' : `M${x(a).toFixed(1)} ${V_BASE}L`}${x(a).toFixed(1)} ${yLift(lift).toFixed(1)}`;
          drawing = true;
        } else if (drawing) {
          d += `L${x(a).toFixed(1)} ${V_BASE}`;
          drawing = false;
        }
      }
      return d;
    };
    return { w, x, piston: line(yPiston), intake: open('in'), exhaust: open('ex') };
  }, [width]);

  const place = (phi: number) => {
    const at = String(g.x(phi));
    head.current?.setAttribute('x1', at);
    head.current?.setAttribute('x2', at);
    dot.current?.setAttribute('cx', at);
    dot.current?.setAttribute('cy', String(yPiston(phi)));
    if (inText.current) inText.current.textContent = `${valveLift('in', phi).toFixed(1)} mm`;
    if (exText.current) exText.current.textContent = `${valveLift('ex', phi).toFixed(1)} mm`;
    if (pistonText.current) pistonText.current.textContent = `${travel(phi).toFixed(1)} mm`;
  };
  useCrank((phi) => place(toLocal(phi, cyl)));
  // Re-place after a resize or a change of cylinder, when the crank may not be moving.
  useEffect(() => place(toLocal(clock.phi, cyl)), [g, cyl]);

  const fromPointer = (e: PointerEvent<SVGSVGElement>) => {
    const r = e.currentTarget.getBoundingClientRect();
    scrubTo(toCrank(Math.min(719.9, Math.max(0, ((e.clientX - r.left) / r.width) * 720)), cyl));
  };

  return (
    <figure className="timing" style={{ margin: 0 }} aria-label="Piston and valve timing over two turns of the crank">
      <svg
        ref={svg}
        height={HEIGHT}
        aria-hidden
        onPointerDown={(e) => {
          if (e.button !== 0) return;
          e.currentTarget.setPointerCapture(e.pointerId);
          fromPointer(e);
        }}
        onPointerMove={(e) => e.currentTarget.hasPointerCapture(e.pointerId) && fromPointer(e)}
      >
        <rect width={g.w} height={HEIGHT} fill="transparent" />
        {width > 0 && (
          <>
            {[180, 360, 540].map((a) => (
              <line key={a} x1={g.x(a)} x2={g.x(a)} y1={0} y2={HEIGHT} stroke="var(--line)" />
            ))}
            <line x1={0} x2={g.w} y1={V_BASE} y2={V_BASE} stroke="var(--line)" />
            <path d={g.piston} fill="none" stroke="var(--ink)" strokeWidth={1.25} />
            <path d={g.intake} fill="none" stroke="var(--red)" strokeWidth={1.5} />
            <path d={g.exhaust} fill="none" stroke="var(--pink)" strokeWidth={1.5} />
            <circle cx={g.x(IGNITION)} cy={V_BASE} r={2.5} fill="var(--red)" />
            <text x={g.x(IGNITION)} y={V_BASE - 8} textAnchor="middle">
              spark
            </text>
            <line ref={head} y1={0} y2={HEIGHT} stroke="var(--ink)" strokeWidth={1} />
            <circle ref={dot} r={3} fill="var(--ink)" />
          </>
        )}
      </svg>
      <div className="items">
        <span className="item ink">
          Piston <b ref={pistonText} />
        </span>
        <span className="item on">
          Intake <b ref={inText} />
        </span>
        <span className="item dim">
          Exhaust <b ref={exText} />
        </span>
      </div>
    </figure>
  );
}
