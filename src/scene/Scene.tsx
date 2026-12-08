// The 3D view: a full-viewport canvas behind the interface. It talks to the
// rest of the app only through the store.
import { Canvas } from '@react-three/fiber';
import { useRef } from 'react';
import { usePages } from '../shell/pages';
import { useStore } from '../state/store';
import './scene.css';
import { Studio } from './Studio';
import { World } from './World';

export default function Scene() {
  const host = useRef<HTMLDivElement>(null);
  // Behind the car it loads and warms up, then sleeps until it is wanted.
  const ready = useStore((s) => s.ready);
  const away = usePages((s) => s.page !== 'engine' && !s.moving);
  return (
    <div ref={host} className="fx-host">
      <Canvas
        role="img"
        aria-label="Interactive 3D model of an air-cooled flat-six"
        dpr={[1, 2]}
        frameloop={ready && away ? 'never' : 'always'}
        shadows="percentage"
        gl={{ antialias: false, alpha: false, stencil: false, powerPreference: 'high-performance' }}
        camera={{ fov: 23, near: 0.15, far: 1200, position: [7, 4, 12] }}
      >
        <Studio />
        <World host={host} />
      </Canvas>
    </div>
  );
}
