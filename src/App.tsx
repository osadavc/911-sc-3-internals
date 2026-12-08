import { Component, lazy, Suspense, useEffect, type ReactNode } from 'react';
import './index.css';
import { clock, useStore } from './state/store';

const Scene = lazy(() => import('./scene/Scene'));
const Interface = lazy(() => import('./ui/Interface'));

// ?only=scene or ?only=ui mounts one half, for isolated work and testing.
const only = new URLSearchParams(location.search).get('only');

if (import.meta.env.DEV) Object.assign(window, { __app: { useStore, clock } });

class Boundary extends Component<{ name: string; children: ReactNode }, { error: Error | null }> {
  state = { error: null as Error | null };
  static getDerivedStateFromError(error: Error) {
    return { error };
  }
  componentDidCatch() {
    // Take the loading screen down, or it would hide the message below.
    useStore.getState().setReady(true);
  }
  render() {
    if (!this.state.error) return this.props.children;
    return (
      <div style={{ position: 'fixed', inset: 0, display: 'grid', placeItems: 'center', padding: 24, textAlign: 'center' }}>
        <div>
          <p>The {this.props.name} failed to load.</p>
          <p style={{ opacity: 0.6, fontSize: 13 }}>{this.state.error.message}</p>
        </div>
      </div>
    );
  }
}

export default function App() {
  useEffect(() => {
    if (only === 'ui') useStore.getState().setReady(true);
  }, []);
  return (
    <>
      {only !== 'ui' && (
        <Boundary name="3D view">
          <Suspense fallback={null}>
            <Scene />
          </Suspense>
        </Boundary>
      )}
      {only !== 'scene' && (
        <Boundary name="interface">
          <Suspense fallback={null}>
            <Interface />
          </Suspense>
        </Boundary>
      )}
    </>
  );
}
