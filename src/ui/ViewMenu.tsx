// The fixed views, turning by itself, and the keys.
import { useStore, type CameraKind } from '../state/store';
import { lookFrom } from './actions';
import { COMPACT, useMediaQuery, useUi } from './hooks';
import { Popover } from './Popover';

/** In the order of their number keys. Front and rear are the car's. */
const VIEWS: [kind: CameraKind, name: string][] = [
  ['home', 'Home'],
  ['rear', 'Rear'],
  ['front', 'Front'],
  ['left', 'Left'],
  ['right', 'Right'],
  ['top', 'Top'],
  ['under', 'Under'],
];

const KEYS: [string, string][] = [
  ['/', 'Find a part'],
  ['X C F L', 'X-ray, cutaway, flat lay, labels'],
  ['E', 'Explode'],
  ['Space', 'Run, pause'],
  ['← →', 'Turn the crank'],
  ['⌫', 'Put all back'],
  ['Esc', 'Close'],
  ['R', 'Reset'],
];

function Views() {
  const autoRotate = useStore((s) => s.autoRotate);
  const layout = useStore((s) => s.layout);
  const compact = useMediaQuery(COMPACT);
  return (
    <>
      <div className="views">
        {VIEWS.map(([kind, name], i) => (
          <button
            key={kind}
            type="button"
            className="quiet"
            aria-keyshortcuts={String(i + 1)}
            onClick={() => {
              lookFrom(kind);
              // On a small screen the panel is in the way of what it just showed.
              if (compact) useUi.getState().setPopover(null);
            }}
          >
            {name}
            <kbd>{i + 1}</kbd>
          </button>
        ))}
      </div>
      <button
        type="button"
        role="switch"
        className="spin"
        aria-checked={autoRotate && !layout}
        disabled={layout}
        onClick={() => useStore.getState().setAutoRotate(!autoRotate)}
      >
        Auto-rotate
        <span aria-hidden="true" />
      </button>
      <dl className="keys">
        {KEYS.map(([key, does]) => (
          <div key={key}>
            <dt>
              <kbd>{key}</kbd>
            </dt>
            <dd>{does}</dd>
          </div>
        ))}
      </dl>
    </>
  );
}

export function ViewMenu() {
  return (
    <Popover id="view" label="View" title="Views, auto-rotate and keys" className="quiet" button="View">
      <Views />
    </Popover>
  );
}
