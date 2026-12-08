// Global keyboard shortcuts.
import { useEffect } from 'react';
import { wrap } from '../engine/kinematics';
import { clock, useStore, type CameraKind } from '../state/store';
import { glideExplode, lookFrom, resetAll, scrubTo, stopGlide, toggleExplode, toggleFlatLay, toggleLook, toggleRun } from './actions';
import { isActive } from '../shell/pages';
import { focusedByPointer, useUi } from './hooks';

const CAMERAS: Record<string, CameraKind> = { 1: 'home', 2: 'rear', 3: 'front', 4: 'left', 5: 'right', 6: 'top', 7: 'under' };

const isTyping = (el: HTMLElement) => el.matches('textarea, select, [contenteditable="true"], input:not([type="range"]):not([type="checkbox"])');

function handle(e: KeyboardEvent) {
  if (e.defaultPrevented || e.metaKey || e.ctrlKey || e.altKey || !isActive('engine')) return;
  const target = e.target instanceof HTMLElement ? e.target : document.body;
  if (isTyping(target)) return;

  const s = useStore.getState();
  const ui = useUi.getState();
  if (!s.ready) return;

  const key = e.key.length === 1 ? e.key.toLowerCase() : e.key;

  // Leave native behaviour alone for controls reached by keyboard.
  if ((key === ' ' || key === 'Enter') && target.matches('button, a, summary') && !focusedByPointer()) return;
  if (key.startsWith('Arrow') && target.matches('input[type="range"]') && !focusedByPointer()) return;

  // A key pressed after a click would otherwise draw a focus ring round what was
  // clicked. (Arrows stay with a slider that has focus.)
  if (focusedByPointer() && key !== 'Tab' && key !== 'Shift' && target.matches('button, a, input[type="range"]')
    && !(key.startsWith('Arrow') && target.matches('input') && !s.run)) target.blur();

  const done = () => e.preventDefault();

  if (s.run && (key === 'ArrowLeft' || key === 'ArrowRight')) {
    done();
    scrubTo(wrap(clock.phi) + (key === 'ArrowRight' ? 1 : -1) * (e.shiftKey ? 30 : 5));
    return;
  }

  if (key === ' ') {
    done();
    if (e.repeat) return;
    if (s.run) s.setRunning(!s.running);
    else toggleRun();
    return;
  }

  if (e.repeat) return;

  const actions: Record<string, () => void> = {
    '/': () => {
      ui.setSheet(false);
      ui.setPopover('find');
    },
    Escape: () => {
      if (ui.popover) ui.setPopover(null);
      else if (ui.sheet) ui.setSheet(false);
      else if (s.segment || s.selected.size) s.clearSelection();
      else if (s.only) s.setOnly(null);
      else if (s.layout) s.setLayout(false);
      else if (s.run) toggleRun();
      else if (s.explode > 0) glideExplode(0);
    },
    Backspace: () => {
      stopGlide();
      s.putAllBack();
    },
    e: toggleExplode,
    x: () => toggleLook('xray'),
    c: () => toggleLook('cutaway'),
    f: toggleFlatLay,
    l: () => s.setLabels(!s.labels),
    r: resetAll,
  };
  const action = actions[key] ?? (key in CAMERAS ? () => lookFrom(CAMERAS[key]) : undefined);
  if (!action) return;
  done();
  action();
}

export function useShortcuts() {
  useEffect(() => {
    window.addEventListener('keydown', handle);
    return () => window.removeEventListener('keydown', handle);
  }, []);
}
