import { useCallback, useEffect, useSyncExternalStore } from 'react';
import { create } from 'zustand';
import type { SegmentId } from '../data/segments';
import { useStore, type Insets } from '../state/store';
import { focusedByPointer } from '../shell/focus';

/* ------------------------------------------------------------------ UI-only state */

/** The panels that open from the top bar. */
export type PopoverId = 'find' | 'view';

interface UiState {
  /** The segment whose parts are listed. */
  open: SegmentId | null;
  /** The list, on narrow screens. */
  sheet: boolean;
  popover: PopoverId | null;
  /** Valve timing chart in Run. */
  timing: boolean;
  /** Cylinder the Run view follows. */
  cyl: number;
  setOpen(open: SegmentId | null): void;
  setSheet(sheet: boolean): void;
  setPopover(popover: PopoverId | null): void;
  setTiming(timing: boolean): void;
  setCyl(cyl: number): void;
}

export const useUi = create<UiState>()((set) => ({
  open: null,
  sheet: false,
  popover: null,
  timing: false,
  cyl: 1,
  setOpen: (open) => set({ open }),
  setSheet: (sheet) => set({ sheet }),
  setPopover: (popover) => set({ popover }),
  setTiming: (timing) => set({ timing }),
  setCyl: (cyl) => set({ cyl }),
}));

/* ------------------------------------------------------------------ media queries */

export function useMediaQuery(query: string) {
  const subscribe = useCallback(
    (cb: () => void) => {
      const m = window.matchMedia(query);
      m.addEventListener('change', cb);
      return () => m.removeEventListener('change', cb);
    },
    [query],
  );
  return useSyncExternalStore(subscribe, () => window.matchMedia(query).matches);
}

/** Narrow or short: the list folds into a button. Mirrored in index.css. */
export const COMPACT = '(max-width: 860px), (max-height: 560px)';
/** Upright and narrow: the card sits above the toolbar. */
export const PHONE = '(max-width: 600px)';
export const LOW = '(max-height: 560px) and (min-width: 700px)';

export const reducedMotion = () => window.matchMedia('(prefers-reduced-motion: reduce)').matches;

/** Tells the scene how much of the screen the interface takes, so it can centre in the rest. */
export function useInsets({ top, right, bottom, left }: Insets) {
  useEffect(() => useStore.getState().setInsets({ top, right, bottom, left }), [top, right, bottom, left]);
}

export { focusedByPointer };

/* ------------------------------------------------------------------ hovering */

/** Hover handlers that light parts up in the 3D view. */
export const hoverProps = (ids: readonly string[]) => ({
  onPointerEnter: (e: React.PointerEvent) => {
    if (e.pointerType !== 'touch') useStore.getState().hover(ids, true);
  },
  onPointerLeave: () => useStore.getState().hover(null),
  // Keyboard focus only: a tap would otherwise leave the highlight behind.
  onFocus: () => {
    if (!focusedByPointer()) useStore.getState().hover(ids, true);
  },
  onBlur: () => useStore.getState().hover(null),
});
