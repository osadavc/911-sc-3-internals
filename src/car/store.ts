// What the car page is showing. The scene eases towards these values.
import { create } from 'zustand';

export type View = 'quarter' | 'side' | 'rear' | 'front' | 'top' | 'bay';
export type Look = 'glass' | 'paint';

export const PAINTS = [
  { id: 'red', name: 'Red', hex: '#b4120e', metalness: 0.05, roughness: 0.32, light: 1.05 },
  { id: 'silver', name: 'Silver', hex: '#b4b8bd', metalness: 0.85, roughness: 0.34, light: 1.15 },
  { id: 'white', name: 'White', hex: '#f7f5ef', metalness: 0, roughness: 0.3, light: 1.65 },
  { id: 'slate', name: 'Slate blue', hex: '#2c415a', metalness: 0.55, roughness: 0.3, light: 1.15 },
] as const;
export type Paint = (typeof PAINTS)[number]['id'];

interface State {
  ready: boolean;
  error: string | null;
  look: Look;
  paint: Paint;
  view: View;
  /** Where the engine is on its way out: 0 in the car, 1 on the floor behind it. */
  drop: number;
  /** While true the drop is being animated to `dropTo`. */
  dropTo: number | null;
  lid: boolean;
  run: boolean;
  flat: boolean;
  hovered: string | null;
  /** The engine is fitted: it can arrive after the car. */
  engine: boolean;
  /** The pointer or focus is on a way into the engine. */
  engineHover: boolean;
  /** Whether the lid was open before the engine-bay view opened it. */
  lidBefore: boolean | null;
  /** Bumped to ask the camera to return to the chosen view. */
  nonce: number;
  setReady: () => void;
  setLook: (look: Look) => void;
  setPaint: (paint: Paint) => void;
  setView: (view: View) => void;
  scrub: (drop: number) => void;
  toggleDrop: () => void;
  toggleLid: () => void;
  toggleRun: () => void;
  setFlat: (flat: boolean) => void;
  setHovered: (hovered: string | null) => void;
  setEngineHover: (engineHover: boolean) => void;
}

export const useCar = create<State>()((set) => ({
  ready: false,
  error: null,
  look: 'glass',
  paint: 'red',
  view: 'rear',
  drop: 0,
  dropTo: null,
  lid: false,
  run: false,
  flat: false,
  hovered: null,
  engine: false,
  engineHover: false,
  lidBefore: null,
  nonce: 0,
  setReady: () => set({ ready: true }),
  setLook: (look) => set({ look, flat: false }),
  setPaint: (paint) => set({ paint }),
  // The bay view opens the lid, and leaving it puts the lid back as it was.
  setView: (view) =>
    set((s) => {
      const entering = view === 'bay' && s.view !== 'bay';
      const leaving = view !== 'bay' && s.view === 'bay';
      return {
        view,
        flat: false,
        nonce: s.nonce + 1,
        lid: view === 'bay' ? true : leaving && s.lidBefore !== null ? s.lidBefore : s.lid,
        lidBefore: entering ? s.lid : leaving ? null : s.lidBefore,
      };
    }),
  // An engine on its way out is not running.
  scrub: (drop) => set((s) => ({ drop, dropTo: null, flat: false, run: drop > 0 ? false : s.run })),
  toggleDrop: () =>
    set((s) => {
      const out = (s.dropTo ?? s.drop) < 0.5;
      return { dropTo: out ? 1 : 0, flat: false, run: out ? false : s.run, lid: out ? false : s.lid, lidBefore: out ? null : s.lidBefore };
    }),
  toggleLid: () => set((s) => ({ lid: !s.lid, flat: false, lidBefore: null })),
  // Starting it puts it back in the car; stopping it moves nothing.
  toggleRun: () => set((s) => (s.run ? { run: false } : { run: true, flat: false, dropTo: s.drop > 0 ? 0 : s.dropTo })),
  setFlat: (flat) =>
    set((s) => ({
      flat,
      hovered: null,
      nonce: s.nonce + 1,
      run: flat ? false : s.run,
      dropTo: flat && s.drop > 0 ? 0 : s.dropTo,
      lid: flat ? false : s.lid,
      lidBefore: flat ? null : s.lidBefore,
      // The flat lay is a way out of the bay, so it does not lead back into it.
      view: flat && s.view === 'bay' ? 'rear' : s.view,
    })),
  setHovered: (hovered) => set({ hovered }),
  setEngineHover: (engineHover) => set({ engineHover }),
}));
