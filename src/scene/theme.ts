// Colours the scene uses, kept in one place: a flat light page, ink, one red.
import { Color } from 'three';

export const BACKGROUND = '#f4f2f3';
export const INK = '#161618';
export const ACCENT = '#d3100b';
export const SELECT = ACCENT;
/** Hover stays quiet: a thin ink line. */
export const HOVER = INK;
/** The soft cast shadow on the floor. */
export const SHADOW = '#4a4250';

/**
 * The scene is tone mapped (Khronos neutral) after rendering. This returns the
 * linear colour to draw so that exactly `hex` comes out the other side.
 */
export function forDisplay(hex: string): Color {
  const out = new Color(hex);
  const { r, g, b } = out;
  const newPeak = Math.max(r, g, b);
  let c = [r, g, b];
  const start = 0.76;
  if (newPeak >= start) {
    const d = 1 - start;
    const peak = (d * d) / Math.max(1 - newPeak, 1e-4) - d + start;
    const grey = 1 - 1 / (0.15 * (peak - newPeak) + 1);
    c = c.map((v) => ((v - grey * newPeak) / (1 - grey)) * (peak / newPeak));
  }
  const low = Math.min(...c);
  const lift = low < 0.04 ? Math.sqrt(Math.max(low, 0) / 6.25) - low : 0.04;
  return out.setRGB(c[0] + lift, c[1] + lift, c[2] + lift);
}

/** Camera layer the cast shadow renders. */
export const LAYER_PART = 1;
/** Camera layer for the selection outline mask. */
export const LAYER_OUTLINE = 2;
