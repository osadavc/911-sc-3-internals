// The two cam chains. Pins run round a path of arcs and straight runs, described
// in src/generated/chain.json (written by cad/parts/camdrive.py); the app draws
// one link mesh per pair of neighbouring pins. Without that file the chains stay
// as the still meshes in the model.
import type { Matrix4 } from 'three';
import { SCALE } from './kinematics';

type XY = [number, number];
export type ChainSegment = { units: number } & (
  | { type: 'arc'; c: XY; r: number; s: number; t0: number; sweep: number }
  | { type: 'line'; a: XY; b: XY }
);
export interface ChainBank { z: number; u0: number; clipLink: number; segments: ChainSegment[] }
export interface ChainData {
  pitch: number;
  links: number;
  linksPerCrankDeg: number;
  banks: Record<'L' | 'R', ChainBank>;
}

/** Link meshes in the model that are not parts: pins at x = 0 and x = pitch. */
export const LINK_TEMPLATES = ['chain-link-inner', 'chain-link-outer', 'chain-link-clip'] as const;

// Tools run outside Vite and hand the file over themselves.
const handed = (globalThis as { __ENGINE__?: { chain?: ChainData } }).__ENGINE__;
const found = handed ? handed.chain
  : Object.values(import.meta.glob<ChainData>('../generated/chain.json', { eager: true, import: 'default' }))[0];

export const CHAIN: ChainData | null =
  found && found.pitch > 0 && found.links > 0 && found.banks?.L?.segments?.length && found.banks.R?.segments?.length ? found : null;

/** Which bank's chain an instance is, if it is one. */
export const chainSide = (instanceId: string): 'L' | 'R' | null =>
  instanceId === 'chain_L' ? 'L' : instanceId === 'chain_R' ? 'R' : null;

/** The point `u` links along a bank's path, mm in the engine's XY plane. */
export function chainPoint(chain: ChainData, side: 'L' | 'R', u: number, out: XY = [0, 0]): XY {
  const { segments } = chain.banks[side];
  let left = ((u % chain.links) + chain.links) % chain.links;
  let i = 0;
  while (i < segments.length - 1 && left > segments[i].units) left -= segments[i++].units;
  const segment = segments[i];
  const f = segment.units > 1e-9 ? Math.min(1, left / segment.units) : 0;
  if (segment.type === 'arc') {
    const t = segment.t0 + segment.s * segment.sweep * f;
    out[0] = segment.c[0] + segment.r * Math.cos(t);
    out[1] = segment.c[1] + segment.r * Math.sin(t);
  } else {
    out[0] = segment.a[0] + (segment.b[0] - segment.a[0]) * f;
    out[1] = segment.a[1] + (segment.b[1] - segment.a[1]) * f;
  }
  return out;
}

const from: XY = [0, 0];
const to: XY = [0, 0];

/**
 * Where link `i` is at crank angle `phi`: takes a link mesh (pins at x = 0 and
 * x = pitch) to the engine frame, in scene units. Even links are inner links.
 */
export function linkMatrix(chain: ChainData, side: 'L' | 'R', i: number, phi: number, out: Matrix4): Matrix4 {
  const bank = chain.banks[side];
  const u = bank.u0 + i + chain.linksPerCrankDeg * phi;
  chainPoint(chain, side, u, from);
  chainPoint(chain, side, u + 1, to);
  const length = Math.hypot(to[0] - from[0], to[1] - from[1]) || 1;
  const x = (to[0] - from[0]) / length;
  const y = (to[1] - from[1]) / length;
  // Pins sit a hair closer than the pitch on a wheel, so the link is centred.
  return out.set(
    x, -y, 0, ((from[0] + to[0]) / 2 - (x * chain.pitch) / 2) * SCALE,
    y, x, 0, ((from[1] + to[1]) / 2 - (y * chain.pitch) / 2) * SCALE,
    0, 0, 1, bank.z * SCALE,
    0, 0, 0, 1,
  );
}

// A new file mid-session would leave the live scene half rebuilt.
if (import.meta.hot) import.meta.hot.accept(() => location.reload());
