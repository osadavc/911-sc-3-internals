// Tileable surface grain generated in code (the CAD has no UVs, so the
// materials sample this triplanar). RG = bump slope, B = height, A = mottling.
import { DataTexture, LinearFilter, LinearMipmapLinearFilter, RepeatWrapping, RGBAFormat } from 'three';

const SIZE = 512;

function random(seed: number) {
  return () => {
    seed = (seed + 0x6d2b79f5) | 0;
    let t = Math.imul(seed ^ (seed >>> 15), 1 | seed);
    t = (t + Math.imul(t ^ (t >>> 7), 61 | t)) ^ t;
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

/** Adds periodic value noise with `cells` lattice cells across the tile. */
function addOctave(out: Float32Array, cells: number, amplitude: number, rnd: () => number) {
  const lattice = new Float32Array(cells * cells);
  for (let i = 0; i < lattice.length; i++) lattice[i] = rnd() * 2 - 1;
  const fade = (t: number) => t * t * (3 - 2 * t);
  for (let y = 0; y < SIZE; y++) {
    const gy = (y / SIZE) * cells;
    const y0 = Math.floor(gy);
    const ty = fade(gy - y0);
    const y1 = (y0 + 1) % cells;
    for (let x = 0; x < SIZE; x++) {
      const gx = (x / SIZE) * cells;
      const x0 = Math.floor(gx);
      const tx = fade(gx - x0);
      const x1 = (x0 + 1) % cells;
      const a = lattice[y0 * cells + x0] + (lattice[y0 * cells + x1] - lattice[y0 * cells + x0]) * tx;
      const b = lattice[y1 * cells + x0] + (lattice[y1 * cells + x1] - lattice[y1 * cells + x0]) * tx;
      out[y * SIZE + x] += (a + (b - a) * ty) * amplitude;
    }
  }
}

let cached: DataTexture | null = null;

export function grainTexture(): DataTexture {
  if (cached) return cached;
  const rnd = random(1983);
  const height = new Float32Array(SIZE * SIZE);
  addOctave(height, 24, 0.35, rnd);
  addOctave(height, 56, 0.4, rnd);
  addOctave(height, 128, 0.42, rnd);
  addOctave(height, 256, 0.22, rnd);
  const mottle = new Float32Array(SIZE * SIZE);
  addOctave(mottle, 4, 0.55, rnd);
  addOctave(mottle, 9, 0.3, rnd);
  addOctave(mottle, 21, 0.18, rnd);

  const data = new Uint8Array(SIZE * SIZE * 4);
  const at = (x: number, y: number) => height[((y + SIZE) % SIZE) * SIZE + ((x + SIZE) % SIZE)];
  const byte = (v: number) => Math.max(0, Math.min(255, Math.round(v * 255)));
  for (let y = 0; y < SIZE; y++) {
    for (let x = 0; x < SIZE; x++) {
      const i = (y * SIZE + x) * 4;
      const dx = (at(x + 1, y) - at(x - 1, y)) * 1.6;
      const dy = (at(x, y + 1) - at(x, y - 1)) * 1.6;
      data[i] = byte(0.5 - dx * 0.5);
      data[i + 1] = byte(0.5 - dy * 0.5);
      data[i + 2] = byte(0.5 + height[y * SIZE + x] * 0.5);
      data[i + 3] = byte(0.5 + mottle[y * SIZE + x] * 0.55);
    }
  }
  const texture = new DataTexture(data, SIZE, SIZE, RGBAFormat);
  texture.wrapS = texture.wrapT = RepeatWrapping;
  texture.magFilter = LinearFilter;
  texture.minFilter = LinearMipmapLinearFilter;
  texture.generateMipmaps = true;
  texture.anisotropy = 8;
  texture.needsUpdate = true;
  cached = texture;
  return texture;
}
