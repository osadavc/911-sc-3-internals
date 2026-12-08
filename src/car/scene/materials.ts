// One material per key in car.glb, the engine's metals, and the glass shell.
//
// Switching between paint and glass is a scan from nose to tail: painted
// fragments ahead of the scan are dropped and the glass shell shows there.
// The shading they share is in finish.ts.
import {
  AddEquation, BackSide, Color, CustomBlending, DoubleSide, FrontSide, LessEqualDepth, MeshBasicMaterial,
  MeshPhysicalMaterial, MeshStandardMaterial, OneFactor, OneMinusSrcAlphaFactor, ShaderMaterial, type Material,
  type MeshPhysicalMaterialParameters,
} from 'three';
import type { Paint } from '../store';
import { finish, lacquer, wipe, type Finish } from './finish';
import { redraw } from './redraw';

export { wipe };

export function scanned<T extends MeshStandardMaterial>(material: T): T {
  return finish(material, { scan: true });
}

const physical = (p: MeshPhysicalMaterialParameters, f: Finish = {}) => finish(new MeshPhysicalMaterial(p), f);

/** Seen through, with reflections that are not faded by how clear it is. */
function clear(p: MeshPhysicalMaterialParameters, f: Finish) {
  const m = physical({ ...p, transparent: true, depthWrite: false }, { ...f, clear: true });
  m.blending = CustomBlending;
  m.blendEquation = AddEquation;
  m.blendSrc = OneFactor;
  m.blendDst = OneMinusSrcAlphaFactor;
  return m;
}

interface Lacquer {
  color: string;
  metalness: number;
  roughness: number;
  /** How much the coat under the lacquer mirrors on its own. */
  specular: number;
  flake: number;
  flop: number;
  /** Gain on what is reflected. */
  gain: number;
}

const LACQUERS: Record<Paint, Lacquer> = {
  red: { color: '#b80c08', metalness: 0, roughness: 0.46, specular: 0.16, flake: 0, flop: 0.16, gain: 1 },
  silver: { color: '#c4c8cc', metalness: 0.9, roughness: 0.27, specular: 1, flake: 0.7, flop: 0.3, gain: 1 },
  white: { color: '#efede7', metalness: 0, roughness: 0.5, specular: 0.14, flake: 0, flop: 0.05, gain: 1.05 },
  slate: { color: '#334a67', metalness: 0.72, roughness: 0.27, specular: 1, flake: 0.85, flop: 0.42, gain: 1 },
};

/** Shell materials: swapped for glass by the scan. */
export function shellMaterials() {
  const red = LACQUERS.red;
  lacquer.uFlake.value = red.flake;
  lacquer.uFlop.value = red.flop;
  lacquer.uGain.value = red.gain;
  return {
    paint: scanned(physical({
      color: red.color, metalness: red.metalness, roughness: red.roughness, specularIntensity: red.specular,
      clearcoat: 1, clearcoatRoughness: 0.02,
    }, { kind: 'paint' })),
    glass: scanned(clear({ color: '#0b1713', metalness: 0, roughness: 0, ior: 1.52, opacity: 0.46, side: DoubleSide }, { boost: 1.25, ao: 0.5 })),
    seal: scanned(physical({ color: '#1c1c1f', metalness: 0, roughness: 0.4, specularIntensity: 0.9 }, { ao: 0.8, boost: 1.2 })),
    trim: scanned(physical({ color: '#161619', metalness: 0, roughness: 0.34, side: DoubleSide })),
    chrome: scanned(physical({ color: '#e1e3e5', metalness: 1, roughness: 0.07 })),
    lens: scanned(clear({ color: '#dfe8ec', metalness: 0, roughness: 0.03, ior: 1.52, opacity: 0.07, emissive: '#fff1cf', emissiveIntensity: 0 }, { kind: 'flutes', boost: 1.8, ao: 0.2 })),
    lens_red: scanned(physical({
      color: '#8c0508', metalness: 0.55, roughness: 0.27, clearcoat: 1, clearcoatRoughness: 0.02,
      emissive: '#ff1a10', emissiveIntensity: 0, side: DoubleSide,
    }, { kind: 'facets', ao: 0.7 })),
    lens_amber: scanned(physical({
      color: '#e07c05', metalness: 0.5, roughness: 0.27, clearcoat: 1, clearcoatRoughness: 0.02,
      emissive: '#ff8a00', emissiveIntensity: 0, side: DoubleSide,
    }, { kind: 'facets', ao: 0.7 })),
    reflector: scanned(physical({
      color: '#eef0f2', metalness: 1, roughness: 0.1, side: DoubleSide, emissive: '#fff0c8', emissiveIntensity: 0,
    }, { ao: 0.35, boost: 1.15 })),
    liner: scanned(physical({ color: '#101011', metalness: 0, roughness: 0.95, specularIntensity: 0.15, side: DoubleSide }, { kind: 'grain', grain: [14, 0.12] })),
  };
}

/** Mechanicals and cabin: solid in both looks. */
export function solidMaterials(): Record<string, Material> {
  return {
    tyre: physical({ color: '#2b2b2d', metalness: 0, roughness: 0.56, specularIntensity: 0.85 }, { kind: 'tyre', ao: 0.85, boost: 1.35 }),
    rim: physical({ color: '#c3c5c6', metalness: 0.9, roughness: 0.34 }, { kind: 'grain', grain: [46, 0.012], ao: 0.7 }),
    rim_lip: physical({ color: '#dcdee0', metalness: 1, roughness: 0.23 }, { kind: 'turned', ao: 0.2 }),
    rim_dark: physical({ color: '#1d1e21', metalness: 0.45, roughness: 0.42 }),
    chrome: physical({ color: '#e1e3e5', metalness: 1, roughness: 0.07 }),
    disc: physical({ color: '#97989b', metalness: 0.95, roughness: 0.4 }, { kind: 'turned', boost: 1.35 }),
    caliper: physical({ color: '#5a5243', metalness: 0.75, roughness: 0.45 }, { kind: 'grain', grain: [22, 0.07], boost: 1.3 }),
    cast: physical({ color: '#a7a8a4', metalness: 0.82, roughness: 0.52 }, { kind: 'grain', grain: [18, 0.09], boost: 1.45, ao: 0.8 }),
    cast_dark: physical({ color: '#55575b', metalness: 0.8, roughness: 0.46 }, { kind: 'grain', grain: [18, 0.09], boost: 1.35, ao: 0.8 }),
    steel: physical({ color: '#a2a5aa', metalness: 0.95, roughness: 0.32 }, { boost: 1.35, ao: 0.85 }),
    steel_dark: physical({ color: '#26282c', metalness: 0.75, roughness: 0.36, clearcoat: 0.35, clearcoatRoughness: 0.25 }),
    boot: physical({ color: '#17171a', metalness: 0, roughness: 0.52, specularIntensity: 0.8 }),
    spring: physical({ color: '#1c1d20', metalness: 0.7, roughness: 0.4 }),
    interior: physical({ color: '#232224', metalness: 0, roughness: 0.58 }, { kind: 'grain', grain: [24, 0.09] }),
    fabric: physical({ color: '#34312f', metalness: 0, roughness: 0.92, sheen: 0.5, sheenColor: new Color('#8a817a') }, { kind: 'grain', grain: [34, 0.16] }),
    tank: physical({ color: '#4a4d52', metalness: 0.7, roughness: 0.44 }),
    floor: physical({ color: '#232427', metalness: 0.15, roughness: 0.74, side: DoubleSide }),
    lens: physical({ color: '#cfd6da', metalness: 0.2, roughness: 0.1 }),
  };
}

/** The engine's own material keys (cad/lib.py). */
const ENGINE: Record<string, [string, number, number]> = {
  al_cast: ['#b4b4b2', 0.84, 0.52],
  al_fin: ['#989da4', 0.9, 0.42],
  al_machined: ['#d3d6da', 1, 0.24],
  mg_cover: ['#8e9087', 0.82, 0.46],
  steel_forged: ['#696c74', 0.94, 0.42],
  steel_polished: ['#c4c7cd', 1, 0.13],
  steel_dark: ['#2b2d32', 0.84, 0.35],
  steel_zinc: ['#aeada6', 1, 0.34],
  steel_exhaust: ['#8f857a', 0.9, 0.4],
  steel_valve: ['#98958f', 1, 0.26],
  paint_black: ['#141416', 0.25, 0.34],
  fiberglass: ['#17181a', 0.1, 0.46],
  plastic_black: ['#141416', 0.05, 0.42],
  plastic_red: ['#7c1510', 0.05, 0.38],
  rubber: ['#0e0e10', 0, 0.66],
  brass: ['#b89c60', 1, 0.3],
  copper: ['#b87650', 1, 0.32],
  bronze: ['#b5723a', 1, 0.3],
  ceramic: ['#d9d4c6', 0, 0.22],
  gasket: ['#303533', 0.1, 0.74],
  gasket_metal: ['#bb754c', 1, 0.32],
  paper_filter: ['#bfa06a', 0, 0.8],
};

export function engineMaterial(name: string): Material {
  const [color, metalness, roughness] = ENGINE[name] ?? ['#9a9a9a', 0.7, 0.45];
  const cast = name === 'al_cast' || name === 'mg_cover';
  // the engine is what this is about: let its metals catch more of the room
  const lit: Finish = { boost: metalness > 0.5 ? 1.5 : 1.15, ao: 0.78 };
  // finished faces can lie exactly on the metal under them, and are the ones seen
  const skin = name === 'al_machined' || name === 'steel_polished' || name === 'steel_valve_hot';
  const surface = { color, metalness, roughness, polygonOffset: skin, polygonOffsetFactor: -1, polygonOffsetUnits: -1 };
  return physical(surface, cast ? { ...lit, kind: 'grain', grain: [18, 0.09] } : lit);
}

const target = new Color();

/**
 * Ease the lacquer towards a colour, by `k` of what is left. The scene is drawn
 * on demand, so it asks for frames itself until it has arrived.
 */
export function setPaint(material: MeshPhysicalMaterial, id: Paint, k: number) {
  const p = LACQUERS[id];
  target.set(p.color);
  const c = material.color;
  const left = Math.max(
    Math.abs(target.r - c.r), Math.abs(target.g - c.g), Math.abs(target.b - c.b),
    Math.abs(p.metalness - material.metalness), Math.abs(p.roughness - material.roughness),
    Math.abs(p.specular - material.specularIntensity), Math.abs(p.flake - lacquer.uFlake.value),
    Math.abs(p.flop - lacquer.uFlop.value),
  );
  if (left === 0) return;
  const t = left < 0.004 ? 1 : k;
  c.lerp(target, t);
  material.metalness += (p.metalness - material.metalness) * t;
  material.roughness += (p.roughness - material.roughness) * t;
  material.specularIntensity += (p.specular - material.specularIntensity) * t;
  lacquer.uFlake.value += (p.flake - lacquer.uFlake.value) * t;
  lacquer.uFlop.value += (p.flop - lacquer.uFlop.value) * t;
  lacquer.uGain.value += (p.gain - lacquer.uGain.value) * t;
  redraw.mark();
}

// --- the glass shell ---------------------------------------------------------------
const vertex = /* glsl */ `
  varying vec3 vN;
  varying vec3 vW;
  void main() {
    vec4 w = modelMatrix * vec4(position, 1.0);
    vW = w.xyz;
    vN = normalize(mat3(modelMatrix) * normal);
    vec4 mv = modelViewMatrix * vec4(position, 1.0);
    gl_Position = projectionMatrix * mv;
  }
`;

const fragment = /* glsl */ `
  uniform vec3 uTint;
  uniform vec3 uRim;
  uniform float uBase;
  uniform float uFres;
  uniform float uWipe;
  uniform float uEdge;
  uniform float uGlint;
  varying vec3 vN;
  varying vec3 vW;
  void main() {
    if (vW.z >= uWipe) discard;
    vec3 N = normalize(vN);
    vec3 V = normalize(cameraPosition - vW);
    if (dot(N, V) < 0.0) N = -N;
    float f = pow(1.0 - clamp(dot(N, V), 0.0, 1.0), 2.6);
    vec3 R = reflect(-V, N);
    // two long softboxes, seen in the glass
    float glint = smoothstep(0.78, 0.86, R.y) * (1.0 - smoothstep(0.90, 0.97, R.y));
    glint += 0.7 * smoothstep(0.16, 0.2, R.y) * (1.0 - smoothstep(0.23, 0.3, R.y));
    glint *= uGlint;
    vec3 color = mix(uTint, uRim, f);
    float alpha = uBase + uFres * f;
    color = mix(color, vec3(1.0), glint * 0.85);
    alpha += glint * 0.14;
    float edge = uEdge * (1.0 - smoothstep(0.0, 0.5, uWipe - vW.z));
    color = mix(color, vec3(0.16, 0.2, 0.27), edge);
    alpha = max(alpha, edge * 0.8);
    gl_FragColor = vec4(color, clamp(alpha, 0.0, 1.0));
    #include <colorspace_fragment>
  }
`;

function ghost(tint: string, rim: string, base: number, fres: number, side: typeof FrontSide | typeof BackSide, glint = 1) {
  return new ShaderMaterial({
    uniforms: {
      uTint: { value: new Color(tint) },
      uRim: { value: new Color(rim) },
      uBase: { value: base },
      uFres: { value: fres },
      uGlint: { value: glint },
      uWipe: wipe.uWipe,
      uEdge: wipe.uEdge,
    },
    vertexShader: vertex,
    fragmentShader: fragment,
    transparent: true,
    depthWrite: false,
    depthFunc: LessEqualDepth,
    polygonOffset: true,
    polygonOffsetFactor: -0.5,
    polygonOffsetUnits: -2,
    side,
  });
}

/** Back faces, a depth-only pass, then the nearest front faces: one clean layer. */
export function ghostMaterials() {
  const prepass = new MeshBasicMaterial({ colorWrite: false, side: DoubleSide, transparent: true });
  prepass.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, wipe);
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying float vScanZ;')
      .replace('#include <project_vertex>', '#include <project_vertex>\nvScanZ = (modelMatrix * vec4(transformed, 1.0)).z;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying float vScanZ;\nuniform float uWipe;')
      .replace('#include <clipping_planes_fragment>', '#include <clipping_planes_fragment>\nif (vScanZ >= uWipe) discard;');
  };
  prepass.customProgramCacheKey = () => 'prepass';
  return {
    // painted panels
    shell: { back: ghost('#c9d0da', '#6d7787', 0.012, 0.2, BackSide, 0.5), front: ghost('#cdd5e0', '#39445a', 0.045, 0.7, FrontSide) },
    // windows, a touch cooler and denser
    window: { back: ghost('#a9bac8', '#5d6e82', 0.02, 0.16, BackSide, 0.5), front: ghost('#93a9bd', '#39485c', 0.1, 0.5, FrontSide) },
    // the cabin, floor, tank and spare: there, but out of the way
    interior: ghost('#8f97a6', '#4a5366', 0.035, 0.34, FrontSide, 0),
    floor: ghost('#9aa1ae', '#626b7c', 0.022, 0.16, FrontSide, 0),
    prepass,
  };
}
