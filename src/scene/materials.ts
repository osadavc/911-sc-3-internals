// One physical material per CAD material key, plus the shader additions every
// part shares: object-space grain, state glow, dissolve and the cutaway cap.
import {
  Color, CustomBlending, DoubleSide, FrontSide, Matrix4, MeshPhysicalMaterial, MinEquation,
  OneFactor, ShaderMaterial, Vector2, Vector4, type MeshPhysicalMaterialParameters,
} from 'three';
import { grainTexture } from './noise';
import { BACKGROUND, forDisplay } from './theme';

interface Surface {
  color: string;
  metalness: number;
  roughness: number;
  /** Grain tiles per scene unit (100 mm), bump, roughness and colour variation. */
  grain: [number, number, number, number];
  extra?: MeshPhysicalMaterialParameters;
}

const SURFACES: Record<string, Surface> = {
  al_cast: { color: '#b6b6b5', metalness: 0.86, roughness: 0.52, grain: [2.9, 0.15, 0.16, 0.08] },
  al_fin: { color: '#9a9fa6', metalness: 0.92, roughness: 0.4, grain: [3.1, 0.09, 0.14, 0.08] },
  al_machined: { color: '#d3d6da', metalness: 1, roughness: 0.22, grain: [3.0, 0.015, 0.07, 0.03] },
  al_piston: { color: '#c5beb0', metalness: 0.95, roughness: 0.31, grain: [2.6, 0.035, 0.09, 0.05] },
  coating_skirt: { color: '#2e2e33', metalness: 0.4, roughness: 0.52, grain: [3.4, 0.08, 0.12, 0.1] },
  mg_cover: { color: '#8e9087', metalness: 0.85, roughness: 0.46, grain: [3.0, 0.12, 0.14, 0.07] },
  steel_forged: { color: '#696c74', metalness: 0.96, roughness: 0.41, grain: [2.6, 0.11, 0.16, 0.12] },
  steel_polished: { color: '#c4c7cd', metalness: 1, roughness: 0.11, grain: [1.5, 0.005, 0.05, 0.02] },
  steel_dark: {
    color: '#2b2d32', metalness: 0.86, roughness: 0.34, grain: [3.0, 0.03, 0.1, 0.06],
    extra: { clearcoat: 0.35, clearcoatRoughness: 0.22 },
  },
  steel_zinc: {
    color: '#aeada6', metalness: 1, roughness: 0.34, grain: [2.8, 0.025, 0.12, 0.07],
    extra: { iridescence: 0.05, iridescenceIOR: 1.5, iridescenceThicknessMaximum: 320 },
  },
  steel_valve: { color: '#98958f', metalness: 1, roughness: 0.25, grain: [2.6, 0.02, 0.09, 0.06] },
  steel_valve_hot: {
    color: '#8b6a54', metalness: 1, roughness: 0.31, grain: [2.2, 0.03, 0.12, 0.18],
    extra: { iridescence: 0.4, iridescenceIOR: 1.7, iridescenceThicknessMaximum: 440 },
  },
  bronze: { color: '#a67c58', metalness: 1, roughness: 0.29, grain: [2.6, 0.03, 0.1, 0.09] },
  bearing: { color: '#9d938a', metalness: 0.95, roughness: 0.34, grain: [2.0, 0.02, 0.12, 0.09] },
  ceramic: {
    color: '#d9d4c6', metalness: 0, roughness: 0.24, grain: [3.0, 0.005, 0.03, 0.02],
    extra: { clearcoat: 0.6, clearcoatRoughness: 0.12, specularIntensity: 0.7 },
  },
  gasket: { color: '#303533', metalness: 0.1, roughness: 0.74, grain: [3.6, 0.2, 0.18, 0.18] },
  gasket_metal: { color: '#bb754c', metalness: 1, roughness: 0.32, grain: [2.4, 0.03, 0.12, 0.09] },
  steel_exhaust: { color: '#8f857a', metalness: 0.9, roughness: 0.4, grain: [2.4, 0.05, 0.14, 0.14] },
  brass: { color: '#b89c60', metalness: 1, roughness: 0.3, grain: [2.8, 0.02, 0.1, 0.06] },
  copper: { color: '#b87650', metalness: 1, roughness: 0.32, grain: [2.6, 0.03, 0.12, 0.09] },
  paint_black: {
    color: '#17181a', metalness: 0.25, roughness: 0.36, grain: [3.2, 0.04, 0.1, 0.06],
    extra: { clearcoat: 0.3, clearcoatRoughness: 0.3 },
  },
  fiberglass: { color: '#191a1d', metalness: 0.1, roughness: 0.48, grain: [3.4, 0.1, 0.14, 0.08] },
  plastic_black: { color: '#161619', metalness: 0.05, roughness: 0.42, grain: [3.4, 0.05, 0.1, 0.05] },
  plastic_red: { color: '#7c1510', metalness: 0.05, roughness: 0.38, grain: [3.0, 0.02, 0.06, 0.03] },
  rubber: { color: '#131315', metalness: 0, roughness: 0.66, grain: [3.6, 0.1, 0.12, 0.06] },
  paper_filter: { color: '#bfa06a', metalness: 0, roughness: 0.82, grain: [3.6, 0.15, 0.1, 0.1] },
};

/** Finishes modelled as skins over another surface (cam boxes, camshafts, exchangers). */
const SKINS = new Set(['al_machined', 'steel_polished', 'steel_valve_hot']);

/** A cut plane beyond anything in the model. */
export const NO_CUT = 100;

export interface RigUniforms {
  uGlowColor: { value: Color };
  uGlow: { value: number };
  /** Rest-pose z (scene units) beyond which a cut part is sliced away,
   *  for x < 0 and x > 0: the section steps between the staggered banks. */
  uCut: { value: Vector2 };
  /** The part's current z displacement, to place the cap plane in the world. */
  uShiftZ: { value: number };
  /** 1 = fully there, 0 = dissolved. */
  uFade: { value: number };
  /** 0 = as it is, towards 1 = washed into the page. */
  uDim: { value: number };
  uCapColor: { value: Color };
  /** Wall thickness of a hollow part, scene units; 0 for a solid one. */
  uWall: { value: number };
}

export const createRigUniforms = (capColor: Color, wall = 0): RigUniforms => ({
  uGlowColor: { value: new Color(0, 0, 0) },
  uGlow: { value: 0 },
  uCut: { value: new Vector2(NO_CUT, NO_CUT) },
  uShiftZ: { value: 0 },
  uFade: { value: 1 },
  uDim: { value: 0 },
  uCapColor: { value: capColor },
  uWall: { value: wall },
});

/** `base` is the fast path; `fade` can dissolve; `cut` is sliced and capped. */
export type Variant = 'base' | 'fade' | 'cut';

// uRest places the mesh in the model's rest frame (where the cut is measured);
// uFrame places it where the grain is drawn, shared by every copy of a mesh so
// that a part looks the same whether it draws itself or as part of a batch.
const VERT_PARS = /* glsl */ `
uniform mat4 uRest;
uniform mat4 uFrame;
varying vec3 vRest;
varying vec3 vGrain;
varying vec3 vGrainN;
#ifdef SPIN
flat varying mat3 vSpin;
#endif
#ifdef CUT
varying vec3 vCutWorld;
#endif
`;

const VERT_MAIN = /* glsl */ `
// Where the vertex sits in its part: chain links add their own place.
vec4 inPart = vec4(transformed, 1.0);
#ifdef USE_INSTANCING
inPart = instanceMatrix * inPart;
#endif
vRest = (uRest * inPart).xyz;
vGrain = (uFrame * vec4(transformed, 1.0)).xyz;
vGrainN = mat3(uFrame) * objectNormal;
// Turns the grain frame's bumps to where this copy points.
#ifdef USE_BATCHING
vSpin = mat3(batchingMatrix);
// An enlarged copy keeps the same depth of grain.
vSpin /= length(vSpin[0]);
#elif defined(USE_INSTANCING)
vSpin = mat3(instanceMatrix) * inverse(mat3(uFrame));
#endif
#ifdef CUT
vCutWorld = (modelMatrix * inPart).xyz;
#endif
`;

const FRAG_PARS = /* glsl */ `
uniform mat3 normalMatrix;
uniform mat4 uFrame;
uniform sampler2D uNoise;
uniform vec4 uGrain;
uniform vec3 uGlowColor;
uniform float uGlow;
uniform vec2 uCut;
uniform float uShiftZ;
uniform float uFade;
uniform float uDim;
uniform vec3 uPage;
uniform vec3 uCapColor;
uniform float uWall;
varying vec3 vRest;
varying vec3 vGrain;
varying vec3 vGrainN;
#ifdef SPIN
flat varying mat3 vSpin;
#endif
#ifdef CUT
varying vec3 vCutWorld;
#endif
`;

const FRAG_TOP = /* glsl */ `
#ifdef FADE
  if (uFade < 0.999) {
    float dither = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    if (dither >= uFade) discard;
  }
#endif
#ifdef CUT
  float limit = vRest.x > 0.0 ? uCut.y : uCut.x;
  if (vRest.z > limit) discard;
  // The cut edge of a hollow part's skin, inside and out.
  bool edge = uWall > 0.0 && vRest.z > limit - uWall;
  if (!gl_FrontFacing && uWall > 0.0 && !edge) {
    // Inside it: the far wall, in shadow and darker the deeper it is.
    float open = abs(dot(normalize(vNormal), normalize(vViewPosition)));
    float deep = clamp((limit - vRest.z) / 1.4, 0.0, 1.0);
    vec3 inside = vec3(0.03, 0.031, 0.034) + vec3(0.12) * open * open * (1.0 - 0.65 * deep);
    gl_FragColor = vec4(mix(mix(inside, uPage, uDim), vec3(0.9, 0.38, 0.34), uGlow * 0.5), 1.0);
    return;
  }
  if (!gl_FrontFacing || edge) {
    // Looking into a sliced solid: paint it flat, as if the cut face were here.
    // (True depth is kept, so nearer surfaces still hide it correctly.)
    float planeZ = limit + uShiftZ;
    vec3 ray = vCutWorld - cameraPosition;
    vec2 onCut = abs(ray.z) > 1e-4 ? (cameraPosition + ray * ((planeZ - cameraPosition.z) / ray.z)).xy : vCutWorld.xy;
    float speckle = texture2D(uNoise, onCut * 2.3).b - 0.5;
    float wash = texture2D(uNoise, onCut * 0.31).a - 0.5;
    float lift = clamp(onCut.y * 0.07, -0.07, 0.09);
    vec3 paint = uCapColor * (1.0 + lift + speckle * 0.07 + wash * 0.1);
    // A highlighted section turns paler.
    gl_FragColor = vec4(mix(mix(paint, uPage, uDim), vec3(0.9, 0.38, 0.34), uGlow * 0.8), 1.0);
    return;
  }
#endif
`;

const FRAG_GRAIN = /* glsl */ `
vec3 triN = normalize(vGrainN);
vec3 triW = pow(abs(triN), vec3(4.0));
triW /= triW.x + triW.y + triW.z;
vec3 triP = vGrain * uGrain.x;
vec4 tx = texture2D(uNoise, triP.zy);
vec4 ty = texture2D(uNoise, triP.xz + 0.37);
vec4 tz = texture2D(uNoise, triP.xy + 0.71);
float grainH = dot(vec3(tx.b, ty.b, tz.b), triW) - 0.5;
vec3 mottleP = vGrain * 1.25;
float mottle = dot(vec3(texture2D(uNoise, mottleP.zy).a, texture2D(uNoise, mottleP.xz).a, texture2D(uNoise, mottleP.xy).a), triW) - 0.5;
diffuseColor.rgb *= 1.0 + grainH * uGrain.w + mottle * uGrain.w * 0.7;
`;

const FRAG_ROUGH = /* glsl */ `
roughnessFactor = clamp(roughnessFactor + (grainH * 0.8 + mottle) * uGrain.z, 0.05, 1.0);
`;

const FRAG_NORMAL = /* glsl */ `
{
  vec2 sx = tx.rg * 2.0 - 1.0;
  vec2 sy = ty.rg * 2.0 - 1.0;
  vec2 sz = tz.rg * 2.0 - 1.0;
  vec3 slope = triW.x * vec3(0.0, sx.y, sx.x) + triW.y * vec3(sy.x, 0.0, sy.y) + triW.z * vec3(sz.x, sz.y, 0.0);
  slope -= triN * dot(slope, triN);
#ifdef SPIN
  vec3 bump = vSpin * slope;
#else
  vec3 bump = slope * mat3(uFrame);
#endif
  normal = normalize(normal + normalMatrix * bump * uGrain.y);
}
`;

const FRAG_GLOW = /* glsl */ `
outgoingLight = mix(outgoingLight, uPage, uDim);
if (uGlow > 0.0) {
  // Paint the part in the state colour while keeping its own light and shade.
  float facing = saturate(dot(normal, normalize(vViewPosition)));
  float shade = dot(outgoingLight, vec3(0.2126, 0.7152, 0.0722));
  vec3 tinted = uGlowColor * (0.62 + 0.95 * min(shade, 0.8)) + max(shade - 0.55, 0.0) * 0.5;
  outgoingLight = mix(outgoingLight, tinted, saturate(uGlow * (1.0 + 0.9 * pow(1.0 - facing, 3.0))));
}
`;

/** `spin` marks a material for copies that each have their own turn (batched or instanced). */
export function createSurface(key: string, rig: RigUniforms, rest: Matrix4, frame: Matrix4, variant: Variant, spin = false): MeshPhysicalMaterial {
  const surface = SURFACES[key] ?? SURFACES.steel_forged;
  const material = new MeshPhysicalMaterial({
    color: surface.color,
    metalness: surface.metalness,
    roughness: surface.roughness,
    ...surface.extra,
    side: variant === 'cut' ? DoubleSide : FrontSide,
    // A finished face can lie exactly on the metal under it: it is the one seen.
    polygonOffset: SKINS.has(key),
    polygonOffsetFactor: -1,
    polygonOffsetUnits: -1,
  });
  material.name = key;
  if (variant === 'fade') material.defines = { ...material.defines, FADE: '' };
  if (variant === 'cut') material.defines = { ...material.defines, FADE: '', CUT: '' };
  // Three only tells the vertex shader about batching and instancing.
  if (spin) material.defines = { ...material.defines, SPIN: '' };
  const uniforms = {
    ...rig,
    uRest: { value: rest },
    uFrame: { value: frame },
    uNoise: { value: grainTexture() },
    uGrain: { value: new Vector4(...surface.grain) },
    uPage: { value: forDisplay(BACKGROUND) },
  };
  material.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, uniforms);
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', `#include <common>\n${VERT_PARS}`)
      .replace('#include <fog_vertex>', `#include <fog_vertex>\n${VERT_MAIN}`);
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', `#include <common>\n${FRAG_PARS}`)
      .replace('#include <clipping_planes_fragment>', `#include <clipping_planes_fragment>\n${FRAG_TOP}`)
      .replace('#include <color_fragment>', `#include <color_fragment>\n${FRAG_GRAIN}`)
      .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>\n${FRAG_ROUGH}`)
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>\n${FRAG_NORMAL}`)
      .replace('#include <opaque_fragment>', `${FRAG_GLOW}\n#include <opaque_fragment>`);
  };
  material.customProgramCacheKey = () => 'flat6-surface';
  return material;
}

// --- glass shell used by x-ray and "isolate" --------------------------------

/**
 * Drawn like glass in a technical illustration: a pale body with darker edges.
 * Blended with MIN, so stacked fins and walls never add up to a dark blob and
 * darker parts inside show straight through.
 */
export function createGhost(): ShaderMaterial {
  return new ShaderMaterial({
    uniforms: {
      uEdge: { value: new Color() },
      uBody: { value: new Color() },
      uPage: { value: forDisplay(BACKGROUND) },
      uAlpha: { value: 0 },
      uCut: { value: new Vector2(NO_CUT, NO_CUT) },
      uRest: { value: new Matrix4() },
    },
    vertexShader: /* glsl */ `
      #include <common>
      #include <batching_pars_vertex>
      #include <morphtarget_pars_vertex>
      uniform mat4 uRest;
      varying vec3 vN;
      varying vec3 vV;
      varying vec3 vRest;
      void main() {
        #include <batching_vertex>
        #include <beginnormal_vertex>
        #include <morphnormal_vertex>
        #include <defaultnormal_vertex>
        #include <begin_vertex>
        #include <morphtarget_vertex>
        #include <project_vertex>
        vN = transformedNormal;
        vV = -mvPosition.xyz;
        vec4 inPart = vec4(transformed, 1.0);
        #ifdef USE_INSTANCING
        inPart = instanceMatrix * inPart;
        #endif
        vRest = (uRest * inPart).xyz;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 uEdge;
      uniform vec3 uBody;
      uniform vec3 uPage;
      uniform float uAlpha;
      uniform vec2 uCut;
      varying vec3 vN;
      varying vec3 vV;
      varying vec3 vRest;
      void main() {
        if (vRest.z > (vRest.x > 0.0 ? uCut.y : uCut.x)) discard;
        float facing = abs(dot(normalize(vN), normalize(vV)));
        float rim = pow(1.0 - facing, 2.2);
        gl_FragColor = vec4(mix(uPage, mix(uBody, uEdge, rim), uAlpha), 1.0);
      }
    `,
    transparent: true,
    depthWrite: false,
    side: DoubleSide,
    blending: CustomBlending,
    blendEquation: MinEquation,
    blendSrc: OneFactor,
    blendDst: OneFactor,
  });
}

/** Writes which highlight a mesh belongs to, for the outline pass. */
export function createMaskMaterial(): ShaderMaterial {
  return new ShaderMaterial({
    uniforms: {
      uChannel: { value: new Vector4(1, 0, 0, 0) },
      uCut: { value: new Vector2(NO_CUT, NO_CUT) },
      uRest: { value: new Matrix4() },
    },
    vertexShader: /* glsl */ `
      #include <common>
      #include <morphtarget_pars_vertex>
      uniform mat4 uRest;
      varying vec3 vRest;
      void main() {
        #include <begin_vertex>
        #include <morphtarget_vertex>
        #include <project_vertex>
        vec4 inPart = vec4(transformed, 1.0);
        #ifdef USE_INSTANCING
        inPart = instanceMatrix * inPart;
        #endif
        vRest = (uRest * inPart).xyz;
      }
    `,
    fragmentShader: /* glsl */ `
      uniform vec4 uChannel;
      uniform vec2 uCut;
      varying vec3 vRest;
      void main() {
        if (vRest.z > (vRest.x > 0.0 ? uCut.y : uCut.x)) discard;
        gl_FragColor = uChannel;
      }
    `,
    side: DoubleSide,
    // The channel values are data: never blend them with the clear colour.
    transparent: false,
  });
}
