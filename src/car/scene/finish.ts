// What every surface in the studio shares, added to three's physical shader:
// the baked occlusion (occlusion.ts), a floor that knows where the car's shadow
// is when it is seen in a reflection, the paint-to-glass scan, and the surface
// detail that is too fine to model (flake, orange peel, tyre relief, lenses).
import { DataTexture, ShaderChunk, Vector4, type MeshStandardMaterial, type Texture } from 'three';

/** World z of the scan: paint is kept behind it (z > uWipe), glass ahead. */
export const wipe = { uWipe: { value: 1000 }, uEdge: { value: 0 } };

const blank = new DataTexture(new Uint8Array(4), 1, 1);
blank.needsUpdate = true;

/** The room as it is this frame; CarScene keeps these up to date. */
export const room = {
  /** How far apart the flat lay is: shell panels forget their neighbours. */
  uFlat: { value: 0 },
  /** The same for what is under the shell, also in glass and engine out. */
  uOpen: { value: 0 },
  uLid: { value: 0 },
  /** The car's floor shadow, as x, z, width, depth, and how much it shows. */
  uFloorMap: { value: blank as Texture },
  uFloorRect: { value: new Vector4(0, 0, 1, 1) },
  uFloor: { value: 0 },
};

/** The one painted surface; setPaint eases these between colours. */
export const lacquer = {
  uFlake: { value: 0 },
  uFlop: { value: 0.18 },
  uGain: { value: 1 },
};

export interface Finish {
  /** Dropped ahead of the paint-to-glass scan. */
  scan?: boolean;
  kind?: 'paint' | 'glass' | 'tyre' | 'turned' | 'flutes' | 'facets' | 'grain';
  /** Glass and lenses: seen through, with their reflections at full strength. */
  clear?: boolean;
  /** Gain on what the surface reflects. */
  boost?: number;
  /** How strongly the baked occlusion applies. */
  ao?: number;
  /** For `grain`: how coarse (per car unit) and how deep. */
  grain?: [number, number];
}

const PARS = /* glsl */ `
  varying vec3 vCar;
  varying vec3 vOcc;
  varying vec3 vWorld;
  varying vec3 vHub;
`;

const VERTEX_PARS = /* glsl */ `
  attribute vec3 aCar;
  attribute vec3 aOcc;
  ${PARS}
`;

const VERTEX = /* glsl */ `
  vCar = aCar;
  vOcc = aOcc;
  vWorld = (modelMatrix * vec4(transformed, 1.0)).xyz;
  vHub = vec3(0.0);
  if (aOcc.z > 2.5) vHub = mat3(normalize(modelMatrix[0].xyz), normalize(modelMatrix[1].xyz), normalize(modelMatrix[2].xyz)) * aCar;
`;

const FRAGMENT_PARS = /* glsl */ `
  ${PARS}
  uniform mat3 normalMatrix;
  uniform float uWipe;
  uniform float uEdge;
  uniform float uFlat;
  uniform float uOpen;
  uniform float uLid;
  uniform float uFloor;
  uniform vec4 uFloorRect;
  uniform sampler2D uFloorMap;
  uniform float uFlake;
  uniform float uFlop;
  uniform float uGain;

  vec3 hash33(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.xxy + p.yxx) * p.zyx);
  }
  float hash13(vec3 p) {
    p = fract(p * 0.1031);
    p += dot(p, p.zyx + 31.32);
    return fract((p.x + p.y) * p.z);
  }
  /** Gradient of smooth value noise. */
  vec3 noiseSlope(vec3 x) {
    vec3 i = floor(x);
    vec3 f = fract(x);
    vec3 u = f * f * (3.0 - 2.0 * f);
    vec3 du = 6.0 * f * (1.0 - f);
    float a = hash13(i);
    float b = hash13(i + vec3(1, 0, 0));
    float c = hash13(i + vec3(0, 1, 0));
    float d = hash13(i + vec3(1, 1, 0));
    float e = hash13(i + vec3(0, 0, 1));
    float f1 = hash13(i + vec3(1, 0, 1));
    float g = hash13(i + vec3(0, 1, 1));
    float h = hash13(i + vec3(1, 1, 1));
    float k1 = b - a, k2 = c - a, k3 = e - a;
    float k4 = a - b - c + d, k5 = a - c - e + g, k6 = a - b - e + f1, k7 = -a + b + c - d + e - f1 - g + h;
    return du * vec3(
      k1 + k4 * u.y + k6 * u.z + k7 * u.y * u.z,
      k2 + k5 * u.z + k4 * u.x + k7 * u.z * u.x,
      k3 + k6 * u.x + k5 * u.y + k7 * u.x * u.y);
  }
  /** Tilt a view-space normal by a slope given in the car's own axes. */
  vec3 tilt(vec3 n, vec3 slope) {
    vec3 s = mat3(normalize(normalMatrix[0]), normalize(normalMatrix[1]), normalize(normalMatrix[2])) * slope;
    s -= n * dot(n, s);
    return normalize(n - s);
  }
  float ridge(float x, float at, float width) {
    float q = (x - at) / width;
    return exp(-q * q);
  }
  /** Moulded relief of a tyre: radius, angle round the axle, distance along it. */
  float tyreHeight(float r, float a, float x, float fine) {
    float h = 0.034 * ridge(r, 2.3, 0.05);
    h -= 0.018 * ridge(r, 2.43, 0.022);
    h += 0.016 * (smoothstep(2.52, 2.57, r) - smoothstep(2.8, 2.85, r));
    h -= 0.012 * ridge(r, 2.9, 0.018);
    h += 0.004 * sin(a * 170.0) * (smoothstep(2.92, 2.95, r) - smoothstep(3.01, 3.04, r)) * fine;
    // shoulder blocks and tread sipes
    float edge = smoothstep(0.46, 0.62, abs(x));
    float slot = smoothstep(0.62, 0.9, sin(a * 52.0 + abs(x) * 4.0));
    h -= 0.05 * slot * edge * smoothstep(2.99, 3.07, r);
    float sipe = smoothstep(0.8, 0.97, sin(a * 76.0 - x * 7.0));
    h -= 0.022 * sipe * (1.0 - edge) * smoothstep(3.12, 3.16, r) * fine;
    return h;
  }
  /** A reflection that goes down meets the floor, and the floor has a shadow. */
  float floorSeen(vec3 d) {
    if (d.y > -0.015 || uFloor <= 0.0) return 1.0;
    float t = max(vWorld.y, 0.0) / -d.y;
    vec2 hit = vWorld.xz + d.xz * t;
    vec2 uv = vec2((hit.x - uFloorRect.x) / uFloorRect.z, (uFloorRect.y - hit.y) / uFloorRect.w) + 0.5;
    if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) return 1.0;
    float shade = clamp(textureLod(uFloorMap, uv, 0.0).a * 1.35, 0.0, 1.0);
    return 1.0 - shade * uFloor * smoothstep(-0.015, -0.16, d.y);
  }
`;

/** Flake, orange peel and the rest: tilts normals before they are lit. */
const SURFACE: Record<NonNullable<Finish['kind']>, string> = {
  paint: /* glsl */ `
    {
      float px = max(length(fwidth(vCar)) * 0.6, 1e-4);
      // metallic flop: bright face on, deeper as the panel turns away
      float facing = saturate(abs(dot(normal, normalize(vViewPosition))));
      diffuseColor.rgb *= mix(1.0 - uFlop, 1.0 + 0.16 * uFlop, pow(facing, 1.4));
      if (uFlake > 0.001) {
        const float cell = 0.014;
        float near = 1.0 - smoothstep(0.45, 1.25, px / cell);
        vec3 f = hash33(floor(vCar / cell)) * 2.0 - 1.0;
        normal = tilt(normal, f * 0.105 * uFlake * near);
        diffuseColor.rgb *= 1.0 + f.x * 0.065 * uFlake * near;
        roughnessFactor = min(1.0, roughnessFactor + 0.03 * uFlake * (1.0 - near));
      }
      // orange peel: the lacquer is never quite flat
      float peel = 1.0 - smoothstep(0.2, 0.75, px * 6.5);
      float ripple = 1.0 - smoothstep(0.2, 0.75, px * 2.2);
      vec3 slope = noiseSlope(vCar * 6.5) * 0.0042 * peel + noiseSlope(vCar * 2.2 + 11.0) * 0.0022 * ripple;
      clearcoatNormal = tilt(clearcoatNormal, slope);
    }
  `,
  glass: '',
  tyre: /* glsl */ `
    {
      float r = length(vCar.yz);
      if (r > 1.0) {
        float px = max(length(fwidth(vCar)) * 0.6, 1e-4);
        float fine = 1.0 - smoothstep(0.3, 0.8, px * 28.0);
        float shown = 1.0 - smoothstep(0.5, 1.4, px * 14.0);
        float a = atan(vCar.y, vCar.z);
        const float e = 0.01;
        float h = tyreHeight(r, a, vCar.x, fine);
        vec3 out_ = vec3(0.0, vCar.y, vCar.z) / r;
        vec3 round_ = vec3(0.0, cos(a), -sin(a));
        vec3 slope = out_ * (tyreHeight(r + e, a, vCar.x, fine) - h) + round_ * (tyreHeight(r, a + e / r, vCar.x, fine) - h)
          + vec3(tyreHeight(r, a, vCar.x + e, fine) - h, 0.0, 0.0);
        normal = tilt(normal, slope / e * 0.85 * (0.35 + 0.65 * shown));
        // the moulded band is a touch smoother, grooves hold the dark
        float band = smoothstep(2.52, 2.57, r) - smoothstep(2.8, 2.85, r);
        roughnessFactor *= 1.0 - 0.16 * band - 0.14 * ridge(r, 2.3, 0.07) + 0.12 * smoothstep(3.0, 3.12, r);
        diffuseColor.rgb *= 1.0 + 0.25 * band + clamp(h * 12.0, -0.6, 0.4);
        diffuseColor.rgb *= 1.0 + (hash13(floor(vCar * 45.0)) - 0.5) * 0.22 * fine;
      }
    }
  `,
  turned: /* glsl */ `
    {
      float r = length(vCar.yz);
      float px = max(length(fwidth(vCar)) * 0.6, 1e-4);
      float shown = 1.0 - smoothstep(0.4, 1.2, px * 30.0);
      float ring = hash13(vec3(floor(r * 46.0), 7.0, 3.0)) - 0.5;
      roughnessFactor = clamp(roughnessFactor * (1.0 + ring * 1.1 * shown), 0.05, 1.0);
      diffuseColor.rgb *= 1.0 + ring * 0.12 * shown;
    }
  `,
  flutes: /* glsl */ `
    {
      float px = max(length(fwidth(vCar)) * 0.6, 1e-4);
      float shown = 1.0 - smoothstep(0.35, 1.0, px * 9.0);
      float wave = cos(vCar.x * 56.0);
      float rows = cos(vCar.y * 23.0);
      normal = tilt(normal, vec3(wave * 0.09, rows * 0.035, 0.0) * shown);
    }
  `,
  facets: /* glsl */ `
    {
      float px = max(length(fwidth(vCar)) * 0.6, 1e-4);
      float shown = 1.0 - smoothstep(0.35, 1.0, px * 8.0);
      vec2 cell = fract(vec2(vCar.x, vCar.y) * 8.0) - 0.5;
      vec2 lean = abs(cell.x) > abs(cell.y) ? vec2(sign(cell.x), 0.0) : vec2(0.0, sign(cell.y));
      normal = tilt(normal, vec3(lean * 0.12, 0.0) * shown);
      float seam = smoothstep(0.38, 0.5, max(abs(cell.x), abs(cell.y)));
      diffuseColor.rgb *= 1.0 + (0.12 - 0.34 * seam) * shown;
      diffuseColor.rgb *= 1.0 + 0.2 * cos(vCar.y * 19.0);
    }
  `,
  grain: /* glsl */ `
    {
      float px = max(length(fwidth(vCar)) * 0.6, 1e-4);
      float shown = 1.0 - smoothstep(0.35, 1.0, px * GRAIN_SCALE);
      normal = tilt(normal, noiseSlope(vCar * GRAIN_SCALE) * GRAIN_DEPTH * shown);
    }
  `,
};

const OCCLUSION = /* glsl */ `
  {
    float klass = vOcc.z;
    float open = klass < 0.5 ? max(uOpen, uLid * 0.75) : klass < 1.5 ? uFlat : klass < 2.5 ? max(uFlat, uLid) : uOpen;
    // laid out on their own, parts forget the neighbours they were baked beside
    float occ = mix(vOcc.x, vOcc.y, open) * (1.0 - 0.75 * uFlat);
    if (klass > 2.5) {
      // wheels turn, so the arch and the floor are worked out where they are
      float arch = smoothstep(-0.4, 3.2, vHub.y) * 0.46 * (1.0 - open);
      float ground = (1.0 - smoothstep(0.0, 1.0, vWorld.y)) * 0.4 * (1.0 - uFlat);
      occ = 1.0 - (1.0 - occ) * (1.0 - arch) * (1.0 - ground);
    }
    float ao = mix(1.0, clamp(1.0 - occ, 0.0, 1.0), AO_STRENGTH);
    reflectedLight.indirectDiffuse *= ao;
    float nv = saturate(dot(geometryNormal, geometryViewDir));
    reflectedLight.indirectSpecular *= computeSpecularOcclusion(nv, ao, material.roughness);
    #ifdef USE_CLEARCOAT
      clearcoatSpecularIndirect *= computeSpecularOcclusion(saturate(dot(geometryClearcoatNormal, geometryViewDir)), ao, material.clearcoatRoughness);
    #endif
    #ifdef USE_SHEEN
      sheenSpecularIndirect *= ao;
    #endif
  }
`;

const CLEAR_OUTPUT = /* glsl */ `
  float steep = pow(1.0 - saturate(dot(geometryNormal, geometryViewDir)), 3.0);
  float body = clamp(diffuseColor.a + (1.0 - diffuseColor.a) * steep * 0.75, 0.0, 1.0);
  // reflections lie on top at full strength; only what is behind is dimmed
  gl_FragColor = vec4(totalSpecular + totalDiffuse * body + totalEmissiveRadiance, body);
`;

/**
 * The canvas blends encoded colours, where simply adding a reflection washes
 * out; screening it over what is behind is close to adding light.
 */
const SCREEN = 'gl_FragColor.a = 1.0 - (1.0 - gl_FragColor.a) * (1.0 - clamp(dot(gl_FragColor.rgb, vec3(0.3333)), 0.0, 1.0));';

const float = (n: number) => n.toFixed(4);

type Compile = MeshStandardMaterial['onBeforeCompile'];

const compile: Compile = function (this: MeshStandardMaterial, shader) {
  const f = this.userData.finish as Finish;
  Object.assign(shader.uniforms, wipe, room, lacquer);
  const painted = f.kind === 'paint';
  const radiance = `${float(f.boost ?? 1)}${painted ? ' * uGain' : ''} * floorSeen(reflectVec)`;
  const env = ShaderChunk.envmap_physical_pars_fragment.replace(
    'return envMapColor.rgb * envMapIntensity;',
    `return envMapColor.rgb * envMapIntensity * (${radiance});`,
  );
  const surface = f.kind
    ? SURFACE[f.kind].replace(/GRAIN_SCALE/g, float(f.grain?.[0] ?? 20)).replace(/GRAIN_DEPTH/g, float(f.grain?.[1] ?? 0.05))
    : '';
  shader.vertexShader = shader.vertexShader
    .replace('#include <common>', `#include <common>\n${VERTEX_PARS}`)
    .replace('#include <project_vertex>', `#include <project_vertex>\n${VERTEX}`);
  shader.fragmentShader = shader.fragmentShader
    .replace('#include <common>', `#include <common>\n${FRAGMENT_PARS}`)
    .replace('#include <envmap_physical_pars_fragment>', env)
    .replace('#include <clipping_planes_fragment>', `#include <clipping_planes_fragment>\n${f.scan ? 'if (vWorld.z < uWipe) discard;' : ''}`)
    .replace('#include <clearcoat_normal_fragment_maps>', `#include <clearcoat_normal_fragment_maps>\n${surface}`)
    // the lacquer mirrors a little more than glass would, as under bigger lamps
    .replace('#include <lights_physical_fragment>', `#include <lights_physical_fragment>\n${painted ? 'material.clearcoatF0 = vec3(0.07);' : ''}`)
    .replace('#include <colorspace_fragment>', `#include <colorspace_fragment>\n${f.clear ? SCREEN : ''}`)
    .replace('#include <aomap_fragment>', `#include <aomap_fragment>\n${OCCLUSION.replace('AO_STRENGTH', float(f.ao ?? 1))}`)
    .replace(
      '#include <opaque_fragment>',
      `${f.clear ? CLEAR_OUTPUT : '#include <opaque_fragment>'}
      ${f.scan ? 'gl_FragColor.rgb = mix(gl_FragColor.rgb, vec3(1.0), uEdge * (1.0 - smoothstep(0.0, 0.5, vWorld.z - uWipe)));' : ''}`,
    );
};

function key(this: MeshStandardMaterial) {
  return `studio:${JSON.stringify(this.userData.finish)}`;
}

/**
 * Give a material the studio's shading. The description lives in userData, so
 * a clone can be finished again (clone() drops the shader hooks).
 */
export function finish<T extends MeshStandardMaterial>(material: T, more: Finish = {}): T {
  material.userData.finish = { ...(material.userData.finish as Finish | undefined), ...more };
  material.onBeforeCompile = compile;
  material.customProgramCacheKey = key;
  return material;
}
