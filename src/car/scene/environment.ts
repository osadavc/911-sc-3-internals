// A car studio drawn in a shader and filtered into the environment the
// materials reflect: a white cove that is brightest at the horizon, a darker
// floor, and a few large softboxes with feathered edges. The sharp horizon and
// the soft sources are what make a glossy surface read as paint.
import {
  BackSide, Mesh, PMREMGenerator, Scene, ShaderMaterial, SphereGeometry, Vector3, Vector4, type WebGLRenderer,
  type WebGLRenderTarget,
} from 'three';

interface Light {
  /** Degrees. Azimuth 0 is behind the car, -90 its left side, 180 ahead. */
  at: [azimuth: number, elevation: number];
  /** Angular size in degrees: across, then up. */
  size: [number, number];
  /** Radiance; a value below zero is a black flag that blocks that much. */
  power: number;
  /** Width of the soft edge, as a share of the shorter side. */
  feather: number;
  /** How much the middle is brighter than the edge. */
  falloff?: number;
  /** How far the upper edge dies away: a gradient rather than a second edge. */
  fade?: number;
  warm?: number;
  /** Turn about its own centre, degrees. */
  roll?: number;
}

const LIGHTS: Light[] = [
  // the long scrim overhead, a little to the left of the car
  { at: [-90, 76], size: [124, 40], power: 3.2, feather: 0.34, falloff: 0.45, warm: 0.02, fade: 0.9 },
  // strips that draw one line along each shoulder
  { at: [-90, 21], size: [124, 8], power: 5.5, feather: 0.34, falloff: 0.3 },
  { at: [90, 27], size: [114, 9.5], power: 3.6, feather: 0.38, falloff: 0.3, warm: -0.02 },
  // nose and tail
  { at: [180, 33], size: [62, 18], power: 3.0, feather: 0.34, falloff: 0.45, warm: 0.015 },
  { at: [0, 40], size: [54, 14], power: 2.3, feather: 0.4, falloff: 0.45, warm: -0.015 },
  // high kickers over the far corners
  { at: [-30, 48], size: [26, 13], power: 1.1, feather: 0.7 },
  { at: [140, 46], size: [30, 14], power: 1.0, feather: 0.7 },
  // black flags, so the corners of the car turn away into something dark
  { at: [-136, 9], size: [19, 40], power: -0.85, feather: 0.6 },
  { at: [-44, 9], size: [19, 40], power: -0.82, feather: 0.6 },
  { at: [46, 9], size: [22, 40], power: -0.7, feather: 0.7 },
  { at: [134, 9], size: [22, 40], power: -0.7, feather: 0.7 },
];

const direction = (azimuth: number, elevation: number) => {
  const a = (azimuth * Math.PI) / 180;
  const e = (elevation * Math.PI) / 180;
  return new Vector3(Math.sin(a) * Math.cos(e), Math.sin(e), Math.cos(a) * Math.cos(e));
};

function studioMaterial() {
  const centre: Vector3[] = [];
  const across: Vector3[] = [];
  const up: Vector3[] = [];
  const shape: Vector4[] = [];
  const tone: Vector3[] = [];
  for (const light of LIGHTS) {
    const c = direction(...light.at);
    const a = ((light.at[0] + 90) * Math.PI) / 180;
    const u = new Vector3(Math.sin(a), 0, Math.cos(a));
    const v = new Vector3().crossVectors(u, c).normalize();
    if (v.y < 0 || (Math.abs(v.y) < 1e-4 && v.dot(c) < 0)) v.negate();
    if (light.roll) {
      u.applyAxisAngle(c, (light.roll * Math.PI) / 180);
      v.applyAxisAngle(c, (light.roll * Math.PI) / 180);
    }
    const w = Math.tan((light.size[0] * Math.PI) / 360);
    const h = Math.tan((light.size[1] * Math.PI) / 360);
    centre.push(c);
    across.push(u);
    up.push(v);
    shape.push(new Vector4(w, h, light.feather * Math.min(w, h), light.falloff ?? 0.2));
    tone.push(new Vector3(light.power, light.warm ?? 0, light.fade ?? 0));
  }
  return new ShaderMaterial({
    side: BackSide,
    depthWrite: false,
    defines: { LIGHTS: LIGHTS.length },
    uniforms: {
      uCentre: { value: centre },
      uAcross: { value: across },
      uUp: { value: up },
      uShape: { value: shape },
      uTone: { value: tone },
    },
    vertexShader: 'varying vec3 vDir; void main() { vDir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: /* glsl */ `
      uniform vec3 uCentre[LIGHTS];
      uniform vec3 uAcross[LIGHTS];
      uniform vec3 uUp[LIGHTS];
      uniform vec4 uShape[LIGHTS];
      uniform vec3 uTone[LIGHTS];
      varying vec3 vDir;

      void main() {
        vec3 d = normalize(vDir);
        float e = degrees(asin(clamp(d.y, -1.0, 1.0)));

        // the cove: bright at the horizon, falling away towards the ceiling
        float cove = mix(1.02, 0.52, smoothstep(2.0, 30.0, e));
        cove = mix(cove, 0.26, smoothstep(30.0, 75.0, e));
        // the floor: a dark line under the horizon, lighter underfoot
        float floorTone = mix(0.34, 0.11, smoothstep(-1.0, -7.0, e));
        floorTone = mix(floorTone, 0.2, smoothstep(-12.0, -35.0, e));
        floorTone = mix(floorTone, 0.4, smoothstep(-35.0, -80.0, e));
        float base = mix(floorTone, cove, smoothstep(-1.6, 1.4, e));
        // a little unevenness round the room, so flanks are not all alike
        base *= 1.0 + 0.1 * d.z * d.z - 0.12 * smoothstep(0.55, 0.98, abs(d.x)) * step(0.0, d.y) * smoothstep(6.0, 16.0, e);

        vec3 color = vec3(base) * vec3(0.992, 0.995, 1.004);
        for (int i = 0; i < LIGHTS; i++) {
          float facing = dot(d, uCentre[i]);
          if (facing <= 0.05) continue;
          vec2 p = vec2(dot(d, uAcross[i]), dot(d, uUp[i])) / facing;
          vec4 s = uShape[i];
          float corner = min(s.x, s.y) * 0.55;
          vec2 q = abs(p) - s.xy + corner;
          float dist = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - corner;
          float cover = 1.0 - smoothstep(-s.z, s.z, dist);
          if (cover <= 0.0) continue;
          vec2 n = p / s.xy;
          float shade = 1.0 - s.w * clamp(dot(n, n) * 0.75, 0.0, 1.0);
          cover *= 1.0 - uTone[i].z * smoothstep(-0.35, 1.0, n.y);
          float power = uTone[i].x;
          if (power < 0.0) {
            color *= 1.0 + power * cover * smoothstep(-3.0, 3.0, e);
          } else {
            float warm = uTone[i].y;
            color = mix(color, power * shade * vec3(1.0 + warm, 1.0, 1.0 - warm), cover);
          }
        }
        gl_FragColor = vec4(color, 1.0);
      }
    `,
  });
}

/** Filtered once; the caller disposes of the target. */
export function studioEnvironment(gl: WebGLRenderer): WebGLRenderTarget {
  const scene = new Scene();
  const material = studioMaterial();
  const sphere = new Mesh(new SphereGeometry(10, 128, 64), material);
  scene.add(sphere);
  const pmrem = new PMREMGenerator(gl);
  const target = pmrem.fromScene(scene, 0, 0.1, 100, { size: 512 });
  pmrem.dispose();
  sphere.geometry.dispose();
  material.dispose();
  return target;
}
