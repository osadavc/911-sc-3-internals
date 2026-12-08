// What happens inside a cylinder: a soft gas volume between piston crown and
// chamber, tinted by stroke, a flame front from the plug, and the spark. The
// whole engine has six, each at its own point in the cycle.
import {
  BackSide, BufferAttribute, BufferGeometry, CanvasTexture, Color, CustomBlending, Group, Mesh,
  OneFactor, OneMinusSrcAlphaFactor, PointLight, ShaderMaterial, Sprite, SpriteMaterial, SRGBColorSpace, Vector3,
} from 'three';
import type { SegmentId } from '../data/segments';
import { CYLINDER, cylinderMatrix, localPhi, pinX, SCALE, spec, wrap } from '../engine/kinematics';
import { planeOf, sectioned } from '../engine/section';
import { clock, type AppState } from '../state/store';
import { NO_CUT } from './materials';
import { clamp, damp, smoothstep } from './util';

const R = 46.9;
const PLUG = new Vector3(...(spec.PLUG_TIP as [number, number, number])).multiplyScalar(SCALE);

const crownX = (r: number) => spec.CROWN_X + (r < spec.DOME_BASE_R ? spec.DOME_H * (1 - (r / spec.DOME_BASE_R) ** 2) : 0) + 0.35;
const chamberX = (r: number) => spec.CHAMBER_SPHERE_X + Math.sqrt(spec.CHAMBER_SPHERE_R ** 2 - r * r) - 0.35;

/** Closed surface of revolution; `aCrown` marks vertices that ride the piston. */
function volumeGeometry() {
  const rings: [number, number, number][] = []; // x, radius, rides the piston
  const N = 14;
  for (let i = 0; i <= N; i++) rings.push([crownX((R * i) / N), (R * i) / N, 1]);
  for (let i = N; i >= 0; i--) rings.push([chamberX((R * i) / N), (R * i) / N, 0]);
  const around = 56;
  const position = new Float32Array(rings.length * (around + 1) * 3);
  const crown = new Float32Array(rings.length * (around + 1));
  const index: number[] = [];
  let v = 0;
  for (const [x, r, rides] of rings) {
    for (let j = 0; j <= around; j++) {
      const a = (j / around) * Math.PI * 2;
      position.set([x * SCALE, r * Math.cos(a) * SCALE, r * Math.sin(a) * SCALE], v * 3);
      crown[v++] = rides;
    }
  }
  for (let i = 0; i < rings.length - 1; i++) {
    for (let j = 0; j < around; j++) {
      const a = i * (around + 1) + j;
      const b = a + around + 1;
      index.push(a, a + 1, b, b, a + 1, b + 1); // wound outwards
    }
  }
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(position, 3));
  geometry.setAttribute('aCrown', new BufferAttribute(crown, 1));
  geometry.setIndex(index);
  return geometry;
}

/** phi, colour (linear), density per 100 mm. Saturated, to read on white. */
const KEYS: [number, [number, number, number], number][] = [
  [0, [0.05, 0.25, 0.8], 0.6],
  [90, [0.05, 0.3, 0.9], 0.9],
  [180, [0.06, 0.28, 0.85], 0.95],
  [270, [0.2, 0.16, 0.8], 1.5],
  [334, [0.42, 0.1, 0.66], 2.8],
  [346, [1.15, 0.34, 0.04], 2.8],
  [372, [1.2, 0.3, 0.02], 3.6],
  [450, [0.9, 0.09, 0.02], 2.1],
  [540, [0.45, 0.1, 0.06], 1.3],
  [600, [0.27, 0.2, 0.18], 1.2],
  [680, [0.24, 0.21, 0.2], 0.85],
  [720, [0.05, 0.25, 0.8], 0.6],
];

function radial(size: number, stops: [number, string][]) {
  const canvas = document.createElement('canvas');
  canvas.width = canvas.height = size;
  const g = canvas.getContext('2d')!;
  const c = size / 2;
  const fill = g.createRadialGradient(c, c, 0, c, c, c);
  for (const [at, color] of stops) fill.addColorStop(at, color);
  g.fillStyle = fill;
  g.fillRect(0, 0, size, size);
  return { canvas, g, c };
}

const asTexture = (canvas: HTMLCanvasElement) => {
  const texture = new CanvasTexture(canvas);
  texture.colorSpace = SRGBColorSpace;
  return texture;
};

/** A blue-edged white star: on a light page it cannot rely on adding light. */
function sparkTexture() {
  const { canvas, g, c } = radial(256, [
    [0, 'rgba(40,96,255,0.95)'],
    [0.22, 'rgba(50,105,250,0.55)'],
    [0.6, 'rgba(70,120,255,0)'],
  ]);
  g.translate(c, c);
  for (let i = 0; i < 6; i++) {
    g.rotate(Math.PI / 3 + (i % 2) * 0.2);
    const ray = g.createLinearGradient(0, 0, c * (i % 2 ? 0.62 : 0.95), 0);
    ray.addColorStop(0, 'rgba(45,100,255,1)');
    ray.addColorStop(1, 'rgba(45,100,255,0)');
    g.fillStyle = ray;
    g.beginPath();
    g.moveTo(0, -5);
    g.lineTo(c, 0);
    g.lineTo(0, 5);
    g.fill();
  }
  const core = g.createRadialGradient(0, 0, 0, 0, 0, c * 0.2);
  core.addColorStop(0, 'rgba(255,255,255,1)');
  core.addColorStop(0.55, 'rgba(255,255,255,1)');
  core.addColorStop(1, 'rgba(190,215,255,0)');
  g.fillStyle = core;
  g.fillRect(-c, -c, 2 * c, 2 * c);
  return asTexture(canvas);
}

const haloTexture = () => asTexture(radial(128, [
  [0, 'rgba(255,160,40,0.9)'],
  [0.4, 'rgba(255,130,30,0.35)'],
  [1, 'rgba(255,120,20,0)'],
]).canvas);

function gasMaterial() {
  return new ShaderMaterial({
    uniforms: {
      uShift: { value: 0 },
      uColor: { value: new Color() },
      uDensity: { value: 0 },
      uFlame: { value: -1 },
      uFlameAmount: { value: 0 },
      uCutZ: { value: NO_CUT },
      uAlpha: { value: 0 },
      uTime: { value: 0 },
      uPlug: { value: PLUG },
    },
    vertexShader: /* glsl */ `
      attribute float aCrown;
      uniform float uShift;
      varying vec3 vPoint;
      varying vec3 vEye;
      varying vec4 vAlong;
      void main() {
        // Everything is worked out in the cylinder's own frame.
        vec3 p = position;
        p.x += aCrown * uShift;
        vPoint = p;
        vEye = (inverse(modelMatrix) * vec4(cameraPosition, 1.0)).xyz;
        vAlong = vec4(modelMatrix[0][2], modelMatrix[1][2], modelMatrix[2][2], modelMatrix[3][2]);
        gl_Position = projectionMatrix * viewMatrix * modelMatrix * vec4(p, 1.0);
      }
    `,
    fragmentShader: /* glsl */ `
      uniform float uShift;
      uniform vec3 uColor;
      uniform float uDensity;
      uniform float uFlame;
      uniform float uFlameAmount;
      uniform float uCutZ;
      uniform float uAlpha;
      uniform float uTime;
      uniform vec3 uPlug;
      varying vec3 vPoint;
      varying vec3 vEye;
      varying vec4 vAlong;

      float hash(vec3 p) { return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453); }
      float noise(vec3 p) {
        vec3 i = floor(p), f = fract(p);
        f = f * f * (3.0 - 2.0 * f);
        return mix(mix(mix(hash(i), hash(i + vec3(1,0,0)), f.x), mix(hash(i + vec3(0,1,0)), hash(i + vec3(1,1,0)), f.x), f.y),
                   mix(mix(hash(i + vec3(0,0,1)), hash(i + vec3(1,0,1)), f.x), mix(hash(i + vec3(0,1,1)), hash(i + vec3(1,1,1)), f.x), f.y), f.z);
      }
      float inside(vec3 p) {
        float r = length(p.yz) * 100.0;
        if (r > ${R.toFixed(2)} || dot(vAlong.xyz, p) + vAlong.w > uCutZ) return 0.0;
        float x = p.x * 100.0;
        float k = r / ${spec.DOME_BASE_R.toFixed(2)};
        float crown = ${(spec.CROWN_X + 0.35).toFixed(2)} + uShift * 100.0 + ${spec.DOME_H.toFixed(2)} * max(0.0, 1.0 - k * k);
        float roof = ${(spec.CHAMBER_SPHERE_X - 0.35).toFixed(2)} + sqrt(${(spec.CHAMBER_SPHERE_R ** 2).toFixed(2)} - r * r);
        if (x < crown - 0.2 || x > roof + 0.2) return 0.0;
        return 0.45 + 0.55 * smoothstep(${R.toFixed(2)}, ${(R - 14).toFixed(2)}, r);
      }

      void main() {
        // March from the far wall back towards the eye.
        vec3 dir = normalize(vEye - vPoint);
        const int STEPS = 30;
        float reach = 1.5;
        float h = reach / float(STEPS);
        float t = h * fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453);
        vec3 glow = vec3(0.0);
        float cover = 0.0;
        for (int i = 0; i < STEPS; i++) {
          vec3 p = vPoint + dir * t;
          t += h;
          float body = inside(p);
          if (body <= 0.0) continue;
          float swirl = noise(p * 7.0 + vec3(uTime * 0.9, uTime * 1.7, -uTime)) * 0.65
            + noise(p * 17.0 - vec3(uTime * 2.3)) * 0.35;
          float wisp = smoothstep(0.28, 0.72, swirl);
          float density = body * uDensity * (0.12 + 1.5 * wisp);
          vec3 colour = uColor * (0.72 + 0.56 * wisp);
          if (uFlame >= 0.0) {
            float d = distance(p, uPlug) + (swirl - 0.5) * 0.22;
            float burnt = smoothstep(uFlame + 0.04, uFlame - 0.12, d);
            float front = exp(-pow((d - uFlame) / 0.07, 2.0)) * uFlameAmount;
            colour = mix(mix(vec3(0.42, 0.1, 0.66), colour, burnt), vec3(1.35, 0.72, 0.03), min(front, 1.0));
            density *= 1.0 + front * 1.4;
          }
          float a = (1.0 - exp(-density * h * 1.15)) * (1.0 - cover);
          glow += colour * a;
          cover += a;
        }
        // Premultiplied: gas tints what is behind it rather than adding light.
        gl_FragColor = vec4(glow * uAlpha * 0.88, cover * uAlpha * 0.88);
      }
    `,
    side: BackSide,
    transparent: true,
    depthWrite: false,
    blending: CustomBlending,
    blendSrc: OneFactor,
    blendDst: OneMinusSrcAlphaFactor,
  });
}

/** One cylinder's gas and spark, in a group placed where the cylinder is. */
class Chamber {
  readonly group = new Group();
  readonly gas = gasMaterial();
  readonly spark: Sprite;
  readonly halo: Sprite;
  private flash = 0;
  private previous = 0;
  presence = 0;

  constructor(readonly cyl: number, volume: BufferGeometry, maps: [CanvasTexture, CanvasTexture]) {
    cylinderMatrix(cyl).decompose(this.group.position, this.group.quaternion, this.group.scale);
    const mesh = new Mesh(volume, this.gas);
    mesh.frustumCulled = false;
    mesh.renderOrder = 3;
    mesh.raycast = () => {};
    const sprite = (map: CanvasTexture, gain: number) => {
      const s = new Sprite(new SpriteMaterial({ map, color: new Color(gain, gain, gain), transparent: true, depthWrite: false }));
      s.position.copy(PLUG);
      s.renderOrder = 5;
      s.raycast = () => {};
      return s;
    };
    this.spark = sprite(maps[0], 1.25);
    this.halo = sprite(maps[1], 1.1);
    this.halo.material.depthTest = false;
    this.halo.renderOrder = 4;
    this.group.add(mesh, this.spark, this.halo);
    this.group.visible = false;
  }

  /** Draws everything once, invisibly, so its shaders are ready when needed. */
  prime(on: boolean) {
    this.group.visible = on;
    this.spark.visible = this.halo.visible = on;
    this.gas.uniforms.uAlpha.value = 0;
    this.spark.material.opacity = this.halo.material.opacity = 0;
  }

  /** Returns the light this cylinder gives off, as [intensity, whiteness]. */
  update(dt: number, wanted: boolean, running: boolean, time: number, cut: number): [number, number] {
    this.presence = damp(this.presence, wanted ? 1 : 0, wanted ? 4 : 14, dt);
    const phi = localPhi(this.cyl, clock.phi);
    if (this.presence < 0.01) {
      this.group.visible = false;
      this.previous = phi;
      return [0, 0];
    }
    this.group.visible = true;

    // Fire the flash when the crank sweeps past the ignition angle, however fast.
    const ign = spec.IGNITION_PHI;
    const swept = wrap(phi - this.previous);
    if (running && swept < 360 && wrap(ign - this.previous) <= swept && swept > 0) this.flash = 1;
    this.previous = phi;
    this.flash *= Math.exp(-dt * 11);
    const since = wrap(phi - ign);
    const held = since < 45 ? Math.exp(-since / 11) : 0;
    const spark = Math.max(this.flash, held);

    let i = 0;
    while (i < KEYS.length - 2 && phi > KEYS[i + 1][0]) i++;
    const [p0, c0, d0] = KEYS[i];
    const [p1, c1, d1] = KEYS[i + 1];
    const k = clamp((phi - p0) / (p1 - p0));
    const u = this.gas.uniforms;
    (u.uColor.value as Color).setRGB(c0[0] + (c1[0] - c0[0]) * k, c0[1] + (c1[1] - c0[1]) * k, c0[2] + (c1[2] - c0[2]) * k);
    u.uShift.value = (pinX(phi) - spec.PIN_X_TDC) * SCALE;
    // Squeezed gas is denser, which also keeps the thin chamber at the top visible.
    const squeeze = clamp(1 + (pinX(phi) - spec.PIN_X_TDC) / spec.STROKE);
    u.uDensity.value = (d0 + (d1 - d0) * k) * (1 + 1.8 * squeeze * squeeze * squeeze);
    u.uFlame.value = since < 90 ? 0.04 + since / 55 : -1;
    u.uFlameAmount.value = 1 - smoothstep(30, 90, since);
    u.uCutZ.value = cut;
    u.uAlpha.value = this.presence;
    u.uTime.value = time;

    this.spark.visible = this.halo.visible = spark > 0.02;
    this.spark.scale.setScalar(0.3 + 0.6 * spark);
    this.spark.material.opacity = spark * this.presence;
    this.halo.scale.setScalar(0.35 + 0.65 * spark);
    this.halo.material.opacity = spark * 0.55 * this.presence;

    const burn = since < 150 ? smoothstep(0, 30, since) * (1 - smoothstep(40, 150, since)) : 0;
    return [(spark * 1.6 + burn * 1.3) * this.presence, spark];
  }
}

export class Combustion {
  readonly group = new Group();
  private readonly chambers: Chamber[];
  /** One light, moved to whichever cylinder is burning: adding or hiding lights
   *  makes every material recompile, which stalls for seconds. */
  private readonly light = new PointLight('#ffffff', 0, 2.4, 1.6);
  private time = 0;

  constructor() {
    const volume = volumeGeometry();
    const maps: [CanvasTexture, CanvasTexture] = [sparkTexture(), haloTexture()];
    this.chambers = [1, 2, 3, 4, 5, 6].map((cyl) => new Chamber(cyl, volume, maps));
    this.group.add(...this.chambers.map((c) => c.group), this.light);
  }

  prime(on: boolean) {
    for (const chamber of this.chambers) chamber.prime(on);
  }

  update(dt: number, state: AppState) {
    // The gas only makes sense with the cylinders and the crank where they belong.
    const away = (id: SegmentId) => state.out.has(id) || state.hidden.has(id);
    const looking = (state.look === 'cutaway' || state.look === 'xray') && !state.layout && state.explode < 0.02
      && state.pulled.size === 0 && !away('crank');
    const cutting = state.look === 'cutaway';
    this.time += state.running ? dt : 0;
    let brightest = 0;
    let white = 0;
    for (const chamber of this.chambers) {
      const { cyl } = chamber;
      // The cut shows only the bores it passes through; the glass shows all six.
      const bank: SegmentId = CYLINDER[cyl].bank === 'L' ? 'bank-left' : 'bank-right';
      const wanted = looking && !away(bank) && (!cutting || sectioned(cyl, state.cut))
        && (!state.only || state.only === bank || state.only === 'crank');
      const cut = !cutting ? NO_CUT : planeOf(CYLINDER[cyl].bank, state.cut) * SCALE;
      const [glow, spark] = chamber.update(dt, wanted, state.running, this.time, cut);
      if (glow > brightest) {
        brightest = glow;
        white = spark;
        this.light.position.copy(PLUG).applyQuaternion(chamber.group.quaternion).add(chamber.group.position);
      }
    }
    this.light.color.setRGB(1, 0.55 + 0.4 * white, 0.25 + 0.7 * white);
    this.light.intensity = brightest;
  }
}
