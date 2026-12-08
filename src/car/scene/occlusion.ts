// Ambient occlusion, baked per vertex when the car is built: how much of the
// studio each point can see, from a few hundred directions. It is what seats
// the trim in the paint, darkens the arches and the shut lines of the lamps,
// and costs nothing while the car turns. A slow renderer shows the car on part
// of the directions and finishes the rest behind it.
//
// Each mesh gets its own geometry with two extra attributes (finish.ts):
//   aCar  where the vertex rests in the car (wheels: from their own hub)
//   aOcc  occlusion when assembled, occlusion on its own, and what it is
import {
  AddEquation, BufferAttribute, BufferGeometry, Color, CustomBlending, DataTexture, DepthTexture, DoubleSide,
  FloatType, HalfFloatType, Matrix3, Matrix4, Mesh, MeshBasicMaterial, NearestFilter, OneFactor, OrthographicCamera,
  PlaneGeometry, RGBAFormat, Scene, ShaderMaterial, UnsignedIntType, Vector3, WebGLRenderTarget, DataUtils,
  type Material, type Object3D, type WebGLRenderer,
} from 'three';
import type { Finish } from './finish';
import { redraw } from './redraw';

const SHELL = new Set(['body', 'glass', 'bumpers', 'lamps', 'details']);

/** Class numbers read by the shader. */
const MECHANICAL = 0;
const PANEL = 1;
const LID = 2;
const WHEEL = 3;

interface Item {
  mesh: Mesh;
  matrix: Matrix4;
  klass: number;
  clear: boolean;
  /** The floor pan and engine bay: gone once things are taken apart. */
  pan: boolean;
  hub: Vector3 | null;
  /** First texel of its vertices. */
  start: number;
  count: number;
}

const WIDTH = 2048;
const DEPTH = 2048;
const CENTRE = new Vector3(0, 6.5, 0.7);
const RADIUS = 25;

function collect(root: Object3D, skip: Object3D): Item[] {
  root.updateWorldMatrix(true, true);
  const inverse = root.matrixWorld.clone().invert();
  const hubs = new Map<string, Vector3>();
  root.traverse((o) => {
    const { pivot, group } = o.userData as { pivot?: number[]; group?: string };
    if (pivot && group === 'wheel') hubs.set(o.name.split('_')[1], new Vector3().fromArray(pivot));
  });

  const items: Item[] = [];
  let start = 0;
  const walk = (o: Object3D) => {
    if (o === skip) return;
    const mesh = o as Mesh;
    if (mesh.isMesh && !o.userData.ghost && !(o as { isLineSegments2?: boolean }).isLineSegments2) {
      let node: Object3D | null = o;
      while (node && !node.userData.group) node = node.parent;
      const group = (node?.userData.group as string | undefined) ?? 'drive';
      const wheel = group === 'wheel' || group === 'brake';
      const klass = node?.name === 'engine-lid' ? LID : SHELL.has(group) ? PANEL : wheel ? WHEEL : MECHANICAL;
      const count = mesh.geometry.getAttribute('position').count;
      items.push({
        mesh,
        matrix: new Matrix4().multiplyMatrices(inverse, mesh.matrixWorld),
        klass,
        clear: (mesh.material as Material).transparent,
        pan: group === 'floor',
        hub: wheel ? (hubs.get(node!.name.split('_')[1]) ?? null) : null,
        start,
        count,
      });
      start += count;
    }
    for (const child of o.children) walk(child);
  };
  walk(root);
  return items;
}

/** Evenly spread directions over the whole sphere. */
function directions(n: number) {
  return Array.from({ length: n }, (_, i) => {
    const y = 1 - (2 * (i + 0.5)) / n;
    const r = Math.sqrt(1 - y * y);
    const a = i * Math.PI * (3 - Math.sqrt(5));
    return new Vector3(Math.cos(a) * r, y, Math.sin(a) * r);
  });
}

function casters(items: Item[], material: Material, keep: (item: Item) => boolean) {
  const scene = new Scene();
  for (const item of items) {
    if (!keep(item)) continue;
    const copy = new Mesh(item.mesh.geometry, material);
    copy.matrixAutoUpdate = false;
    copy.matrix.copy(item.matrix);
    copy.frustumCulled = false;
    scene.add(copy);
  }
  return scene;
}

const breathe = () => new Promise((done) => setTimeout(done, 0));
const nextFrame = () => new Promise((done) => requestAnimationFrame(done));

/** Reorders so that any first part of the list is spread as evenly as all of it. */
const mixed = <T>(list: T[]) =>
  list.map((item, i) => ({ item, at: (i * 0.754877666) % 1 })).sort((a, b) => a.at - b.at).map(({ item }) => item);

export interface BakeOptions {
  /** Called once, as soon as the car is fit to be seen. */
  show?: () => void;
  /** False once the car has been thrown away. */
  live?: () => boolean;
}

/** Resolves when the bake is complete. */
export async function bakeOcclusion(gl: WebGLRenderer, root: Object3D, skip: Object3D, { show, live = () => true }: BakeOptions = {}) {
  const items = collect(root, skip);
  const total = items.reduce((a, i) => a + i.count, 0);
  const height = Math.ceil(total / WIDTH);

  // every vertex, as a texel: where it is and which way it faces
  const positions = new Float32Array(WIDTH * height * 4);
  const normals = new Float32Array(WIDTH * height * 4);
  const p = new Vector3();
  const n = new Vector3();
  for (const item of items) {
    const position = item.mesh.geometry.getAttribute('position');
    const normal = item.mesh.geometry.getAttribute('normal');
    const turn = new Matrix3().getNormalMatrix(item.matrix);
    for (let i = 0; i < item.count; i++) {
      const at = (item.start + i) * 4;
      p.fromBufferAttribute(position, i).applyMatrix4(item.matrix);
      n.fromBufferAttribute(normal, i).applyMatrix3(turn).normalize();
      positions[at] = p.x;
      positions[at + 1] = p.y;
      positions[at + 2] = p.z;
      positions[at + 3] = 1;
      normals[at] = n.x;
      normals[at + 1] = n.y;
      normals[at + 2] = n.z;
    }
  }
  const table = (data: Float32Array) => {
    const t = new DataTexture(data, WIDTH, height, RGBAFormat, FloatType);
    t.needsUpdate = true;
    return t;
  };
  const uPos = table(positions);
  const uNrm = table(normals);

  const depth = new WebGLRenderTarget(DEPTH, DEPTH, { depthTexture: new DepthTexture(DEPTH, DEPTH, UnsignedIntType) });
  const sum = new WebGLRenderTarget(WIDTH, height, {
    type: HalfFloatType, minFilter: NearestFilter, magFilter: NearestFilter, depthBuffer: false,
  });
  const gather = new ShaderMaterial({
    uniforms: {
      uPos: { value: uPos },
      uNrm: { value: uNrm },
      uDepth: { value: depth.depthTexture },
      uMatrix: { value: new Matrix4() },
      uDir: { value: new Vector3() },
      uOwn: { value: 0 },
      uWeight: { value: 1 },
    },
    vertexShader: 'void main() { gl_Position = vec4(position.xy, 0.0, 1.0); }',
    fragmentShader: /* glsl */ `
      uniform sampler2D uPos;
      uniform sampler2D uNrm;
      uniform sampler2D uDepth;
      uniform mat4 uMatrix;
      uniform vec3 uDir;
      uniform float uOwn;
      uniform float uWeight;
      void main() {
        ivec2 at = ivec2(gl_FragCoord.xy);
        vec4 point = texelFetch(uPos, at, 0);
        if (point.w == 0.0) discard;
        vec3 n = texelFetch(uNrm, at, 0).xyz;
        float c = dot(n, uDir);
        if (c <= 0.0) discard;
        vec4 clip = uMatrix * vec4(point.xyz + n * 0.075 + uDir * 0.05, 1.0);
        vec3 s = clip.xyz * 0.5 + 0.5;
        float seen = step(s.z, texture2D(uDepth, s.xy).r + 0.0006);
        // light from below is only what the floor sends back
        float from = (uOwn < 0.5 && uDir.y < 0.0) ? 0.5 : 1.0;
        vec2 v = vec2(c * seen * from, c) * uWeight;
        gl_FragColor = uOwn < 0.5 ? vec4(v, 0.0, 0.0) : vec4(0.0, 0.0, v);
      }
    `,
    blending: CustomBlending,
    blendEquation: AddEquation,
    blendSrc: OneFactor,
    blendDst: OneFactor,
    blendSrcAlpha: OneFactor,
    blendDstAlpha: OneFactor,
    depthTest: false,
    depthWrite: false,
    transparent: true,
  });
  const quad = new Mesh(new PlaneGeometry(2, 2), gather);
  quad.frustumCulled = false;
  const flat = new Scene().add(quad);
  const ink = new MeshBasicMaterial({ colorWrite: false, side: DoubleSide });
  const camera = new OrthographicCamera(-RADIUS, RADIUS, RADIUS, -RADIUS, 1, RADIUS * 4);

  const previous = gl.getRenderTarget();
  const colour = gl.getClearColor(new Color());
  const alpha = gl.getClearAlpha();
  const auto = gl.autoClear;
  const restore = () => {
    gl.setRenderTarget(previous);
    gl.setClearColor(colour, alpha);
    gl.autoClear = auto;
  };
  const clearSum = () => {
    gl.setClearColor('#000000', 0);
    gl.setRenderTarget(sum);
    gl.clear();
  };
  clearSum();
  restore();

  const passes = [
    // the car as it stands
    { scene: casters(items, ink, (i) => !i.clear), rays: directions(180), own: 0 },
    // what is under the shell, with the shell taken away
    { scene: casters(items, ink, (i) => !i.clear && !i.pan && (i.klass === MECHANICAL || i.klass === WHEEL)), rays: directions(110), own: 1 },
  ];
  // both kinds of light together, so that stopping early leaves neither out
  const jobs = mixed(passes.flatMap(({ scene, rays, own }) => rays.map((ray) => ({ scene, own, ray, weight: 16 / rays.length }))));
  const draw = ({ scene, own, ray, weight }: (typeof jobs)[number]) => {
    gather.uniforms.uOwn.value = own;
    // keeps the running sums small enough for half floats
    gather.uniforms.uWeight.value = weight;
    camera.position.copy(CENTRE).addScaledVector(ray, RADIUS * 2);
    camera.up.set(0, 1, 0);
    if (Math.abs(ray.y) > 0.99) camera.up.set(1, 0, 0);
    camera.lookAt(CENTRE);
    camera.updateMatrixWorld();
    gather.uniforms.uMatrix.value.multiplyMatrices(camera.projectionMatrix, camera.matrixWorldInverse);
    gather.uniforms.uDir.value.copy(ray);
    gl.autoClear = false;
    gl.setRenderTarget(depth);
    gl.clear();
    gl.render(scene, camera);
    gl.setRenderTarget(sum);
    gl.render(flat, camera);
    restore();
  };

  const half = new Uint16Array(WIDTH * height * 4);
  const read = (at: number) => DataUtils.fromHalfFloat(half[at]);
  const baked = new Map<Item, BufferGeometry>();
  /** What has been gathered so far, onto the vertices. */
  const apply = () => {
    gl.readRenderTargetPixels(sum, 0, 0, WIDTH, height, half);
    gl.setRenderTarget(previous);
    for (const item of items) {
      let geometry = baked.get(item);
      if (!geometry) {
        const car = new Float32Array(item.count * 3);
        const kind = (item.mesh.material as Material).userData.finish as Finish | undefined;
        // round patterns only make sense on something that sits on a hub
        const round = kind?.kind === 'tyre' || kind?.kind === 'turned';
        if (!round || item.hub) {
          for (let i = 0; i < item.count; i++) {
            const t = (item.start + i) * 4;
            car[i * 3] = positions[t] - (item.hub?.x ?? 0);
            car[i * 3 + 1] = positions[t + 1] - (item.hub?.y ?? 0);
            car[i * 3 + 2] = positions[t + 2] - (item.hub?.z ?? 0);
          }
        }
        const source = item.mesh.geometry;
        geometry = new BufferGeometry();
        geometry.setIndex(source.getIndex());
        for (const [name, attribute] of Object.entries(source.attributes)) geometry.setAttribute(name, attribute);
        geometry.setAttribute('aCar', new BufferAttribute(car, 3));
        geometry.setAttribute('aOcc', new BufferAttribute(new Float32Array(item.count * 3), 3));
        geometry.boundingBox = source.boundingBox;
        geometry.boundingSphere = source.boundingSphere;
        item.mesh.geometry = geometry;
        baked.set(item, geometry);
      }
      const attribute = geometry.getAttribute('aOcc') as BufferAttribute;
      const occ = attribute.array;
      const panel = item.klass === PANEL || item.klass === LID;
      for (let i = 0; i < item.count; i++) {
        const t = (item.start + i) * 4;
        const whole = read(t + 1) > 0 ? 1 - read(t) / read(t + 1) : 0;
        const own = read(t + 3) > 0 ? 1 - read(t + 2) / read(t + 3) : 0;
        occ[i * 3] = Math.min(0.9, Math.max(0, item.klass === WHEEL ? own : whole));
        occ[i * 3 + 1] = panel ? 0 : Math.min(0.9, Math.max(0, own));
        occ[i * 3 + 2] = item.klass;
      }
      attribute.needsUpdate = true;
    }
    redraw.mark();
  };

  let done = 0;
  const upTo = (n: number) => {
    while (done < Math.min(n, jobs.length)) draw(jobs[done++]);
  };
  const pixel = new Uint16Array(4);
  /** Waits for the GPU to have drawn what it was given, so it can be timed. */
  const settle = () => {
    gl.readRenderTargetPixels(sum, 0, 0, 1, 1, pixel);
    gl.setRenderTarget(previous);
  };
  upTo(4);
  settle(); // the first draws also build the shaders
  const from = performance.now();
  upTo(16);
  settle();
  const quick = ((performance.now() - from) / 12) * jobs.length < 1500;
  let shown = false;
  if (quick) {
    while (done < jobs.length) {
      upTo(done + 24);
      await breathe();
    }
  } else {
    if (show) {
      while (live() && done < 96 && (done < 32 || performance.now() - from < 1200)) {
        upTo(done + 4);
        settle();
        await breathe();
      }
      if (live()) {
        apply();
        show();
        shown = true;
      }
    }
    while (live() && done < jobs.length) {
      upTo(done + 6);
      settle();
      await nextFrame();
    }
  }
  if (live()) {
    apply();
    if (!shown) show?.();
  }

  uPos.dispose();
  uNrm.dispose();
  depth.depthTexture?.dispose();
  depth.dispose();
  sum.dispose();
  gather.dispose();
  ink.dispose();
  quad.geometry.dispose();
}
