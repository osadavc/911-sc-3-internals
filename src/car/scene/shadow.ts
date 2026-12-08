// Soft floor shadows, baked once: the shadows cast by a wide overhead source,
// one direction at a time, added up. What touches the floor stays crisp and
// dark, what is higher spreads out.
import {
  AddEquation, Color, CustomBlending, DoubleSide, HalfFloatType, LinearFilter, Mesh, MeshBasicMaterial, OneFactor,
  OrthographicCamera, PlaneGeometry, Scene, ShaderMaterial, Vector2, WebGLRenderTarget, type Object3D, type WebGLRenderer,
} from 'three';

const QUAD = 'varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }';

/** Everything pressed onto the floor along one direction of the light. */
const cast = new ShaderMaterial({
  uniforms: { uLean: { value: new Vector2() }, uCeiling: { value: 199 } },
  vertexShader: /* glsl */ `
    uniform vec2 uLean;
    varying float vHeight;
    void main() {
      vec4 w = modelMatrix * vec4(position, 1.0);
      vHeight = w.y;
      w.xz += uLean * max(w.y, 0.0);
      gl_Position = projectionMatrix * viewMatrix * w;
    }
  `,
  fragmentShader: /* glsl */ `
    uniform float uCeiling;
    varying float vHeight;
    void main() {
      if (vHeight > uCeiling) discard;
      gl_FragColor = vec4(1.0);
    }
  `,
  side: DoubleSide,
  depthTest: false,
  depthWrite: false,
});

const add = new ShaderMaterial({
  uniforms: { uMap: { value: null }, uWeight: { value: 1 } },
  vertexShader: QUAD,
  fragmentShader: /* glsl */ `
    uniform sampler2D uMap;
    uniform float uWeight;
    varying vec2 vUv;
    void main() { gl_FragColor = vec4(0.0, 0.0, 0.0, texture2D(uMap, vUv).r * uWeight); }
  `,
  blending: CustomBlending,
  blendEquation: AddEquation,
  blendSrc: OneFactor,
  blendDst: OneFactor,
  blendSrcAlpha: OneFactor,
  blendDstAlpha: OneFactor,
  transparent: true,
  depthTest: false,
  depthWrite: false,
});

/** Takes the steps between directions out. */
const soften = new ShaderMaterial({
  uniforms: { uMap: { value: null }, uStep: { value: new Vector2() } },
  vertexShader: QUAD,
  fragmentShader: /* glsl */ `
    uniform sampler2D uMap;
    uniform vec2 uStep;
    varying vec2 vUv;
    void main() {
      float a = 0.0;
      float total = 0.0;
      for (int i = -6; i <= 6; i++) {
        float w = exp(-float(i * i) / 16.0);
        a += texture2D(uMap, vUv + uStep * float(i)).a * w;
        total += w;
      }
      gl_FragColor = vec4(0.0, 0.0, 0.0, a / total);
    }
  `,
  depthTest: false,
  depthWrite: false,
});

/** Whether this renderer takes long over one view of the car; found out once. */
let slow: boolean | undefined;

function timeOne(gl: WebGLRenderer, scene: Scene, camera: OrthographicCamera, into: WebGLRenderTarget) {
  const pixel = new Uint16Array(4);
  const draw = () => {
    gl.setRenderTarget(into);
    gl.render(scene, camera);
    gl.readRenderTargetPixels(into, 0, 0, 1, 1, pixel);
  };
  draw(); // the first also builds the shader
  const from = performance.now();
  draw();
  return performance.now() - from;
}

/** 0 with the car on its wheels, 1 up on the lift: its shadow thins out. */
export const airborne = { value: 0 };

export interface Bounds {
  x: number;
  z: number;
  width: number;
  depth: number;
}

export class Shadow {
  readonly mesh: Mesh<PlaneGeometry, MeshBasicMaterial>;
  private target: WebGLRenderTarget;
  private swap: WebGLRenderTarget;
  private gain = { value: 1 };
  private lifts = { value: 0 };

  constructor(readonly bounds: Bounds, resolution = 512) {
    const size = Math.min(resolution, 1536);
    const w = bounds.width >= bounds.depth ? size : Math.round((size * bounds.width) / bounds.depth);
    const h = bounds.depth > bounds.width ? size : Math.round((size * bounds.depth) / bounds.width);
    const options = { type: HalfFloatType, minFilter: LinearFilter, magFilter: LinearFilter, depthBuffer: false };
    this.target = new WebGLRenderTarget(w, h, options);
    this.swap = new WebGLRenderTarget(w, h, options);
    const material = new MeshBasicMaterial({
      map: this.target.texture, transparent: true, opacity: 0.3, depthWrite: false, color: new Color('#252128'),
      toneMapped: false,
    });
    material.onBeforeCompile = (shader) => {
      shader.uniforms.uGain = this.gain;
      shader.uniforms.uLifts = this.lifts;
      shader.uniforms.uAirborne = airborne;
      shader.fragmentShader = shader.fragmentShader
        .replace('#include <common>', '#include <common>\nuniform float uGain; uniform float uLifts; uniform float uAirborne;')
        .replace(
          '#include <map_fragment>',
          /* glsl */ `
          float occ = texture2D(map, vMapUv).a;
          vec2 edge = smoothstep(0.0, 0.14, min(vMapUv, 1.0 - vMapUv));
          float grain = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453) - 0.5;
          float cover = uGain * (1.0 - 0.4 * uLifts * uAirborne) * pow(occ, 1.2) * edge.x * edge.y;
          diffuseColor.a = clamp(diffuseColor.a * cover + grain / 255.0 * step(0.003, occ), 0.0, 0.93);
          `,
        );
    };
    material.customProgramCacheKey = () => 'shadow';
    this.mesh = new Mesh(new PlaneGeometry(bounds.width, bounds.depth), material);
    this.mesh.rotation.x = -Math.PI / 2;
    this.mesh.position.set(bounds.x, 0.01, bounds.z);
    this.mesh.renderOrder = -1;
    this.mesh.raycast = () => {};
  }

  /** The shadow itself, for what reflects the floor. */
  get texture() {
    return this.target.texture;
  }

  /**
   * Cast `meshes` (with their current world transforms) onto the floor. `blur`
   * is how soft, in scene units; only what is below `ceiling` casts.
   */
  bake(gl: WebGLRenderer, meshes: Object3D[], blur: number, ceiling = 199) {
    const { x, z, width, depth } = this.bounds;
    const camera = new OrthographicCamera(-width / 2, width / 2, depth / 2, -depth / 2, 1, 202);
    camera.position.set(x, 200, z);
    camera.up.set(0, 0, -1);
    camera.lookAt(x, 0, z);
    const scene = new Scene();
    for (const source of meshes) {
      source.updateWorldMatrix(true, false);
      const copy = new Mesh((source as Mesh).geometry, cast);
      copy.matrixAutoUpdate = false;
      copy.matrix.copy(source.matrixWorld);
      copy.frustumCulled = false;
      scene.add(copy);
    }

    const { width: w, height: h } = this.target;
    const one = new WebGLRenderTarget(w, h, { type: HalfFloatType, depthBuffer: false });
    const quad = new Mesh(new PlaneGeometry(2, 2), add);
    quad.frustumCulled = false;
    const flat = new Scene().add(quad);

    const previous = gl.getRenderTarget();
    const clear = gl.getClearColor(new Color());
    const alpha = gl.getClearAlpha();
    const auto = gl.autoClear;
    gl.setClearColor('#000000', 0);
    gl.autoClear = false;
    gl.setRenderTarget(this.swap);
    gl.clear();

    // the flat lay is many small things: a narrower source and more softening
    const big = Math.max(w, h) > 1024;
    slow ??= timeOne(gl, scene, camera, one) > 12;
    // on a slow renderer fewer directions, softened the same, so the car is not held up
    const samples = Math.ceil((big ? 36 : 80) / (slow ? 3 : 1));
    // how wide the source is, as seen from the floor
    const spread = big ? 0.26 : Math.min(1.35, 0.24 + blur * 0.34);
    const rays = Array.from({ length: samples }, (_, i) => {
      const r = Math.sqrt((i + 0.5) / samples) * spread;
      const a = i * Math.PI * (3 - Math.sqrt(5));
      return { x: Math.cos(a) * r, z: Math.sin(a) * r, weight: 1 / (1 + r * r * 0.7) };
    });
    const total = rays.reduce((a, r) => a + r.weight, 0);
    cast.uniforms.uCeiling.value = ceiling;
    add.uniforms.uMap.value = one.texture;
    for (const ray of rays) {
      cast.uniforms.uLean.value.set(ray.x, ray.z);
      gl.setRenderTarget(one);
      gl.clear();
      gl.render(scene, camera);
      add.uniforms.uWeight.value = ray.weight / total;
      gl.setRenderTarget(this.swap);
      gl.render(flat, camera);
    }

    quad.material = soften;
    const reach = blur * (big ? 0.55 : 0.2);
    soften.uniforms.uMap.value = this.swap.texture;
    soften.uniforms.uStep.value.set(reach / width / 6, 0);
    gl.setRenderTarget(one);
    gl.clear();
    gl.render(flat, camera);
    soften.uniforms.uMap.value = one.texture;
    soften.uniforms.uStep.value.set(0, reach / depth / 6);
    gl.setRenderTarget(this.target);
    gl.clear();
    gl.render(flat, camera);

    gl.setRenderTarget(previous);
    gl.setClearColor(clear, alpha);
    gl.autoClear = auto;
    one.dispose();
    quad.geometry.dispose();

    this.gain.value = blur > 2.5 ? 2.7 : ceiling < 10 ? 1.45 : 1.7;
    // the widest one is the body's, which leaves the floor with the car
    this.lifts.value = blur > 2.5 ? 1 : 0;
    this.mesh.userData.blur = blur;
  }

  dispose() {
    this.mesh.removeFromParent();
    this.target.dispose();
    this.swap.dispose();
    this.mesh.geometry.dispose();
    this.mesh.material.dispose();
  }
}
