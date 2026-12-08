// One soft shadow on the floor, cast along the key light. The parts are
// flattened onto the floor in a single pass and blurred, so it stays smooth at
// any softness. Rendered only when something moved.
import {
  Box3, Color, CustomBlending, DoubleSide, HalfFloatType, MaxEquation, Mesh, OneFactor, OrthographicCamera,
  PlaneGeometry, Scene, ShaderMaterial, Vector2, Vector3, WebGLRenderTarget, type WebGLRenderer,
} from 'three';
import { LAYER_PART, SHADOW } from './theme';

const SIZE = 512;
/** World units (100 mm) of blur: a crisp-ish core and a wide falloff. */
const TIGHT = 0.022;
const WIDE = 0.085;

const quadVertex = /* glsl */ `
  varying vec2 vUv;
  void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }
`;

const target = (size: number) => new WebGLRenderTarget(size, size, { type: HalfFloatType, depthBuffer: false, stencilBuffer: false });

export class CastShadow {
  readonly mesh: Mesh<PlaneGeometry, ShaderMaterial>;
  private readonly camera = new OrthographicCamera(-1, 1, 1, -1, 0, 100);
  private readonly sharp = target(SIZE);
  private readonly tight = target(SIZE / 2);
  private readonly wide = target(SIZE / 4);
  private readonly pingTight = target(SIZE / 2);
  private readonly pingWide = target(SIZE / 4);
  private readonly flatten = new ShaderMaterial({
    uniforms: { uFloor: { value: 0 }, uSlope: { value: new Vector2() } },
    vertexShader: /* glsl */ `
      #include <common>
      #include <batching_pars_vertex>
      #include <morphtarget_pars_vertex>
      uniform float uFloor;
      uniform vec2 uSlope;
      varying float vHeight;
      void main() {
        #include <batching_vertex>
        #include <begin_vertex>
        #include <morphtarget_vertex>
        vec4 world = vec4(transformed, 1.0);
        #ifdef USE_BATCHING
        world = batchingMatrix * world;
        #endif
        #ifdef USE_INSTANCING
        world = instanceMatrix * world;
        #endif
        world = modelMatrix * world;
        vHeight = max(world.y - uFloor, 0.0);
        world.xz -= uSlope * vHeight;
        world.y = uFloor;
        gl_Position = projectionMatrix * viewMatrix * world;
      }
    `,
    fragmentShader: /* glsl */ `
      varying float vHeight;
      void main() {
        // Higher parts cast a paler shadow.
        gl_FragColor = vec4(1.0 - 0.55 * clamp(vHeight / 3.5, 0.0, 1.0));
      }
    `,
    side: DoubleSide,
    depthTest: false,
    depthWrite: false,
    transparent: true,
    blending: CustomBlending,
    blendEquation: MaxEquation,
    blendSrc: OneFactor,
    blendDst: OneFactor,
  });
  private readonly blur = new ShaderMaterial({
    uniforms: { tMap: { value: null }, uStep: { value: new Vector2() } },
    vertexShader: quadVertex,
    fragmentShader: /* glsl */ `
      uniform sampler2D tMap;
      uniform vec2 uStep;
      varying vec2 vUv;
      void main() {
        float sum = 0.0;
        float total = 0.0;
        for (int i = -8; i <= 8; i++) {
          float w = exp(-float(i * i) / 24.0);
          sum += texture2D(tMap, vUv + uStep * float(i)).r * w;
          total += w;
        }
        gl_FragColor = vec4(sum / total);
      }
    `,
    depthTest: false,
    depthWrite: false,
  });
  private readonly quad = new Mesh(new PlaneGeometry(2, 2), this.blur);
  private readonly quadScene = new Scene().add(this.quad);
  private readonly quadCamera = new OrthographicCamera();
  private readonly clear = new Color();
  private readonly area = new Box3();
  private readonly corner = new Vector3();

  constructor() {
    const geometry = new PlaneGeometry(1, 1);
    geometry.rotateX(-Math.PI / 2);
    const uv = geometry.getAttribute('uv');
    // The camera looks down with +z at the top of its picture.
    for (let i = 0; i < uv.count; i++) uv.setXY(i, 1 - uv.getX(i), 1 - uv.getY(i));
    const material = new ShaderMaterial({
      uniforms: {
        tTight: { value: this.tight.texture },
        tWide: { value: this.wide.texture },
        uColor: { value: new Color(SHADOW) },
        uOpacity: { value: 0.42 },
      },
      vertexShader: /* glsl */ `
        varying vec2 vUv;
        void main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }
      `,
      fragmentShader: /* glsl */ `
        uniform sampler2D tTight;
        uniform sampler2D tWide;
        uniform vec3 uColor;
        uniform float uOpacity;
        varying vec2 vUv;
        void main() {
          float a = texture2D(tTight, vUv).r * 0.6 + texture2D(tWide, vUv).r * 0.4;
          vec2 edge = smoothstep(vec2(0.0), vec2(0.04), vUv) * smoothstep(vec2(0.0), vec2(0.04), 1.0 - vUv);
          gl_FragColor = vec4(uColor, a * uOpacity * edge.x * edge.y);
        }
      `,
      transparent: true,
      depthWrite: false,
    });
    this.mesh = new Mesh(geometry, material);
    this.mesh.renderOrder = -5;
    this.mesh.raycast = () => {};
    this.mesh.frustumCulled = false;
    this.camera.layers.set(LAYER_PART);
    this.camera.up.set(0, 0, 1);
  }

  private pass(renderer: WebGLRenderer, from: WebGLRenderTarget, to: WebGLRenderTarget, x: number, y: number) {
    this.blur.uniforms.tMap.value = from.texture;
    (this.blur.uniforms.uStep.value as Vector2).set(x, y);
    renderer.setRenderTarget(to);
    renderer.render(this.quadScene, this.quadCamera);
  }

  /** `light` points from the parts towards the key light. */
  render(renderer: WebGLRenderer, scene: Scene, bounds: Box3, floor: number, light: Vector3) {
    const slope = this.flatten.uniforms.uSlope.value as Vector2;
    slope.set(light.x / light.y, light.z / light.y);
    // Where the shadow of everything can reach.
    this.area.makeEmpty();
    for (let i = 0; i < 8; i++) {
      const height = Math.max((i & 2 ? bounds.max.y : bounds.min.y) - floor, 0);
      this.corner.set(
        (i & 1 ? bounds.max.x : bounds.min.x) - slope.x * height,
        floor,
        (i & 4 ? bounds.max.z : bounds.min.z) - slope.y * height,
      );
      this.area.expandByPoint(this.corner);
    }
    const x = (this.area.min.x + this.area.max.x) / 2;
    const z = (this.area.min.z + this.area.max.z) / 2;
    const size = Math.max(this.area.max.x - this.area.min.x, this.area.max.z - this.area.min.z) + 1.2;

    const camera = this.camera;
    camera.left = camera.bottom = -size / 2;
    camera.right = camera.top = size / 2;
    camera.position.set(x, floor + 20, z);
    camera.lookAt(x, floor, z);
    camera.updateProjectionMatrix();
    this.mesh.position.set(x, floor, z);
    this.mesh.scale.set(size, 1, size);
    this.flatten.uniforms.uFloor.value = floor;

    const override = scene.overrideMaterial;
    const alpha = renderer.getClearAlpha();
    const autoClear = renderer.autoClear;
    const shadows = renderer.shadowMap.needsUpdate;
    renderer.getClearColor(this.clear);
    renderer.shadowMap.needsUpdate = false;
    renderer.autoClear = true;
    renderer.setClearColor(0x000000, 0);
    scene.overrideMaterial = this.flatten;
    renderer.setRenderTarget(this.sharp);
    renderer.render(scene, camera);
    scene.overrideMaterial = override;

    const tight = TIGHT / size / 4;
    const wide = WIDE / size / 4;
    this.pass(renderer, this.sharp, this.pingTight, tight, 0);
    this.pass(renderer, this.pingTight, this.tight, 0, tight);
    this.pass(renderer, this.tight, this.pingWide, wide, 0);
    this.pass(renderer, this.pingWide, this.wide, 0, wide);

    renderer.setRenderTarget(null);
    renderer.setClearColor(this.clear, alpha);
    renderer.autoClear = autoClear;
    renderer.shadowMap.needsUpdate = shadows;
  }

  dispose() {
    for (const t of [this.sharp, this.tight, this.wide, this.pingTight, this.pingWide]) t.dispose();
  }
}
