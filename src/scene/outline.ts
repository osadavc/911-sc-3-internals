// Silhouette lines around the selected and hovered parts.
// Only those parts are re-drawn into a mask, so it is cheap at any model size,
// and the line stays faintly visible where something hides the part.
import { BlendFunction, Effect, EffectAttribute } from 'postprocessing';
import {
  Color, DepthTexture, LinearFilter, Mesh, Uniform, UnsignedIntType, Vector2, Vector4, WebGLRenderTarget,
  type Camera, type Matrix4, type Scene, type ShaderMaterial, type WebGLRenderer,
} from 'three';
import { createMaskMaterial } from './materials';
import { HOVER, LAYER_OUTLINE, SELECT } from './theme';

const fragment = /* glsl */ `
uniform sampler2D tMask;
uniform sampler2D tMaskDepth;
uniform vec2 uTexel;
uniform float uRadius;
uniform float uActive;
uniform vec3 uSelect;
uniform vec3 uHover;

void mainImage(const in vec4 inputColor, const in vec2 uv, const in float depth, out vec4 outputColor) {
  outputColor = inputColor;
  if (uActive < 0.5) return;
  vec4 here = texture2D(tMask, uv);
  vec4 around = vec4(0.0);
  float nearest = 1.0;
  for (int i = 0; i < 12; i++) {
    float a = float(i) * 0.5235988;
    vec2 p = uv + vec2(cos(a), sin(a)) * uTexel * uRadius;
    vec4 s = texture2D(tMask, p);
    around = max(around, s);
    if (dot(s, vec4(1.0)) > 0.02) nearest = min(nearest, texture2D(tMaskDepth, p).r);
  }
  float covered = dot(here, vec4(1.0));
  if (covered > 0.02) nearest = min(nearest, texture2D(tMaskDepth, uv).r);
  vec4 edge = clamp(around - here, 0.0, 1.0);
  // Distances from the camera, to see whether something stands in front.
  float sceneAt = -getViewZ(depth);
  float partAt = -getViewZ(nearest);
  float hidden = nearest < 1.0 ? smoothstep(0.04, 0.1, partAt - sceneAt) : 0.0;
  float show = mix(1.0, 0.3, hidden);

  vec3 colour = inputColor.rgb;
  // Parts hidden behind others get a faint wash, so you can see where they are.
  float inside = hidden * step(0.02, covered);
  colour = mix(colour, uSelect, inside * here.x * 0.09);
  colour = mix(colour, uHover, min(edge.y, 1.0) * 0.66 * (1.0 - hidden));
  // What is pointed at by name shows as a tint, through whatever is in front.
  colour = mix(colour, uSelect, step(0.02, here.z) * mix(0.16, 0.3, hidden));
  colour = mix(colour, uSelect, min(edge.z, 1.0) * mix(0.75, 0.5, hidden));
  colour = mix(colour, uSelect, min(edge.x * 1.2, 1.0) * show);
  outputColor = vec4(colour, inputColor.a);
}
`;

export class OutlineEffect extends Effect {
  /** Set by the scene when any part is in the outline layer. */
  enabledParts = false;
  private readonly target: WebGLRenderTarget;
  readonly mask: ShaderMaterial = createMaskMaterial();
  private readonly previousClear = new Color();

  constructor(private readonly scene: Scene, private readonly camera: Camera) {
    const target = new WebGLRenderTarget(1, 1, { minFilter: LinearFilter, magFilter: LinearFilter, stencilBuffer: false });
    target.depthTexture = new DepthTexture(1, 1, UnsignedIntType);
    super('PartOutline', fragment, {
      blendFunction: BlendFunction.SRC,
      attributes: EffectAttribute.DEPTH,
      uniforms: new Map<string, Uniform>([
        ['tMask', new Uniform(target.texture)],
        ['tMaskDepth', new Uniform(target.depthTexture)],
        ['uTexel', new Uniform(new Vector2())],
        ['uRadius', new Uniform(2)],
        ['uActive', new Uniform(0)],
        ['uSelect', new Uniform(new Color(SELECT))],
        ['uHover', new Uniform(new Color(HOVER))],
      ]),
    });
    this.target = target;
  }

  /** Lets a mesh tell the mask which highlight it belongs to. */
  register(mesh: Mesh) {
    mesh.onBeforeRender = (_r, _s, _c, _g, material) => {
      if (material !== this.mask) return;
      const u = this.mask.uniforms;
      (u.uChannel.value as Vector4).copy(mesh.userData.channel as Vector4);
      (u.uCut.value as Vector2).copy(mesh.userData.cut as Vector2);
      u.uRest.value = mesh.userData.rest as Matrix4;
      this.mask.uniformsNeedUpdate = true;
    };
  }

  override update(renderer: WebGLRenderer) {
    this.uniforms.get('uActive')!.value = this.enabledParts ? 1 : 0;
    if (!this.enabledParts) return;
    const { scene, camera } = this;
    const layers = camera.layers.mask;
    const override = scene.overrideMaterial;
    const alpha = renderer.getClearAlpha();
    const autoClear = renderer.autoClear;
    renderer.getClearColor(this.previousClear);

    camera.layers.set(LAYER_OUTLINE);
    scene.overrideMaterial = this.mask;
    renderer.setRenderTarget(this.target);
    renderer.setClearColor(0x000000, 0);
    renderer.autoClear = true;
    renderer.render(scene, camera);

    camera.layers.mask = layers;
    scene.overrideMaterial = override;
    renderer.setClearColor(this.previousClear, alpha);
    renderer.autoClear = autoClear;
    renderer.setRenderTarget(null);
  }

  override setSize(width: number, height: number) {
    this.target.setSize(width, height);
    (this.uniforms.get('uTexel')!.value as Vector2).set(1 / width, 1 / height);
    this.uniforms.get('uRadius')!.value = Math.max(1.4, Math.min(2.8, height / 640));
  }
}
