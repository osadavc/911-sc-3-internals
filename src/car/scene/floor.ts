// A faint, soft reflection in the studio floor: the car drawn again from under
// it, then laid on the floor, blurred and faded with the height of what is
// being reflected, so only what is close to the ground stays sharp.
import {
  Color, DepthTexture, HalfFloatType, LinearFilter, LinearMipmapLinearFilter, Matrix4, Mesh, PerspectiveCamera,
  PlaneGeometry, ShaderMaterial, UnsignedIntType, Vector2, Vector3, WebGLRenderTarget, type Object3D, type Scene,
  type WebGLRenderer,
} from 'three';

export class FloorReflection {
  readonly mesh: Mesh<PlaneGeometry, ShaderMaterial>;
  /** How much shows, 0 to skip the second drawing altogether. */
  strength = 0;
  private target: WebGLRenderTarget;
  private view = new PerspectiveCamera();
  private size = new Vector2();

  constructor() {
    this.target = new WebGLRenderTarget(4, 4, {
      type: HalfFloatType,
      minFilter: LinearMipmapLinearFilter,
      magFilter: LinearFilter,
      generateMipmaps: true,
      depthTexture: new DepthTexture(4, 4, UnsignedIntType),
    });
    const material = new ShaderMaterial({
      uniforms: {
        uColor: { value: this.target.texture },
        uDepth: { value: this.target.depthTexture },
        uProject: { value: new Matrix4() },
        uUnproject: { value: new Matrix4() },
        uTexel: { value: new Vector2() },
        uStrength: { value: 0 },
      },
      vertexShader: /* glsl */ `
        uniform mat4 uProject;
        varying vec4 vAt;
        void main() {
          vec4 w = modelMatrix * vec4(position, 1.0);
          vAt = uProject * w;
          gl_Position = projectionMatrix * viewMatrix * w;
        }
      `,
      fragmentShader: /* glsl */ `
        uniform sampler2D uColor;
        uniform sampler2D uDepth;
        uniform mat4 uUnproject;
        uniform vec2 uTexel;
        uniform float uStrength;
        varying vec4 vAt;

        float heightAt(vec2 uv) {
          float d = textureLod(uDepth, uv, 0.0).r;
          if (d >= 1.0) return -1.0;
          vec4 w = uUnproject * vec4(vec3(uv, d) * 2.0 - 1.0, 1.0);
          return max(w.y / w.w, 0.0);
        }

        void main() {
          vec2 uv = vAt.xy / vAt.w;
          if (any(lessThan(uv, vec2(0.0))) || any(greaterThan(uv, vec2(1.0)))) discard;
          float turn = fract(sin(dot(gl_FragCoord.xy, vec2(12.9898, 78.233))) * 43758.5453) * 6.2831853;
          // how high is what is reflected here (look round, for soft edges)
          float h = heightAt(uv);
          for (int i = 0; i < 4; i++) {
            float a = turn + float(i) * 1.5707963;
            float near = heightAt(uv + vec2(cos(a), sin(a)) * uTexel * 9.0);
            if (near >= 0.0) h = h < 0.0 ? near : min(h, near);
          }
          if (h < 0.0) discard;
          float radius = 1.2 + h * 5.0;
          float lod = max(log2(radius * 0.55), 0.0);
          vec4 sum = textureLod(uColor, uv, lod);
          for (int i = 0; i < 8; i++) {
            float a = turn + float(i) * 2.3999632;
            float r = sqrt((float(i) + 0.5) / 8.0) * radius;
            sum += textureLod(uColor, uv + vec2(cos(a), sin(a)) * r * uTexel, lod);
          }
          sum /= 9.0;
          float cover = clamp(sum.a, 0.0, 1.0);
          if (cover < 0.002) discard;
          gl_FragColor = vec4(sum.rgb / cover, 1.0);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
          float grain = (fract(turn * 7.31) - 0.5) / 255.0;
          gl_FragColor.a = clamp(cover * uStrength * exp(-h * 0.42) + grain, 0.0, 1.0);
        }
      `,
      transparent: true,
      depthWrite: false,
    });
    this.mesh = new Mesh(new PlaneGeometry(90, 110), material);
    this.mesh.rotation.x = -Math.PI / 2;
    this.mesh.position.set(0, 0.004, 0.7);
    this.mesh.renderOrder = -3;
    this.mesh.raycast = () => {};
    this.mesh.visible = false;
  }

  /** Draw the scene from under the floor; call just before drawing it. */
  render(gl: WebGLRenderer, scene: Scene, camera: PerspectiveCamera, hide: Object3D[]) {
    const on = this.strength > 0.002;
    this.mesh.visible = false;
    if (!on) return;
    gl.getDrawingBufferSize(this.size);
    const w = Math.max(4, Math.round(this.size.x / 2));
    const h = Math.max(4, Math.round(this.size.y / 2));
    if (this.target.width !== w || this.target.height !== h) this.target.setSize(w, h);

    const at = new Vector3().setFromMatrixPosition(camera.matrixWorld);
    const turn = new Matrix4().extractRotation(camera.matrixWorld);
    const look = new Vector3(0, 0, -1).applyMatrix4(turn).add(at);
    const view = this.view;
    view.position.set(at.x, -at.y, at.z);
    view.up.set(0, 1, 0).applyMatrix4(turn);
    view.up.y *= -1;
    view.lookAt(look.x, -look.y, look.z);
    view.updateMatrixWorld();
    view.projectionMatrix.copy(camera.projectionMatrix);
    view.projectionMatrixInverse.copy(camera.projectionMatrix).invert();

    const { uniforms } = this.mesh.material;
    uniforms.uProject.value
      .set(0.5, 0, 0, 0.5, 0, 0.5, 0, 0.5, 0, 0, 0.5, 0.5, 0, 0, 0, 1)
      .multiply(view.projectionMatrix)
      .multiply(view.matrixWorldInverse);
    uniforms.uUnproject.value.multiplyMatrices(view.matrixWorld, view.projectionMatrixInverse);
    uniforms.uTexel.value.set(1 / w, 1 / h);
    uniforms.uStrength.value = this.strength;

    const shown = hide.map((o) => o.visible);
    for (const o of hide) o.visible = false;
    const background = scene.background;
    scene.background = null;
    const previous = gl.getRenderTarget();
    const clear = gl.getClearColor(new Color());
    const alpha = gl.getClearAlpha();
    gl.setClearColor('#000000', 0);
    gl.setRenderTarget(this.target);
    gl.clear();
    gl.render(scene, view);
    gl.setRenderTarget(previous);
    gl.setClearColor(clear, alpha);
    scene.background = background;
    hide.forEach((o, i) => (o.visible = shown[i]));
    this.mesh.visible = true;
  }

  dispose() {
    this.target.depthTexture?.dispose();
    this.target.dispose();
    this.mesh.geometry.dispose();
    this.mesh.material.dispose();
  }
}
