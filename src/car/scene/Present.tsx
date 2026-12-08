// Draws the frame. While anything moves it is drawn once, straight to the
// screen. Once everything rests, the same picture is drawn again a few times,
// each time nudged by part of a pixel, and the average replaces it: edges,
// highlights and flake settle without anything visibly switching on.
import { useFrame, useThree } from '@react-three/fiber';
import { useEffect, useMemo, useRef } from 'react';
import {
  FramebufferTexture, HalfFloatType, Mesh, OrthographicCamera, PlaneGeometry, Scene, ShaderMaterial, Vector2,
  WebGLRenderTarget, type PerspectiveCamera,
} from 'three';
import type { FloorReflection } from './floor';
import { redraw } from './redraw';
import type { CarRig } from './rig';

const SAMPLES = 24;

/** A well-spread sequence, for where inside the pixel each pass looks. */
function halton(i: number, base: number) {
  let f = 1;
  let r = 0;
  while (i > 0) {
    f /= base;
    r += f * (i % base);
    i = Math.floor(i / base);
  }
  return r;
}

class Refiner {
  private frame: FramebufferTexture | null = null;
  private sum = new WebGLRenderTarget(4, 4, { type: HalfFloatType, depthBuffer: false });
  private material = new ShaderMaterial({
    uniforms: { uMap: { value: null }, uShare: { value: 1 } },
    vertexShader: 'varying vec2 vUv; void main() { vUv = uv; gl_Position = vec4(position.xy, 0.0, 1.0); }',
    // colours pass through as they are: they were already finished for the screen
    fragmentShader: 'uniform sampler2D uMap; uniform float uShare; varying vec2 vUv; void main() { gl_FragColor = vec4(texture2D(uMap, vUv).rgb, uShare); }',
    transparent: true,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
  });
  private quad = new Mesh(new PlaneGeometry(2, 2), this.material);
  private scene = new Scene().add(this.quad);
  private camera = new OrthographicCamera();

  /** Take what is on the screen as pass number `n` and show the average. */
  add(gl: Parameters<FloorReflection['render']>[0], size: Vector2, n: number) {
    if (!this.frame || this.frame.image.width !== size.x || this.frame.image.height !== size.y) {
      this.frame?.dispose();
      this.frame = new FramebufferTexture(size.x, size.y);
      this.sum.setSize(size.x, size.y);
    }
    gl.copyFramebufferToTexture(this.frame);
    const auto = gl.autoClear;
    gl.autoClear = false;
    this.material.uniforms.uMap.value = this.frame;
    this.material.uniforms.uShare.value = 1 / n;
    gl.setRenderTarget(this.sum);
    gl.render(this.scene, this.camera);
    gl.setRenderTarget(null);
    if (n > 1) {
      this.material.uniforms.uMap.value = this.sum.texture;
      this.material.uniforms.uShare.value = 1;
      gl.render(this.scene, this.camera);
    }
    gl.autoClear = auto;
  }

  dispose() {
    this.frame?.dispose();
    this.sum.dispose();
    this.material.dispose();
    this.quad.geometry.dispose();
  }
}

export function Present({ rig, floor }: { rig: CarRig; floor: FloorReflection }) {
  const gl = useThree((s) => s.gl);
  const scene = useThree((s) => s.scene);
  const camera = useThree((s) => s.camera) as PerspectiveCamera;
  const invalidate = useThree((s) => s.invalidate);
  const refiner = useMemo(() => new Refiner(), []);
  const last = useRef({ stamp: -1, view: new Float64Array(32), width: 0, height: 0, pass: 0 });
  const size = useMemo(() => new Vector2(), []);

  useEffect(() => () => refiner.dispose(), [refiner]);

  // a positive priority takes drawing over from the canvas
  useFrame(() => {
    const was = last.current;
    gl.getDrawingBufferSize(size);
    camera.updateMatrixWorld();
    let moved = was.stamp !== redraw.stamp || was.width !== size.x || was.height !== size.y;
    for (let i = 0; i < 16; i++) {
      const v = camera.matrixWorld.elements[i];
      const p = camera.projectionMatrix.elements[i];
      if (Math.abs(was.view[i] - v) > 1e-5 || Math.abs(was.view[i + 16] - p) > 1e-6) moved = true;
      was.view[i] = v;
      was.view[i + 16] = p;
    }
    was.stamp = redraw.stamp;
    was.width = size.x;
    was.height = size.y;
    was.pass = moved ? 0 : was.pass + 1;
    if (was.pass > SAMPLES) return;

    // pass 1 repeats the picture on screen; the nudging starts after it
    const nudge = was.pass > 1;
    const { elements } = camera.projectionMatrix;
    const x = elements[8];
    const y = elements[9];
    if (nudge) {
      elements[8] += ((halton(was.pass, 2) - 0.5) * 2) / size.x;
      elements[9] += ((halton(was.pass, 3) - 0.5) * 2) / size.y;
    }
    floor.render(gl, scene, camera, [rig.shadows]);
    gl.render(scene, camera);
    elements[8] = x;
    elements[9] = y;
    if (was.pass > 0) refiner.add(gl, size, was.pass);
    if (was.pass < SAMPLES) invalidate();
  }, 1);

  return null;
}
