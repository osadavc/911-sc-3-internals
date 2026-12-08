// The feature lines in car.glb. On the glass body they are pencil lines of a
// steady width. On paint they are the shut gaps: dark, and as wide on screen as
// a few millimetres of car would be.
import { Color, type BufferGeometry, type LineSegments, type PerspectiveCamera } from 'three';
import { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
import { LineSegments2 } from 'three/examples/jsm/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/examples/jsm/lines/LineSegmentsGeometry.js';
import { wipe } from './materials';

export interface LineSet {
  /** Near-side lines: tested against the shell's own depth. */
  front: LineMaterial;
  /** Everything, faintly: the far side showing through the glass. */
  back: LineMaterial;
}

const made: LineMaterial[] = [];

function material(width: number, order: number): LineMaterial {
  const m = new LineMaterial({
    color: new Color('#222a38'),
    linewidth: width,
    transparent: true,
    depthWrite: false,
    alphaToCoverage: false,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -8,
  });
  m.userData.order = order;
  m.userData.width = width;
  m.onBeforeCompile = (shader) => {
    Object.assign(shader.uniforms, { uWipe: wipe.uWipe });
    shader.vertexShader = shader.vertexShader
      .replace('#include <common>', '#include <common>\nvarying float vScanZ;')
      .replace('void main() {', 'void main() {\nvScanZ = (modelMatrix * vec4(position.y < 0.5 ? instanceStart : instanceEnd, 1.0)).z;');
    shader.fragmentShader = shader.fragmentShader
      .replace('#include <common>', '#include <common>\nvarying float vScanZ;\nuniform float uWipe;')
      .replace(
        'gl_FragColor = vec4( diffuseColor.rgb, alpha );',
        'float painted = step(uWipe, vScanZ);\ngl_FragColor = vec4(mix(diffuseColor.rgb, vec3(0.0), painted), alpha * mix(1.0, 1.25, painted));',
      );
  };
  m.customProgramCacheKey = () => 'feature-line';
  made.push(m);
  return m;
}

const GAP = 0.032;

/** Size the lines for where the camera is; `glass` is how see-through the body is. */
export function fitLines(camera: PerspectiveCamera, height: number, glass: number) {
  const distance = Math.hypot(camera.position.x, camera.position.y - 6, camera.position.z - 0.7);
  const unitsPerPixel = (2 * distance * Math.tan((camera.fov * Math.PI) / 360)) / height;
  const gap = Math.min(3.2, Math.max(0.7, GAP / unitsPerPixel));
  for (const m of made) {
    const width = (m.userData.width as number) * glass + gap * (1 - glass);
    if (m.linewidth !== width) m.linewidth = width;
  }
}

export function lineSet(): LineSet {
  return { front: material(1.15, 8), back: material(0.9, 3) };
}

/** Pairs of world points from an indexed glTF line primitive. */
function segments(geometry: BufferGeometry) {
  const position = geometry.getAttribute('position');
  const index = geometry.getIndex();
  const count = index ? index.count : position.count;
  const out = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    const v = index ? index.getX(i) : i;
    out[i * 3] = position.getX(v);
    out[i * 3 + 1] = position.getY(v);
    out[i * 3 + 2] = position.getZ(v);
  }
  return out;
}

export function fatLines(source: LineSegments, m: LineMaterial): LineSegments2 {
  const geometry = new LineSegmentsGeometry();
  geometry.setPositions(segments(source.geometry));
  const line = new LineSegments2(geometry, m);
  line.position.copy(source.position);
  line.quaternion.copy(source.quaternion);
  line.scale.copy(source.scale);
  line.renderOrder = m.userData.order as number;
  line.raycast = () => {};
  return line;
}
