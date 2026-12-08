// Finds a point on a part that the camera can really see, so a label's leader
// line never ends on something buried inside the engine.
import { Matrix3, Raycaster, Vector3, type Intersection, type PerspectiveCamera } from 'three';
import type { Rig } from './model';
import type { Stage } from './stage';

const SAMPLES = 40;

interface Sample { point: Vector3; normal: Vector3 }

/** Points spread evenly over a part's surface, in its rest frame. */
function surfaceSamples(rig: Rig): Sample[] {
  const triangles: { body: number; t: number; upTo: number }[] = [];
  let total = 0;
  const a = new Vector3();
  const b = new Vector3();
  const c = new Vector3();
  const corners = (shape: number, t: number) => {
    const { geometry, rest } = rig.shapes[shape];
    const position = geometry.getAttribute('position');
    const index = geometry.index;
    [a, b, c].forEach((v, k) => v.fromBufferAttribute(position, index ? index.getX(t * 3 + k) : t * 3 + k).applyMatrix4(rest));
  };
  rig.shapes.forEach(({ geometry }, n) => {
    const count = (geometry.index ? geometry.index.count : geometry.getAttribute('position').count) / 3;
    // Very dense meshes are thinned; the samples stay representative.
    const stride = Math.max(1, Math.floor(count / 1500));
    for (let t = 0; t < count; t += stride) {
      corners(n, t);
      total += b.sub(a).cross(c.sub(a)).length();
      triangles.push({ body: n, t, upTo: total });
    }
  });
  const samples: Sample[] = [];
  let cursor = 0;
  for (let k = 0; k < SAMPLES && triangles.length; k++) {
    const target = ((k + 0.5) / SAMPLES) * total;
    while (cursor < triangles.length - 1 && triangles[cursor].upTo < target) cursor++;
    const { body, t } = triangles[cursor];
    corners(body, t);
    let u = (k * 0.618034 + 0.17) % 1;
    let v = (k * 0.414214 + 0.29) % 1;
    if (u + v > 1) [u, v] = [1 - u, 1 - v];
    b.sub(a);
    c.sub(a);
    const point = a.clone().addScaledVector(b, u).addScaledVector(c, v);
    const normal = b.clone().cross(c).normalize().multiplyScalar(rig.shapes[body].rest.determinant() < 0 ? -1 : 1);
    samples.push({ point, normal });
  }
  return samples;
}

export class Anchors {
  private readonly samples = new Map<string, Sample[]>();
  private readonly chosen = new Map<string, number>();
  private readonly ray = new Raycaster();
  private readonly hits: Intersection[] = [];
  private readonly world = new Vector3();
  private readonly normal = new Vector3();
  private readonly toEye = new Vector3();
  private readonly normalMatrix = new Matrix3();

  constructor(private readonly stage: Stage, private readonly camera: PerspectiveCamera) {}

  private sees(rig: Rig, sample: Sample): boolean {
    if (rig.draw === 'hidden') return false;
    this.world.copy(sample.point).applyMatrix4(rig.group.matrix);
    if (this.stage.clipped(rig, this.world)) return false;
    this.normal.copy(sample.normal).applyMatrix3(this.normalMatrix.getNormalMatrix(rig.group.matrix));
    this.toEye.subVectors(this.camera.position, this.world);
    const distance = this.toEye.length();
    if (this.normal.dot(this.toEye) < distance * 0.2) return false;
    this.ray.set(this.camera.position, this.toEye.multiplyScalar(-1 / distance));
    this.ray.far = distance - 0.03;
    for (const hit of this.stage.raycast(this.ray, this.hits)) {
      const other = hit.object.userData.rig as Rig;
      if (this.stage.clipped(other, hit.point) || other.ghost > 0.5) continue;
      return other === rig;
    }
    return true;
  }

  /** Re-tests a part and returns whether any of it can be seen. */
  refresh(rig: Rig): boolean {
    let samples = this.samples.get(rig.id);
    if (!samples) this.samples.set(rig.id, (samples = surfaceSamples(rig)));
    const previous = this.chosen.get(rig.id);
    // Staying put while still visible keeps labels from hopping about.
    if (previous !== undefined && previous >= 0 && this.sees(rig, samples[previous])) return true;
    const visible: number[] = [];
    const middle = new Vector3();
    samples.forEach((sample, i) => {
      if (!this.sees(rig, sample)) return;
      visible.push(i);
      middle.add(sample.point);
    });
    if (visible.length < 2) {
      this.chosen.set(rig.id, -1);
      return false;
    }
    middle.divideScalar(visible.length);
    let best = visible[0];
    for (const i of visible) {
      if (samples[i].point.distanceToSquared(middle) < samples[best].point.distanceToSquared(middle)) best = i;
    }
    this.chosen.set(rig.id, best);
    return true;
  }

  /** Current world position of the anchor; null while hidden or not yet tested. */
  get(rig: Rig, out: Vector3): Vector3 | null {
    const i = this.chosen.get(rig.id) ?? -1;
    return i < 0 ? null : out.copy(this.samples.get(rig.id)![i].point).applyMatrix4(rig.group.matrix);
  }

  forget() {
    this.chosen.clear();
  }
}
