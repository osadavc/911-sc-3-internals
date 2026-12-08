// Whatever is simply sitting there is drawn in a handful of calls: one batch per
// material, and one for everything that has turned to glass. A part that is lit,
// sliced or half faded steps out of its batch and draws itself (see stage.ts).
import { BatchedMesh, BufferAttribute, BufferGeometry, Color, Group, Matrix3, Matrix4, Vector3 } from 'three';
import { createGhost, createRigUniforms, createSurface } from './materials';
import type { Draw, Rig } from './model';
import { LAYER_PART } from './theme';
import { damp } from './util';

interface Slot { mesh: BatchedMesh; id: number }
export interface Batched {
  solid: Slot;
  glass: Slot;
  /** Batch geometry -> this copy at rest. */
  place: Matrix4;
}

/** A plain float copy in the grain frame, so any (quantised) mesh can share a batch. */
function bake(source: BufferGeometry, frame: Matrix4): BufferGeometry {
  const position = source.getAttribute('position');
  const normal = source.getAttribute('normal');
  const positions = new Float32Array(position.count * 3);
  const normals = new Float32Array(position.count * 3);
  const turn = new Matrix3().getNormalMatrix(frame);
  const v = new Vector3();
  for (let i = 0; i < position.count; i++) {
    v.fromBufferAttribute(position, i).applyMatrix4(frame).toArray(positions, i * 3);
    v.fromBufferAttribute(normal, i).applyMatrix3(turn).normalize().toArray(normals, i * 3);
  }
  const index = source.index;
  const indices = new Uint32Array(index ? index.count : position.count);
  for (let i = 0; i < indices.length; i++) indices[i] = index ? index.getX(i) : i;
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(positions, 3));
  geometry.setAttribute('normal', new BufferAttribute(normals, 3));
  geometry.setIndex(new BufferAttribute(indices, 1));
  return geometry;
}

function batchOf(geometries: BufferGeometry[], instances: number, material: BatchedMesh['material']) {
  const vertices = geometries.reduce((n, g) => n + g.getAttribute('position').count, 0);
  const indices = geometries.reduce((n, g) => n + g.index!.count, 0);
  const mesh = new BatchedMesh(instances, vertices, indices, material as never);
  const ids = new Map(geometries.map((g) => [g, mesh.addGeometry(g)]));
  // Opaque (or MIN blended) copies look the same in any order.
  mesh.sortObjects = false;
  mesh.frustumCulled = false;
  mesh.matrixAutoUpdate = false;
  mesh.raycast = () => {};
  return { mesh, ids };
}

export class Batches {
  readonly root = new Group();
  private readonly glass: BatchedMesh | null = null;
  private readonly glassMaterial = createGhost();
  private readonly matrix = new Matrix4();
  /** How far the solid batches are washed into the page; shared by all of them. */
  private readonly dim = { value: 0 };
  private panes = 0;
  private priming = false;

  constructor(rigs: Rig[]) {
    const copies = rigs.filter((r) => r.batchable).flatMap((rig) => rig.bodies.map((body) => ({ rig, body })));
    if (!copies.length) return;
    const baked = new Map<BufferGeometry, BufferGeometry>();
    const buckets = new Map<string, typeof copies>();
    for (const copy of copies) {
      const { geometry } = copy.body.mesh;
      if (!baked.has(geometry)) baked.set(geometry, bake(geometry, copy.body.frame));
      const key = `${copy.body.key}${copy.rig.inlaid ? ' inlaid' : ''}`;
      const bucket = buckets.get(key);
      if (bucket) bucket.push(copy);
      else buckets.set(key, [copy]);
    }

    const glass = batchOf([...baked.values()], copies.length, this.glassMaterial);
    glass.mesh.renderOrder = 2;
    glass.mesh.visible = false;
    this.glass = glass.mesh;

    const identity = new Matrix4();
    for (const bucket of buckets.values()) {
      const material = createSurface(bucket[0].body.key, { ...createRigUniforms(new Color()), uDim: this.dim }, identity, identity, 'base', true);
      if (bucket[0].rig.inlaid) Object.assign(material, { polygonOffset: true, polygonOffsetFactor: -1, polygonOffsetUnits: -2 });
      const solid = batchOf([...new Set(bucket.map((c) => baked.get(c.body.mesh.geometry)!))], bucket.length, material);
      // Drawn first, so passes that swap in one material switch programs once.
      solid.mesh.renderOrder = -1;
      solid.mesh.castShadow = true;
      solid.mesh.receiveShadow = true;
      solid.mesh.layers.enable(LAYER_PART);
      this.root.add(solid.mesh);
      for (const { body } of bucket) {
        const geometry = baked.get(body.mesh.geometry)!;
        const slot = { mesh: solid.mesh, id: solid.mesh.addInstance(solid.ids.get(geometry)!) };
        const pane = { mesh: glass.mesh, id: glass.mesh.addInstance(glass.ids.get(geometry)!) };
        const place = body.rest.clone().multiply(body.frame.clone().invert());
        slot.mesh.setMatrixAt(slot.id, place);
        pane.mesh.setMatrixAt(pane.id, place);
        // Rigs start out drawing themselves.
        slot.mesh.setVisibleAt(slot.id, false);
        pane.mesh.setVisibleAt(pane.id, false);
        body.batched = { solid: slot, glass: pane, place };
      }
    }
    this.root.add(glass.mesh);
  }

  /** Follow a rig that has moved. */
  move(rig: Rig) {
    for (const { batched } of rig.bodies) {
      if (!batched) continue;
      this.matrix.multiplyMatrices(rig.group.matrix, batched.place);
      batched.solid.mesh.setMatrixAt(batched.solid.id, this.matrix);
      batched.glass.mesh.setMatrixAt(batched.glass.id, this.matrix);
    }
  }

  /** Call before changing `rig.draw` to `next`. */
  show(rig: Rig, next: Draw) {
    for (const { batched } of rig.bodies) {
      if (!batched) continue;
      batched.solid.mesh.setVisibleAt(batched.solid.id, next === 'solid');
      batched.glass.mesh.setVisibleAt(batched.glass.id, next === 'glass');
      this.panes += Number(next === 'glass') - Number(rig.draw === 'glass');
    }
  }

  /** Draws the glass batch once, invisibly, so its shader is ready. */
  prime(on: boolean) {
    this.priming = on;
  }

  /** Tint of everything in glass; `gently` fades it in when it first appears. */
  update(dt: number, edge: Color, body: Color, gently: boolean, dim: number) {
    this.dim.value = dim;
    if (!this.glass) return;
    this.glass.visible = this.panes > 0 || this.priming;
    const u = this.glassMaterial.uniforms;
    (u.uEdge.value as Color).copy(edge);
    (u.uBody.value as Color).copy(body);
    u.uAlpha.value = !this.panes ? 0 : gently ? damp(u.uAlpha.value as number, 1, 9, dt) : 1;
  }
}
