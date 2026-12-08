// Keeps many-instance engines cheap: identical meshes (nuts, studs, valves...)
// share one geometry, and picking trees are built only when they are needed.
import { Sphere, type BufferGeometry, type Intersection, type Mesh, type Raycaster, type TypedArray } from 'three';
import { acceleratedRaycast, MeshBVH } from 'three-mesh-bvh';

const equal = (a?: TypedArray | null, b?: TypedArray | null) => {
  if (!a || !b) return a === b;
  if (a.length !== b.length) return false;
  for (let i = 0; i < a.length; i++) if (a[i] !== b[i]) return false;
  return true;
};

const same = (a: BufferGeometry, b: BufferGeometry) =>
  equal(a.getAttribute('position').array as TypedArray, b.getAttribute('position').array as TypedArray)
  && equal(a.index?.array as TypedArray, b.index?.array as TypedArray)
  && equal(a.getAttribute('normal')?.array as TypedArray, b.getAttribute('normal')?.array as TypedArray);

export interface GeometryPool {
  /** The shared copy of `geometry`, with its bounds computed. */
  share(geometry: BufferGeometry): BufferGeometry;
}

/** Must see geometries before any picking tree reorders their indices. */
export function createGeometryPool(): GeometryPool {
  const pool = new Map<string, BufferGeometry[]>();
  return {
    share(geometry) {
      const key = `${geometry.getAttribute('position').count}:${geometry.index?.count}`;
      const alike = pool.get(key) ?? [];
      // The loader already shares one geometry between copies of a mesh.
      if (alike.includes(geometry)) return geometry;
      const found = alike.find((other) => same(other, geometry));
      if (found) {
        geometry.dispose();
        return found;
      }
      geometry.computeBoundingBox();
      geometry.computeBoundingSphere();
      alike.push(geometry);
      pool.set(key, alike);
      return geometry;
    },
  };
}

const build = (geometry: BufferGeometry) => {
  geometry.boundsTree ??= new MeshBVH(geometry, { maxLeafTris: 8 });
};

const sphere = new Sphere();

function raycast(this: Mesh, raycaster: Raycaster, hits: Intersection[]) {
  if (!this.geometry.boundsTree) {
    sphere.copy(this.geometry.boundingSphere!).applyMatrix4(this.matrixWorld);
    if (!raycaster.ray.intersectsSphere(sphere)) return;
    build(this.geometry);
  }
  acceleratedRaycast.call(this, raycaster, hits);
}

/** Accelerated picking whose tree is built on first need. */
export function lazyBvh(mesh: Mesh) {
  mesh.raycast = raycast;
}

/** Builds the remaining trees while the browser is idle. Returns a stop function. */
export function warmBvh(meshes: Mesh[]): () => void {
  const queue = meshes.filter((m) => m.raycast === raycast);
  const idle = window.requestIdleCallback ?? ((fn: () => void) => window.setTimeout(fn, 32));
  const cancel = window.cancelIdleCallback ?? window.clearTimeout;
  let handle = 0;
  const step = () => {
    const started = performance.now();
    while (queue.length && performance.now() - started < 6) build(queue.pop()!.geometry);
    if (queue.length) handle = idle(step);
  };
  handle = idle(step);
  return () => {
    queue.length = 0;
    cancel(handle);
  };
}
