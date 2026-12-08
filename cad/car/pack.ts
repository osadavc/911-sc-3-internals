// bun cad/car/pack.ts
// Shrinks cad/car/out/car.glb into public/models/car.glb: welds, simplifies the
// mechanicals and trim, and meshopt-compresses.
import { NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS } from '@gltf-transform/extensions';
import { meshopt, simplifyPrimitive, weld } from '@gltf-transform/functions';
import { MeshoptEncoder, MeshoptSimplifier } from 'meshoptimizer';
import { statSync } from 'node:fs';

const root = new URL('../..', import.meta.url).pathname;
const input = `${root}cad/car/out/car.glb`;
const output = `${root}public/models/car.glb`;

await MeshoptEncoder.ready;
await MeshoptSimplifier.ready;
const io = new NodeIO().registerExtensions(ALL_EXTENSIONS).registerDependencies({ 'meshopt.encoder': MeshoptEncoder });
const doc = await io.read(input);

const triangles = () => {
  let drawn = 0;
  const count = new Map<unknown, number>();
  for (const mesh of doc.getRoot().listMeshes()) {
    const n = mesh.listPrimitives().reduce((a, p) => a + (p.getMode() === 4 ? (p.getIndices()?.getCount() ?? 0) / 3 : 0), 0);
    count.set(mesh, n);
  }
  for (const node of doc.getRoot().listNodes()) drawn += count.get(node.getMesh()) ?? 0;
  return Math.round(drawn);
};
const before = triangles();
const names = () => doc.getRoot().listNodes().map((n) => n.getName()).sort().join();
const wanted = names();

await doc.transform(weld());
// Allowed deviation, as a fraction of each primitive's size, per material.
const ERROR: Record<string, number> = { tyre: 0.0007, cast: 0.0012 };
for (const mesh of doc.getRoot().listMeshes()) {
  for (const prim of mesh.listPrimitives()) {
    if (prim.getMode() !== 4) continue;
    const material = prim.getMaterial()?.getName() ?? '';
    // Paint and glass stay as lofted: thinning them ripples the reflections.
    if (material === 'paint' || material === 'glass') continue;
    simplifyPrimitive(prim, {
      simplifier: MeshoptSimplifier,
      ratio: 0.3,
      error: ERROR[material] ?? 0.0008,
    });
  }
}
// 'medium' skips the lossy normal filter, which stepped the paint's reflections.
await doc.transform(meshopt({ encoder: MeshoptEncoder, level: 'medium', quantizeNormal: 16, quantizePosition: 16 }));
if (names() !== wanted) throw new Error('node names changed');
await io.write(output, doc);

const mb = (p: string) => (statSync(p).size / 1e6).toFixed(2);
console.log(`triangles ${before.toLocaleString()} -> ${triangles().toLocaleString()}; ${mb(input)} MB -> ${mb(output)} MB`);
