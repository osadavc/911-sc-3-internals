// bun tools/optimize.ts <in.glb> <out.glb> [--error 0.0008] [--ratio 0.25] [--no-compress]
// Shrinks the CAD export for the web. Node names and shared meshes are kept.
//   error: allowed deviation as a fraction of each mesh's size
//   ratio: triangle fraction to aim for (it stops earlier if `error` is reached)
import { NodeIO } from '@gltf-transform/core';
import { ALL_EXTENSIONS } from '@gltf-transform/extensions';
import { meshopt, simplify, weld } from '@gltf-transform/functions';
import { MeshoptEncoder, MeshoptSimplifier } from 'meshoptimizer';
import { statSync } from 'node:fs';

const [input, output, ...rest] = process.argv.slice(2);
if (!input || !output) throw new Error('usage: bun tools/optimize.ts <in.glb> <out.glb>');
const option = (name: string, fallback: number) => {
  const i = rest.indexOf(name);
  return i < 0 ? fallback : Number(rest[i + 1]);
};
const error = option('--error', 0.0008);
const ratio = option('--ratio', 0.25);
const compress = !rest.includes('--no-compress');

await MeshoptEncoder.ready;
await MeshoptSimplifier.ready;
const io = new NodeIO().registerExtensions(ALL_EXTENSIONS).registerDependencies({ 'meshopt.encoder': MeshoptEncoder });
const doc = await io.read(input);

const triangles = () => {
  let stored = 0;
  let drawn = 0;
  const count = new Map<unknown, number>();
  for (const mesh of doc.getRoot().listMeshes()) {
    const n = mesh.listPrimitives().reduce((a, p) => a + (p.getIndices()?.getCount() ?? 0) / 3, 0);
    count.set(mesh, n);
    stored += n;
  }
  for (const node of doc.getRoot().listNodes()) drawn += count.get(node.getMesh()) ?? 0;
  return { stored: Math.round(stored), drawn: Math.round(drawn) };
};

const names = () => doc.getRoot().listNodes().map((n) => n.getName()).sort().join();
const before = { ...triangles(), names: names() };

await doc.transform(weld(), simplify({ simplifier: MeshoptSimplifier, ratio, error }));
if (compress) await doc.transform(meshopt({ encoder: MeshoptEncoder, level: 'medium' }));
if (names() !== before.names) throw new Error('node names changed: the app would not find its parts');
await io.write(output, doc);

const after = triangles();
const mb = (p: string) => (statSync(p).size / 1e6).toFixed(1);
console.log(`triangles drawn ${before.drawn.toLocaleString()} -> ${after.drawn.toLocaleString()}, ` +
  `stored ${before.stored.toLocaleString()} -> ${after.stored.toLocaleString()}; ${mb(input)} MB -> ${mb(output)} MB`);
