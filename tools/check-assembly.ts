// bun tools/check-assembly.ts [model.glb]
// Validates the part catalogue and the rest pose as the app sees them: the module
// files in src/data/engine/ with public/models/engine-full.glb, or the GLB given.
// tools/check-engine.ts checks the module files against the CAD export.
import { existsSync, readdirSync, readFileSync } from 'node:fs';
import layout from '../src/generated/layout.json';

const root = new URL('..', import.meta.url).pathname;

/** Node names in a GLB, from its JSON header. */
function glbNodes(path: string): Set<string> {
  const file = readFileSync(path);
  const { nodes } = JSON.parse(file.subarray(20, 20 + file.readUInt32LE(12)).toString()) as { nodes: { name?: string }[] };
  return new Set(nodes.map((n) => n.name ?? ''));
}

// The app gathers the modules with Vite's glob; hand it the same files here.
const dir = `${root}src/data/engine/`;
const modules = Object.fromEntries(readdirSync(dir)
  .filter((f) => f.endsWith('.ts') && f !== 'types.ts')
  .map((f) => [`./engine/${f}`, () => import(`${dir}${f}`)]));
const meshes = glbNodes(process.argv[2] ?? `${root}public/models/engine-full.glb`);
const chainFile = `${root}src/generated/chain.json`;
const chain = existsSync(chainFile) ? JSON.parse(readFileSync(chainFile, 'utf8')) : undefined;
Object.assign(globalThis, { __ENGINE__: { modules, nodes: meshes, chain } });

const { INSTANCE, INSTANCES, PART } = await import('../src/data/parts');
const { SEGMENTS, SEGMENT_OF } = await import('../src/data/segments');
const { CHAIN, chainPoint, LINK_TEMPLATES } = await import('../src/engine/chain');
const { CYLINDER, cylinderMatrix, poseMatrix, SCALE, spec } = await import('../src/engine/kinematics');

const errors: string[] = [];
for (const i of INSTANCES) {
  if (!PART.has(i.partId)) errors.push(`${i.id}: unknown part ${i.partId}`);
  if (i.carriedBy && !INSTANCE.has(i.carriedBy)) errors.push(`${i.id}: carried by unknown ${i.carriedBy}`);
  if (!SEGMENT_OF.get(i.id)) errors.push(`${i.id}: belongs to no segment`);
  if (!i.procedural && !meshes.has(i.id)) errors.push(`${i.id}: no mesh in the GLB`);
}
const templates = new Set<string>(LINK_TEMPLATES);
for (const node of meshes) if (!INSTANCE.has(node) && !templates.has(node)) errors.push(`GLB node ${node} is not in the catalogue`);

/** How far a transform is from doing nothing. */
const offIdentity = (e: number[]) => Math.max(...e.map((v, k) => Math.abs(v - (k % 5 === 0 ? 1 : 0))));

const inCylinder = ['rod', 'piston', 'rocker', 'valve', 'spring'];
for (const i of INSTANCES) {
  const { motion } = PART.get(i.partId)!;
  if (inCylinder.includes(motion) && !i.cyl) errors.push(`${i.id}: motion ${motion} needs cyl`);
  if (motion === 'spin' && !i.spin) errors.push(`${i.id}: motion spin needs spin`);
  // Each part is modelled where its own cylinder's cycle starts.
  const rest = i.cyl && motion !== 'spin' ? CYLINDER[i.cyl].fire + 360 : 0;
  const off = offIdentity(poseMatrix(motion, i, rest).elements);
  if (off > 2e-3) errors.push(`${i.id}: not at its modelled pose when its cycle starts (${off})`);
  if (i.partId === 'camshaft' && i.spin && Math.abs(i.spin.ratio * i.spin.axis[2] - layout.CAM_RATIO) > 1e-6) {
    errors.push(`${i.id}: camshaft must turn at ${layout.CAM_RATIO} times crank speed about +Z`);
  }
}
// Every big end stays on its crankpin as the crankshaft (as catalogued) turns.
const spin = INSTANCE.get('crankshaft')?.spin ?? { center: [0, 0, 0] as [number, number, number], axis: [0, 0, 1] as [number, number, number], ratio: layout.CRANK_RATIO };
const { Vector3 } = await import('three');
let worst = 0;
for (let n = 1; n <= 6; n++) {
  const angle = ((layout.THROW_DEG as Record<string, number>)[n] * Math.PI) / 180;
  for (let phi = 0; phi < 720; phi += 7) {
    const bigEnd = new Vector3(spec.CRANK_R * SCALE, 0, 0).applyMatrix4(cylinderMatrix(n)).applyMatrix4(poseMatrix('rod', { cyl: n }, phi));
    const pin = new Vector3(Math.cos(angle) * spec.CRANK_R, Math.sin(angle) * spec.CRANK_R, CYLINDER[n].z)
      .multiplyScalar(SCALE).applyMatrix4(poseMatrix('spin', { spin }, phi));
    worst = Math.max(worst, bigEnd.distanceTo(pin) / SCALE);
  }
}
if (worst > 0.01) errors.push(`rod big ends leave the crankpins by ${worst.toFixed(2)} mm`);

if (CHAIN) {
  for (const side of ['L', 'R'] as const) {
    const { segments } = CHAIN.banks[side];
    const units = segments.reduce((n, s) => n + s.units, 0);
    if (Math.abs(units - CHAIN.links) > 0.01) errors.push(`chain ${side}: path is ${units.toFixed(2)} links long, not ${CHAIN.links}`);
    // Neighbouring pins stay one pitch apart all the way round.
    let stretch = 0;
    for (let u = 0; u < CHAIN.links; u += 0.25) {
      const a = chainPoint(CHAIN, side, u);
      const b = chainPoint(CHAIN, side, u + 1);
      stretch = Math.max(stretch, Math.abs(Math.hypot(b[0] - a[0], b[1] - a[1]) - CHAIN.pitch));
    }
    if (stretch > 0.6) errors.push(`chain ${side}: pins drift ${stretch.toFixed(2)} mm from the pitch`);
    // The chain and the camshaft it drives turn together.
    const cam = INSTANCES.find((i) => i.id === `camshaft_${side}`)?.spin;
    let u = 0;
    for (const s of segments) {
      if (s.type === 'arc' && cam && Math.hypot(s.c[0] - cam.center[0], s.c[1] - cam.center[1]) < 1) {
        const perDegree = ((s.s * s.sweep) / s.units) * CHAIN.linksPerCrankDeg * (180 / Math.PI);
        if (Math.abs(perDegree - cam.ratio * cam.axis[2]) > 0.002) {
          errors.push(`chain ${side}: turns the cam wheel at ${perDegree.toFixed(3)} times crank speed, camshaft at ${cam.ratio * cam.axis[2]}`);
        }
      }
      u += s.units;
    }
  }
}

console.log(`${INSTANCES.length} instances, ${PART.size} parts${CHAIN ? ', travelling chains' : ''}`);
console.log(SEGMENTS.map((g) => `  ${g.name}: ${g.ids.length}`).join('\n'));
if (errors.length) { console.log(errors.slice(0, 80).join('\n')); process.exit(1); }
console.log('catalogue OK');
