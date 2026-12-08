// The engine from public/models/engine-full.glb, readied for the car: the
// insides are dropped (you can't see them), the rest is thinned and merged into
// a few meshes per assembly. Node name = part id, engine frame, 1 unit = 100 mm.
import { BufferAttribute, BufferGeometry, Group, Mesh, Vector3, type Material, type Object3D } from 'three';
import { mergeGeometries } from 'three/examples/jsm/utils/BufferGeometryUtils.js';
import { MeshoptSimplifier } from 'meshoptimizer';
import { engineMaterial } from './materials';

/** Parts sealed inside the case, heads and covers, plus chain-link templates. */
const INSIDE =
  /^(piston|ring-|wrist-|small-end|connecting-rod|rod-|valve[_-](?!cover)|spring-|retainer|keeper|rocker|adjuster|locknut_|lock-washer|camshaft|crankshaft|main-bearing|thrust-|nose-bearing|intermediate-shaft|is-|oil-pump|pump-|chain(?!-housing|-cover|case|cover)|chain-link|idler|tensioner(?!-nut)|ramp-|cam-sprocket|sprocket-|head-stud|head-gasket|base-gasket|head-washer|flywheel|clutch-disc|pressure-plate|pilot-bearing|timing-gear|distributor-drive|distributor-rotor|gear-|woodruff|pulley-pin|relief-|oil-strainer|cover-gasket|chaincase-gasket|chaincover-gasket|breather-gasket|intake-gasket|exhaust-port-gasket)/;

export type Assembly = 'engine-block' | 'exhaust' | 'intake' | 'cooling';

const ASSEMBLY: [Assembly, RegExp][] = [
  ['exhaust', /^(muffler|catalytic|converter|crossover|heat-exchanger|exhaust-|tailpipe|oxygen)/],
  ['intake', /^(airbox|air-filter|airflow|runner|intake|injector|fuel|throttle|sensor-plate|warmup|cold-start|aux-air|decel|boot-clamp|coupler-clamp|frequency|vacuum|booster|lid-strap|line-clip|arm-clip)/],
  ['cooling', /^(fan|alternator|air-shroud|shroud|tin|engine-tin|deflector|heater-duct|cooling)/],
];

/** Parts that turn while it runs: [id pattern, centre y, ratio to the crank]. */
const SPINNERS: [RegExp, number, number][] = [
  [/^(crank-pulley|pulley-bolt|pulley-washer)$/, 0, 1],
  [/^(fan$|fan-pulley|fan-wheel|fan-nut|fan-washer|fan-hub|alternator-pulley|alternator-rotor)/, 1.95, 65 / 39],
];

export interface EngineParts {
  groups: Record<Assembly, Group>;
  spinners: { pivot: Group; ratio: number }[];
  triangles: number;
}

/** Quantised attributes become plain floats, so they can be moved and merged. */
function floats(geometry: BufferGeometry, name: 'position' | 'normal') {
  const a = geometry.getAttribute(name);
  const out = new Float32Array(a.count * 3);
  for (let i = 0; i < a.count; i++) {
    out[i * 3] = a.getX(i);
    out[i * 3 + 1] = a.getY(i);
    out[i * 3 + 2] = a.getZ(i);
  }
  return out;
}

function thin(geometry: BufferGeometry): BufferGeometry {
  const position = floats(geometry, 'position');
  const normal = floats(geometry, 'normal');
  const source = geometry.getIndex();
  const count = source ? source.count : position.length / 3;
  let index = new Uint32Array(count);
  for (let i = 0; i < count; i++) index[i] = source ? source.getX(i) : i;
  if (index.length > 1200) {
    const target = Math.max(600, Math.floor((index.length * 0.34) / 3) * 3);
    index = MeshoptSimplifier.simplify(index, position, 3, target, 0.006)[0] as Uint32Array<ArrayBuffer>;
  }
  // keep only the vertices still used
  const remap = new Int32Array(position.length / 3).fill(-1);
  let used = 0;
  const out = new Uint32Array(index.length);
  for (let i = 0; i < index.length; i++) {
    if (remap[index[i]] < 0) remap[index[i]] = used++;
    out[i] = remap[index[i]];
  }
  const p = new Float32Array(used * 3);
  const n = new Float32Array(used * 3);
  for (let v = 0; v < remap.length; v++) {
    const to = remap[v];
    if (to < 0) continue;
    p.set(position.subarray(v * 3, v * 3 + 3), to * 3);
    n.set(normal.subarray(v * 3, v * 3 + 3), to * 3);
  }
  const g = new BufferGeometry();
  g.setAttribute('position', new BufferAttribute(p, 3));
  g.setAttribute('normal', new BufferAttribute(n, 3));
  g.setIndex(new BufferAttribute(out, 1));
  return g;
}

export async function prepareEngine(scene: Object3D): Promise<EngineParts> {
  await MeshoptSimplifier.ready;
  scene.updateMatrixWorld(true);
  const cache = new Map<string, BufferGeometry>();
  const materials = new Map<string, Material>();
  // bucket -> material name -> geometries
  const buckets = new Map<string, Map<string, BufferGeometry[]>>();
  for (const node of scene.children) {
    const id = node.name;
    if (INSIDE.test(id)) continue;
    const assembly = ASSEMBLY.find(([, re]) => re.test(id))?.[0] ?? 'engine-block';
    const spin = SPINNERS.findIndex(([re]) => re.test(id));
    const key = spin < 0 ? assembly : `${assembly}|${spin}`;
    node.traverse((o) => {
      const mesh = o as Mesh;
      if (!mesh.isMesh) return;
      let base = cache.get(mesh.geometry.uuid);
      if (!base) cache.set(mesh.geometry.uuid, (base = thin(mesh.geometry)));
      const geometry = base.clone().applyMatrix4(mesh.matrixWorld);
      const name = (mesh.material as Material).name;
      let byMaterial = buckets.get(key);
      if (!byMaterial) buckets.set(key, (byMaterial = new Map()));
      let list = byMaterial.get(name);
      if (!list) byMaterial.set(name, (list = []));
      list.push(geometry);
    });
  }

  const groups = {
    'engine-block': new Group(),
    exhaust: new Group(),
    intake: new Group(),
    cooling: new Group(),
  } as Record<Assembly, Group>;
  const spinners: EngineParts['spinners'] = [];
  let triangles = 0;
  for (const [key, byMaterial] of buckets) {
    const [assembly, spin] = key.split('|') as [Assembly, string | undefined];
    let parent: Group = groups[assembly];
    const centre = new Vector3();
    if (spin !== undefined) {
      const [, y, ratio] = SPINNERS[Number(spin)];
      centre.set(0, y, 0);
      const pivot = new Group();
      pivot.position.copy(centre);
      parent.add(pivot);
      parent = pivot;
      spinners.push({ pivot, ratio });
    }
    for (const [name, list] of byMaterial) {
      const merged = mergeGeometries(list, false);
      if (!merged) continue;
      merged.translate(-centre.x, -centre.y, -centre.z);
      let material = materials.get(name);
      if (!material) materials.set(name, (material = engineMaterial(name)));
      const mesh = new Mesh(merged, material);
      mesh.name = `${assembly}:${name}`;
      triangles += merged.index!.count / 3;
      parent.add(mesh);
      list.forEach((g) => g.dispose());
    }
  }
  return { groups, spinners, triangles };
}
