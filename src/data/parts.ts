// Part catalogue and assembly data of the engine, gathered from the module files
// in ./engine. Instance ids are GLB node names. Offsets are millimetres in the
// engine's frame.
import type * as E from './engine/types';

export type Vec3 = E.Vec3;
export type Side = E.Side;
export type Spin = E.Spin;
export type GroupId = E.GroupId;
export type Motion = E.Motion;
export type Part = E.Part;

export interface Group { id: GroupId; name: string; color: string }
export type Instance = Omit<E.Instance, 'label' | 'blockedBy'> & {
  /** Display name including which one, e.g. "Valve (intake)". */
  label: string;
};
interface Catalogue { groups: Group[]; parts: Part[]; instances: Instance[]; order: Map<string, number> }

/** Lets tools run the catalogue outside the browser. */
interface Injected {
  modules: Record<string, () => Promise<unknown>>;
  nodes: Set<string> | null;
}
const injected = (globalThis as { __ENGINE__?: Injected }).__ENGINE__;

/** The model that goes with this catalogue, in public/models. */
export const MODEL_FILE = 'engine-full.glb';

/** The engine's systems, from the outside in. */
const ENGINE_GROUPS: Group[] = [
  { id: 'exhaust', name: 'Exhaust', color: '#b8674a' },
  { id: 'ignition', name: 'Ignition', color: '#c2992f' },
  { id: 'intake', name: 'Intake and fuel', color: '#4f86c4' },
  { id: 'cooling', name: 'Fan and cooling', color: '#3f9c97' },
  { id: 'flywheel', name: 'Flywheel and clutch', color: '#767b8a' },
  { id: 'cam-drive', name: 'Cam drive', color: '#9a70bb' },
  { id: 'cam-box', name: 'Cam boxes', color: '#8fa3b8' },
  { id: 'valve-gear', name: 'Valve gear', color: '#d8a344' },
  { id: 'head', name: 'Cylinder heads', color: '#d9785a' },
  { id: 'cylinder', name: 'Cylinders', color: '#74a891' },
  { id: 'piston', name: 'Pistons', color: '#b293d3' },
  { id: 'rotating', name: 'Crank and rods', color: '#639fd4' },
  { id: 'case', name: 'Crankcase and oil', color: '#8b8d74' },
];

const isVec = (v: unknown): v is Vec3 => Array.isArray(v) && v.length === 3 && v.every((n) => Number.isFinite(n));
/** The objects in a list that may be half written. */
const items = <T>(v: unknown): T[] => (Array.isArray(v) ? (v.filter((x) => x && typeof x === 'object') as T[]) : []);
const some = (ids: Iterable<string>) => {
  const all = [...ids];
  return `${all.slice(0, 6).join(', ')}${all.length > 6 ? ', ...' : ''}`;
};

/** Node names in a GLB, reading only as far as its JSON header. */
async function modelNodes(url: string): Promise<Set<string> | null> {
  try {
    const response = await fetch(url);
    const reader = response.ok ? response.body?.getReader() : undefined;
    if (!reader) return null;
    let bytes = new Uint8Array(0);
    let wanted = 20;
    while (bytes.length < wanted) {
      const { value, done } = await reader.read();
      if (done) break;
      const joined = new Uint8Array(bytes.length + value.length);
      joined.set(bytes);
      joined.set(value, bytes.length);
      bytes = joined;
      if (bytes.length >= 20) wanted = 20 + new DataView(bytes.buffer).getUint32(12, true);
    }
    void reader.cancel();
    const { nodes } = JSON.parse(new TextDecoder().decode(bytes.subarray(20, wanted))) as { nodes: { name?: string }[] };
    return new Set(nodes.map((n) => n.name ?? ''));
  } catch {
    return null;
  }
}

/** One module's data, or nothing if the file does not (yet) load. */
async function moduleData(path: string, load: () => Promise<unknown>): Promise<Partial<E.ModuleData> | null> {
  let timer: ReturnType<typeof setTimeout> | undefined;
  try {
    const slow = new Promise<never>((_, reject) => { timer = setTimeout(() => reject(new Error('timed out')), 10_000); });
    const { data } = (await Promise.race([load(), slow])) as { data?: Partial<E.ModuleData> };
    if (!data) console.warn(`${path} exports no data yet`);
    return data ?? null;
  } catch (error) {
    console.warn(`${path} could not be loaded`, error);
    return null;
  } finally {
    clearTimeout(timer);
  }
}

async function engineCatalogue(): Promise<Catalogue> {
  const loaders = injected?.modules ?? import.meta.glob(['./engine/*.ts', '!./engine/types.ts']);
  const [loaded, nodes] = await Promise.all([
    Promise.all(Object.keys(loaders).sort().map((path) => moduleData(path, loaders[path]))),
    injected ? injected.nodes : modelNodes(`${import.meta.env.BASE_URL}models/${MODEL_FILE}`),
  ]);
  const modules = loaded.filter((m) => !!m);

  const known = new Set<string>(ENGINE_GROUPS.map((g) => g.id));
  const parts = new Map<string, Part>();
  for (const p of modules.flatMap((m) => items<Part>(m.parts))) {
    if (typeof p.id !== 'string' || parts.has(p.id)) continue;
    parts.set(p.id, {
      ...p,
      name: p.name || p.id,
      group: known.has(p.group) ? p.group : 'case',
      motion: p.motion || 'static',
      material: p.material ?? '',
      summary: p.summary ?? '',
      detail: p.detail ?? '',
    });
  }

  const instances = new Map<string, Instance>();
  const unusable: string[] = [];
  for (const i of modules.flatMap((m) => items<E.Instance>(m.instances))) {
    const part = parts.get(i.partId);
    if (typeof i.id !== 'string' || !part || instances.has(i.id)) {
      unusable.push(String(i.id));
      continue;
    }
    const cyl = i.cyl && i.cyl >= 1 && i.cyl <= 6 ? i.cyl : undefined;
    const spin = i.spin && isVec(i.spin.center) && isVec(i.spin.axis) && Number.isFinite(i.spin.ratio) ? i.spin : undefined;
    // Only valve springs are generated by the app.
    const procedural = !!i.procedural && /^spring-(outer|inner)$/.test(i.partId) && !!i.side && !!cyl;
    instances.set(i.id, {
      ...i,
      label: i.label || part.name,
      offset: isVec(i.offset) ? i.offset : [0, 0, 0],
      via: isVec(i.via) ? i.via : undefined,
      explodeTo: isVec(i.explodeTo) ? i.explodeTo : undefined,
      cyl,
      spin,
      procedural,
    });
  }

  // Leave out what the model does not hold yet.
  const meshless = nodes ? [...instances.values()].filter((i) => !i.procedural && !nodes.has(i.id)).map((i) => i.id) : [];
  if (meshless.length < instances.size) for (const id of meshless) instances.delete(id);

  const missing = new Set<string>();
  for (const i of instances.values()) {
    if (i.carriedBy && !instances.has(i.carriedBy)) {
      missing.add(i.carriedBy);
      i.carriedBy = undefined;
    }
  }
  // A loop of parts carrying each other would never end.
  for (const first of instances.values()) {
    const seen = new Set([first.id]);
    for (let i = first; i.carriedBy; i = instances.get(i.carriedBy)!) {
      if (seen.has(i.carriedBy)) {
        i.carriedBy = undefined;
        break;
      }
      seen.add(i.carriedBy);
    }
  }

  // The modules list their parts in the order they come off a real engine. The
  // exploded view and the flat lay use that to let outer parts move first.
  const sequence = modules.flatMap((m) => items<E.Step>(m.steps))
    .sort((a, b) => (a.order ?? 999) - (b.order ?? 999))
    .flatMap((s) => (Array.isArray(s.instances) ? s.instances : []))
    .filter((id) => instances.has(id));
  const unique = [...new Set(sequence)];
  const order = new Map(unique.map((id, i) => [id, i / Math.max(1, unique.length - 1)]));

  if (unusable.length) console.warn(`${unusable.length} instances are duplicated or name an unknown part (${some(unusable)})`);
  if (meshless.length) console.warn(`${meshless.length} instances have no mesh in ${MODEL_FILE} yet (${some(meshless)})`);
  if (missing.size) console.warn(`dropped references to ${missing.size} parts that do not exist yet (${some(missing)})`);

  const used = new Set([...instances.values()].map((i) => i.partId));
  return { groups: ENGINE_GROUPS, parts: [...parts.values()].filter((p) => used.has(p.id)), instances: [...instances.values()], order };
}

const catalogue = await engineCatalogue();

// The scene is built once from this data, so a change to it (module files are
// saved while the app is open) reloads the page rather than patching it live.
if (import.meta.hot) import.meta.hot.accept(() => location.reload());

export const GROUPS: Group[] = catalogue.groups;
export const PARTS: Part[] = catalogue.parts;
export const PART = new Map(PARTS.map((p) => [p.id, p]));
export const INSTANCES: Instance[] = catalogue.instances;
export const INSTANCE = new Map(INSTANCES.map((i) => [i.id, i]));
export const partOf = (instanceId: string): Part => PART.get(INSTANCE.get(instanceId)!.partId)!;
/** Where an instance comes in the real order of removal: 0 first, 1 last. */
export const ORDER: ReadonlyMap<string, number> = catalogue.order;
