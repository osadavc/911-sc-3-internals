// bun tools/check-engine.ts [module ...]
// Validates the whole-engine data in src/data/engine/ against the geometry in
// cad/out/engine/. Modules not written yet are tolerated and listed.
import { existsSync, readdirSync, readFileSync } from 'node:fs';
import type { Instance, ModuleData, Step } from '../src/data/engine/types';

const MODULES = ['cylinders', 'cambank', 'case', 'crank', 'camdrive', 'intake', 'exhaust', 'cooling', 'ignition'];
const dir = new URL('../src/data/engine/', import.meta.url).pathname;
const out = new URL('../cad/out/engine/', import.meta.url).pathname;
const present = MODULES.filter((m) => existsSync(`${dir}${m}.ts`));
const focus = process.argv.slice(2).length ? process.argv.slice(2) : present;
const missing = MODULES.filter((m) => !present.includes(m));

const parts = new Map<string, string>();
const instances = new Map<string, Instance & { module: string }>();
const steps: (Step & { module: string })[] = [];
const errors: string[] = [];
const pending = new Set<string>();

for (const m of present) {
  const { data } = (await import(`${dir}${m}.ts`)) as { data: ModuleData };
  for (const p of data.parts) {
    if (parts.has(p.id)) errors.push(`${m}: part id ${p.id} already used by ${parts.get(p.id)}`);
    parts.set(p.id, m);
  }
  for (const i of data.instances) {
    if (instances.has(i.id)) errors.push(`${m}: instance id ${i.id} already used`);
    instances.set(i.id, { ...i, module: m });
  }
  for (const s of data.steps) steps.push({ ...s, module: m });
}

for (const i of instances.values()) {
  const part = parts.get(i.partId);
  if (!part) errors.push(`${i.id}: unknown part ${i.partId}`);
  if (i.id.includes('.')) errors.push(`${i.id}: node ids may not contain dots`);
  for (const ref of [...i.blockedBy, ...(i.carriedBy ? [i.carriedBy] : [])]) {
    if (instances.has(ref)) continue;
    if (missing.length) pending.add(ref);
    else errors.push(`${i.id}: unknown ref ${ref}`);
  }
}
for (const m of focus) {
  const file = `${out}${m}.json`;
  if (!existsSync(file)) { errors.push(`${m}: no geometry yet (run engine.py --only ${m})`); continue; }
  const nodes = Object.keys(JSON.parse(readFileSync(file, 'utf8')));
  const mine = [...instances.values()].filter((i) => i.module === m);
  for (const node of nodes) if (!instances.has(node) && !node.startsWith('chain-link-')) errors.push(`${m}: mesh ${node} has no instance entry`);
  for (const i of mine) if (!i.procedural && !nodes.includes(i.id)) errors.push(`${m}: instance ${i.id} has no mesh`);
}

// Teardown: replay every step in order. References to unwritten modules count as already removed.
steps.sort((a, b) => a.order - b.order);
const removed = new Set<string>();
const waiting = (id: string) => (instances.get(id)?.blockedBy ?? []).filter((b) => instances.has(b) && !removed.has(b));
for (const step of steps) {
  const todo = new Set(step.instances);
  for (const id of todo) if (!instances.has(id)) { errors.push(`step ${step.id}: unknown instance ${id}`); todo.delete(id); }
  while (todo.size) {
    const next = [...todo].find((id) => waiting(id).length === 0);
    if (!next) {
      const [first] = todo;
      errors.push(`step ${step.order} ${step.id}: stuck, e.g. ${first} still blocked by ${waiting(first).join(', ')}`);
      break;
    }
    todo.delete(next);
    removed.add(next);
  }
}
const never = [...instances.values()].filter((i) => !i.fixed && !removed.has(i.id)).map((i) => i.id);
if (never.length) errors.push(`never removed by any step (${never.length}): ${never.slice(0, 12).join(', ')}`);

console.log(`${present.join(', ')}: ${instances.size} instances, ${parts.size} parts, ${steps.length} steps`);
if (missing.length) console.log(`not written yet: ${missing.join(', ')}; ${pending.size} references wait on them`);
if (errors.length) { console.log(errors.slice(0, 80).join('\n')); process.exit(1); }
console.log('OK');
