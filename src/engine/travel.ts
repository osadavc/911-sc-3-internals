// How far an instance has moved from its assembled position.
import { INSTANCE, type Vec3 } from '../data/parts';

/** Adds the position `a` (0..1) of the way along rest -> via -> offset. */
export function addTravel(offset: Vec3, via: Vec3 | undefined, a: number, out: Vec3) {
  const first = via ? Math.hypot(...via) : 0;
  const second = via ? Math.hypot(offset[0] - via[0], offset[1] - via[1], offset[2] - via[2]) : 0;
  if (!via || !first || !second) {
    for (let k = 0; k < 3; k++) out[k] += offset[k] * a;
    return;
  }
  const along = a * (first + second);
  for (let k = 0; k < 3; k++) {
    out[k] += along <= first ? via[k] * (along / first) : via[k] + (offset[k] - via[k]) * ((along - first) / second);
  }
}

/**
 * Displacement in mm of an instance in the exploded view, summed along its
 * carriedBy chain. `amount(instanceId)` is 0..1 of the way along
 * rest -> via -> offset. An instance with `explodeTo` explodes somewhere else:
 * for it `amount` stays 0 and `spread(instanceId)` moves it towards `explodeTo`.
 */
export function offsetOf(
  id: string,
  amount: (instanceId: string) => number,
  out: Vec3 = [0, 0, 0],
  spread: (instanceId: string) => number = () => 0,
): Vec3 {
  out[0] = out[1] = out[2] = 0;
  for (let i = INSTANCE.get(id); i; i = i.carriedBy ? INSTANCE.get(i.carriedBy) : undefined) {
    const a = amount(i.id);
    addTravel(i.offset, i.via, a, out);
    if (!i.explodeTo) continue;
    // Fades out as the travel takes over, so neither ever jumps.
    const s = spread(i.id) * Math.max(0, 1 - a);
    for (let k = 0; k < 3; k++) out[k] += i.explodeTo[k] * s;
  }
  return out;
}
