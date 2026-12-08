// The six cylinders as the interface lists them.
import layout from '../generated/layout.json';

export type Bank = 'L' | 'R';
export interface Cylinder {
  n: number;
  bank: Bank;
  z: number;
  fire: number;
}

export const CYLINDERS: Cylinder[] = Object.entries(layout.CYLINDERS)
  .map(([n, c]) => ({ n: Number(n), bank: c.bank as Bank, z: c.z, fire: c.fire }))
  .sort((a, b) => a.n - b.n);

export const bankName = (b: Bank) => (b === 'L' ? 'left bank' : 'right bank');
