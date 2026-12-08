// The picture is drawn on demand and refined while nothing moves (Present.tsx):
// anything that changes it says so here.
import { invalidate } from '@react-three/fiber';

export const redraw = {
  stamp: 0,
  mark() {
    redraw.stamp++;
    invalidate();
  },
};
