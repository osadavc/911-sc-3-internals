// The engine as the way into the explorer: pointing at it, its highlight, and the
// camera's move from the car to the explorer's view of it.
import type { CameraControls } from '@react-three/drei';
import { Box3, Color, Group, Matrix4, Ray, Spherical, Vector3, type Mesh, type MeshStandardMaterial, type Object3D, type PerspectiveCamera } from 'three';
import { ease, explorer, inspect, move } from '../../shell/pages';
import { useCar } from '../store';
import type { EngineParts } from './engine';
import { redraw } from './redraw';
import { CarRig } from './rig';

const ASSEMBLIES = ['engine-block', 'exhaust', 'intake', 'cooling'];
const TINT = new Color('#d3100b');

/** A car can be built before its engine has arrived. */
export const NO_ENGINE: EngineParts = { groups: {} as EngineParts['groups'], spinners: [], triangles: 0 };

const holders = (rig: CarRig) => ASSEMBLIES.flatMap((name) => rig.root.getObjectByName(name) ?? []);

function materials(of: Object3D[]): MeshStandardMaterial[] {
  const found = new Set<MeshStandardMaterial>();
  for (const root of of) {
    root.traverse((o) => {
      const material = (o as Mesh).material as MeshStandardMaterial | undefined;
      if (material) found.add(material);
    });
  }
  return [...found];
}

/** Mounts a late engine in a car already built; returns what was added. */
export function fitEngine(rig: CarRig, parts: EngineParts): Object3D[] {
  // A car of nothing but its engine, so the mounting stays the rig's own.
  const donor = new CarRig(new Group(), parts);
  const added = [...donor['drive'].children];
  for (const holder of added) rig['drive'].add(holder);
  rig['pieces'].push(...donor['pieces']);
  rig['spinners'].push(...donor['spinners']);
  rig['laid'] = null;
  donor.dispose();
  return added;
}

/** Brings a late engine up out of nothing, so that it does not pop in. */
export function fadeIn(added: Object3D[]) {
  const all = materials(added);
  const set = (opacity: number) => {
    for (const material of all) {
      if (material.transparent !== opacity < 1) material.needsUpdate = true;
      material.transparent = opacity < 1;
      material.opacity = opacity;
    }
    redraw.mark();
  };
  set(0);
  for (const holder of added) holder.visible = true;
  const from = performance.now();
  const step = (now: number) => {
    const t = Math.min(1, Math.max(0, (now - from) / 600));
    set(ease(t));
    if (t < 1) requestAnimationFrame(step);
  };
  requestAnimationFrame(step);
}

/** Starts the move into the engine; nothing to inspect while it lies in pieces. */
export function enter() {
  const s = useCar.getState();
  if (!s.engine || s.flat) return;
  s.setEngineHover(false);
  inspect();
}

export class Entry {
  private boxes: Box3[] = [];
  private surfaces: MeshStandardMaterial[] = [];
  private glow = 0;
  private readonly ray = new Ray();
  private readonly inverse = new Matrix4();

  constructor(private readonly rig: CarRig) {}

  /** What the engine's own coordinates are measured from, once it is fitted. */
  frame(): Object3D | null {
    return this.rig.root.getObjectByName('engine-block')?.children[0] ?? null;
  }

  private measure(): Object3D | null {
    const frame = this.frame();
    if (!frame || this.boxes.length) return frame;
    frame.updateWorldMatrix(true, false);
    this.inverse.copy(frame.matrixWorld).invert();
    this.boxes = holders(this.rig).map((holder) => {
      holder.updateWorldMatrix(true, true);
      return new Box3().setFromObject(holder).applyMatrix4(this.inverse);
    });
    this.surfaces = materials(holders(this.rig));
    return frame;
  }

  hit(ray: Ray): boolean {
    const frame = this.measure();
    if (!frame) return false;
    frame.updateWorldMatrix(true, false);
    this.ray.copy(ray).applyMatrix4(this.inverse.copy(frame.matrixWorld).invert());
    return this.boxes.some((box) => this.ray.intersectsBox(box));
  }

  /** Eases the engine's highlight on or off; true while it is changing. */
  light(on: boolean, dt: number): boolean {
    this.measure();
    const goal = Number(on);
    if (this.glow === goal) return false;
    this.glow += (goal - this.glow) * (1 - Math.exp(-16 * dt));
    if (Math.abs(goal - this.glow) < 0.01) this.glow = goal;
    for (const material of this.surfaces) material.emissive?.copy(TINT).multiplyScalar(this.glow * 0.06);
    return true;
  }
}

interface Start {
  position: Vector3;
  target: Vector3;
  offsetX: number;
  offsetY: number;
  fov: number;
  minDistance: number;
  drop: number;
  lid: boolean;
  run: boolean;
  width: number;
  height: number;
}

/** The car's half of the move: the engine out of it, and the camera after it. */
export class Journey {
  private start: Start | null = null;

  /** Before the car is posed: the engine as far out as the move has got. */
  pose(controls: CameraControls, camera: PerspectiveCamera, size: { width: number; height: number }) {
    if (!move.on) {
      if (this.start) this.end(controls, camera, size);
      return;
    }
    const car = useCar.getState();
    this.start ??= {
      position: camera.position.clone(),
      target: controls.getTarget(new Vector3(), false),
      offsetX: camera.view?.offsetX ?? 0,
      offsetY: camera.view?.offsetY ?? 0,
      fov: camera.fov,
      minDistance: controls.minDistance,
      drop: car.drop,
      lid: car.lid,
      run: car.run,
      width: size.width,
      height: size.height,
    };
    useCar.setState({ drop: this.start.drop + (1 - this.start.drop) * move.drop, dropTo: null, run: false });
  }

  /** After: from where the camera was round to where the explorer looks from. */
  aim(frame: Object3D | null, controls: CameraControls, camera: PerspectiveCamera, size: { width: number; height: number }) {
    const from = this.start;
    if (!move.on || !from) return;
    const to = explorer.pose?.();
    const w = ease(move.aim);
    const target = from.target.clone();
    const position = from.position.clone();
    let { offsetX, offsetY, fov } = from;
    if (to && frame && w > 0) {
      frame.updateWorldMatrix(true, false);
      const at = to.target.applyMatrix4(frame.matrixWorld);
      const a = new Spherical().setFromVector3(position.sub(target));
      const b = new Spherical().setFromVector3(to.position.applyMatrix4(frame.matrixWorld).sub(at));
      // Swing round what is looked at, the short way, closing in as it goes.
      const turn = Math.PI * 2;
      const swing = ((((b.theta - a.theta + Math.PI) % turn) + turn) % turn) - Math.PI;
      target.lerp(at, w);
      position.setFromSphericalCoords(a.radius * (b.radius / a.radius) ** w, a.phi + (b.phi - a.phi) * w, a.theta + swing * w).add(target);
      offsetX += (to.offsetX - offsetX) * w;
      offsetY += (to.offsetY - offsetY) * w;
      fov += (to.fov - fov) * w;
    }
    controls.minDistance = 1;
    void controls.setLookAt(position.x, position.y, position.z, target.x, target.y, target.z, false);
    controls.update(0);
    camera.fov = fov;
    camera.setViewOffset(size.width, size.height, offsetX, offsetY, size.width, size.height);
  }

  /** The car as it was before the move. */
  private end(controls: CameraControls, camera: PerspectiveCamera, size: { width: number; height: number }) {
    const from = this.start!;
    this.start = null;
    useCar.setState((s) => ({
      drop: from.drop,
      dropTo: null,
      lid: from.lid,
      run: from.run,
      // A screen that changed shape meanwhile needs the view framed afresh.
      nonce: from.width === size.width && from.height === size.height ? s.nonce : s.nonce + 1,
    }));
    controls.minDistance = from.minDistance;
    void controls.setLookAt(from.position.x, from.position.y, from.position.z, from.target.x, from.target.y, from.target.z, false);
    controls.update(0);
    camera.fov = from.fov;
    camera.setViewOffset(size.width, size.height, from.offsetX, from.offsetY, size.width, size.height);
  }
}
