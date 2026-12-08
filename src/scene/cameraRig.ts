// Framing. Fits what is visible into the part of the screen the interface does
// not cover, answers camera commands, and re-fits gently as things change
// without ever fighting a hand that is on the controls.
import type { CameraControls as Controls } from '@react-three/drei';
import type { ComponentRef } from 'react';
import { Box3, PerspectiveCamera, Vector3 } from 'three';
import { SEGMENT } from '../data/segments';
import { isActive } from '../shell/pages';
import type { AppState, CameraKind, Insets } from '../state/store';
import type { Area, Stage } from './stage';
import type { Layout } from './layout';
import type { Eye } from './present';
import { damp, reducedMotion } from './util';

export type CameraControlsImpl = ComponentRef<typeof Controls>;

interface View { azimuth: number; polar: number }

// The engine is first seen from behind the car and a little to its left: fan to
// the fore, with both banks and both steps of the cutaway in view.
const home = (aspect: number): View => (aspect < 0.8 ? { azimuth: -0.75, polar: 1.0 } : { azimuth: -0.52, polar: 1.12 });
const level = Math.PI / 2;
/** Azimuth 0 looks from +Z, the fan end, which is the rear of the car. */
const PRESETS: Record<Exclude<CameraKind, 'home' | 'all' | 'segment' | 'parts'>, View> = {
  front: { azimuth: Math.PI, polar: level },
  rear: { azimuth: 0, polar: level },
  left: { azimuth: -level, polar: level },
  right: { azimuth: level, polar: level },
  top: { azimuth: 0, polar: 0.001 },
  under: { azimuth: 0, polar: Math.PI - 0.001 },
};

export class CameraRig {
  /** True while the person is orbiting, panning or zooming. */
  private active = false;
  private touched = -10;
  private time = 0;
  private nonce = -1;
  private key = '';
  private frameKey = '';
  private pending = false;
  /** Whether a drag pans, as it does over the flat lay, or turns. */
  private panning = false;
  /** The flat lay the camera is being held over. */
  private table: Layout | null = null;
  private fitted = 10;
  private first = true;
  private readonly shown: Insets = { top: 0, right: 0, bottom: 0, left: 0 };
  /** Principal point offset in normalised device coordinates. */
  private readonly principal = { x: 0, y: 0 };
  private readonly dispose: () => void;

  constructor(private readonly controls: CameraControlsImpl, private readonly camera: PerspectiveCamera) {
    controls.smoothTime = 0.34;
    controls.draggingSmoothTime = 0.1;
    controls.dollyToCursor = true;
    controls.dollySpeed = 0.7;
    controls.truckSpeed = 1.7;
    controls.minDistance = 1.3;
    controls.maxDistance = 110;
    controls.restThreshold = 0.002;

    // Zoom-to-cursor must be measured from the shifted principal point.
    const internal = controls as unknown as { _dollyInternal: (delta: number, x: number, y: number) => void };
    const dolly = internal._dollyInternal;
    internal._dollyInternal = (delta, x, y) => dolly(delta, x - this.principal.x, y - this.principal.y);

    const start = () => { this.active = true; };
    const end = () => { this.active = false; this.touched = this.time; };
    const move = () => { this.touched = this.time; };
    controls.addEventListener('controlstart', start);
    controls.addEventListener('controlend', end);
    controls.addEventListener('control', move);
    this.dispose = () => {
      internal._dollyInternal = dolly;
      controls.removeEventListener('controlstart', start);
      controls.removeEventListener('controlend', end);
      controls.removeEventListener('control', move);
    };
  }

  destroy() {
    this.dispose();
  }

  private area(width: number, height: number) {
    const { top, right, bottom, left } = this.shown;
    return { w: Math.max(width * 0.35, width - left - right), h: Math.max(height * 0.35, height - top - bottom) };
  }

  /** Where the camera looks from, for placing what is taken out. */
  eye(): Eye {
    this.camera.updateMatrixWorld();
    const m = this.camera.matrixWorld;
    return {
      right: new Vector3().setFromMatrixColumn(m, 0),
      up: new Vector3().setFromMatrixColumn(m, 1),
      back: new Vector3().setFromMatrixColumn(m, 2),
      distance: this.fitted,
    };
  }

  /** The size of the uncovered area. */
  clear(width: number, height: number, insets: Insets): Area {
    return { w: Math.max(width * 0.35, width - insets.left - insets.right), h: Math.max(height * 0.35, height - insets.top - insets.bottom) };
  }

  /** Tightest target and distance that keep every point inside the clear area. */
  private fit(points: Vector3[], view: View, width: number, height: number, margin: number) {
    const area = this.area(width, height);
    const tan = Math.tan((this.camera.fov * Math.PI) / 360);
    const tanH = (tan * area.w) / height / margin;
    const tanV = (tan * area.h) / height / margin;
    const sinP = Math.sin(view.polar);
    const dir = new Vector3(sinP * Math.sin(view.azimuth), Math.cos(view.polar), sinP * Math.cos(view.azimuth));
    const right = new Vector3(Math.cos(view.azimuth), 0, -Math.sin(view.azimuth));
    const up = new Vector3().crossVectors(dir, right);
    const centre = new Box3().setFromPoints(points).getCenter(new Vector3());
    let ax = -Infinity, bx = Infinity, ay = -Infinity, by = Infinity;
    const rel = new Vector3();
    for (const p of points) {
      rel.subVectors(p, centre);
      const x = rel.dot(right), y = rel.dot(up), z = rel.dot(dir);
      ax = Math.max(ax, x + z * tanH);
      bx = Math.min(bx, x - z * tanH);
      ay = Math.max(ay, y + z * tanV);
      by = Math.min(by, y - z * tanV);
    }
    const distance = Math.max((ax - bx) / (2 * tanH), (ay - by) / (2 * tanV), 1.8);
    const target = centre.addScaledVector(right, (ax + bx) / 2).addScaledVector(up, (ay + by) / 2);
    return { target, distance };
  }

  private current(): View {
    return { azimuth: this.controls.azimuthAngle, polar: this.controls.polarAngle };
  }

  private margin(state: AppState, width: number) {
    if (state.layout) return 1.05;
    if (state.out.size || state.pulled.size) return 1.08;
    if (state.labels && width > 700) return 1.28;
    return width < 600 ? 1.06 : 1.13;
  }

  private go(target: Vector3, distance: number, view: View | null, smooth: boolean) {
    const c = this.controls;
    c.maxDistance = Math.max(c.maxDistance, distance * 1.02);
    if (view) {
      c.normalizeRotations();
      // Take the short way round.
      const turn = Math.PI * 2;
      const azimuth = view.azimuth + Math.round((c.azimuthAngle - view.azimuth) / turn) * turn;
      void c.rotateTo(azimuth, view.polar, smooth);
    }
    void c.moveTo(target.x, target.y, target.z, smooth);
    void c.dollyTo(distance, smooth);
  }

  private command(state: AppState, stage: Stage, width: number, height: number, smooth: boolean) {
    const { kind, segment, ids } = state.camera;
    const { w, h } = this.clear(width, height, state.insets);
    let view: View | null = null;
    if (kind === 'home') view = home(w / h);
    else if (kind === 'segment') {
      const [azimuth, polar] = SEGMENT.get(segment!)!.view;
      view = { azimuth, polar };
    } else if (kind !== 'all' && kind !== 'parts') view = PRESETS[kind];
    // The table is looked at from just in front of straight down.
    if (state.layout && (kind === 'top' || kind === 'home')) view = { azimuth: 0, polar: 0.2 };
    const all = this.fit(stage.framingPoints(state), view ?? this.current(), width, height, this.margin(state, width));
    this.fitted = all.distance;
    // A part taken out of the engine is framed with all of it, never closer.
    // On the flat lay it is gone up to.
    if (kind === 'parts' && ids && state.layout) {
      const close = this.fit(stage.framingPoints(state, ids), this.current(), width, height, 1.9);
      this.go(close.target, Math.min(all.distance, Math.max(close.distance, 12)), null, smooth);
      return;
    }
    this.go(all.target, all.distance, view, smooth);
  }

  update(dt: number, state: AppState, stage: Stage, width: number, height: number) {
    this.time += dt;
    const smooth = !reducedMotion();

    // The near plane decides how finely depth is told apart. Left close in, parts
    // seen from far off, as on the flat lay, flicker where their faces are only
    // millimetres apart. Out it goes as the camera backs away.
    const near = Math.max(0.15, (this.controls.distance - 20) * 0.3);
    if (Math.abs(near - this.camera.near) > near * 0.02) {
      this.camera.near = near;
      this.camera.updateProjectionMatrix();
    }

    // Slide the optical centre into the uncovered area.
    for (const edge of ['top', 'right', 'bottom', 'left'] as const) {
      const goal = state.insets[edge];
      this.shown[edge] = this.first || !smooth ? goal : damp(this.shown[edge], goal, 8, dt);
      if (Math.abs(this.shown[edge] - goal) < 0.5) this.shown[edge] = goal;
    }
    const offsetX = (this.shown.right - this.shown.left) / 2;
    const offsetY = (this.shown.bottom - this.shown.top) / 2;
    const view = this.camera.view;
    if (!view || !view.enabled || view.offsetX !== offsetX || view.offsetY !== offsetY || view.fullWidth !== width || view.fullHeight !== height) {
      this.camera.setViewOffset(width, height, offsetX, offsetY, width, height);
    }
    this.principal.x = (-2 * offsetX) / width;
    this.principal.y = (2 * offsetY) / height;

    // Over the flat lay, panning and zooming cannot lose the table.
    const table = state.layout ? stage.layout : null;
    if (table !== this.table) {
      this.table = table;
      this.controls.minDistance = table ? 5 : 1.3;
      this.controls.maxPolarAngle = table ? 1.05 : Math.PI;
      if (table) {
        const box = table.bounds.clone().expandByScalar(0.3);
        box.min.y -= 5;
        box.max.y += 5;
        this.controls.setBoundary(box);
      } else this.controls.setBoundary();
    }

    // The table is already all in view when fitted: there is little to gain by
    // backing further off, and its names would pile up.
    this.controls.maxDistance = table ? this.fitted * 1.02 : Math.max(60, this.fitted * 2.5);

    // A drag turns the engine, but pushes the flat lay about like a map.
    if (state.layout !== this.panning) {
      this.panning = state.layout;
      const { ACTION } = this.controls.constructor as unknown as { ACTION: Record<string, number> };
      const buttons = this.controls.mouseButtons as unknown as Record<string, number>;
      const touches = this.controls.touches as unknown as Record<string, number>;
      buttons.left = state.layout ? ACTION.TRUCK : ACTION.ROTATE;
      buttons.right = state.layout ? ACTION.ROTATE : ACTION.TRUCK;
      touches.one = state.layout ? ACTION.TOUCH_TRUCK : ACTION.TOUCH_ROTATE;
    }

    // What the framing depends on: content (full re-fit) and screen (keep zoom).
    const contentKey = [state.explode.toFixed(3), state.layout, state.layoutOf, state.labels && !state.layout, stage.settled].join('|');
    const { insets } = state;
    const frameKey = [width, height, insets.top, insets.right, insets.bottom, insets.left].join('|');

    if (state.camera.nonce !== this.nonce) {
      this.nonce = state.camera.nonce;
      Object.assign(this.shown, state.insets);
      this.command(state, stage, width, height, smooth && !this.first && !state.camera.snap);
      // Not when it is the engine just out of the car that is arriving.
      if (this.first && smooth && isActive('engine')) {
        // Opening move: start a little wide and turned, then settle.
        const c = this.controls;
        const { azimuthAngle, polarAngle, distance } = c;
        void c.rotateTo(azimuthAngle - 0.45, polarAngle - 0.12, false);
        void c.dollyTo(distance * 1.28, false);
        c.smoothTime = 0.9;
        void c.rotateTo(azimuthAngle, polarAngle, true);
        void c.dollyTo(distance, true);
        window.setTimeout(() => { c.smoothTime = 0.34; }, 2200);
      }
      this.first = false;
      this.key = contentKey;
      this.frameKey = frameKey;
      this.pending = false;
    }

    if (contentKey !== this.key) {
      this.key = contentKey;
      this.pending = true;
    }

    if (frameKey !== this.frameKey) {
      this.frameKey = frameKey;
      // The screen changed shape: scale the distance, keep the person's framing.
      const settled = { ...this.shown };
      Object.assign(this.shown, state.insets);
      const fit = this.fit(stage.framingPoints(state), this.current(), width, height, this.margin(state, width));
      Object.assign(this.shown, settled);
      if (this.time - this.touched > 4 || this.touched < 0) {
        this.go(fit.target, fit.distance, null, smooth);
      } else {
        void this.controls.dollyTo((this.controls.distance / this.fitted) * fit.distance, smooth);
      }
      this.fitted = fit.distance;
    }

    // Turning by itself until a hand is on it; a table is not for spinning.
    if (state.autoRotate && !state.layout && !this.active && this.time - this.touched > 1.2) {
      void this.controls.rotate(dt * 0.22, 0, smooth);
    }

    if (this.pending && !this.active && this.time - this.touched > 0.25) {
      this.pending = false;
      const settled = { ...this.shown };
      Object.assign(this.shown, state.insets);
      const fit = this.fit(stage.framingPoints(state), this.current(), width, height, this.margin(state, width));
      Object.assign(this.shown, settled);
      this.fitted = fit.distance;
      this.go(fit.target, fit.distance, null, smooth);
    }
  }
}
