// Pointer on the model: hover names a part, a click takes it out or puts it
// back. Dragging is always the camera's. Works with mouse, pen and touch.
import { Raycaster, Vector2, Vector3, type Intersection, type PerspectiveCamera } from 'three';
import { useStore } from '../state/store';
import type { Rig } from './model';
import type { Stage } from './stage';

interface Press {
  pointer: number;
  x: number;
  y: number;
  at: number;
  hit: Rig | null;
  slop: number;
  moved: boolean;
}

export class Interaction {
  /** Last pointer position over the view, in element pixels. */
  readonly pointer = { x: 0, y: 0, inside: false, touch: false };
  private press: Press | null = null;
  private readonly fingers = new Set<number>();
  private lastClick = { id: null as string | null, at: 0, x: 0, y: 0 };
  private dirty = false;
  private seenState = '';
  private settling = 0;
  private frames = 0;
  private readonly ray = new Raycaster();
  private readonly ndc = new Vector2();
  private readonly hits: Intersection[] = [];
  private readonly seen = new Vector3();
  private readonly cleanup: (() => void)[] = [];

  constructor(private readonly el: HTMLElement, private readonly stage: Stage, private readonly camera: PerspectiveCamera) {
    const on = (target: HTMLElement | Window, type: string, handler: (e: PointerEvent) => void) => {
      target.addEventListener(type, handler as EventListener);
      this.cleanup.push(() => target.removeEventListener(type, handler as EventListener));
    };
    on(el, 'pointerdown', this.down);
    on(window, 'pointermove', this.move);
    on(window, 'pointerup', this.up);
    on(window, 'pointercancel', this.cancel);
    on(el, 'pointerleave', this.leave);
  }

  destroy() {
    for (const off of this.cleanup) off();
  }

  private local(e: PointerEvent) {
    const r = this.el.getBoundingClientRect();
    return { x: e.clientX - r.left, y: e.clientY - r.top };
  }

  /** The part under a point, preferring solid parts over glass ones. */
  pick(x: number, y: number, reach: number): Rig | null {
    const w = this.el.clientWidth;
    const h = this.el.clientHeight;
    const state = useStore.getState();
    // Glass can be picked where it is all there is to see through: the x-ray
    // shell, and the engine standing behind a part that was just taken out.
    const behind = [...state.selected].some((id) => state.pulled.has(id));
    let glass: Rig | null = null;
    // Only the cutaway needs to look past the first surface of a mesh.
    (this.ray as Raycaster & { firstHitOnly?: boolean }).firstHitOnly = state.look !== 'cutaway';
    // A small ring of extra rays makes tiny parts easy to catch.
    for (let i = 0; i <= 8; i++) {
      const angle = (i - 1) * (Math.PI / 4);
      const px = x + (i ? Math.cos(angle) * reach : 0);
      const py = y + (i ? Math.sin(angle) * reach : 0);
      this.ndc.set((px / w) * 2 - 1, 1 - (py / h) * 2);
      this.ray.setFromCamera(this.ndc, this.camera);
      for (const hit of this.stage.raycast(this.ray, this.hits)) {
        const rig = hit.object.userData.rig as Rig;
        // Ignore the half that the cutaway has taken away.
        if (this.stage.clipped(rig, hit.point)) continue;
        if (rig.ghost > 0.5) {
          if (!state.layout && !state.only && (behind || state.look === 'xray')) glass ??= rig;
          continue;
        }
        return rig;
      }
    }
    return glass;
  }

  private down = (e: PointerEvent) => {
    this.fingers.add(e.pointerId);
    this.pointer.touch = e.pointerType === 'touch';
    // A second finger is a pinch, not a tap.
    if (this.fingers.size > 1 || e.button !== 0) {
      this.press = null;
      return;
    }
    const { x, y } = this.local(e);
    this.press = {
      pointer: e.pointerId, x, y, at: performance.now(), hit: this.pick(x, y, this.pointer.touch ? 13 : 3),
      slop: this.pointer.touch ? 10 : 5, moved: false,
    };
  };

  private move = (e: PointerEvent) => {
    const { x, y } = this.local(e);
    const press = this.press;
    if (press && e.pointerId === press.pointer && Math.hypot(x - press.x, y - press.y) > press.slop) press.moved = true;
    if (e.target instanceof Node && this.el.contains(e.target)) {
      this.pointer.x = x;
      this.pointer.y = y;
      this.pointer.inside = e.pointerType !== 'touch';
      this.pointer.touch = e.pointerType === 'touch';
      this.dirty = true;
    } else if (this.pointer.inside) this.leave();
  };

  private up = (e: PointerEvent) => {
    this.fingers.delete(e.pointerId);
    const press = this.press;
    if (!press || e.pointerId !== press.pointer) return;
    this.press = null;
    if (press.moved || performance.now() - press.at > 700) return;
    this.click(press);
  };

  private cancel = (e: PointerEvent) => {
    this.fingers.delete(e.pointerId);
    if (this.press?.pointer === e.pointerId) this.press = null;
  };

  private leave = () => {
    if (this.pointer.inside) useStore.getState().hover(null);
    this.pointer.inside = false;
    this.el.style.cursor = '';
  };

  private click(press: Press) {
    const state = useStore.getState();
    const now = performance.now();
    const id = press.hit?.id ?? null;
    const twice = now - this.lastClick.at < 380
      && this.lastClick.id === id
      && Math.hypot(press.x - this.lastClick.x, press.y - this.lastClick.y) < 24;
    this.lastClick = { id, at: twice ? 0 : now, x: press.x, y: press.y };
    if (!press.hit) {
      state.clearSelection();
      if (twice) state.frame('home');
      return;
    }
    // On the flat lay a double click goes in close.
    if (state.layout && twice) {
      if (!state.selected.has(press.hit.id)) state.toggleParts([press.hit.id]);
      state.frame('parts', { ids: [press.hit.id] });
      return;
    }
    // Clicking what is out, or riding on something that is, puts that back.
    const held = state.layout ? undefined : press.hit.carriers.find((c) => state.pulled.has(c.id));
    state.toggleParts([(held ?? press.hit).id]);
  }

  /** Once per frame: hover under the pointer, and the cursor shape. */
  update() {
    this.frames++;
    if (!this.pointer.inside || this.press?.moved) return;
    // Re-test now and then so parts or the camera moving under a still pointer update too.
    if (this.frames % 6 === 0) {
      const moved = this.seen.distanceToSquared(this.camera.position) > 1e-6;
      this.seen.copy(this.camera.position);
      // So does changing the view: clipped and glassy parts pick differently,
      // and keep changing for a second while they sweep in.
      const { look, cut, only, hidden, layout } = useStore.getState();
      const seen = `${look}${cut}|${only}|${hidden.size}|${layout}`;
      if (seen !== this.seenState) this.settling = 12;
      this.seenState = seen;
      if (moved || this.stage.moving || this.settling-- > 0) this.dirty = true;
    }
    if (!this.dirty) return;
    this.dirty = false;
    const rig = this.pick(this.pointer.x, this.pointer.y, 3);
    useStore.getState().hover(rig ? [rig.id] : null);
    this.el.style.cursor = rig ? 'pointer' : '';
  }
}
