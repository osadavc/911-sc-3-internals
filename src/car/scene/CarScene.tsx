// The canvas: loads both models, runs the rig and frames the camera.
import { CameraControls, useGLTF, useProgress } from '@react-three/drei';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { Suspense, useEffect, useMemo, useRef, useState } from 'react';
import { Box3, NeutralToneMapping, Plane, Raycaster, Vector2, Vector3, type Mesh, type MeshBasicMaterial, type Object3D, type PerspectiveCamera, type PlaneGeometry } from 'three';
import { move, usePages } from '../../shell/pages';
import { useCar, type View } from '../store';
import { prepareEngine } from './engine';
import { enter, Entry, fadeIn, fitEngine, Journey, NO_ENGINE } from './entry';
import { room } from './finish';
import { FloorReflection } from './floor';
import { fitLines } from './lines';
import { bakeOcclusion } from './occlusion';
import { Present } from './Present';
import { redraw } from './redraw';
import { CarRig, dropPose } from './rig';
import { airborne } from './shadow';
import { Studio } from './Studio';

const CAR = `${import.meta.env.BASE_URL}models/car.glb`;
const ENGINE = `${import.meta.env.BASE_URL}models/engine-full.glb`;
const FOV = 22;
const BACKGROUND = '#f4f2f3';

/** Azimuth and polar angle, what to look at, and the box that must fit. */
const VIEWS: Record<View, { az: number; polar: number; at: [number, number, number]; w: number; h: number; near: number }> = {
  quarter: { az: -2.32, polar: 1.355, at: [0, 5.9, 0.2], w: 42, h: 19, near: 8 },
  side: { az: -Math.PI / 2, polar: 1.548, at: [0, 6.2, 0.7], w: 47, h: 16, near: 8 },
  rear: { az: -0.92, polar: 1.32, at: [0, 5.8, 1], w: 42, h: 19, near: 8 },
  front: { az: -Math.PI, polar: 1.49, at: [0, 6.4, 0], w: 21, h: 16, near: 20 },
  top: { az: -Math.PI / 2, polar: 0.0001, at: [0, 3, 0.7], w: 47, h: 21, near: 4 },
  bay: { az: -0.24, polar: 0.62, at: [0, 6.8, 15.6], w: 22, h: 17, near: 4 },
};

/** The car's own floor shadow, so that reflections going down can find it. */
function floorShadow(rig: CarRig) {
  const soft = (rig.shadows.children as Mesh<PlaneGeometry, MeshBasicMaterial>[]).reduce((a, b) =>
    (b.userData.blur ?? 0) > (a.userData.blur ?? 0) ? b : a);
  const { width, height } = soft.geometry.parameters;
  room.uFloorMap.value = soft.material.map!;
  room.uFloorRect.value.set(soft.position.x, soft.position.z, width, height);
}

/** What the surfaces need to know about the state of the car, each frame. */
function surroundings(rig: CarRig, floor: FloorReflection) {
  const { drop } = useCar.getState();
  const flat = rig.flatness;
  const lifted = dropPose(drop).lift / 6.4;
  airborne.value = lifted;
  room.uFlat.value = flat;
  room.uLid.value = rig['lid'] * (1 - flat);
  room.uOpen.value = Math.max(flat, rig['glass'], Math.min(1, drop * 4));
  room.uFloor.value = 0.82 * (1 - flat) * Math.max(0, 1 - lifted * 2.5);
  floor.strength = 0.17 * (1 - rig['glass']) * (1 - Math.min(1, flat * 4)) * Math.max(0, 1 - lifted * 3);
}

/** Room kept clear for the words at the top and bottom, in pixels. */
const margins = (width: number) =>
  width < 700 ? { top: 96, bottom: 244, side: 8 } : { top: 70, bottom: width < 1240 ? 170 : 148, side: 40 };

function frameFor(width: number, height: number, w: number, h: number, near: number) {
  const m = margins(width);
  const tan = Math.tan(((FOV / 2) * Math.PI) / 180);
  const usableH = Math.max(height - m.top - m.bottom, height * 0.4);
  const usableW = width - m.side * 2;
  const byHeight = (h / 2 / tan) * (height / usableH);
  const byWidth = (w / 2 / (tan * (width / height))) * (width / usableW);
  return Math.max(byHeight, byWidth) + near;
}

function Driver({ rig, floor }: { rig: CarRig; floor: FloorReflection }) {
  const controls = useThree((s) => s.controls) as unknown as CameraControls | null;
  const camera = useThree((s) => s.camera) as PerspectiveCamera;
  const size = useThree((s) => s.size);
  const gl = useThree((s) => s.gl);
  const invalidate = useThree((s) => s.invalidate);
  const view = useCar((s) => s.view);
  const flat = useCar((s) => s.flat);
  const nonce = useCar((s) => s.nonce);
  const first = useRef(true);
  const busy = useRef(false);
  const entry = useMemo(() => new Entry(rig), [rig]);
  const journey = useMemo(() => new Journey(), []);

  // anything chosen in the interface needs a new frame
  useEffect(() => useCar.subscribe(() => redraw.mark()), []);

  // keep the car clear of the controls along the bottom
  useEffect(() => {
    const m = margins(size.width);
    camera.setViewOffset(size.width, size.height, 0, (m.bottom - m.top) / 2, size.width, size.height);
    camera.updateProjectionMatrix();
    invalidate();
  }, [camera, size, invalidate]);

  useEffect(() => {
    if (!controls) return;
    const smooth = !first.current;
    first.current = false;
    let az: number, polar: number, distance: number;
    let at: [number, number, number];
    if (flat) {
      const laid = rig.arrange(size.width < size.height, gl);
      [az, polar, at] = [0, 0.0001, [0, 0, 0]];
      distance = frameFor(size.width, size.height, laid.width + 2, laid.depth + 2, 0);
    } else {
      const v = VIEWS[view];
      [az, polar, at] = [v.az, v.polar, v.at];
      distance = frameFor(size.width, size.height, v.w, v.h, v.near);
    }
    // The table can be pushed about and zoomed, but not lost.
    if (flat) {
      const { width: w, depth: d } = rig.flatLayout!;
      controls.setBoundary(new Box3(new Vector3(-w / 2, -1, -d / 2), new Vector3(w / 2, 1, d / 2)));
    } else controls.setBoundary();
    controls.maxDistance = flat ? distance * 1.1 : 520;
    // turn the short way round
    const turn = Math.PI * 2;
    const now = controls.azimuthAngle;
    az = now + ((((az - now + Math.PI) % turn) + turn) % turn) - Math.PI;
    controls.smoothTime = 0.45;
    void controls.rotateTo(az, polar, smooth);
    void controls.moveTo(...at, smooth);
    void controls.dollyTo(distance, smooth);
    invalidate();
  }, [controls, view, flat, nonce, size, rig, gl, invalidate]);

  // pointing at things in the flat lay, and at the engine otherwise
  useEffect(() => {
    if (!controls) return;
    const element = gl.domElement;
    const ray = new Raycaster();
    const floor = new Plane(new Vector3(0, 1, 0), -0.6);
    const hit = new Vector3();
    const ndc = new Vector2();
    let last: { x: number; y: number } | null = null;
    let press: { id: number; x: number; y: number; at: number } | null = null;
    const fingers = new Set<number>();
    const cast = (x: number, y: number) => {
      const box = element.getBoundingClientRect();
      ndc.set(((x - box.left) / box.width) * 2 - 1, -((y - box.top) / box.height) * 2 + 1);
      camera.updateMatrixWorld();
      ray.setFromCamera(ndc, camera);
    };
    const piece = () => {
      const state = useCar.getState();
      if (!state.flat) return;
      let id: string | null = null;
      if (last) {
        cast(last.x, last.y);
        id = ray.ray.intersectPlane(floor, hit) ? rig.pieceAt(hit.x, hit.z) : null;
      }
      if (id !== state.hovered) state.setHovered(id);
    };
    // The engine can be pointed at wherever it can be seen.
    const onEngine = (x: number, y: number) => {
      const s = useCar.getState();
      if (!s.engine || s.flat || !(s.look === 'glass' || s.drop > 0.5 || s.view === 'bay')) return false;
      cast(x, y);
      return entry.hit(ray.ray);
    };
    const point = (on: boolean) => {
      element.style.cursor = on ? 'pointer' : '';
      if (useCar.getState().engineHover !== on) useCar.getState().setEngineHover(on);
    };
    const moved = (e: PointerEvent) => {
      last = { x: e.clientX, y: e.clientY };
      piece();
      if (e.pointerType === 'mouse') point(!e.buttons && onEngine(e.clientX, e.clientY));
    };
    const down = (e: PointerEvent) => {
      fingers.add(e.pointerId);
      press = fingers.size === 1 && e.button === 0 ? { id: e.pointerId, x: e.clientX, y: e.clientY, at: e.timeStamp } : null;
      last = { x: e.clientX, y: e.clientY };
      piece();
    };
    const up = (e: PointerEvent) => {
      fingers.delete(e.pointerId);
      const tap = press?.id === e.pointerId && e.timeStamp - press.at < 600 && Math.hypot(e.clientX - press.x, e.clientY - press.y) < 7;
      press = null;
      if (!tap || !onEngine(e.clientX, e.clientY)) return;
      point(false);
      enter();
    };
    const cancel = (e: PointerEvent) => {
      fingers.delete(e.pointerId);
      press = null;
    };
    const leave = () => {
      last = null;
      if (useCar.getState().hovered) useCar.getState().setHovered(null);
      point(false);
    };
    element.addEventListener('pointermove', moved);
    element.addEventListener('pointerdown', down);
    element.addEventListener('pointerup', up);
    element.addEventListener('pointercancel', cancel);
    element.addEventListener('pointerleave', leave);
    // Panning or zooming slides things out from under a pointer that is still.
    controls.addEventListener('update', piece);
    return () => {
      element.removeEventListener('pointermove', moved);
      element.removeEventListener('pointerdown', down);
      element.removeEventListener('pointerup', up);
      element.removeEventListener('pointercancel', cancel);
      element.removeEventListener('pointerleave', leave);
      controls.removeEventListener('update', piece);
    };
  }, [gl, camera, rig, controls, entry]);

  useFrame((_, delta) => {
    // a long idle between demanded frames must not jump the animations
    const dt = busy.current ? Math.min(delta, 1 / 12) : 1 / 60;
    // Only once the view has been framed is there somewhere to move from.
    if (controls && !first.current) journey.pose(controls, camera, size);
    const moving = rig.update(dt, size);
    busy.current = moving;
    // follow the engine as it comes out, so it all stays in frame
    const pose = dropPose(useCar.getState().drop);
    const out = Math.max(pose.lift / 6.4, pose.back / 16.5);
    const scale = 1 - 0.2 * out;
    rig.root.scale.setScalar(scale);
    rig.root.position.set(0, -pose.lift * 0.32 * scale, -pose.back * 0.54 * scale);
    if (controls) journey.aim(entry.frame(), controls, camera, size);
    surroundings(rig, floor);
    fitLines(camera, size.height, rig['glass']);
    if (entry.light(useCar.getState().engineHover && !move.on, dt)) redraw.mark();
    if (moving) redraw.mark();
    if (!first.current && useCar.getState().engine && !usePages.getState().carReady) usePages.setState({ carReady: true });
  });
  return null;
}

/** The engine's file, loaded without holding the car up. */
function Engine({ onLoad }: { onLoad: (scene: Object3D) => void }) {
  const engine = useGLTF(ENGINE);
  useEffect(() => onLoad(engine.scene), [engine, onLoad]);
  return null;
}

function Model() {
  const car = useGLTF(CAR);
  const [rig, setRig] = useState<CarRig | null>(null);
  const gl = useThree((s) => s.gl);
  const controls = useThree((s) => s.controls);
  const floor = useMemo(() => new FloorReflection(), []);
  const coming = useMemo(() => {
    let give!: (scene: Object3D) => void;
    const scene = new Promise<Object3D>((done) => (give = done));
    return { give, scene };
  }, []);

  useEffect(() => () => floor.dispose(), [floor]);

  useEffect(() => {
    let live = true;
    let made: CarRig | null = null;
    const parts = coming.scene.then(prepareEngine);
    const shadows = (built: CarRig) => {
      built.update(0.001, { width: window.innerWidth, height: window.innerHeight });
      built.bakeShadows(gl);
      floorShadow(built);
    };
    void (async () => {
      // The engine is usually right behind the car, and then both are drawn at
      // once. When it is not, the car is shown first and the engine fades in.
      const early = await Promise.race([parts, new Promise<null>((done) => setTimeout(done, 350, null))]);
      if (!live) return;
      const built = (made = new CarRig(car.scene.clone(true), early ?? NO_ENGINE));
      shadows(built);
      const show = () => {
        surroundings(built, floor);
        setRig(built);
        if (import.meta.env.DEV) Object.assign(window, { __rig: built });
        useCar.setState({ engine: !!early });
        useCar.getState().setReady();
        redraw.mark();
      };
      await bakeOcclusion(gl, built.root, built.shadows, { show, live: () => live });
      if (!live || early) return;
      const late = await parts;
      if (!live) return;
      const added = fitEngine(built, late);
      shadows(built);
      for (const holder of added) holder.visible = false;
      await bakeOcclusion(gl, built.root, built.shadows, { live: () => live });
      if (!live) return;
      fadeIn(added);
      // A flat lay already on the table gets its engine too.
      useCar.setState((s) => ({ engine: true, nonce: s.flat ? s.nonce + 1 : s.nonce }));
    })();
    return () => {
      live = false;
      made?.dispose();
    };
  }, [car, coming, gl, floor]);

  return (
    <>
      <Suspense fallback={null}>
        <Engine onLoad={coming.give} />
      </Suspense>
      {rig && (
        <>
          <primitive object={rig.root} />
          <primitive object={floor.mesh} />
          {controls && <Driver rig={rig} floor={floor} />}
          <Present rig={rig} floor={floor} />
        </>
      )}
    </>
  );
}

function Progress() {
  const progress = useProgress((s) => s.progress);
  const ready = useCar((s) => s.ready);
  return (
    <div className={ready ? 'loading done' : 'loading'} aria-live="polite">
      <span>Loading {Math.min(99, Math.round(progress))}%</span>
    </div>
  );
}

export default function CarScene() {
  const flat = useCar((s) => s.flat);
  return (
    <>
      <Canvas
        className="stage"
        frameloop="demand"
        dpr={[1, 2]}
        camera={{ fov: FOV, near: 2, far: 2000, position: [-70, 24, 54] }}
        gl={{ antialias: true, toneMapping: NeutralToneMapping, powerPreference: 'high-performance', preserveDrawingBuffer: false }}
      >
        <color attach="background" args={[BACKGROUND]} />
        <Studio />
        <CameraControls
          makeDefault
          minDistance={14}
          maxDistance={520}
          maxPolarAngle={Math.PI / 2 + 0.02}
          mouseButtons-left={flat ? 2 : 1}
          mouseButtons-right={0}
          touches-one={flat ? 128 : 64}
          dollyToCursor={flat}
          azimuthRotateSpeed={flat ? 0 : 0.7}
          polarRotateSpeed={flat ? 0 : 0.7}
          dollySpeed={0.6}
          touches-two={flat ? 4096 : 1024}
        />
        <Suspense fallback={null}>
          <Model />
        </Suspense>
      </Canvas>
      <Progress />
    </>
  );
}

useGLTF.preload(CAR);
useGLTF.preload(ENGINE);
