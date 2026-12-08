// Everything inside the canvas: loads the model, then drives it frame by frame.
import { CameraControls, PerformanceMonitor } from '@react-three/drei';
import { useFrame, useThree } from '@react-three/fiber';
import { EffectComposer, N8AO, ToneMapping } from '@react-three/postprocessing';
import { ToneMappingMode } from 'postprocessing';
import { useEffect, useMemo, useRef, useState, type ComponentRef, type RefObject } from 'react';
import { Box3, DirectionalLight, PerspectiveCamera, Vector3 } from 'three';
import { MODEL_FILE } from '../data/parts';
import { SCALE } from '../engine/kinematics';
import { explorer, usePages } from '../shell/pages';
import { CUT_RANGE, CUT_STEP } from '../engine/section';
import { useStore } from '../state/store';
import { CameraRig } from './cameraRig';
import { CastShadow } from './castShadow';
import { Combustion } from './combustion';
import { Interaction } from './interaction';
import { warmBvh } from './geometry';
import { prepareLayout } from './layout';
import { prepareReach } from './present';
import { loadModel, type Model } from './model';
import { OutlineEffect } from './outline';
import { Overlay } from './overlay';
import { Stage } from './stage';
import { createBackdrop } from './Studio';
import { damp, smoothstep } from './util';
import { createWarmup } from './warmup';

const MODEL_URL = `${import.meta.env.BASE_URL}models/${MODEL_FILE}`;
// Dense screens need fewer samples per pixel. If frames drop, resolution steps
// down, and at the last step ambient occlusion goes too.
const SAMPLES = window.devicePixelRatio > 1.5 ? 2 : 4;
/** Strength of the ambient occlusion. */
const AO = 1.7;
const DENSITY = [2, 1.5, 1.15, 1.15];
/** Frames drawn behind the loading screen so every shader is compiled. */
const WARMUP = 5;
/** Studio lamps as [turn from the camera, elevation] in radians. They travel
 *  with the camera, so every angle is lit like a product shot. */
const KEY: [number, number] = [-0.5, 0.96];
const FILL: [number, number] = [0.96, 0.38];
const RIM: [number, number] = [2.8, 0.61];

const aim = (out: Vector3, azimuth: number, [turn, up]: [number, number], below = 0) => {
  // Seen from underneath, the lamps swing under the floor too.
  const elevation = up + (-0.75 - up) * below;
  return out.set(Math.cos(elevation) * Math.sin(azimuth + turn), Math.sin(elevation), Math.cos(elevation) * Math.cos(azimuth + turn));
};

interface Runtime {
  stage: Stage;
  rig: CameraRig;
  interaction: Interaction;
  overlay: Overlay;
  warmup: ReturnType<typeof createWarmup>;
  frame: number;
}

export function World({ host }: { host: RefObject<HTMLDivElement | null> }) {
  const gl = useThree((s) => s.gl);
  const scene = useThree((s) => s.scene);
  const camera = useThree((s) => s.camera) as PerspectiveCamera;
  const setDpr = useThree((s) => s.setDpr);
  const [model, setModel] = useState<Model | null>(null);
  const controls = useRef<ComponentRef<typeof CameraControls>>(null);
  const runtime = useRef<Runtime | null>(null);
  const aoRef = useRef<ComponentRef<typeof N8AO>>(null);
  const strain = useRef(0);
  // Frame times say nothing while it is loading behind the car.
  const watched = usePages((s) => s.page === 'engine' && !s.moving);
  const ease = (by: number) => {
    strain.current = Math.max(0, Math.min(DENSITY.length - 1, strain.current + by));
    setDpr(Math.min(window.devicePixelRatio, DENSITY[strain.current]));
    if (aoRef.current) aoRef.current.enabled = strain.current < DENSITY.length - 1;
  };

  const backdrop = useMemo(createBackdrop, []);
  const shadow = useMemo(() => new CastShadow(), []);
  const combustion = useMemo(() => new Combustion(), []);
  const outline = useMemo(() => new OutlineEffect(scene, camera), [scene, camera]);
  const lamps = useMemo(() => {
    const key = new DirectionalLight('#ffffff', 1.5);
    key.castShadow = true;
    key.shadow.mapSize.set(2048, 2048);
    key.shadow.bias = -0.0003;
    key.shadow.normalBias = 0.018;
    key.shadow.radius = 6;
    return { key, fill: new DirectionalLight('#ffffff', 0.3), rim: new DirectionalLight('#ffffff', 0.55) };
  }, []);
  const toLight = useMemo(() => new Vector3(), []);
  const toKey = useMemo(() => new Vector3(), []);
  const toLamp = useMemo(() => new Vector3(), []);

  useEffect(() => {
    let alive = true;
    const store = useStore.getState();
    store.setReady(false);
    store.setProgress(0.02);
    loadModel(MODEL_URL, (f) => store.setProgress(0.02 + f * 0.83))
      .then((loaded) => {
        if (!alive) return;
        store.setProgress(0.9);
        // "Cut depth 0" has to clear the whole engine, both banks' planes.
        useStore.setState({ cutRange: [CUT_RANGE[0], Math.ceil(((loaded.farCut - 0.6) / SCALE + CUT_STEP) / 10 + 0.5) * 10] });
        setModel(loaded);
      })
      .catch((error: unknown) => console.error('Could not load the engine model', error));
    return () => { alive = false; };
  }, []);

  useEffect(() => {
    gl.shadowMap.autoUpdate = false;
    // The scene never moves, and forcing it to would redo every part's matrix.
    scene.matrixAutoUpdate = false;
  }, [gl, scene]);

  useEffect(() => {
    if (!model || !host.current || !controls.current) return;
    for (const r of model.rigs) for (const b of r.bodies) {
      outline.register(b.mesh);
      outline.register(b.ghost);
    }
    const warmup = createWarmup(model, outline);
    const stage = new Stage(model, useStore.getState());
    const rig = new CameraRig(controls.current, camera);
    const interaction = new Interaction(host.current, stage, camera);
    const overlay = new Overlay(host.current, stage, camera, interaction);
    runtime.current = { stage, rig, interaction, overlay, warmup, frame: 0 };
    if (import.meta.env.DEV) {
      Object.assign(window, {
        __scene: {
          stage,
          interaction,
          gl,
          camera,
          /** Screen position of a part's centre, for scripted tests. */
          screen: (id: string) => {
            const p = stage.centreOf(id, new Vector3());
            if (!p) return null;
            p.project(camera);
            return [Math.round((p.x * 0.5 + 0.5) * gl.domElement.clientWidth), Math.round((0.5 - p.y * 0.5) * gl.domElement.clientHeight)];
          },
        },
      });
    }
    // For the move to and from the car: where this view looks from.
    const target = new Vector3();
    explorer.settle = (smooth) => useStore.getState().reset(!smooth);
    explorer.pose = () => {
      const view = camera.view;
      if (!useStore.getState().ready || !view || !controls.current) return null;
      controls.current.getTarget(target);
      return { position: camera.position.clone(), target: target.clone(), fov: camera.fov, offsetX: view.offsetX, offsetY: view.offsetY };
    };
    const stopPreparing = prepareLayout(model);
    const stopWarming = warmBvh(model.picks);
    const stopReaching = prepareReach(model);
    return () => {
      stopPreparing();
      stopWarming();
      stopReaching();
      explorer.pose = explorer.settle = null;
      interaction.destroy();
      overlay.destroy();
      rig.destroy();
      runtime.current = null;
    };
  }, [model, host, camera, gl, outline]);

  useEffect(() => () => shadow.dispose(), [shadow]);

  // AO should ignore the glass shells; they do not occlude anything.
  useEffect(() => {
    if (aoRef.current) aoRef.current.configuration.transparencyAware = false;
  });

  const bounds = useMemo(() => new Box3(), []);
  const floor = useRef({ y: -1.16, azimuth: 99, below: 0, fresh: true });

  useFrame((state, delta) => {
    const run = runtime.current;
    if (!run) return;
    const dt = Math.min(delta, 1 / 20);
    const s = useStore.getState();
    const { width, height } = state.size;
    const { stage, rig, interaction, overlay } = run;

    stage.update(dt, s, rig.clear(width, height, s.insets), () => rig.eye());
    // Its shadow and the occlusion in its crevices step back with the engine.
    shadow.mesh.material.uniforms.uOpacity.value = 0.42 * (1 - 0.55 * stage.dim);
    const ao = aoRef.current?.configuration;
    const occlusion = AO * (1 - 0.88 * stage.dim);
    if (ao && ao.intensity !== occlusion) ao.intensity = occlusion;
    rig.update(dt, s, stage, width, height);
    interaction.update();
    combustion.update(dt, s);

    // Outline pass only runs when something is highlighted.
    run.frame++;
    outline.enabledParts = !!(s.selected.size || s.hovered.size || (s.segment && s.out.has(s.segment))) || run.frame < WARMUP;
    // Compile the sliced, dissolving, glass and outline shaders before they are needed.
    if (run.frame === 1) {
      scene.add(run.warmup);
      combustion.prime(true);
      stage.model.batches.prime(true);
    }
    if (run.frame === 3) {
      scene.remove(run.warmup);
      combustion.prime(false);
      stage.model.batches.prime(false);
    }

    // The lamps travel with the camera; floor and shadows follow the parts.
    const f = floor.current;
    const azimuth = controls.current?.azimuthAngle ?? 0;
    const below = smoothstep(1.75, 2.35, controls.current?.polarAngle ?? 1);
    // A big engine redraws its shadows less eagerly: they cost a pass each.
    const { big } = stage;
    const turned = Math.abs(azimuth - f.azimuth) > (big ? 0.03 : 0.004) || Math.abs(below - f.below) > 0.03;
    lamps.fill.position.copy(aim(toLamp, azimuth, FILL, below));
    lamps.rim.position.copy(aim(toLamp, azimuth, RIM, below));
    const busy = stage.moving || turned;
    const dirty = stage.shadowsDirty || stage.floorDirty || turned;
    if (dirty && (run.frame % (big ? 3 : 2) === 0 || !busy || run.frame < WARMUP)) {
      stage.currentBounds(bounds);
      const goalY = stage.floorFor(bounds, s);
      const dropping = Math.abs(f.y - goalY) > 0.002;
      f.y = f.fresh ? goalY : damp(f.y, goalY, 14, dt * 2);
      if (stage.floorDirty || turned || dropping || f.fresh) shadow.render(gl, scene, bounds, f.y, aim(toLight, azimuth, KEY));
      f.fresh = false;
      f.azimuth = azimuth;
      f.below = below;

      const { key } = lamps;
      bounds.getCenter(key.target.position);
      key.target.updateMatrixWorld();
      const radius = bounds.getSize(toLamp).length() / 2 + 0.1;
      key.position.copy(aim(toKey, azimuth, KEY, below)).multiplyScalar(radius * 2 + 4).add(key.target.position);
      const cam = key.shadow.camera;
      cam.left = cam.bottom = -radius;
      cam.right = cam.top = radius;
      cam.near = 0.1;
      cam.far = radius * 4 + 8;
      cam.updateProjectionMatrix();
      gl.shadowMap.needsUpdate = true;
      stage.shadowsDirty = stage.floorDirty = Math.abs(f.y - goalY) > 0.002;
    }

    overlay.update(dt, s, width, height);

    if (run.frame === WARMUP) {
      s.setProgress(1);
      s.setReady(true);
    }
  });

  return (
    <>
      <CameraControls ref={controls} makeDefault />
      <primitive object={backdrop} />
      <primitive object={lamps.key} />
      <primitive object={lamps.key.target} />
      <primitive object={lamps.fill} />
      <primitive object={lamps.rim} />
      <primitive object={shadow.mesh} />
      <primitive object={combustion.group} />
      {model && <primitive object={model.root} />}
      {watched && (
        <PerformanceMonitor
          onDecline={() => ease(1)}
          onIncline={() => ease(-1)}
          flipflops={3}
          onFallback={() => ease(1)}
        />
      )}
      <EffectComposer multisampling={SAMPLES} stencilBuffer={false}>
        <N8AO ref={aoRef} halfRes aoRadius={0.22} distanceFalloff={0.5} intensity={AO} aoSamples={16} denoiseSamples={6} denoiseRadius={10} color="#241f28" />
        <ToneMapping mode={ToneMappingMode.NEUTRAL} />
        <primitive object={outline} />
      </EffectComposer>
    </>
  );
}
