// Loads the GLB and turns every catalogue instance into a "rig": a group the
// stage poses, with its meshes, bounds and animation state.
import { Box3, Color, Group, InstancedMesh, Matrix4, Mesh, Quaternion, ShaderMaterial, Sphere, Vector3, type MeshPhysicalMaterial, type Object3D, type BufferGeometry } from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { MeshoptDecoder } from 'three/addons/libs/meshopt_decoder.module.js';
import { INSTANCES, ORDER, PART, type GroupId, type Instance, type Part, type Side } from '../data/parts';
import { HOST_OF, SEGMENT_OF, type SegmentId } from '../data/segments';
import { chainSide } from '../engine/chain';
import { CYLINDER, cylinderMatrix } from '../engine/kinematics';
import { Batches, type Batched } from './batches';
import { createChainDrive, linkTemplates, type ChainDrive, type LinkTemplates } from './chain';
import { createGeometryPool, lazyBvh, type GeometryPool } from './geometry';
import { createGhost, createRigUniforms, createSurface, NO_CUT, type RigUniforms, type Variant } from './materials';
import type { Present } from './present';
import { springGeometry, springProxy } from './springs';
import { ACCENT, forDisplay, LAYER_PART } from './theme';
import type { SpringState } from './util';

export interface Body {
  mesh: Mesh;
  /** Glass twin sharing the geometry, used by x-ray and isolate. */
  ghost: Mesh;
  ghostMaterial: ShaderMaterial;
  key: string;
  /** Mesh space to the model's frame (scene units) in the rest pose. */
  rest: Matrix4;
  /** Mesh space to where the grain is drawn: the same for every copy of a mesh. */
  frame: Matrix4;
  materials: Partial<Record<Variant, MeshPhysicalMaterial>>;
  batched?: Batched;
}

/** How a rig is on screen right now: in a batch, by itself, or not at all. */
export type Draw = 'solid' | 'glass' | 'self' | 'hidden';

/** A piece of a part's shape as modelled, for labels and the flat lay. */
export interface Shape { geometry: BufferGeometry; rest: Matrix4 }

export interface Rig {
  id: string;
  inst: Instance;
  part: Part;
  group: Group;
  bodies: Body[];
  /** The still shape; the same as the bodies except for a travelling chain. */
  shapes: Shape[];
  /** Set on a cam chain drawn link by link. */
  chain?: ChainDrive;
  picks: Mesh[];
  uniforms: RigUniforms;
  /** Rest-pose bounds in the model's frame, scene units. */
  box: Box3;
  center: Vector3;
  /** Bounds where it is now. */
  world: Box3;
  /** Which side of the stepped section it is on; null spans both. */
  bank: 'L' | 'R' | null;
  /** Turns to glass in x-ray. */
  casing: boolean;
  /** Sliced by the cutaway; otherwise it is shown whole. */
  clippable: boolean;
  /** Sits flush inside something else and must win the depth tie. */
  inlaid: boolean;
  /** Too small for its shadow to be seen, so it skips the shadow map. */
  tiny: boolean;
  /** Springs change shape, so they cannot join a batch. */
  batchable: boolean;
  draw: Draw;
  /** Where it comes in the real order of removal, 0..1, used to stagger motion. */
  order: number;
  seg: SegmentId;
  /** A second segment it rides out with, when its own is still in. */
  host?: SegmentId;
  /** Itself, then whatever it is mounted on, all the way down. */
  carriers: Rig[];
  /** Where it goes when taken out on its own, and 0..1 of the way there. */
  present: Present | null;
  pull: SpringState;

  /** The explode slider; `spread` for parts with an exploded position of their own. */
  amount: SpringState;
  spread: SpringState;
  hold: number;
  /** The translation and enlargement it is drawn with. */
  offset: Vector3;
  size: number;
  lay: number;
  layHold: number;
  layPos: Vector3;
  /** `layPos` as it is being approached. */
  layShown: Vector3;
  layQuat: Quaternion;
  layBox: Box3;
  glow: number;
  ghost: number;
}

/** Everything standing between the eye and the moving parts. */
const OUTER: GroupId[] = ['case', 'cooling', 'intake', 'exhaust', 'ignition'];
const isCasing = (part: Part) =>
  part.motion === 'static' && !/bearing|shell|spark-plug/.test(part.id)
  && (OUTER.includes(part.group) || /^cylinder-(head|barrel)$|housing|cover|gasket/.test(part.id));

/** What the cutaway leaves whole: the shafts, the cam drive's chains and wheels, the valve gear. */
const WHOLE = /^(crankshaft|camshaft|intermediate-shaft|rocker-shaft|wrist-pin|spring-seat|spark-plug|timing-chain|cam-sprocket|sprocket-|idler-|is-|thrust-|lock-washer|cam-nut|chain-tensioner|chain-ramp|timing-gear)/;
const clippable = (part: Part) => !['rod', 'valve', 'rocker', 'spring'].includes(part.motion) && !WHOLE.test(part.id);

/** Section faces: the one red, in shades so neighbouring parts stay apart. */
/** Pressings and mouldings drawn as one closed skin: a section through them is a ring. */
const HOLLOW = /^(muffler|catalytic-converter|heat-exchanger|airbox|intake-boot)$/;

function capColor(partId: string): Color {
  if (partId.includes('gasket')) return forDisplay('#4c1210');
  if (partId.startsWith('ring-')) return forDisplay('#740b08');
  if (partId === 'piston') return forDisplay('#e4544a');
  if (/valve-guide|valve-seat|bearing/.test(partId)) return forDisplay('#eb9285');
  if (partId === 'cylinder-barrel') return forDisplay('#ad0d09');
  if (/stud|nut|washer|clip|bolt/.test(partId)) return forDisplay('#860c08');
  return forDisplay(ACCENT);
}

/** Parts inlaid flush into others win the depth tie, so cut faces do not shimmer. */
const INLAID = new Set(['valve-seat', 'valve-guide', 'head-gasket', 'base-gasket', 'cover-gasket', 'ring-top', 'ring-second', 'ring-oil', 'small-end-bush', 'main-bearing', 'rod-bearing']);

const orderOf = (inst: Instance) => ORDER.get(inst.id) ?? (inst.carriedBy ? ORDER.get(inst.carriedBy) : undefined) ?? 1;

function createBody(mesh: Mesh, key: string, rest: Matrix4, frame: Matrix4, uniforms: RigUniforms): Body {
  const base = createSurface(key, uniforms, rest, frame, 'base', mesh instanceof InstancedMesh);
  mesh.material = base;
  mesh.castShadow = true;
  mesh.receiveShadow = true;
  mesh.layers.enable(LAYER_PART);
  const ghostMaterial = createGhost();
  ghostMaterial.uniforms.uRest.value = rest;
  let ghost: Mesh;
  if (mesh instanceof InstancedMesh) {
    const twin = new InstancedMesh(mesh.geometry, ghostMaterial, mesh.count);
    // One set of link positions for both.
    twin.instanceMatrix = mesh.instanceMatrix;
    twin.boundingSphere = mesh.boundingSphere;
    ghost = twin;
  } else ghost = new Mesh(mesh.geometry, ghostMaterial);
  ghost.visible = false;
  ghost.renderOrder = 2;
  ghost.raycast = () => {};
  if (mesh.morphTargetInfluences) {
    ghost.morphTargetInfluences = mesh.morphTargetInfluences;
    ghost.morphTargetDictionary = mesh.morphTargetDictionary;
  }
  mesh.add(ghost);
  return { mesh, ghost, ghostMaterial, key, rest, frame, materials: { base } };
}

export function bodyMaterial(rig: Rig, body: Body, variant: Variant): MeshPhysicalMaterial {
  let material = body.materials[variant];
  if (!material) {
    material = body.materials[variant] = createSurface(body.key, rig.uniforms, body.rest, body.frame, variant, body.mesh instanceof InstancedMesh);
    inlay(rig.inlaid, material);
  }
  return material;
}

function inlay(inlaid: boolean, material: MeshPhysicalMaterial) {
  if (!inlaid) return;
  material.polygonOffset = true;
  material.polygonOffsetFactor = -1;
  material.polygonOffsetUnits = -2;
}

function createRig(
  inst: Instance, node: Object3D | null, pool: GeometryPool, frames: Map<BufferGeometry, Matrix4>, links: LinkTemplates | null,
): Rig | null {
  const part = PART.get(inst.partId)!;
  const uniforms = createRigUniforms(capColor(inst.partId), HOLLOW.test(inst.partId) ? 0.045 : 0);
  const group = new Group();
  group.name = `rig:${inst.id}`;
  group.matrixAutoUpdate = false;

  const bodies: Body[] = [];
  const shapes: Shape[] = [];
  const picks: Mesh[] = [];
  const box = new Box3();
  const travelling = links && chainSide(inst.id);
  let chain: ChainDrive | undefined;

  if (inst.procedural) {
    const kind = inst.partId === 'spring-outer' ? 'outer' : 'inner';
    const side = inst.side as Side;
    const place = inst.cyl ? cylinderMatrix(inst.cyl) : new Matrix4();
    const mesh = new Mesh(springGeometry(kind, side));
    mesh.applyMatrix4(place);
    mesh.morphTargetInfluences = [0];
    mesh.morphTargetDictionary = { compressed: 0 };
    group.add(mesh);
    bodies.push(createBody(mesh, 'steel_dark', place, new Matrix4(), uniforms));
    const proxy = new Mesh(springProxy(kind, side));
    proxy.applyMatrix4(place);
    proxy.visible = false;
    group.add(proxy);
    picks.push(proxy);
    box.copy(mesh.geometry.boundingBox!).applyMatrix4(place);
    shapes.push({ geometry: mesh.geometry, rest: place });
  } else {
    if (!node) return null;
    node.removeFromParent();
    group.add(node);
    group.updateMatrixWorld(true);
    const meshes: Mesh[] = [];
    node.traverse((o) => { if ((o as Mesh).isMesh) meshes.push(o as Mesh); });
    if (!meshes.length) return null;
    for (const mesh of meshes) {
      const key = (mesh.material as { name: string }).name;
      const rest = mesh.matrixWorld.clone();
      mesh.geometry = pool.share(mesh.geometry);
      box.union(mesh.geometry.boundingBox!.clone().applyMatrix4(rest));
      lazyBvh(mesh);
      shapes.push({ geometry: mesh.geometry, rest });
      picks.push(mesh);
      // A travelling chain keeps its still mesh unseen, to be picked by.
      if (travelling) {
        mesh.visible = false;
        continue;
      }
      let frame = frames.get(mesh.geometry);
      if (!frame) frames.set(mesh.geometry, (frame = rest));
      bodies.push(createBody(mesh, key, rest, frame, uniforms));
    }
    if (travelling) {
      const bounds = box.getBoundingSphere(new Sphere());
      chain = createChainDrive(links, travelling, bounds, pool);
      for (const { mesh, key, local } of chain.pieces) {
        group.add(mesh);
        // Positions come per link, so only the grain needs the mesh's own frame.
        bodies.push(createBody(mesh, key, new Matrix4(), local, uniforms));
      }
    }
  }
  // Nothing below the rig group ever moves on its own.
  group.traverse((child) => {
    if (child === group) return;
    child.updateMatrix();
    child.matrixAutoUpdate = false;
  });
  // World matrices are only recomputed when the rig moves (stage.place).
  group.updateMatrixWorld(true);

  const inlaid = INLAID.has(inst.partId);
  const rig: Rig = {
    id: inst.id, inst, part, group, bodies, shapes, chain, picks, uniforms, box,
    center: box.getCenter(new Vector3()),
    world: box.clone(),
    // A chain reaches past the middle to the intermediate shaft, but is one bank's.
    bank: inst.cyl ? CYLINDER[inst.cyl].bank : chainSide(inst.id) ?? (box.max.x <= 0.02 ? 'L' : box.min.x >= -0.02 ? 'R' : null),
    casing: isCasing(part),
    clippable: clippable(part),
    inlaid,
    tiny: box.getSize(new Vector3()).length() < 0.25,
    // A mirrored copy would be drawn inside out from a batch.
    batchable: part.motion !== 'spring' && !inst.procedural && !chain
      && bodies.every((b) => b.rest.determinant() * b.frame.determinant() > 0),
    draw: 'self',
    order: orderOf(inst),
    seg: SEGMENT_OF.get(inst.id)!,
    host: HOST_OF.get(inst.id),
    carriers: [], present: null, pull: { x: 0, v: 0 },
    amount: { x: 0, v: 0 }, spread: { x: 0, v: 0 }, hold: 0,
    offset: new Vector3(),
    size: 1,
    lay: 0, layHold: 0, layPos: new Vector3(), layShown: new Vector3(), layQuat: new Quaternion(), layBox: new Box3(),
    glow: 0, ghost: 0,
  };
  uniforms.uCut.value.setScalar(NO_CUT);
  for (const body of bodies) inlay(inlaid, body.materials.base!);
  for (const pick of picks) pick.userData.rig = rig;
  for (const body of bodies) body.mesh.userData.rig = rig;
  return rig;
}

export interface Model {
  root: Group;
  rigs: Rig[];
  byId: Map<string, Rig>;
  picks: Mesh[];
  batches: Batches;
  /** Height of the floor the parts stand over. */
  floorY: number;
  /** A cut plane just past the model: nothing is sliced. */
  farCut: number;
}

export function loadModel(url: string, onProgress: (fraction: number) => void): Promise<Model> {
  return new Promise((resolve, reject) => {
    new GLTFLoader().setMeshoptDecoder(MeshoptDecoder).load(
      url,
      (gltf) => {
        const nodes = new Map<string, Object3D>();
        for (const child of gltf.scene.children) nodes.set((child.userData.name as string) ?? child.name, child);
        const rigs: Rig[] = [];
        const pool = createGeometryPool();
        const frames = new Map<BufferGeometry, Matrix4>();
        const absent: string[] = [];
        const links = linkTemplates(nodes);
        for (const inst of INSTANCES) {
          const rig = createRig(inst, nodes.get(inst.id) ?? null, pool, frames, links);
          if (rig) rigs.push(rig);
          else absent.push(inst.id);
        }
        if (absent.length) console.warn(`The model has no mesh for ${absent.length} parts: ${absent.slice(0, 8).join(', ')}`);

        const root = new Group();
        root.name = 'engine';
        // Left on, this would recompute every part's matrix on every pass.
        root.matrixAutoUpdate = false;
        const batches = new Batches(rigs);
        root.add(batches.root);
        const bounds = new Box3();
        for (const rig of rigs) {
          root.add(rig.group);
          bounds.union(rig.box);
        }
        const byId = new Map(rigs.map((r) => [r.id, r]));
        for (const rig of rigs) {
          for (let r: Rig | undefined = rig; r; r = r.inst.carriedBy ? byId.get(r.inst.carriedBy) : undefined) rig.carriers.push(r);
        }
        resolve({
          root, rigs, batches, byId,
          picks: rigs.flatMap((r) => r.picks),
          floorY: Math.min(-1.16, bounds.min.y - 0.12),
          farCut: bounds.max.z + 0.6,
        });
      },
      (event) => {
        // The dev server and compressed hosting can omit the length.
        const total = event.total || 12e6;
        onProgress(Math.min(1, event.loaded / total));
      },
      reject,
    );
  });
}
