// Puts car.glb and the engine together and moves them: the glass scan, the
// engine drop, the lid, running, and the flat lay.
import {
  Group, Mesh, PlaneGeometry, Quaternion, ShaderMaterial, Vector2, Vector3,
  type LineSegments, type Material, type MeshPhysicalMaterial, type Object3D, type WebGLRenderer,
} from 'three';
import type { LineMaterial } from 'three/examples/jsm/lines/LineMaterial.js';
import spec from '../generated/car.json';
import { useCar } from '../store';
import type { Assembly, EngineParts } from './engine';
import { layout, type Layout, type Piece } from './flatlay';
import { fatLines, lineSet, type LineSet } from './lines';
import { ghostMaterials, scanned, setPaint, shellMaterials, solidMaterials, wipe } from './materials';
import { Shadow } from './shadow';

/** Node groups that make up the shell: painted, or glass. */
const SHELL = new Set(['body', 'glass', 'bumpers', 'lamps', 'details']);
/** Groups that fade to a faint outline when the shell is glass. */
const QUIET = new Set(['cabin', 'floor', 'front']);

const ease = (t: number) => t * t * t * (t * (t * 6 - 15) + 10);
const clamp = (t: number) => Math.min(1, Math.max(0, t));
const span = (a: number, b: number, t: number) => ease(clamp((t - a) / (b - a)));
const damp = (from: number, to: number, rate: number, dt: number) => from + (to - from) * (1 - Math.exp(-rate * dt));
const towards = (from: number, to: number, step: number) => (from < to ? Math.min(to, from + step) : Math.max(to, from - step));

/** How the drop is choreographed, as the car sits on a lift. */
export function dropPose(d: number) {
  return {
    lift: 6.4 * span(0.02, 0.46, d),
    lower: 1.12 * span(0.3, 0.64, d),
    back: 16.5 * span(0.56, 1, d),
  };
}

function hoverPlate() {
  const size = new Vector2(1, 1);
  const material = new ShaderMaterial({
    uniforms: { uSize: { value: size } },
    vertexShader: 'varying vec2 vUv; void main() { vUv = uv; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0); }',
    fragmentShader: /* glsl */ `
      uniform vec2 uSize;
      varying vec2 vUv;
      void main() {
        float r = 0.7;
        vec2 q = abs((vUv - 0.5) * uSize) - uSize * 0.5 + r;
        float d = length(max(q, 0.0)) + min(max(q.x, q.y), 0.0) - r;
        float a = 1.0 - smoothstep(-fwidth(d), 0.0, d);
        gl_FragColor = vec4(0.0, 0.0, 0.01, a * 0.05);
      }
    `,
    transparent: true,
    depthWrite: false,
  });
  const mesh = new Mesh(new PlaneGeometry(1, 1), material);
  mesh.rotation.x = -Math.PI / 2;
  mesh.renderOrder = -2;
  mesh.visible = false;
  return { mesh, size };
}

export class CarRig {
  readonly root = new Group();
  private body = new Group();
  private drive = new Group();
  private pieces: Piece[] = [];
  private shell = shellMaterials();
  private solid = solidMaterials();
  private ghost = ghostMaterials();
  private soft = new Map<string, Material>();
  private paintMeshes: Object3D[] = [];
  private ghostMeshes: Object3D[] = [];
  private liners: Object3D[] = [];
  private spinners: { pivot: Group; axis: 'x' | 'z'; ratio: number }[] = [];
  private lidPivot: Group | null = null;
  private fixed: Object3D[] = [];
  private plate = hoverPlate();
  private lines: { shut: LineSet; crease: LineSet } = { shut: lineSet(), crease: lineSet() };
  readonly triangles: number;

  // eased values
  private glass = 1;
  private flat = 0;
  private lid = 0;
  private speed = 0;
  private angle = 0;
  private clock = 0;

  private laid: Layout | null = null;
  private portrait = false;

  private carShadow = new Shadow({ x: 0, z: 0.7, width: 32, depth: 58 }, 384);
  private contactShadow = new Shadow({ x: 0, z: 0.7, width: 24, depth: 34 }, 512);
  private driveShadow = new Shadow({ x: 0, z: spec.engine[2] - 1, width: 16, depth: 22 }, 256);
  private flatShadow: Shadow | null = null;
  readonly shadows = new Group();

  constructor(car: Object3D, engine: EngineParts) {
    this.root.add(this.body, this.drive, this.shadows);
    this.shadows.add(this.carShadow.mesh, this.contactShadow.mesh, this.driveShadow.mesh);
    let triangles = engine.triangles;
    const hinge = new Vector3().fromArray(spec.lidHinge);

    for (const node of [...car.children]) {
      const { group, face, top, pivot } = node.userData as { group: string; face: number[]; top: number[]; pivot?: number[] };
      const id = node.name;
      const holder = new Group();
      holder.name = id;
      let into: Object3D = holder;
      const around = id === 'engine-lid' ? hinge : pivot ? new Vector3().fromArray(pivot) : null;
      if (around) {
        const turn = new Group();
        turn.position.copy(around);
        const back = new Group();
        back.position.copy(around).negate();
        turn.add(back);
        holder.add(turn);
        into = back;
        if (id === 'engine-lid') this.lidPivot = turn;
        else this.spinners.push({ pivot: turn, axis: 'x', ratio: 1 });
      }
      into.add(node);
      triangles += this.dress(node, group, id);
      (group === 'drive' && !id.startsWith('driveshaft') ? this.drive : this.body).add(holder);
      if (group === 'floor' || id === 'strut-mounts') this.fixed.push(holder);
      else this.pieces.push({ id, holder, face: new Vector3().fromArray(face), top: new Vector3().fromArray(top) });
    }

    for (const [name, assembly] of Object.entries(engine.groups) as [Assembly, Group][]) {
      if (!assembly.children.length) continue;
      const holder = new Group();
      holder.name = name;
      const place = new Group();
      place.position.fromArray(spec.engine);
      place.add(assembly);
      holder.add(place);
      this.drive.add(holder);
      this.pieces.push({ id: name, holder, face: new Vector3(0, 1, 0), top: new Vector3(1, 0, 0) });
    }
    for (const s of engine.spinners) this.spinners.push({ pivot: s.pivot, axis: 'z', ratio: -s.ratio * 1.3 });
    this.shadows.add(this.plate.mesh);
    // the tail lamp strip stands up the page so its row stays short
    const strip = this.pieces.find((p) => p.id === 'tail-lamps');
    if (strip) strip.top.set(1, 0, 0);
    this.triangles = Math.round(triangles);
  }

  /** Give a node's meshes their materials; shell parts also get glass copies. */
  private dress(node: Object3D, group: string, id: string): number {
    const shell = SHELL.has(group);
    const found: Mesh[] = [];
    const lines: LineSegments[] = [];
    node.traverse((o) => {
      if ((o as Mesh).isMesh) found.push(o as Mesh);
      else if ((o as LineSegments).isLineSegments) lines.push(o as LineSegments);
    });
    let triangles = 0;
    for (const mesh of found) {
      const name = (mesh.material as Material).name;
      triangles += (mesh.geometry.index?.count ?? 0) / 3;
      if (shell) {
        // mirror glass is plain chrome, so it stays dark when the lamps light
        const key = name === 'reflector' && id.startsWith('mirror') ? 'chrome' : name;
        mesh.material = this.shell[key as keyof ReturnType<typeof shellMaterials>] ?? this.solid[key];
        if (name === 'glass' || name === 'lens') mesh.renderOrder = 2;
        this.paintMeshes.push(mesh);
        if (name === 'liner') this.liners.push(mesh);
        const kind = name === 'paint' ? this.ghost.shell : name === 'glass' ? this.ghost.window : null;
        // the rear bumper's fog lamp gets no glass copy: its overrider has none, so it would float
        const tinted = (name === 'lens_red' && id !== 'rear-bumper') || name === 'lens_amber' || name === 'lens';
        if (kind || tinted) {
          const pair = kind ?? this.tinted(name);
          for (const [material, order] of [[pair.back, 4], [this.ghost.prepass, 5], [pair.front, 6]] as const) {
            const copy = new Mesh(mesh.geometry, material);
            copy.position.copy(mesh.position);
            copy.quaternion.copy(mesh.quaternion);
            copy.scale.copy(mesh.scale);
            copy.renderOrder = order;
            copy.userData.ghost = true;
            mesh.parent!.add(copy);
            this.ghostMeshes.push(copy);
          }
        }
      } else if (QUIET.has(group)) {
        mesh.material = this.softened(name);
        this.paintMeshes.push(mesh);
        const copy = new Mesh(mesh.geometry, group === 'floor' ? this.ghost.floor : this.ghost.interior);
        copy.position.copy(mesh.position);
        copy.quaternion.copy(mesh.quaternion);
        copy.scale.copy(mesh.scale);
        copy.renderOrder = 1;
        copy.userData.ghost = true;
        mesh.parent!.add(copy);
        this.ghostMeshes.push(copy);
      } else {
        mesh.material = this.solid[name] ?? this.solid.steel;
      }
    }
    for (const line of lines) {
      const crease = (line.material as Material).name === 'crease';
      const set = crease ? this.lines.crease : this.lines.shut;
      const parent = line.parent!;
      parent.add(fatLines(line, set.back), fatLines(line, set.front));
      parent.remove(line);
    }
    return triangles;
  }

  private tints = new Map<string, ReturnType<typeof ghostMaterials>['shell']>();
  private tinted(name: string) {
    let pair = this.tints.get(name);
    if (!pair) {
      const fresh = ghostMaterials().shell;
      const [tint, rim, base] =
        name === 'lens_red' ? ['#d0453b', '#8f1d17', 0.2] : name === 'lens_amber' ? ['#e59a3a', '#a85f0c', 0.34] : ['#c5d3de', '#44566b', 0.1];
      for (const m of [fresh.back, fresh.front]) {
        m.uniforms.uTint.value.set(tint as string);
        m.uniforms.uRim.value.set(rim as string);
        m.uniforms.uBase.value = base;
      }
      this.tints.set(name, (pair = fresh));
    }
    return pair;
  }

  /** A copy of a solid material that the scan removes. */
  private softened(name: string): Material {
    let m = this.soft.get(name);
    if (!m) {
      m = scanned((this.solid[name] ?? this.solid.steel).clone() as MeshPhysicalMaterial);
      this.soft.set(name, m);
    }
    return m;
  }

  get flatLayout() {
    return this.laid;
  }

  /** Recompute the flat lay (once, and when the screen turns). */
  arrange(portrait: boolean, gl: WebGLRenderer) {
    if (this.laid && this.portrait === portrait) return this.laid;
    this.portrait = portrait;
    const saved = this.save();
    this.laid = layout(this.pieces, this.root, portrait);
    // bake the shadow of everything laid out
    this.pose(1);
    this.root.updateWorldMatrix(true, true);
    const { width, depth } = this.laid;
    this.flatShadow?.dispose();
    this.flatShadow?.mesh.removeFromParent();
    this.flatShadow = new Shadow({ x: 0, z: 0, width: width + 6, depth: depth + 6 }, 2048);
    const casting = this.solidMeshes(this.pieces.map((p) => p.holder)).filter((m) => !this.liners.includes(m));
    this.flatShadow.bake(gl, casting, 0.9);
    this.flatShadow.mesh.material.opacity = 0;
    this.flatShadow.mesh.position.x += 0.28;
    this.flatShadow.mesh.position.z += 0.34;
    this.shadows.add(this.flatShadow.mesh);
    this.restore(saved);
    return this.laid;
  }

  private save() {
    const saved = this.pieces.map((p) => [p.holder.position.clone(), p.holder.quaternion.clone()] as const);
    for (const p of this.pieces) {
      p.holder.position.set(0, 0, 0);
      p.holder.quaternion.identity();
    }
    const state = {
      saved,
      body: this.body.position.clone(),
      drive: this.drive.position.clone(),
      at: this.root.position.clone(),
      scale: this.root.scale.x,
      lid: this.lidPivot?.rotation.x ?? 0,
    };
    this.body.position.set(0, 0, 0);
    this.drive.position.set(0, 0, 0);
    this.root.position.set(0, 0, 0);
    this.root.scale.setScalar(1);
    if (this.lidPivot) this.lidPivot.rotation.x = 0;
    return state;
  }

  private restore(state: ReturnType<CarRig['save']>) {
    this.pieces.forEach((p, i) => {
      p.holder.position.copy(state.saved[i][0]);
      p.holder.quaternion.copy(state.saved[i][1]);
    });
    this.body.position.copy(state.body);
    this.drive.position.copy(state.drive);
    this.root.position.copy(state.at);
    this.root.scale.setScalar(state.scale);
    if (this.lidPivot) this.lidPivot.rotation.x = state.lid;
  }

  private solidMeshes(roots: Object3D[]) {
    const out: Object3D[] = [];
    for (const root of roots) {
      root.traverse((o) => {
        const mesh = o as Mesh;
        if (!mesh.isMesh || o.userData.ghost || (o as { isLineSegments2?: boolean }).isLineSegments2) return;
        out.push(o);
      });
    }
    return out;
  }

  bakeShadows(gl: WebGLRenderer) {
    this.root.updateWorldMatrix(true, true);
    this.carShadow.bake(gl, this.solidMeshes([this.body]), 3.4);
    const wheels = this.pieces.filter((p) => p.id.startsWith('wheel_')).map((p) => p.holder);
    this.contactShadow.bake(gl, this.solidMeshes(wheels), 0.7, 0.9);
    this.driveShadow.bake(gl, this.solidMeshes([this.drive]), 1.6);
  }

  private pose(f: number) {
    if (!this.laid) return;
    const turn = new Quaternion();
    const centre = new Vector3();
    for (const piece of this.pieces) {
      const spot = this.laid.spots.get(piece.id);
      if (!spot) continue;
      const k = ease(clamp((f - spot.delay) / (1 - 0.38)));
      turn.identity().slerp(spot.turn, k);
      centre.lerpVectors(spot.from, spot.to, k);
      centre.y += Math.sin(Math.PI * k) * 4;
      piece.holder.quaternion.copy(turn);
      piece.holder.position.copy(spot.from).applyQuaternion(turn).negate().add(centre);
    }
  }

  /** One frame. Returns true while anything is still moving. */
  update(dt: number, resolution: { width: number; height: number }) {
    const s = useCar.getState();
    this.clock += dt;

    if (s.dropTo !== null) {
      const next = towards(s.drop, s.dropTo, dt / 3.6);
      useCar.setState({ drop: next, dropTo: next === s.dropTo ? null : s.dropTo });
    }
    const drop = useCar.getState().drop;
    // paint first, then take it apart; put it together, then go back to glass
    const flatTo = s.flat && drop === 0 && this.glass === 0 ? 1 : 0;
    this.flat = towards(this.flat, flatTo, dt / 1.7);
    const glassTo = s.look === 'glass' && !s.flat && this.flat === 0 ? 1 : 0;
    this.glass = towards(this.glass, glassTo, dt / (s.flat ? 0.45 : 0.95));
    this.lid = damp(this.lid, s.lid ? 1 : 0, 5, dt);
    this.speed = damp(this.speed, s.run ? 1 : 0, s.run ? 1.6 : 2.4, dt);
    if (this.speed < 0.002) this.speed = 0;

    // the scan between paint and glass runs nose to tail
    const g = ease(this.glass);
    const scale = this.root.scale.z;
    const z = this.glass <= 0 ? -1000 : this.glass >= 1 ? 1000 : this.root.position.z + scale * (spec.nose - 1.5 + (spec.tail - spec.nose + 3) * g);
    wipe.uWipe.value = z;
    wipe.uEdge.value = this.glass > 0 && this.glass < 1 ? 0.85 : 0;
    for (const m of this.paintMeshes) m.visible = this.glass < 1;
    for (const m of this.ghostMeshes) m.visible = this.glass > 0;
    for (const m of this.liners) m.visible = this.glass < 0.5 && this.flat < 0.15;
    for (const o of this.fixed) o.visible = this.flat < 0.08;
    setPaint(this.shell.paint as MeshPhysicalMaterial, s.paint, 1 - Math.exp(-9 * dt));

    // feature lines
    const flat = ease(this.flat);
    const set = (m: LineMaterial, opacity: number) => {
      m.opacity = opacity;
      m.visible = opacity > 0.004;
      m.resolution.set(resolution.width, resolution.height);
    };
    // On paint the shut gaps are real openings in the mesh, so no stroke is drawn.
    set(this.lines.shut.front, 0.82 * g + 0.26 * flat);
    set(this.lines.shut.back, 0.13 * g);
    set(this.lines.crease.front, 0.5 * g);
    set(this.lines.crease.back, 0.07 * g);

    // the drop
    const pose = dropPose(drop);
    this.body.position.y = pose.lift;
    const shake = this.speed * 0.006;
    this.drive.position.set(Math.sin(this.clock * 67) * shake, -pose.lower + Math.sin(this.clock * 83) * shake, pose.back);

    // lid and running gear
    if (this.lidPivot) this.lidPivot.rotation.x = -1.08 * this.lid * (1 - flat);
    this.angle -= this.speed * dt * Math.PI * 2 * 0.85;
    for (const spinner of this.spinners) spinner.pivot.rotation[spinner.axis] = this.angle * spinner.ratio;
    const lit = this.speed;
    this.shell.lens.emissiveIntensity = 0.6 * lit;
    this.shell.reflector.emissiveIntensity = 0.9 * lit;
    this.shell.lens_red.emissiveIntensity = 0.3 * lit;

    this.pose(this.flat);

    // a soft card under the piece being pointed at
    const spot = s.hovered && this.flat === 1 ? this.laid?.spots.get(s.hovered) : undefined;
    this.plate.mesh.visible = !!spot;
    if (spot) {
      const w = spot.max[0] - spot.min[0] + 1;
      const d = spot.max[1] - spot.min[1] + 1;
      this.plate.mesh.position.set((spot.min[0] + spot.max[0]) / 2, 0.005, (spot.min[1] + spot.max[1]) / 2);
      this.plate.mesh.scale.set(w, d, 1);
      this.plate.size.set(w, d);
    }

    // shadows
    const lifted = pose.lift / 6.4;
    this.carShadow.mesh.material.opacity = (0.25 - 0.11 * g - 0.08 * lifted) * (1 - flat);
    this.carShadow.mesh.scale.setScalar(1 + 0.06 * lifted);
    this.contactShadow.mesh.material.opacity = 0.62 * clamp(1 - lifted * 4) * (1 - flat);
    this.driveShadow.mesh.material.opacity = Math.max(0.34 * lifted, 0.22 * (1 - g)) * (1 - flat);
    this.driveShadow.mesh.position.z = this.driveShadow.bounds.z + pose.back;
    if (this.flatShadow) this.flatShadow.mesh.material.opacity = 0.24 * clamp((this.flat - 0.88) / 0.12);

    return (
      s.dropTo !== null || this.glass !== glassTo || (this.flat > 0 && this.flat < 1) || (s.flat && this.flat < 1) ||
      (!s.flat && s.look === 'glass' && this.glass < 1) || this.speed > 0 ||
      Math.abs(this.lid - (s.lid ? 1 : 0)) > 0.001
    );
  }

  get flatness() {
    return this.flat;
  }

  /** The piece lying under a point of the floor, in the flat lay. */
  pieceAt(x: number, z: number): string | null {
    if (!this.laid || this.flat < 1) return null;
    for (const [id, spot] of this.laid.spots) {
      if (x >= spot.min[0] - 0.3 && x <= spot.max[0] + 0.3 && z >= spot.min[1] - 0.3 && z <= spot.max[1] + 0.3) return id;
    }
    return null;
  }

  dispose() {
    this.contactShadow.dispose();
    this.carShadow.dispose();
    this.driveShadow.dispose();
    this.flatShadow?.dispose();
  }
}
