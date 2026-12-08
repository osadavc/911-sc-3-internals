// The flat lay: every assembly turned face up and set out in tidy rows, with
// the car's front to the left. Rows run down the screen.
import { Matrix4, Quaternion, Vector3, type Mesh, type Object3D } from 'three';

/** Rows of piece ids; a null widens the gap between two families. */
const ROWS: (string | null)[][] = [
  // left side of the car, between its two wheels
  ['wheel_FL', null, 'headlamp_L', 'mirror_L', 'front-wing_L', 'door_L', 'rear-quarter_L', null, 'door-glass_L', 'quarter-glass_L', 'sill_L', null, 'wheel_RL'],
  // down the middle, nose to tail
  ['front-bumper', 'front-lid', null, 'windscreen', 'roof', 'rear-window', null, 'engine-lid', 'tail-lamps', 'rear-bumper'],
  ['wheel_FR', null, 'headlamp_R', 'mirror_R', 'front-wing_R', 'door_R', 'rear-quarter_R', null, 'door-glass_R', 'quarter-glass_R', 'sill_R', null, 'wheel_RR'],
  // what rides in it and what drives it
  ['fuel-tank', 'spare-wheel', null, 'dashboard', 'steering-wheel', 'shifter', 'wipers', null, 'seat_L', 'seat_R', 'rear-seats', null, 'gearbox', 'engine-block', 'intake', 'cooling', 'exhaust'],
  // running gear: front corners outside, rear corners inside, the cross pieces between
  ['disc_FL', 'caliper_FL', 'front-strut_L', 'control-arm_L', 'torsion-bar_L', null, 'disc_RL', 'caliper_RL', 'driveshaft_L', 'trailing-arm_L', 'spring-plate_L', 'rear-damper_L', null,
    'front-crossmember', 'front-antiroll', 'steering-column', 'torsion-tube', 'rear-antiroll', 'engine-mounts', null,
    'rear-damper_R', 'spring-plate_R', 'trailing-arm_R', 'driveshaft_R', 'caliper_RR', 'disc_RR', null, 'torsion-bar_R', 'control-arm_R', 'front-strut_R', 'caliper_FR', 'disc_FR'],
];

const GAP = 1.5;
const FAMILY_GAP = 3.2;
const ROW_GAP = 2.4;

export interface Piece {
  id: string;
  /** The object that is moved; its resting transform is the identity. */
  holder: Object3D;
  face: Vector3;
  top: Vector3;
}

export interface Spot {
  /** Centre of the piece in the car, and where that centre goes. */
  from: Vector3;
  to: Vector3;
  turn: Quaternion;
  /** Footprint on the floor, for pointing at it. */
  min: [number, number];
  max: [number, number];
  delay: number;
}

const FLAT_BASIS = new Matrix4().makeBasis(new Vector3(1, 0, 0), new Vector3(0, 0, -1), new Vector3(0, 1, 0));

/** The rotation that brings `face` upwards and `top` to the top of the page. */
function turnFor(face: Vector3, top: Vector3) {
  const f = face.clone().normalize();
  const t = top.clone().addScaledVector(f, -top.dot(f)).normalize();
  const r = new Vector3().crossVectors(t, f);
  const own = new Matrix4().makeBasis(r, t, f);
  return new Quaternion().setFromRotationMatrix(FLAT_BASIS.clone().multiply(own.transpose()));
}

/** Points of a piece in car coordinates (a sample is plenty for its outline). */
function points(piece: Piece, inverseRoot: Matrix4): Vector3[] {
  const out: Vector3[] = [];
  piece.holder.updateWorldMatrix(true, true);
  piece.holder.traverse((o) => {
    const mesh = o as Mesh;
    if (!mesh.isMesh || (o as { isLineSegments2?: boolean }).isLineSegments2 || o.userData.ghost) return;
    const position = mesh.geometry.getAttribute('position');
    const toCar = new Matrix4().multiplyMatrices(inverseRoot, mesh.matrixWorld);
    const step = Math.max(1, Math.floor(position.count / 900));
    for (let i = 0; i < position.count; i += step) out.push(new Vector3().fromBufferAttribute(position, i).applyMatrix4(toCar));
  });
  return out;
}

export interface Layout {
  spots: Map<string, Spot>;
  width: number;
  depth: number;
}

export function layout(pieces: Piece[], root: Object3D, portrait: boolean): Layout {
  root.updateWorldMatrix(true, true);
  const inverse = root.matrixWorld.clone().invert();
  const byId = new Map(pieces.map((p) => [p.id, p]));
  const spin = new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), portrait ? -Math.PI / 2 : 0);

  type Item = { id: string; turn: Quaternion; from: Vector3; centre: Vector3; size: Vector3; gap: number };
  const rows: Item[][] = [];
  for (const row of ROWS) {
    const items: Item[] = [];
    let family = false;
    for (const id of row) {
      if (id === null) {
        family = true;
        continue;
      }
      const piece = byId.get(id);
      if (!piece) continue;
      const cloud = points(piece, inverse);
      if (!cloud.length) continue;
      const from = new Vector3();
      const min = new Vector3(Infinity, Infinity, Infinity);
      const max = min.clone().negate();
      for (const p of cloud) {
        min.min(p);
        max.max(p);
      }
      from.addVectors(min, max).multiplyScalar(0.5);
      const turn = turnFor(piece.face, piece.top);
      min.set(Infinity, Infinity, Infinity);
      max.copy(min).negate();
      const q = new Vector3();
      for (const p of cloud) {
        q.copy(p).sub(from).applyQuaternion(turn);
        min.min(q);
        max.max(q);
      }
      items.push({
        id,
        turn,
        from,
        centre: new Vector3().addVectors(min, max).multiplyScalar(0.5),
        size: new Vector3().subVectors(max, min),
        gap: items.length === 0 ? 0 : family ? FAMILY_GAP : GAP,
      });
      family = false;
    }
    if (items.length) rows.push(items);
  }

  const widths = rows.map((r) => r.reduce((a, i) => a + i.size.x + i.gap, 0));
  const depths = rows.map((r) => Math.max(...r.map((i) => i.size.z)));
  const width = Math.max(...widths);
  const depth = depths.reduce((a, d) => a + d, 0) + ROW_GAP * (rows.length - 1);
  const spots = new Map<string, Spot>();
  let z = -depth / 2;
  rows.forEach((row, r) => {
    // spread each row to the full width, so the edges line up
    const spare = row.length > 1 ? Math.min((width - widths[r]) / (row.length - 1), 3) : 0;
    const span = widths[r] + spare * (row.length - 1);
    let x = -span / 2;
    for (const item of row) {
      x += item.gap + (item.gap ? spare : 0);
      const cx = x + item.size.x / 2;
      const cz = z + depths[r] / 2;
      x += item.size.x;
      // where the piece's own centre ends up: resting on the floor
      const to = new Vector3(cx - item.centre.x, item.size.y / 2 - item.centre.y, cz - item.centre.z);
      let min: [number, number] = [cx - item.size.x / 2, cz - item.size.z / 2];
      let max: [number, number] = [cx + item.size.x / 2, cz + item.size.z / 2];
      const turn = item.turn.clone();
      if (portrait) {
        to.applyQuaternion(spin);
        turn.premultiply(spin);
        const a = new Vector3(min[0], 0, min[1]).applyQuaternion(spin);
        const b = new Vector3(max[0], 0, max[1]).applyQuaternion(spin);
        min = [Math.min(a.x, b.x), Math.min(a.z, b.z)];
        max = [Math.max(a.x, b.x), Math.max(a.z, b.z)];
      }
      const delay = ((cx + width / 2) / width) * 0.22 + (r / rows.length) * 0.16;
      spots.set(item.id, { from: item.from, to, turn, min, max, delay });
    }
    z += depths[r] + ROW_GAP;
  });
  return portrait ? { spots, width: depth, depth: width } : { spots, width, depth };
}

/** Names for the pieces, shown when you point at one. */
export function pieceName(id: string): string {
  const side = id.endsWith('_L') ? 'Left ' : id.endsWith('_R') ? 'Right ' : '';
  const corner: Record<string, string> = { FL: 'Front left ', FR: 'Front right ', RL: 'Rear left ', RR: 'Rear right ' };
  const [base, tag] = id.split('_');
  const names: Record<string, string> = {
    'front-lid': 'Front lid', 'engine-lid': 'Engine lid and grille', roof: 'Roof', 'front-wing': 'front wing',
    door: 'door', 'rear-quarter': 'rear quarter', sill: 'sill', windscreen: 'Windscreen', 'rear-window': 'Rear window',
    'door-glass': 'door window', 'quarter-glass': 'quarter window', headlamp: 'headlamp', 'tail-lamps': 'Tail lamps',
    'front-bumper': 'Front bumper', 'rear-bumper': 'Rear bumper', mirror: 'mirror', wipers: 'Wipers',
    gearbox: 'Five-speed transaxle', 'engine-block': 'Engine, 3.0 litre flat six', exhaust: 'Exhaust and heat exchangers',
    intake: 'Intake and fuel injection', cooling: 'Cooling fan and shrouds', 'engine-mounts': 'Engine mounts',
    'torsion-tube': 'Rear torsion bar tube', 'rear-antiroll': 'Rear anti-roll bar', 'front-crossmember': 'Crossmember and steering rack',
    'front-antiroll': 'Front anti-roll bar', 'steering-column': 'Steering column', 'fuel-tank': 'Fuel tank',
    'spare-wheel': 'Collapsible spare', 'trailing-arm': 'trailing arm', 'spring-plate': 'spring plate',
    'rear-damper': 'rear damper', 'front-strut': 'front strut', 'control-arm': 'control arm', 'torsion-bar': 'front torsion bar',
    seat: 'seat', 'rear-seats': 'Rear seats', dashboard: 'Dashboard and five dials', 'steering-wheel': 'Steering wheel',
    shifter: 'Gear lever and shift rod', wheel: 'wheel', disc: 'brake disc', caliper: 'caliper', driveshaft: 'drive shaft',
  };
  const name = names[base] ?? base;
  const prefix = tag && corner[tag] ? corner[tag] : side;
  const text = prefix + name;
  return text.charAt(0).toUpperCase() + text.slice(1);
}
