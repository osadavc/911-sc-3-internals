// Draws a cam chain link by link: one InstancedMesh per material of each link
// kind, moved along the path as the crank turns (see engine/chain).
import { DynamicDrawUsage, InstancedMesh, Matrix4, Mesh, type Object3D, type Sphere } from 'three';
import { CHAIN, LINK_TEMPLATES, linkMatrix } from '../engine/chain';
import type { GeometryPool } from './geometry';

/** The meshes of the inner link, outer link and joining clip. */
export type LinkTemplates = Mesh[][];

export function linkTemplates(nodes: Map<string, Object3D>): LinkTemplates | null {
  if (!CHAIN) return null;
  const templates = LINK_TEMPLATES.map((name) => {
    const meshes: Mesh[] = [];
    const node = nodes.get(name);
    node?.updateMatrixWorld(true);
    node?.traverse((o) => { if ((o as Mesh).isMesh) meshes.push(o as Mesh); });
    return meshes;
  });
  return templates.every((meshes) => meshes.length) ? templates : null;
}

interface Piece {
  mesh: InstancedMesh;
  key: string;
  /** Mesh space to link space (pins at x = 0 and x = pitch). */
  local: Matrix4;
  links: number[];
}

export interface ChainDrive {
  pieces: Piece[];
  /** Moves the links to crank angle `phi`; true if they moved. */
  travel(phi: number): boolean;
}

/** `bounds` covers the whole loop, so it holds wherever the links are. */
export function createChainDrive(templates: LinkTemplates, side: 'L' | 'R', bounds: Sphere, pool: GeometryPool): ChainDrive {
  const chain = CHAIN!;
  const all = Array.from({ length: chain.links }, (_, i) => i);
  const kinds = [all.filter((i) => i % 2 === 0), all.filter((i) => i % 2 === 1), [chain.banks[side].clipLink]];

  const pieces = templates.flatMap((meshes, kind) => meshes.map((source): Piece => {
    const mesh = new InstancedMesh(pool.share(source.geometry), source.material, kinds[kind].length);
    mesh.instanceMatrix.setUsage(DynamicDrawUsage);
    mesh.boundingSphere = bounds.clone();
    // The still mesh stands in for picking.
    mesh.raycast = () => {};
    return { mesh, key: (source.material as { name: string }).name, local: source.matrixWorld.clone(), links: kinds[kind] };
  }));

  const places = all.map(() => new Matrix4());
  const matrix = new Matrix4();
  let at = Number.NaN;

  function travel(phi: number) {
    if (Math.abs(phi - at) < 0.01) return false;
    at = phi;
    for (const i of all) linkMatrix(chain, side, i, phi, places[i]);
    for (const { mesh, local, links } of pieces) {
      links.forEach((link, n) => mesh.setMatrixAt(n, matrix.multiplyMatrices(places[link], local)));
      mesh.instanceMatrix.needsUpdate = true;
    }
    return true;
  }

  travel(0);
  return { pieces, travel };
}
