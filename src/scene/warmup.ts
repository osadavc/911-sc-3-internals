// One of each surface in each of its forms, drawn behind the loading screen so
// that hovering, slicing or fading something later never stalls on a compile.
import { Group, InstancedMesh, Matrix4, Mesh, Vector2, Vector4, type Material } from 'three';
import { NO_CUT } from './materials';
import { bodyMaterial, type Body, type Model } from './model';
import type { OutlineEffect } from './outline';
import { LAYER_OUTLINE } from './theme';

export function createWarmup(model: Model, outline: OutlineEffect): Group {
  const group = new Group();
  const seen = new Set<string>();
  const add = (body: Body, material: Material) => {
    // Instancing is its own shader program.
    let mesh: Mesh;
    if (body.mesh instanceof InstancedMesh) {
      const one = new InstancedMesh(body.mesh.geometry, material, 1);
      one.setMatrixAt(0, new Matrix4());
      mesh = one;
    } else mesh = new Mesh(body.mesh.geometry, material);
    mesh.matrixAutoUpdate = false;
    mesh.matrix.copy(body.rest);
    mesh.frustumCulled = false;
    mesh.morphTargetInfluences = body.mesh.morphTargetInfluences;
    mesh.morphTargetDictionary = body.mesh.morphTargetDictionary;
    group.add(mesh);
    return mesh;
  };
  for (const rig of model.rigs) {
    for (const body of rig.bodies) {
      const key = `${body.key} ${rig.part.motion === 'spring'} ${!!rig.chain}`;
      if (seen.has(key)) continue;
      seen.add(key);
      for (const variant of ['base', 'fade', 'cut'] as const) add(body, bodyMaterial(rig, body, variant));
      add(body, body.ghostMaterial);
      const marked = add(body, body.mesh.material as Material);
      marked.layers.enable(LAYER_OUTLINE);
      Object.assign(marked.userData, { channel: new Vector4(), cut: new Vector2(NO_CUT, NO_CUT), rest: body.rest });
      outline.register(marked);
    }
  }
  return group;
}
