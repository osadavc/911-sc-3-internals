// The photo studio, built entirely in code: a white product sweep, with
// softboxes for highlights and black flags so metal keeps its contrast.
import { Environment, Lightformer } from '@react-three/drei';
import { memo, useMemo } from 'react';
import { BufferAttribute, BufferGeometry, Color, Mesh, ShaderMaterial } from 'three';
import { BACKGROUND, forDisplay } from './theme';

/** The flat page behind everything, matching the interface exactly. */
export function createBackdrop() {
  const geometry = new BufferGeometry();
  geometry.setAttribute('position', new BufferAttribute(new Float32Array([-1, -1, 0, 3, -1, 0, -1, 3, 0]), 3));
  const material = new ShaderMaterial({
    uniforms: { uColor: { value: forDisplay(BACKGROUND) } },
    vertexShader: /* glsl */ `
      void main() { gl_Position = vec4(position.xy, 1.0, 1.0); }
    `,
    fragmentShader: /* glsl */ `
      uniform vec3 uColor;
      void main() { gl_FragColor = vec4(uColor, 1.0); }
    `,
    depthTest: false,
    depthWrite: false,
  });
  const mesh = new Mesh(geometry, material);
  mesh.frustumCulled = false;
  mesh.renderOrder = -1000;
  mesh.raycast = () => {};
  return mesh;
}

type Card = { at: [number, number, number]; size: [number, number]; light: number };

/** `light` is the card's brightness: above 1 is a softbox, near 0 a black flag. */
const CARDS: Card[] = [
  // Overhead softbox.
  { at: [0, 7, 1], size: [10, 6], light: 1.4 },
  // Narrow strips give cylinders and fins a long crisp highlight.
  { at: [-6, 2, 5], size: [0.8, 9], light: 2.6 },
  { at: [7.5, 2, 0.5], size: [1.2, 8], light: 2 },
  // Black flags: what makes polished and machined metal read on white.
  { at: [-9, 0.5, 0.5], size: [3.6, 12], light: 0.02 },
  { at: [8, 0, 5.5], size: [2.4, 12], light: 0.04 },
  { at: [0, -1.9, 9], size: [18, 1.5], light: 0.14 },
  { at: [3.5, 0, -9], size: [3.5, 10], light: 0.03 },
  { at: [-5, 0.5, -7], size: [1.6, 10], light: 0.08 },
  // Rim from behind, a soft front fill, and the bounce off a white table.
  { at: [-1, 4, -8], size: [7, 1.4], light: 2 },
  { at: [2, 3, 9], size: [7, 2.6], light: 1.25 },
  { at: [0, -7, 0], size: [14, 14], light: 0.85 },
];

export const Studio = memo(function Studio() {
  const room = useMemo(() => new Color().setRGB(0.36, 0.355, 0.36), []);
  return (
    <Environment resolution={512} frames={1} environmentIntensity={1.1}>
      <color attach="background" args={[room]} />
      {CARDS.map((card, i) => (
        <Lightformer key={i} form="rect" color="#ffffff" intensity={card.light} position={card.at} scale={[card.size[0], card.size[1], 1]} target={[0, 0, 0]} />
      ))}
    </Environment>
  );
});
