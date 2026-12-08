// The studio the car stands in (see environment.ts), handed to every material.
import { useThree } from '@react-three/fiber';
import { memo, useLayoutEffect } from 'react';
import { studioEnvironment } from './environment';

export const Studio = memo(function Studio() {
  const gl = useThree((s) => s.gl);
  const scene = useThree((s) => s.scene);
  const invalidate = useThree((s) => s.invalidate);
  useLayoutEffect(() => {
    const target = studioEnvironment(gl);
    scene.environment = target.texture;
    invalidate();
    return () => {
      scene.environment = null;
      target.dispose();
    };
  }, [gl, scene, invalidate]);
  return null;
});
