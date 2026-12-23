import type { Vec3 } from '../robot/math.ts';

export const cameraNames = ['head', 'left', 'right'] as const;
export type CameraName = (typeof cameraNames)[number];
export const cameraId = (name: CameraName) => `${name}_camera`;

export const depthCamera = { width: 424, height: 240, rate: 30, depthFov: 58, colorFov: 42, nearest: 0.105, farthest: 10 } as const;

const onHand: Vec3 = [-0.044, -0.005, 0.1125];
export const mounts: Record<CameraName, { body: string; position: Vec3 }> = {
  head: { body: 'head_camera', position: [0, 0, 0] },
  left: { body: 'left_rg2_base', position: onHand },
  right: { body: 'right_rg2_base', position: onHand },
};
export const mountTurn = [0, Math.SQRT1_2, -Math.SQRT1_2, 0] as const;
