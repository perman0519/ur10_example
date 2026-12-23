import { radians, type Joints } from '../robot/ur10.ts';

export const sides = ['left', 'right'] as const;
export type Side = (typeof sides)[number];
export type Both<Value> = Record<Side, Value>;
export const both = <Value>(build: (side: Side) => Value): Both<Value> => ({ left: build('left'), right: build('right') });
export const prefixOf = (side: Side) => `${side}_`;

export const maxTorque = [150, 150, 150, 28, 28, 28] as const;
export const armServo = {
  stiffness: [8000, 8000, 6000, 1600, 1200, 600],
  damping: [500, 500, 320, 60, 45, 22],
} as const;

export const wheels = ['left_wheel', 'right_wheel'] as const;
export const wheel = { radius: 0.1, track: 0.403, stiffness: 2500, damping: 160, torque: 60 } as const;

export const readyPose: Both<Joints> = {
  left: [137, -53, 122, -39, -53, 0].map(radians),
  right: [178, -58, 147, -127, 168, -180].map(radians),
};
export const travelPose: Both<Joints> = {
  left: [146, -17, 138, 16, -31, 0].map(radians),
  right: [218, -30, 145, -215, 184, -180].map(radians),
};
