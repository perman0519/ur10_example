import { radians, type Joints } from '../robot/ur10.ts';

export const sides = ['left', 'right'] as const;
export type Side = (typeof sides)[number];
export type Both<Value> = Record<Side, Value>;
export const both = <Value>(build: (side: Side) => Value): Both<Value> => ({ left: build('left'), right: build('right') });
export const otherSide = (side: Side): Side => (side === 'left' ? 'right' : 'left');
export const prefixOf = (side: Side) => `${side}_`;

export const maxTorque = [150, 150, 150, 28, 28, 28] as const;
export const armServo = {
  stiffness: [8000, 8000, 6000, 1600, 1200, 600],
  damping: [500, 500, 320, 60, 45, 22],
} as const;

export const wheels = ['left_wheel', 'right_wheel'] as const;
export const wheel = { radius: 0.1, track: 0.403, stiffness: 2500, damping: 160, torque: 60 } as const;

const mirrored = (left: readonly number[]): Both<Joints> => {
  const [pan, lift, elbow, tilt, turn, spin] = left;
  return { left: left.map(radians), right: [180 - pan, -180 - lift, -elbow, -180 - tilt, -turn, 180 - spin].map(radians) };
};
export const readyPose = mirrored([137, -53, 122, -39, -53, 0]);
export const travelPose: Both<Joints> = {
  left: [115, 1, 91, -49, -59, 0].map(radians),
  right: [145, -182, -92, -184, 82, 180].map(radians),
};
export const viewPose = mirrored([109.7, -78.5, 76.2, 2.3, -70.3, 0]);
