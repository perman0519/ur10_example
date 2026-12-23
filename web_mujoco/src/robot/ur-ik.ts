import type { ArmPoses } from './arm-ik.ts';
import type { Vec3 } from './math.ts';

export interface UrSizes {
  d1: number;
  a2: number;
  a3: number;
  d4: number;
  d5: number;
  d6: number;
}

export const ur7e: UrSizes = { d1: 0.1625, a2: -0.425, a3: -0.3922, d4: 0.1333, d5: 0.0997, d6: 0.0996 };

const wrapped = (angle: number) => angle - 2 * Math.PI * Math.round(angle / (2 * Math.PI));

export const urPoses = ({ d1, a2, a3, d4, d5, d6 }: UrSizes): ArmPoses => (position, rotation) => {
  const result: number[][] = [];
  const [x, y, z] = [0, 1, 2].map((axis) => position[axis] - d6 * rotation[3 * axis + 2]);
  const radius = Math.hypot(x, y);
  if (radius < d4) return result;
  for (const side of [1, -1]) {
    const q1 = Math.atan2(y, x) + side * Math.acos(d4 / radius) + Math.PI / 2;
    const [s1, c1] = [Math.sin(q1), Math.cos(q1)];
    const cosine5 = (position[0] * s1 - position[1] * c1 - d4) / d6;
    if (Math.abs(cosine5) > 1) continue;
    const inPlane = ([px, py, pz]: Vec3): Vec3 => [px * c1 + py * s1, pz, px * s1 - py * c1];
    for (const flip of [1, -1]) {
      const q5 = flip * Math.acos(cosine5);
      const s5 = Math.sin(q5);
      if (Math.abs(s5) < 1e-4) continue;
      const q6 = Math.atan2((-rotation[1] * s1 + rotation[4] * c1) / s5, (rotation[0] * s1 - rotation[3] * c1) / s5);
      const [s6, c6] = [Math.sin(q6), Math.cos(q6)];
      const across = [0, 1, 2].map((row) => s6 * rotation[3 * row] + c6 * rotation[3 * row + 1]) as Vec3;
      const forearm = inPlane(across);
      const [ex, ey] = inPlane([x, y, z - d1]);
      const reachX = ex + d5 * forearm[0];
      const reachY = ey + d5 * forearm[1];
      const reach = Math.hypot(reachX, reachY);
      const cosine3 = (reach * reach - a2 * a2 - a3 * a3) / (2 * a2 * a3);
      if (Math.abs(cosine3) > 1) continue;
      const total = Math.atan2(-forearm[0], forearm[1]);
      for (const bend of [1, -1]) {
        const q3 = bend * Math.acos(cosine3);
        const q2 = -Math.atan2(reachY, -reachX) + Math.asin((a3 * Math.sin(q3)) / reach);
        result.push([q1, q2, q3, total - q2 - q3, q5, q6].map(wrapped));
      }
    }
  }
  return result;
};
