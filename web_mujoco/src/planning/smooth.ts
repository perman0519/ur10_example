import { add, norm, scale, type Vec3 } from '../robot/math.ts';
import type { Joints } from '../robot/ur10.ts';
import type { Path } from './spline.ts';

const peak = 1.875;

export function ease(u: number): number {
  const x = Math.min(Math.max(u, 0), 1);
  return x ** 3 * (10 - 15 * x + 6 * x ** 2);
}

export function easeMoment(progress: number): number {
  let [low, high] = [0, 1];
  for (let i = 0; i < 30; ++i) {
    const u = (low + high) / 2;
    if (ease(u) < progress) low = u;
    else high = u;
  }
  return low;
}

export const easeTime = (distance: number, topSpeed: number, shortest: number) => Math.max(shortest, (peak * distance) / topSpeed);

export const biggestTurn = (from: Joints, to: Joints) => Math.max(...from.map((value, joint) => Math.abs(to[joint] - value)));

export function sweep(seconds: number, step: number): number[] {
  const count = Math.max(2, Math.round(seconds / step));
  return Array.from({ length: count }, (_, index) => ease((index + 1) / count));
}

export const turn = (from: Joints, to: Joints, seconds: number, step: number): Path =>
  sweep(seconds, step).map((x) => from.map((value, joint) => value + (to[joint] - value) * x));

export function join(path: Path, next: Path, overlap: number) {
  const corner = path.at(-1)!;
  const shared = Math.min(overlap, next.length, path.length - 1);
  const first = path.length - shared;
  next.forEach((joints, index) => {
    const running = path[first + index] ?? corner;
    path[first + index] = joints.map((value, joint) => running[joint] + value - corner[joint]);
  });
}

export interface Glide {
  at: number;
  seconds: number;
  by: Vec3;
}

export const glide = (at: number, by: Vec3, topSpeed: number, shortest: number): Glide =>
  ({ at, by, seconds: easeTime(norm(by), topSpeed, shortest) });

export const glideTo = (from: Vec3, glides: Glide[], time: number): Vec3 =>
  glides.reduce((point, { at, seconds, by }) => add(point, scale(by, ease((time - at) / seconds))), from);

export const topJointSpeed = (path: Path, step: number) =>
  Math.max(0, ...path.slice(1).map((joints, index) => biggestTurn(path[index], joints))) / step;
