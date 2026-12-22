import type { Joints } from '../robot/ur10.ts';

export type Path = Joints[];
export const checkStep = (2 * Math.PI) / 180;

export interface Sample {
  joints: number[];
  velocity: number[];
}

function velocityAt(path: Path, step: number, index: number): number[] {
  if (index <= 0 || index >= path.length - 1) return path[0].map(() => 0);
  return path[index].map((_, joint) => (path[index + 1][joint] - path[index - 1][joint]) / (2 * step));
}

function hermite(path: Path, step: number, segment: number, s: number): Sample {
  const from = path[segment - 1];
  const to = path[segment];
  const leaving = velocityAt(path, step, segment - 1);
  const arriving = velocityAt(path, step, segment);
  const s2 = s * s;
  const s3 = s2 * s;
  return {
    joints: from.map((_, j) =>
      (2 * s3 - 3 * s2 + 1) * from[j] + (s3 - 2 * s2 + s) * step * leaving[j] +
      (3 * s2 - 2 * s3) * to[j] + (s3 - s2) * step * arriving[j]),
    velocity: from.map((_, j) =>
      ((6 * s2 - 6 * s) * (from[j] - to[j])) / step + (3 * s2 - 4 * s + 1) * leaving[j] + (3 * s2 - 2 * s) * arriving[j]),
  };
}

export const duration = (path: Path, step: number) => (path.length - 1) * step;

export function segmentAt(path: Path, step: number, time: number): number {
  return Math.min(Math.max(Math.ceil(time / step - 1e-9), 1), path.length - 1);
}

export function sampleAt(path: Path, step: number, time: number): Sample {
  if (path.length < 2) return { joints: [...path[0]], velocity: path[0].map(() => 0) };
  const segment = segmentAt(path, step, time);
  return hermite(path, step, segment, Math.min(Math.max(time / step - (segment - 1), 0), 1));
}

export function interpolate(path: Path, step: number): { joints: number[]; point: number }[] {
  const result = [{ joints: [...path[0]], point: 0 }];
  for (let point = 1; point < path.length; ++point) {
    const largest = Math.max(...path[point].map((value, joint) => Math.abs(value - path[point - 1][joint])));
    const count = Math.max(1, Math.ceil(largest / checkStep));
    for (let sample = 1; sample <= count; ++sample)
      result.push({ joints: hermite(path, step, point, sample / count).joints, point });
  }
  return result;
}
