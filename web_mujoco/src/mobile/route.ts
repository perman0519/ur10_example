import { easeTime, sweep } from '../planning/smooth.ts';

export type Pose2 = readonly [x: number, y: number, heading: number];
export type Point2 = readonly [x: number, y: number];

export const startPose: Pose2 = [-3.6, -1.5, 0];
export const dockPose: Pose2 = [0, 0, 0];
export const dockLength = 0.3;
const entry = dockPose[0] - dockLength;
export const waypoints: readonly Point2[] = [[startPose[0], startPose[1]], [entry, startPose[1]], [entry, dockPose[1]], [dockPose[0], dockPose[1]]];

const limits = { speed: 0.85, turn: 0.9, acceleration: 0.5, dock: 0.2, smoothing: 0.4 } as const;
const spacing = 0.005;
const tick = 0.01;

export interface Leg {
  from: Point2;
  heading: number;
  length: number;
}

export interface Reference {
  pose: Pose2;
  speed: number;
  turn: number;
  travelled: number;
}

export const wrap = (angle: number) => angle - 2 * Math.PI * Math.round(angle / (2 * Math.PI));

export const legsThrough = (points: readonly Point2[]): Leg[] => points.slice(1).map(([x, y], index) => {
  const from = points[index];
  return { from, heading: Math.atan2(y - from[1], x - from[0]), length: Math.hypot(x - from[0], y - from[1]) };
});

const along = ({ from: [x, y], heading }: Leg, distance: number): Pose2 => [x + distance * Math.cos(heading), y + distance * Math.sin(heading), heading];

export const route = legsThrough(waypoints);
export const routeLength = route.reduce((sum, { length }) => sum + length, 0);
export const routePoses = route.map((leg) => {
  const count = Math.round(leg.length / spacing);
  return Array.from({ length: count + 1 }, (_, index) => along(leg, (index * leg.length) / count));
});

function distances(length: number, slow: number): number[] {
  const count = Math.round(length / spacing);
  const step = length / count;
  const speeds = Array.from({ length: count + 1 }, (_, index): number => (index === 0 || index === count ? 0 : index * step > length - slow ? limits.dock : limits.speed));
  const gain = 2 * limits.acceleration * step;
  for (let index = 1; index <= count; ++index) speeds[index] = Math.min(speeds[index], Math.sqrt(speeds[index - 1] ** 2 + gain));
  for (let index = count - 1; index >= 0; --index) speeds[index] = Math.min(speeds[index], Math.sqrt(speeds[index + 1] ** 2 + gain));

  const plain: number[] = [];
  let [segment, inside] = [0, 0];
  while (segment < count) {
    plain.push(segment * step + inside);
    let left = tick;
    while (left > 0 && segment < count) {
      const average = Math.max((speeds[segment] + speeds[segment + 1]) / 2, 1e-3);
      const need = (step - inside) / average;
      if (need > left) {
        inside += average * left;
        left = 0;
      } else {
        left -= need;
        inside = 0;
        ++segment;
      }
    }
  }
  const window = Math.round(limits.smoothing / tick);
  const at = (index: number) => (index < 0 ? 0 : index >= plain.length ? length : plain[index]);
  let sum = 0;
  return Array.from({ length: plain.length + window }, (_, index) => (sum += at(index) - at(index - window)) / window);
}

const rate = (values: readonly number[], index: number) => (index === 0 || index === values.length - 1 ? 0 : (values[index + 1] - values[index - 1]) / (2 * tick));

export function driveLeg(leg: Leg, slow: number, before = 0): Reference[] {
  const travelled = distances(leg.length, slow);
  return travelled.map((distance, index) => ({ pose: along(leg, distance), speed: rate(travelled, index), turn: 0, travelled: before + distance }));
}

function turnOnSpot([x, y]: Point2, from: number, to: number, travelled: number): Reference[] {
  const angle = wrap(to - from);
  const headings = [0, ...sweep(easeTime(Math.abs(angle), limits.turn, 0), tick)].map((part) => from + angle * part);
  return headings.map((heading, index) => ({ pose: [x, y, heading], speed: 0, turn: rate(headings, index), travelled }));
}

export function driveRoute(legs: readonly Leg[], docking: number): Reference[] {
  let before = 0;
  return legs.flatMap((leg, index) => {
    const turning = index === 0 ? [] : turnOnSpot(leg.from, legs[index - 1].heading, leg.heading, before);
    const driving = driveLeg(leg, index === legs.length - 1 ? docking : 0, before);
    before += leg.length;
    return [...turning, ...driving];
  });
}

export const referenceAt = (references: readonly Reference[], time: number): Reference => {
  const place = Math.min(Math.max(time / tick, 0), references.length - 1);
  const index = Math.min(Math.floor(place), references.length - 2);
  const [a, b, part] = [references[index], references[index + 1], place - index];
  const mix = (from: number, to: number) => from + (to - from) * part;
  return {
    pose: [mix(a.pose[0], b.pose[0]), mix(a.pose[1], b.pose[1]), a.pose[2] + wrap(b.pose[2] - a.pose[2]) * part],
    speed: mix(a.speed, b.speed), turn: mix(a.turn, b.turn), travelled: mix(a.travelled, b.travelled),
  };
};

export const lasting = (references: readonly Reference[]) => (references.length - 1) * tick;
