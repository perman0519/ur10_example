import { ease } from '../planning/smooth.ts';

export type Pose2 = readonly [x: number, y: number, heading: number];
export type Point2 = readonly [x: number, y: number];

export const startPose: Pose2 = [-3.6, -1.5, 0];
export const dockPose: Pose2 = [0, 0, 0];
export const waypoints: readonly Point2[] = [[-3.6, -1.5], [-2.55, -1.5], [-1.5, 0], [0, 0]];
export const cornerReach = 0.85;
export const dockLength = 0.55;

export const limits = { speed: 0.85, turn: 0.75, acceleration: 0.5, dock: 0.2, smoothing: 0.4 } as const;
const spacing = 0.005;
const tick = 0.01;

export interface Track {
  poses: Pose2[];
  bends: number[];
  length: number;
}

export interface Reference {
  pose: Pose2;
  speed: number;
  turn: number;
  travelled: number;
}

export const wrap = (angle: number) => angle - 2 * Math.PI * Math.round(angle / (2 * Math.PI));

export function smoothTrack(points: readonly Point2[], reach: number): Track {
  const headings = points.slice(1).map(([x, y], index) => Math.atan2(y - points[index][1], x - points[index][0]));
  const pieces: { length: number; bend: number }[] = [];
  let used = 0;
  headings.forEach((heading, index) => {
    const whole = Math.hypot(points[index + 1][0] - points[index][0], points[index + 1][1] - points[index][1]);
    const bend = index + 1 < headings.length ? wrap(headings[index + 1] - heading) : 0;
    const next = bend === 0 ? 0 : reach;
    const straight = whole - used - next;
    if (straight < -1e-9) throw new Error('the corners of the route overlap');
    pieces.push({ length: straight, bend: 0 });
    if (bend !== 0) {
      let chord = 0;
      const parts = 400;
      for (let part = 0; part < parts; ++part) chord += Math.cos(bend * (ease((part + 0.5) / parts) - 0.5)) / parts;
      pieces.push({ length: (2 * reach * Math.cos(bend / 2)) / chord, bend });
    }
    used = next;
  });

  let [x, y] = points[0];
  let heading = headings[0];
  const poses: Pose2[] = [[x, y, heading]];
  const bends = [0];
  for (const { length, bend } of pieces) {
    const count = Math.max(1, Math.round(length / spacing));
    const from = heading;
    for (let index = 1; index <= count; ++index) {
      const middle = from + bend * ease((index - 0.5) / count);
      x += (Math.cos(middle) * length) / count;
      y += (Math.sin(middle) * length) / count;
      heading = from + bend * ease(index / count);
      poses.push([x, y, heading]);
      const u = index / count;
      bends.push((bend * 30 * u * u * (1 - u) * (1 - u)) / length);
    }
  }
  return { poses, bends, length: pieces.reduce((sum, piece) => sum + piece.length, 0) };
}

export function timeTrack({ poses, bends, length }: Track, docking: number): Reference[] {
  const step = length / (poses.length - 1);
  const speeds = bends.map((bend, index) =>
    Math.min(index * step > length - docking ? limits.dock : limits.speed, limits.turn / Math.max(Math.abs(bend), 1e-6)));
  const gain = 2 * limits.acceleration * step;
  speeds[0] = speeds[speeds.length - 1] = 0;
  for (let index = 1; index < speeds.length; ++index) speeds[index] = Math.min(speeds[index], Math.sqrt(speeds[index - 1] ** 2 + gain));
  for (let index = speeds.length - 2; index >= 0; --index) speeds[index] = Math.min(speeds[index], Math.sqrt(speeds[index + 1] ** 2 + gain));

  const plain: number[] = [];
  let [segment, inside] = [0, 0];
  while (segment < poses.length - 1) {
    plain.push(segment * step + inside);
    let left = tick;
    while (left > 0 && segment < poses.length - 1) {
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
  const travelled: number[] = [];
  for (let index = 0; index < plain.length + window; ++index) {
    sum += at(index) - at(index - window);
    travelled.push(sum / window);
  }
  return travelled.map((distance, index) => {
    const speed = index === 0 || index === travelled.length - 1 ? 0 : (travelled[index + 1] - travelled[index - 1]) / (2 * tick);
    const place = Math.min(distance / step, poses.length - 1 - 1e-9);
    const [from, part] = [Math.floor(place), place % 1];
    const [a, b] = [poses[from], poses[from + 1]];
    const mix = (axis: number) => a[axis] + (b[axis] - a[axis]) * part;
    return { pose: [mix(0), mix(1), mix(2)], speed, turn: speed * (bends[from] + (bends[from + 1] - bends[from]) * part), travelled: distance };
  });
}

export const referenceAt = (references: readonly Reference[], time: number): Reference => {
  const place = Math.min(Math.max(time / tick, 0), references.length - 1);
  const index = Math.min(Math.floor(place), references.length - 2);
  const [a, b, part] = [references[index], references[index + 1], place - index];
  const mix = (from: number, to: number) => from + (to - from) * part;
  return {
    pose: [mix(a.pose[0], b.pose[0]), mix(a.pose[1], b.pose[1]), mix(a.pose[2], b.pose[2])],
    speed: mix(a.speed, b.speed), turn: mix(a.turn, b.turn), travelled: mix(a.travelled, b.travelled),
  };
};

export const lasting = (references: readonly Reference[]) => (references.length - 1) * tick;
