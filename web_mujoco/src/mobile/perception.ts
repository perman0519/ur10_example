import layout from '../../mjcf/mobile.json' with { type: 'json' };
import sizes from '../../mjcf/parts.json' with { type: 'json' };
import { add, dot, multiply, norm, rotate, rotateBack, scale, solveLinear, subtract, type Mat3, type Vec3 } from '../robot/math.ts';
import type { Pose } from './planning-arms.ts';
import { kindFor, kinds, plateThickness, radiusOf, type Kind } from './plates.ts';
import type { Side } from './robot.ts';
import { cameraNames, depthCamera, type CameraName } from './sensors.ts';

export interface DepthPicture extends Pose {
  depth: ArrayLike<number>;
}
export type Pictures = Record<CameraName, DepthPicture>;

export interface Eyes {
  look: () => { pictures: Pictures | null };
}

export interface FoundPlate {
  kind: Kind;
  pose: Pose;
  quality: number;
}

export type SlotState = 'free' | 'plate' | 'foam' | 'unknown';

interface Cloud {
  eye: Vec3;
  points: number[];
}

const { width, height, depthFov } = depthCamera;
const halfTall = Math.tan((depthFov * Math.PI) / 360);
const halfWide = (halfTall * width) / height;
const { crate, rack: { pin } } = sizes;
const [rackX, rackY, rackTop] = layout.rack.position;
const holeOf: Record<Kind, number> = { disc: sizes.disc.inner / 2, ring: sizes.ring.inner / 2 };
const halfThick = plateThickness / 2;

const pinTop = rackTop + pin.height;
const besidePin = 0.009;
const rackRoom = { across: 0.186, along: layout.rack.length / 2 + 0.03, low: 0.02, high: sizes.ring.outer + 0.04 };
const bin = 0.004;
const peak = { points: 30, apart: 0.03, reach: 0.02 };
const gates = [0.016, 0.016, 0.012, 0.009, 0.007, 0.006, 0.006, 0.006];
const soft = 0.003;
const axialPull = 0.15;
const leanPull = 0.3;
const close = 0.007;
const goodEnough = 0.55;

const slotPitch = (crate.width - 2 * crate.wall) / crate.slots;
const slotAcross = (index: number) => slotPitch * (index - (crate.slots - 1) / 2);
const [wallX, wallY] = [crate.length / 2 - crate.wall, crate.width / 2 - crate.wall];
const rimTop = crate.height + sizes.rim.above;
const foamTop = crate.wall + sizes.foam.spacer;
const boxGates = [0.014, 0.012, 0.009, 0.007, 0.005, 0.005];
const slotMiddle = 0.0085;
const raised = { low: foamTop + 0.008, high: crate.dividerTop + 0.012 };
const enough = 25;

const turned = (angle: number): Mat3 => [Math.cos(angle), -Math.sin(angle), 0, Math.sin(angle), Math.cos(angle), 0, 0, 0, 1];

function cloudIn({ depth, position, rotation: r }: DepthPicture, low: Vec3, high: Vec3): Cloud {
  const points: number[] = [];
  for (let row = 0; row < height; ++row) for (let col = 0; col < width; ++col) {
    const z = depth[row * width + col] / 1000;
    if (z === 0) continue;
    const a = ((2 * (col + 0.5)) / width - 1) * halfWide * z;
    const b = (1 - (2 * (row + 0.5)) / height) * halfTall * z;
    const x = position[0] + r[0] * a + r[1] * b - r[2] * z;
    const y = position[1] + r[3] * a + r[4] * b - r[5] * z;
    const up = position[2] + r[6] * a + r[7] * b - r[8] * z;
    if (x > low[0] && x < high[0] && y > low[1] && y < high[1] && up > low[2] && up < high[2]) points.push(x, y, up);
  }
  return { eye: position, points };
}

function seenAt(picture: DepthPicture, point: Vec3): { expected: number; measured: number; at: Vec3 } | null {
  const [a, b, c] = rotateBack(picture.rotation, subtract(point, picture.position));
  if (c > -depthCamera.nearest) return null;
  const col = Math.floor(((a / -c / halfWide + 1) * width) / 2);
  const row = Math.floor(((1 - b / -c / halfTall) * height) / 2);
  if (col < 0 || col >= width || row < 0 || row >= height) return null;
  const measured = picture.depth[row * width + col] / 1000;
  if (!measured) return null;
  const ray: Vec3 = [((2 * (col + 0.5)) / width - 1) * halfWide * measured, (1 - (2 * (row + 0.5)) / height) * halfTall * measured, -measured];
  return { expected: -c, measured, at: add(picture.position, rotate(picture.rotation, ray)) };
}

const unit = (v: Vec3): Vec3 => scale(v, 1 / norm(v));
export const standing = (centre: Vec3, normal: Vec3): Pose => {
  const [x, y, z] = normal;
  const along = unit([y, -x, 0]);
  return { position: centre, rotation: [along[0], y * along[2] - z * along[1], x, along[1], z * along[0] - x * along[2], y, along[2], x * along[1] - y * along[0], z] };
};

interface Fit {
  centre: Vec3;
  normal: Vec3;
}

function fitPlate(clouds: readonly Cloud[], kind: Kind, start: Fit): Fit {
  const [outer, inner] = [radiusOf(kind), holeOf[kind]];
  let { centre, normal } = start;
  for (const gate of gates) {
    const first = unit([normal[1], -normal[0], 0]);
    const second: Vec3 = [normal[1] * first[2] - normal[2] * first[1], normal[2] * first[0] - normal[0] * first[2], normal[0] * first[1] - normal[1] * first[0]];
    const square = Array.from({ length: 5 }, () => [0, 0, 0, 0, 0]);
    const right = [0, 0, 0, 0, 0];
    const learn = (jacobian: number[], residual: number, weight: number) => {
      for (let i = 0; i < 5; ++i) {
        right[i] -= weight * jacobian[i] * residual;
        for (let j = 0; j < 5; ++j) square[i][j] += weight * jacobian[i] * jacobian[j];
      }
    };
    for (const { eye, points } of clouds) {
      const beside = dot(subtract(eye, centre), normal);
      const facing = Math.sign(beside);
      for (let index = 0; index < points.length; index += 3) {
        const v: Vec3 = [points[index] - centre[0], points[index + 1] - centre[1], points[index + 2] - centre[2]];
        const off = dot(v, normal);
        if (Math.abs(off) > halfThick + gate) continue;
        const flat = subtract(v, scale(normal, off));
        const reach = norm(flat);
        if (reach > outer + gate || reach < inner - gate) continue;
        const out = scale(flat, 1 / reach);
        const outward = dot(subtract(eye, centre), out) > reach;
        const edge = outward ? outer : inner;
        const face = Math.abs(beside) > halfThick ? Math.hypot(off - facing * halfThick, Math.max(0, reach - outer, inner - reach)) : Infinity;
        const rim = edge ? Math.hypot(reach - edge, Math.max(0, Math.abs(off) - halfThick)) : Infinity;
        const distance = Math.min(face, rim);
        if (distance > gate) continue;
        const weight = 1 / (1 + (distance / soft) ** 2);
        const lean = [dot(v, first), dot(v, second)];
        const across = [-normal[0], -normal[1], -normal[2], ...lean];
        if (face <= rim) learn(across, off - facing * halfThick, weight);
        else {
          learn([-out[0], -out[1], -out[2], (-off * lean[0]) / reach, (-off * lean[1]) / reach], reach - edge, weight);
          learn(across, off, weight * axialPull);
        }
      }
    }
    const lean = [dot(start.normal, first), dot(start.normal, second)];
    for (let i = 0; i < 5; ++i) square[i][i] += i < 3 ? 1 : leanPull;
    lean.forEach((value, index) => (right[3 + index] += leanPull * value));
    const [x, y, z, a, b] = solveLinear(square, right);
    centre = add(centre, [x, y, z]);
    normal = unit(add(normal, add(scale(first, a), scale(second, b))));
  }
  return { centre, normal };
}

const onPlate = ([x, y, z]: Vec3, kind: Kind) => {
  const reach = Math.hypot(x, y);
  return Math.abs(z) < halfThick + close && reach < radiusOf(kind) + close && reach > holeOf[kind] - close;
};

function compare(pictures: readonly DepthPicture[], kind: Kind, { position, rotation }: Pose, above: number): { matched: number; through: number } {
  const [outer, inner] = [radiusOf(kind), holeOf[kind]];
  const result = { matched: 0, through: 0 };
  for (const picture of pictures) {
    const eye = rotateBack(rotation, subtract(picture.position, position));
    const face = Math.sign(eye[2]) * halfThick;
    for (let turn = 0; turn < 240; ++turn) {
      const [c, s] = [Math.cos((turn * Math.PI) / 120), Math.sin((turn * Math.PI) / 120)];
      const samples: Vec3[] = eye[0] * c + eye[1] * s > outer ? [[outer * c, outer * s, 0]] : [];
      if (turn % 2 === 0) for (let ring = 0.5; ring < 6; ++ring) {
        const reach = inner + ((outer - inner) * ring) / 6;
        samples.push([reach * c, reach * s, face]);
      }
      for (const sample of samples) {
        const point = add(position, rotate(rotation, sample));
        if (point[2] < above) continue;
        const seen = seenAt(picture, point);
        if (!seen) continue;
        if (onPlate(rotateBack(rotation, subtract(seen.at, position)), kind)) ++result.matched;
        else if (seen.measured > seen.expected + close) ++result.through;
      }
    }
  }
  return result;
}

export function isGone(pictures: Pictures, kind: Kind, pose: Pose): boolean {
  const { matched, through } = compare(cameraNames.map((name) => pictures[name]), kind, pose, pinTop);
  return through > enough && through > 3 * matched;
}

export function* findPlates(pictures: Pictures): Generator<void, FoundPlate[]> {
  const views = cameraNames.map((name) => pictures[name]);
  const low: Vec3 = [rackX - rackRoom.across, rackY - rackRoom.along, rackTop + rackRoom.low];
  const high: Vec3 = [rackX + rackRoom.across, rackY + rackRoom.along, rackTop + rackRoom.high];
  const clouds: Cloud[] = [];
  for (const picture of views) {
    const cloud = cloudIn(picture, low, high);
    const { points } = cloud;
    const kept: number[] = [];
    for (let index = 0; index < points.length; index += 3) {
      const [x, y, z] = [points[index], points[index + 1], points[index + 2]];
      if (z < pinTop + 0.005 && kinds.some((kind) => Math.abs(Math.abs(x - rackX) - pin.offset[kind]) < besidePin)) continue;
      kept.push(x, y, z);
    }
    clouds.push({ ...cloud, points: kept });
    yield;
  }

  const bins = new Array<number>(Math.ceil((2 * rackRoom.along) / bin)).fill(0);
  for (const { points } of clouds) for (let index = 0; index < points.length; index += 3)
    if (points[index + 2] > pinTop + 0.006) ++bins[Math.floor((points[index + 1] - low[1]) / bin)];
  const smooth = bins.map((count, index) => (bins[index - 1] ?? 0) + count + (bins[index + 1] ?? 0));
  const peaks: number[] = [];
  for (const index of smooth.map((_, at) => at).sort((a, b) => smooth[b] - smooth[a])) {
    if (smooth[index] < peak.points) break;
    const y = low[1] + (index + 0.5) * bin;
    if (peaks.every((other) => Math.abs(other - y) > peak.apart)) peaks.push(y);
  }

  const found: FoundPlate[] = [];
  for (const y of peaks) {
    const near = clouds.map(({ eye, points }) => {
      const kept: number[] = [];
      for (let index = 0; index < points.length; index += 3) if (Math.abs(points[index + 1] - y) < peak.reach) kept.push(points[index], points[index + 1], points[index + 2]);
      return { eye, points: kept };
    });
    const heights = near.flatMap(({ points }) => points.filter((_, index) => index % 3 === 2)).sort((a, b) => b - a);
    const top = heights[Math.floor(heights.length * 0.01)];
    let best: FoundPlate | null = null;
    for (const kind of kinds) {
      const { centre, normal } = fitPlate(near, kind, { centre: [rackX, y, top - radiusOf(kind)], normal: [0, 1, 0] });
      const pose = standing([centre[0], centre[1], Math.max(centre[2], rackTop + radiusOf(kind))], normal);
      const { matched, through } = compare(views, kind, pose, pinTop + 0.006);
      let [explained, all] = [0, 0];
      for (const { points } of near) for (let index = 0; index < points.length; index += 3) {
        ++all;
        if (onPlate(rotateBack(pose.rotation, subtract([points[index], points[index + 1], points[index + 2]], pose.position)), kind)) ++explained;
      }
      const quality = matched < enough ? 0 : (matched / (matched + through)) * (explained / all);
      if (quality > goodEnough && quality > (best?.quality ?? 0)) best = { kind, pose, quality };
      yield;
    }
    if (best) found.push(best);
  }
  return found.sort((a, b) => a.pose.position[1] - b.pose.position[1]);
}

export function* findBox(picture: DepthPicture, nominal: Pose): Generator<void, Pose | null> {
  const reach = Math.hypot(crate.length, crate.width) / 2 + 0.03;
  const { position } = nominal;
  const { points } = cloudIn(picture, [position[0] - reach, position[1] - reach, position[2] + raised.low], [position[0] + reach, position[1] + reach, position[2] + rimTop + 0.02]);
  let pose = nominal;
  for (const gate of boxGates) {
    yield;
    const square = Array.from({ length: 4 }, () => [0, 0, 0, 0]);
    const right = [0, 0, 0, 0];
    const used = [0, 0, 0];
    for (let index = 0; index < points.length; index += 3) {
      const [x, y, z] = rotateBack(pose.rotation, subtract([points[index], points[index + 1], points[index + 2]], pose.position));
      const [a, b] = [Math.abs(x) - wallX, Math.abs(y) - wallY];
      const outside = Math.max(a, b);
      const upright = z < rimTop - 0.004;
      const surfaces: [axis: number, distance: number, jacobian: number[]][] = [
        [0, upright && b < 0 ? a : Infinity, [-Math.sign(x), 0, 0, Math.sign(x) * y]],
        [1, upright && a < 0 ? b : Infinity, [0, -Math.sign(y), 0, -Math.sign(y) * x]],
        [2, outside > 0 && outside < crate.wall + sizes.rim.reach ? z - rimTop : Infinity, [0, 0, -1, 0]],
      ];
      const [axis, distance, jacobian] = surfaces.reduce((best, each) => (Math.abs(each[1]) < Math.abs(best[1]) ? each : best));
      if (Math.abs(distance) > gate) continue;
      ++used[axis];
      const weight = 1 / (1 + (distance / soft) ** 2);
      for (let i = 0; i < 4; ++i) {
        right[i] -= weight * jacobian[i] * distance;
        for (let j = 0; j < 4; ++j) square[i][j] += weight * jacobian[i] * jacobian[j];
      }
    }
    if (used.some((count) => count < enough)) return null;
    const [x, y, z, angle] = solveLinear(square, right);
    pose = { position: add(pose.position, rotate(pose.rotation, [x, y, z])), rotation: multiply(pose.rotation, turned(angle)) };
  }
  return pose;
}

export function* lookIntoSlots(pictures: Pictures, side: Side, box: Pose): Generator<void, SlotState[]> {
  const views = [pictures[side], pictures.head];
  const radius = radiusOf(kindFor(side));
  const states: SlotState[] = [];
  for (let index = 0; index < crate.slots; ++index) {
    yield;
    const middle = slotAcross(index);
    const count = { plate: 0, through: 0, foam: 0, deeper: 0 };
    for (const picture of views) for (let x = -0.1; x < 0.101; x += 0.004) {
      const look = (z: number) => {
        const seen = seenAt(picture, add(box.position, rotate(box.rotation, [x, middle, z])));
        return seen && { behind: seen.measured - seen.expected, at: rotateBack(box.rotation, subtract(seen.at, box.position)) };
      };
      const top = crate.dividerTop - radius + Math.sqrt(radius ** 2 - x ** 2);
      for (let z = raised.low + 0.004; z < top - 0.002; z += 0.006) {
        const seen = look(z);
        if (!seen) continue;
        const [along, across, up] = seen.at;
        if (Math.abs(across - middle) < slotMiddle && Math.abs(along) < wallX && up > raised.low && up < raised.high) ++count.plate;
        else if (seen.behind > 0.004) ++count.through;
      }
      const foam = look(foamTop);
      if (foam && Math.abs(foam.behind) < close) ++count.foam;
      else if (foam && foam.behind > 0) ++count.deeper;
    }
    const { plate, through, foam, deeper } = count;
    if (plate > enough && plate > through / 3) states.push('plate');
    else if (foam > 10 && foam > 2 * deeper) states.push('foam');
    else states.push(through > enough && plate < through / 10 ? 'free' : 'unknown');
  }
  return states;
}

export const slotMouth = (box: Pose, index: number): Vec3[] => {
  const [x, y] = [wallX - 0.012, slotPitch / 2 - 0.004];
  const corners = [[-x, -y], [x, -y], [x, y], [-x, y]];
  return Array.from({ length: 41 }, (_, step) => {
    const [from, to, part] = [corners[Math.floor(step / 10) % 4], corners[(Math.floor(step / 10) + 1) % 4], (step % 10) / 10];
    return add(box.position, rotate(box.rotation, [from[0] + (to[0] - from[0]) * part, slotAcross(index) + from[1] + (to[1] - from[1]) * part, crate.dividerTop]));
  });
};
export const slotPoint = (box: Pose, index: number, bed: number): Pose => ({ position: add(box.position, rotate(box.rotation, [0, slotAcross(index), bed])), rotation: box.rotation });
