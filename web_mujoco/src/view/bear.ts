import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { objectKind, type BearKind, type BearName } from '../sim/scene.ts';
import { addShells, beadMaterial, furMaterial, knitMaterial } from './fabric.ts';
import type { Pinch } from './pinch.ts';

type Point = [number, number, number];
type Paint = (point: THREE.Vector3) => THREE.Color;

const middle = 75;
const colour = (hex: number) => new THREE.Color(hex);
const [cream, white] = [colour(0xe9dac8), colour(0xeee8df)];
const looks: Record<BearKind, { coat: THREE.Color; muzzle: THREE.Color; lean: number }> = {
  bear_brown: { coat: colour(0xc0906a), muzzle: cream, lean: 1 },
  bear_white: { coat: colour(0xc9bfb2), muzzle: colour(0xcdb08c), lean: -1 },
};
const wool = colour(0xfffaf0).multiplyScalar(1.4);
const [pink, red, green, brown, black] = [colour(0xf08f8c), colour(0xc41f2a), colour(0x17774a), colour(0x5b3019), colour(0x0b0a0a)];
const vector = (point: Point) => new THREE.Vector3(...point);

function finish(geometry: THREE.BufferGeometry, paint: Paint, pile = 0): THREE.BufferGeometry {
  const { position } = geometry.attributes;
  const colours = new Float32Array(3 * position.count);
  const point = new THREE.Vector3();
  for (let index = 0; index < position.count; ++index) paint(point.fromBufferAttribute(position, index)).toArray(colours, 3 * index);
  geometry.setAttribute('color', new THREE.BufferAttribute(colours, 3));
  geometry.setAttribute('pile', new THREE.BufferAttribute(new Float32Array(position.count).fill(pile / 1000), 1));
  return geometry.translate(0, 0, -middle).scale(1e-3, 1e-3, 1e-3);
}

function ball(centre: Point, radii: Point, detail: number, turn: Point = [0, 0, 0]): THREE.BufferGeometry {
  return new THREE.SphereGeometry(1, detail, Math.round(detail * 0.7)).rotateX(Math.PI / 2).applyMatrix4(
    new THREE.Matrix4().compose(vector(centre), new THREE.Quaternion().setFromEuler(new THREE.Euler(...turn)), vector(radii)));
}

const blush = (coat: THREE.Color): Paint => (point) => {
  const near = Math.hypot(Math.abs(point.x) - 20.5, point.y + 15, point.z - 83.5);
  return coat.clone().lerp(pink, 0.75 * (1 - THREE.MathUtils.smoothstep(near, 1.5, 5.5)));
};

const knot: Point = [1, -20.5, 64];
const tails: Point[][] = [
  [knot, [-7, -23, 59], [-15, -23.5, 49], [-20, -23, 38]],
  [knot, [9, -23, 60], [17, -23, 51], [21.5, -22.5, 41]],
];
const hatTip = (lean: number): Point => [4 * lean, 6, 142.4];

function fur(name: BearKind): THREE.BufferGeometry {
  const { coat, muzzle, lean } = looks[name];
  const plain = (shade: THREE.Color): Paint => () => shade;
  const both = (make: (side: number) => THREE.BufferGeometry) => [1, -1].map(make);
  return mergeGeometries([
    finish(ball([0, 0, 89], [27.5, 22.5, 22.5], 36), blush(coat), 3),
    ...both((side) => finish(ball([side * 23.5, 2, 106], [8, 4.5, 8], 18), plain(coat), 2.6)),
    finish(ball([0, -16.5, 81.5], [12.5, 10, 10], 24), plain(muzzle), 1.7),
    finish(ball([0, 0.5, 45], [18, 15, 24], 26), plain(coat), 3),
    ...both((side) => finish(ball([side * 23.5, -2, 48], [6.5, 6.5, 14.5], 18, [0, -side * 0.42, 0]), plain(coat), 2.8)),
    ...both((side) => finish(ball([side * 9.5, -1.5, 16], [8.5, 11, 13.5], 20), plain(coat), 2.6)),
    ...tails.map((path) => finish(ball(path.at(-1)!, [4.6, 4.6, 4.6], 14), plain(white), 2)),
    finish(ball(hatTip(lean), [5.2, 5.2, 5.2], 16), plain(white), 2.4),
  ]);
}

interface Row {
  centre: THREE.Vector3;
  side: THREE.Vector3;
  out: THREE.Vector3;
  shade: THREE.Color;
}

function tube(rows: Row[], around: number, shape: (angle: number, row: number) => [number, number], stitches: [number, number], closed = false): THREE.BufferGeometry {
  const positions: number[] = [];
  const uvs: number[] = [];
  const colours: number[] = [];
  const index: number[] = [];
  let along = 0;
  rows.forEach(({ centre, side, out, shade }, row) => {
    if (row) along += centre.distanceTo(rows[row - 1].centre);
    for (let step = 0; step <= around; ++step) {
      const [a, b] = shape((2 * Math.PI * step) / around, row);
      positions.push(...centre.clone().addScaledVector(side, a).addScaledVector(out, b).toArray());
      uvs.push((step / around) * stitches[0], along / stitches[1]);
      colours.push(shade.r, shade.g, shade.b);
      if (!row || step === around) continue;
      const here = row * (around + 1) + step;
      const before = here - around - 1;
      index.push(before, before + 1, here, before + 1, here + 1, here);
    }
  });
  if (!closed)
    for (const row of [0, rows.length - 1]) {
      const first = row * (around + 1);
      for (let step = 1; step < around - 1; ++step) index.push(...(row ? [first, first + step, first + step + 1] : [first, first + step + 1, first + step]));
    }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.setAttribute('uv', new THREE.Float32BufferAttribute(uvs, 2));
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colours, 3));
  geometry.setIndex(index);
  geometry.computeVertexNormals();
  return geometry.translate(0, 0, -middle).scale(1e-3, 1e-3, 1e-3);
}

function striped(at: (part: number) => Omit<Row, 'shade'>, stripes: number, steps: number): Row[] {
  return Array.from({ length: stripes }, (_, stripe) =>
    Array.from({ length: steps + 1 }, (_, step) => ({ ...at((stripe + step / steps) / stripes), shade: stripe % 2 ? green : red }))).flat();
}

const flat = (width: number, thickness: number) => (angle: number): [number, number] => {
  const [c, s] = [Math.cos(angle), Math.sin(angle)];
  return [(width / 2) * Math.sign(c) * Math.abs(c) ** 0.6, (thickness / 2) * Math.sign(s) * Math.abs(s) ** 0.8];
};

function scarf(): THREE.BufferGeometry[] {
  const loop = striped((part) => {
    const angle = 2 * Math.PI * part - Math.PI / 2;
    const [c, s] = [Math.cos(angle), Math.sin(angle)];
    const out = new THREE.Vector3(c / 21, s / 18.5, 0).normalize();
    return { centre: vector([21 * c, 18.5 * s, 66.5 + 1.5 * s]), side: new THREE.Vector3(0, 0, 1).addScaledVector(out, -0.3).normalize(), out };
  }, 14, 5);
  const hanging = tails.map((path) => {
    const curve = new THREE.CatmullRomCurve3(path.map(vector));
    const out = new THREE.Vector3(0, -1, 0);
    return striped((part) => ({ centre: curve.getPointAt(part), side: new THREE.Vector3().crossVectors(curve.getTangentAt(part), out).normalize(), out }), 5, 4);
  });
  return [
    tube(loop, 20, flat(12.5, 5.5), [16, 1.7], true),
    ...hanging.map((rows) => tube(rows, 18, flat(11, 4), [14, 1.7])),
    tube([-5, -4, -1.5, 1.5, 4, 5].map((x) => ({
      centre: vector([knot[0] + x, knot[1] - 1.5, knot[2]]), side: new THREE.Vector3(0, 0, 1), out: new THREE.Vector3(0, -1, 0), shade: red,
    })), 18, (angle, row) => flat([8, 11, 12.5, 12.5, 11, 8][row], [3, 6, 7, 7, 6, 3][row])(angle), [14, 1.7]),
  ];
}

function hat(lean: number): THREE.BufferGeometry[] {
  const [across, back] = [new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0)];
  const ribs = 26;
  const profile: [number, number][] = [[106, 12.5], [106.3, 14.8], [108, 16], [111, 16.5], [115, 16.5], [119, 16.1], [121.5, 15.2], [122.6, 13.4], [122.4, 11.5]];
  const cuff = profile.map(([z]) => ({ centre: vector([0, 1, z]), side: across, out: back, shade: wool }));
  const curve = new THREE.CatmullRomCurve3(([[0, 1, 119], [0.3 * lean, 1.5, 126], [2 * lean, 3, 133], hatTip(lean)] as Point[]).map(vector));
  const steps = 14;
  const cone = Array.from({ length: steps + 1 }, (_, step) => ({ centre: curve.getPointAt(step / steps), side: across, out: back, shade: red }));
  return [
    tube(cuff, ribs * 6, (angle, row) => {
      const radius = profile[row][1] + (row > 0 && row < 8 ? 0.7 * Math.cos(ribs * angle) : 0);
      return [radius * Math.cos(angle), radius * Math.sin(angle)];
    }, [ribs, 2], true),
    tube(cone, 40, (angle, row) => {
      const part = row / steps;
      const radius = (14 * (1 - part) ** 0.8 + 2.4 * part) * (1 + 0.05 * Math.sin(3 * angle + 9 * part) * Math.sin(Math.PI * part));
      return [radius * Math.cos(angle), radius * Math.sin(angle)];
    }, [34, 1.8], true),
  ];
}

function beads(): THREE.BufferGeometry {
  const nose = (centre: Point, radii: Point) => finish(ball(centre, radii, 16), () => brown);
  return mergeGeometries([
    ...[1, -1].map((side) => finish(ball([side * 11.5, -23, 92], [2.5, 2, 2.7], 18), () => black)),
    nose([0, -27.6, 85.6], [3.4, 1.7, 2.3]),
    nose([0, -28, 81.5], [0.8, 0.8, 4]),
  ]);
}

export function buildBear(name: BearName, pinch: Pinch): THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>[] {
  const kind = objectKind(name) as BearKind;
  const body = new THREE.Mesh(fur(kind), furMaterial(pinch));
  addShells(body);
  return [body, new THREE.Mesh(mergeGeometries([...scarf(), ...hat(looks[kind].lean)]), knitMaterial(pinch)), new THREE.Mesh(beads(), beadMaterial(pinch))];
}
