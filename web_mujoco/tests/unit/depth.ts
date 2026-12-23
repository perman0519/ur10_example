import type { DepthPicture, Eyes, Pictures } from '../../src/mobile/perception.ts';
import { cameraId, cameraNames, depthCamera } from '../../src/mobile/sensors.ts';
import type { MobileSimulation } from '../../src/mobile/simulation.ts';
import { buildSolids } from '../../src/mobile/solids.ts';
import { nameToId, type Mujoco } from '../../src/sim/mujoco.ts';
import { readDisplay } from '../../src/view/display.ts';

const { width, height, depthFov, nearest, farthest } = depthCamera;
const focal = height / 2 / Math.tan((depthFov * Math.PI) / 360);
const d435 = { baseline: 0.05, subpixel: 0.08 };

function random(seed: number) {
  let state = seed;
  return () => {
    state = (state + 0x6d2b79f5) | 0;
    let mixed = Math.imul(state ^ (state >>> 15), 1 | state);
    mixed = (mixed + Math.imul(mixed ^ (mixed >>> 7), 61 | mixed)) ^ mixed;
    return ((mixed ^ (mixed >>> 14)) >>> 0) / 2 ** 32;
  };
}

export function blur(depth: ArrayLike<number>, next: () => number): Uint16Array {
  const gauss = () => Math.sqrt(-2 * Math.log(1 - next())) * Math.cos(2 * Math.PI * next());
  const cell = 5;
  const across = Math.ceil(width / cell) + 1;
  const patches = Array.from({ length: across * (Math.ceil(height / cell) + 1) }, gauss);
  return Uint16Array.from({ length: width * height }, (_, index) => {
    const [x, y] = [index % width, Math.floor(index / width)];
    let mm = depth[index];
    if (!mm || next() < 0.03) return 0;
    const beside = depth[Math.min(index + (next() < 0.5 ? 1 : width), width * height - 1)];
    if (beside && Math.abs(beside - mm) > 15 && next() < 0.25) mm = beside + (mm - beside) * next();
    const [column, row, a, b] = [Math.floor(x / cell), Math.floor(y / cell), (x % cell) / cell, (y % cell) / cell];
    const at = (i: number, j: number) => patches[(row + j) * across + column + i];
    const patch = (at(0, 0) * (1 - a) + at(1, 0) * a) * (1 - b) + (at(0, 1) * (1 - a) + at(1, 1) * a) * b;
    const sigma = ((mm / 1000) ** 2 * d435.subpixel * 1000) / (focal * d435.baseline);
    return Math.max(1, Math.round(mm + sigma * (0.8 * patch + 0.6 * gauss())));
  });
}

export function softwareEyes(mujoco: Mujoco, simulation: MobileSimulation, files: Map<string, Uint8Array>, noise: boolean): Eyes {
  const { model, data } = simulation;
  const parts = buildSolids(mujoco, model, readDisplay(files.get('display.bin')!)).map(({ id, mesh: { geometry } }) => ({
    id, points: geometry.attributes.position.array as Float32Array, index: geometry.index!.array,
  }));
  const next = random(7);

  const draw = (camera: number): DepthPicture => {
    const position = Array.from(data.cam_xpos.subarray(3 * camera, 3 * camera + 3) as Float64Array) as DepthPicture['position'];
    const rotation = Array.from(data.cam_xmat.subarray(9 * camera, 9 * camera + 9) as Float64Array);
    const nearness = new Float32Array(width * height);
    for (let row = 0; row < height; ++row) for (let column = 0; column < width; ++column) {
      const fall = rotation[8] - (rotation[6] * (column + 0.5 - width / 2) - rotation[7] * (row + 0.5 - height / 2)) / focal;
      if (fall > 0) nearness[row * width + column] = fall / position[2];
    }
    for (const { id, points, index } of parts) {
      const spin = data.xmat.subarray(9 * id, 9 * id + 9) as Float64Array;
      const place = data.xpos.subarray(3 * id, 3 * id + 3) as Float64Array;
      const turn = Array.from({ length: 9 }, (_, cell) => [0, 1, 2].reduce((sum, axis) => sum + rotation[3 * axis + Math.floor(cell / 3)] * spin[3 * axis + (cell % 3)], 0));
      const shift = [0, 1, 2].map((row) => [0, 1, 2].reduce((sum, axis) => sum + rotation[3 * axis + row] * (place[axis] - position[axis]), 0));
      const screen = new Float32Array(points.length);
      for (let at = 0; at < points.length; at += 3) {
        const [x, y, z] = [points[at], points[at + 1], points[at + 2]];
        const inverse = -1 / (turn[6] * x + turn[7] * y + turn[8] * z + shift[2]);
        screen[at] = width / 2 + focal * (turn[0] * x + turn[1] * y + turn[2] * z + shift[0]) * inverse;
        screen[at + 1] = height / 2 - focal * (turn[3] * x + turn[4] * y + turn[5] * z + shift[1]) * inverse;
        screen[at + 2] = inverse;
      }
      for (let corner = 0; corner < index.length; corner += 3) {
        const [a, b, c] = [3 * index[corner], 3 * index[corner + 1], 3 * index[corner + 2]];
        const [ia, ib, ic] = [screen[a + 2], screen[b + 2], screen[c + 2]];
        if (Math.min(ia, ib, ic) <= 0 || Math.max(ia, ib, ic) > 50) continue;
        const [ax, ay, bx, by, cx, cy] = [screen[a], screen[a + 1], screen[b], screen[b + 1], screen[c], screen[c + 1]];
        const area = (bx - ax) * (cy - ay) - (cx - ax) * (by - ay);
        if (area === 0) continue;
        const [left, right] = [Math.max(0, Math.ceil(Math.min(ax, bx, cx) - 0.5)), Math.min(width - 1, Math.floor(Math.max(ax, bx, cx) - 0.5))];
        const [top, bottom] = [Math.max(0, Math.ceil(Math.min(ay, by, cy) - 0.5)), Math.min(height - 1, Math.floor(Math.max(ay, by, cy) - 0.5))];
        for (let row = top; row <= bottom; ++row) for (let column = left; column <= right; ++column) {
          const [px, py] = [column + 0.5, row + 0.5];
          const v = ((px - ax) * (cy - ay) - (cx - ax) * (py - ay)) / area;
          const w = ((bx - ax) * (py - ay) - (px - ax) * (by - ay)) / area;
          if (v < 0 || w < 0 || v + w > 1) continue;
          const near = ia + (ib - ia) * v + (ic - ia) * w;
          const pixel = row * width + column;
          if (near > nearness[pixel]) nearness[pixel] = near;
        }
      }
    }
    const depth = Uint16Array.from(nearness, (near) => (near > 1 / farthest && near < 1 / nearest ? Math.round(1000 / near) : 0));
    return { position, rotation, depth: noise ? blur(depth, next) : depth };
  };

  const cameras = Object.fromEntries(cameraNames.map((name) => [name, nameToId(mujoco, model, 'CAMERA', cameraId(name))]));
  return { look: () => ({ pictures: Object.fromEntries(cameraNames.map((name) => [name, draw(cameras[name])])) as Pictures }) };
}
