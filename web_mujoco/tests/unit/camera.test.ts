import { beforeAll, expect, it } from 'vitest';
import { nameToId, type MjModel } from '../../src/sim/mujoco.ts';
import { createCell, type Cell } from './setup.ts';

let cell: Cell;
let model: MjModel;
beforeAll(async () => {
  cell = await createCell();
  model = cell.simulation.model;
});

const parts = ['casing', 'front', 'modules', 'lens', 'emitter', 'rim', 'pupil'];

function corners(geom: number): number[][] {
  const mesh = model.geom_dataid[geom];
  const [w, x, y, z] = model.geom_quat.subarray(4 * geom, 4 * geom + 4);
  const rows = [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
  return Array.from({ length: model.mesh_vertnum[mesh] }, (_, index) => {
    const from = 3 * (model.mesh_vertadr[mesh] + index);
    const point = model.mesh_vert.subarray(from, from + 3);
    return rows.map((row, axis) => row[0] * point[0] + row[1] * point[1] + row[2] * point[2] + model.geom_pos[3 * geom + axis]);
  });
}

const geomNamed = (name: string) => nameToId(cell.mujoco, model, 'GEOM', `ur_rg2_${name}`);

it('shows a D435 inside the box that the planner keeps clear', () => {
  const hull = geomNamed('camera_hull');
  const all = parts.flatMap((part) => corners(geomNamed(`d435_${part}`)));
  for (let axis = 0; axis < 3; ++axis) {
    const values = all.map((point) => point[axis]);
    const [centre, half] = [model.geom_pos[3 * hull + axis], model.geom_size[3 * hull + axis]];
    expect(Math.min(...values)).toBeGreaterThan(centre - half - 2e-4);
    expect(Math.max(...values)).toBeLessThan(centre + half + 2e-4);
  }
});

it('has the colour lens where the wrist camera was calibrated, facing the fingertips', () => {
  const calibrated = [-0.043, 0.0275, 0.1012 + 0.0024];
  const lens = corners(geomNamed('d435_pupil'));
  calibrated.forEach((value, axis) => {
    const mean = lens.reduce((sum, point) => sum + point[axis], 0) / lens.length;
    expect(Math.abs(mean - value)).toBeLessThan(0.006);
  });
  const front = Math.max(...corners(geomNamed('d435_front')).map((point) => point[2]));
  const back = Math.min(...corners(geomNamed('d435_casing')).map((point) => point[2]));
  expect(front - back).toBeCloseTo(0.024, 2);
});
