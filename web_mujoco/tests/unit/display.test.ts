import * as THREE from 'three';
import { beforeAll, expect, it } from 'vitest';
import { nameToId, type MjModel } from '../../src/sim/mujoco.ts';
import { readDisplay, type Display } from '../../src/view/display.ts';
import { createCell, type Cell } from './setup.ts';

let cell: Cell;
let model: MjModel;
let display: Display;
beforeAll(async () => {
  cell = await createCell();
  model = cell.simulation.model;
  display = readDisplay(cell.files.get('display.bin')!);
});

function box(name: string): THREE.Box3 {
  const { mesh, position, quaternion: [w, x, y, z] } = display.geoms.find((geom) => display.names[geom.mesh] === name)!;
  const pose = new THREE.Matrix4().compose(
    new THREE.Vector3(...position), new THREE.Quaternion(x, y, z, w), new THREE.Vector3(1, 1, 1));
  return new THREE.Box3().setFromBufferAttribute(display.geometries[mesh].attributes.position.clone().applyMatrix4(pose) as THREE.BufferAttribute);
}

const parts = ['casing', 'front', 'modules', 'lens', 'emitter', 'rim', 'pupil'];

it('keeps the meshes that are only drawn out of the physics model', () => {
  expect(display.geoms.length).toBeGreaterThan(20);
  for (let geom = 0; geom < model.ngeom; ++geom)
    expect(model.geom_group[geom] === 2 && model.geom_dataid[geom] >= 0).toBe(false);
  const drawn = display.geometries.reduce((sum, geometry) => sum + geometry.index!.count / 3, 0);
  expect(model.nmeshface).toBeLessThan(drawn / 4);
});

it('hangs every drawn mesh on a body of the robot cell', () => {
  for (const { body, mesh } of display.geoms) {
    expect(nameToId(cell.mujoco, model, 'BODY', body), body).toBeGreaterThanOrEqual(0);
    expect(display.geometries[mesh].index!.count, display.names[mesh]).toBeGreaterThan(0);
  }
});

it('unpacks meshes with valid corners and unit normals', () => {
  for (const { attributes: { position, normal }, index } of display.geometries) {
    expect(Math.max(...Array.from(new Set(index!.array)))).toBe(position.count - 1);
    for (let vertex = 0; vertex < normal.count; vertex += 97)
      expect(Math.hypot(normal.getX(vertex), normal.getY(vertex), normal.getZ(vertex))).toBeCloseTo(1, 5);
  }
});

it('shows a D435 inside the box that the planner keeps clear', () => {
  const hull = nameToId(cell.mujoco, model, 'GEOM', 'ur_rg2_camera_hull');
  const shown = parts.reduce((all, part) => all.union(box(part)), new THREE.Box3());
  for (let axis = 0; axis < 3; ++axis) {
    const [centre, half] = [model.geom_pos[3 * hull + axis], model.geom_size[3 * hull + axis]];
    expect(shown.min.getComponent(axis)).toBeGreaterThan(centre - half - 2e-4);
    expect(shown.max.getComponent(axis)).toBeLessThan(centre + half + 2e-4);
  }
});

it('has the colour lens where the wrist camera was calibrated, facing the fingertips', () => {
  const calibrated = [-0.043, 0.0275, 0.1012 + 0.0024];
  const lens = box('pupil').getCenter(new THREE.Vector3());
  calibrated.forEach((value, axis) => expect(Math.abs(lens.getComponent(axis) - value)).toBeLessThan(0.006));
  expect(box('front').max.z - box('casing').min.z).toBeCloseTo(0.024, 2);
});
