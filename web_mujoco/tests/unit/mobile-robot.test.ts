import { beforeAll, beforeEach, expect, it } from 'vitest';
import type { Mat3, Vec3 } from '../../src/robot/math.ts';
import { ur7e, urPoses } from '../../src/robot/ur-ik.ts';
import { idToName, nameToId } from '../../src/sim/mujoco.ts';
import { PlanningArms } from '../../src/mobile/planning-arms.ts';
import { both, readyPose, sides } from '../../src/mobile/robot.ts';
import { mobilePhysics, mobilePlanning } from '../../src/mobile/scene.ts';
import { cameraId, type CameraName } from '../../src/mobile/sensors.ts';
import { MobileSimulation } from '../../src/mobile/simulation.ts';
import { loadMobile } from './load.ts';

let world: Awaited<ReturnType<typeof loadMobile>>;
let simulation: MobileSimulation;
beforeAll(async () => {
  world = await loadMobile();
  simulation = new MobileSimulation(world.mujoco, mobilePhysics(world.mujoco, world.files));
});
beforeEach(() => simulation.reset());

const run = (seconds: number, each?: () => void) => {
  for (let count = Math.round(seconds / simulation.timestep); count > 0; --count) {
    simulation.step();
    each?.();
  }
};
const moved = (speed: number, turn: number) => {
  const [x, y, heading] = simulation.base();
  for (let part = 1; part <= 100; ++part) {
    simulation.drive((speed * part) / 100, (turn * part) / 100);
    run(0.006);
  }
  run(1.4);
  for (let part = 99; part >= 0; --part) {
    simulation.drive((speed * part) / 100, (turn * part) / 100);
    run(0.006);
  }
  run(0.5);
  const after = simulation.base();
  return { along: after[0] - x, across: after[1] - y, turned: after[2] - heading };
};

it('finds the joints of the UR7e again from the pose of its flange', () => {
  const arms = new PlanningArms(world.mujoco, mobilePlanning(world.mujoco, world.files));
  const solve = urPoses(ur7e);
  let seed = 3;
  const random = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  for (const side of sides) for (let round = 0; round < 100; ++round) {
    const joints = Array.from({ length: 6 }, () => (random() - 0.5) * 5);
    if (Math.abs(Math.sin(joints[2])) < 0.1 || Math.abs(Math.sin(joints[4])) < 0.1) continue;
    arms.place({ left: joints, right: joints }, { left: 0.05, right: 0.05 });
    const turned = arms.arms[side].toolRotation() as Mat3;
    const flange = arms.arms[side].tool().map((value, axis) => value - 0.2312 * turned[3 * axis + 2]) as Vec3;
    const { position, rotation } = arms.arms[side].toBase(flange, turned);
    const misses = solve(position, rotation).map((found) => Math.max(...found.map((value, joint) => Math.abs(Math.sin((value - joints[joint]) / 2)))));
    expect(Math.min(...misses)).toBeLessThan(1e-4);
  }
  arms.dispose();
});

it('rolls forward, back and around on its own wheels', () => {
  const forward = moved(0.8, 0);
  expect(forward.along).toBeCloseTo(1.6, 1);
  expect(Math.abs(forward.across)).toBeLessThan(0.02);
  const back = moved(-0.8, 0);
  expect(back.along).toBeCloseTo(-1.6, 1);
  const spin = moved(0, 0.8);
  expect(spin.turned).toBeCloseTo(1.6, 1);
  expect(Math.hypot(spin.along, spin.across)).toBeLessThan(0.03);
  expect(simulation.wheelTurns().every((angle) => Math.abs(angle) > 1)).toBe(true);
});

it('takes every mounted part along without shifting it', () => {
  const { model, data } = simulation;
  const rigid = Array.from({ length: model.nbody }, (_, id) => ({ id, name: idToName(world.mujoco, model, 'BODY', id) }))
    .filter(({ name }) => /^(enclosure|battery|converter|frame|head_camera|(left|right)_(controller|base_link_inertia))$/.test(name));
  expect(rigid).toHaveLength(9);
  const place = ({ id }: { id: number }) => {
    const { position, rotation } = simulation.basePose();
    const away = [0, 1, 2].map((axis) => data.xpos[3 * id + axis] - position[axis]);
    return [0, 1, 2].map((axis) => away.reduce((sum, value, row) => sum + value * rotation[3 * row + axis], 0));
  };
  const before = rigid.map(place);
  let shift = 0;
  let swing = 0;
  simulation.drive(0.5, 0.6);
  run(2.5, () => {
    rigid.forEach((part, index) => (shift = Math.max(shift, ...place(part).map((value, axis) => Math.abs(value - before[index][axis])))));
    for (const side of sides) swing = Math.max(swing, ...simulation.joints(side).map((value, joint) => Math.abs(value - readyPose[side][joint])));
  });
  expect(Math.hypot(simulation.base()[0] + 3.6, simulation.base()[1] + 1.5)).toBeGreaterThan(0.4);
  expect(shift).toBeLessThan(1e-9);
  expect(swing).toBeLessThan(0.03);
});

it('points the head camera at the floor ahead and the wrist cameras at the grippers', () => {
  const { model, data } = simulation;
  const seen = (name: CameraName, point: ArrayLike<number>) => {
    const id = nameToId(world.mujoco, model, 'CAMERA', cameraId(name));
    const away = [0, 1, 2].map((axis) => point[axis] - data.cam_xpos[3 * id + axis]);
    return [0, 1, 2].map((axis) => away.reduce((sum, value, row) => sum + value * data.cam_xmat[9 * id + 3 * row + axis], 0));
  };
  const [x, y] = simulation.base();
  const [across, up, back] = seen('head', [x + 1.72, y, 0]);
  expect(Math.abs(across)).toBeLessThan(0.01);
  expect(Math.abs(up)).toBeLessThan(0.05);
  expect(back).toBeCloseTo(-2.03, 1);
  for (const side of sides) {
    const [sideways, above, behind] = seen(side, simulation.tool(side).position);
    expect(Math.abs(sideways)).toBeLessThan(0.02);
    expect(above).toBeCloseTo(-0.044, 2);
    expect(behind).toBeLessThan(-0.08);
  }
});

it('moves every joint of both arms on its own', () => {
  for (const side of sides) for (let joint = 0; joint < 6; ++joint) {
    simulation.reset();
    const target = both((name) => readyPose[name].map((value, index) => value + (name === side && index === joint ? 0.12 : 0)));
    const paths = both((name) => Array.from({ length: 13 }, (_, point) => readyPose[name].map((value, index) => value + ((target[name][index] - value) * point) / 12)));
    simulation.start({ paths, step: 0.05, phases: paths.left.map(() => 'approach'), grips: [] });
    run(1);
    for (const name of sides) simulation.joints(name).forEach((value, index) => expect(Math.abs(value - target[name][index])).toBeLessThan(0.004));
  }
});
