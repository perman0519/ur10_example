import { createHash } from 'node:crypto';
import { readFileSync, writeFileSync, mkdirSync } from 'node:fs';
import { afterAll, beforeAll, describe, expect, it } from 'vitest';
import reference from '../fixtures/native-reference.json' with { type: 'json' };
import { interpolate } from '../../src/planning/spline.ts';
import { PlanningRobot, plannerIk } from '../../src/planning/planning-robot.ts';
import { loadArmIk, type ArmPoses } from '../../src/robot/arm-ik.ts';
import { fingertipRise, gripperAngle, gripperWidth } from '../../src/robot/gripper.ts';
import { nameToId } from '../../src/sim/mujoco.ts';
import { loadForNode } from './load.ts';
import { places, planningModel } from '../../src/sim/scene.ts';
import { mountMeshes } from '../../src/sim/spec.ts';

const largest = (a: ArrayLike<number>, b: ArrayLike<number>) =>
  Math.max(...Array.from(a, (value, index) => Math.abs(value - b[index])));
const report: Record<string, unknown> = { mujoco: reference.mujoco };
let robot: PlanningRobot;
let armPoses: ArmPoses;

beforeAll(async () => {
  const { mujoco, files, armIk } = await loadForNode();
  mountMeshes(mujoco, files);
  const model = planningModel(mujoco, files, true);
  for (const added of [...places, 'rack', 'pedestal', 'shelf_profile_table']) {
    const body = nameToId(mujoco, model, 'BODY', added);
    model.body_contype[body] = model.body_conaffinity[body] = 0;
    for (let geom = 0; geom < model.ngeom; ++geom)
      if (model.geom_bodyid[geom] === body) model.geom_contype[geom] = model.geom_conaffinity[geom] = 0;
  }
  robot = new PlanningRobot(mujoco, model);
  armPoses = await loadArmIk(armIk);
});

afterAll(() => {
  mkdirSync('test-results', { recursive: true });
  writeFileSync('test-results/native-comparison.json', JSON.stringify(report, null, 2));
  console.table(report);
});

describe('against the native C++ code', () => {
  it('has the same forward kinematics', () => {
    let position = 0;
    let rotation = 0;
    for (const item of reference.fk) {
      robot.place(item.joints);
      position = Math.max(position, largest(robot.tool(), item.position));
      rotation = Math.max(rotation, largest(robot.toolRotation(), item.rotation));
    }
    report.fk = `${reference.fk.length} poses, position ${position.toExponential(1)} m, rotation ${rotation.toExponential(1)}`;
    expect(position).toBeLessThan(1e-9);
    expect(rotation).toBeLessThan(1e-9);
  });

  it('returns the same analytic arm poses', () => {
    let error = 0;
    let count = 0;
    for (const item of reference.armPoses) {
      const poses = armPoses(item.position, item.rotation);
      expect(poses.length).toBe(item.poses.length);
      poses.forEach((pose, index) => (error = Math.max(error, largest(pose, item.poses[index]))));
      count += poses.length;
    }
    report.armPoses = `${count} solutions, ${error.toExponential(1)} rad`;
    expect(error).toBeLessThan(1e-9);
  });

  it('solves the numeric IK to the same joints', () => {
    let joints = 0;
    let reached = 0;
    let unreachable = 0;
    for (const item of reference.ik) {
      const result = robot.solve(item.seed, item.position, item.rotation, { iterations: 60, ...plannerIk });
      if (item.error < 1e-3) {
        ++reached;
        joints = Math.max(joints, largest(result.joints, item.joints));
        expect(result.error).toBeLessThan(2e-5);
      } else {
        ++unreachable;
        expect(result.error).toBeGreaterThan(1e-3);
      }
    }
    report.ik = `${reached} reached, ${joints.toExponential(1)} rad, ${unreachable} unreachable in both`;
    expect(reached).toBeGreaterThan(40);
    expect(joints).toBeLessThan(1e-6);
  });

  it('interpolates paths identically', () => {
    let error = 0;
    let count = 0;
    for (const item of reference.interpolate) {
      const samples = interpolate(item.path, item.step);
      expect(samples.map(({ point }) => point)).toEqual(item.samples.map(({ point }) => point));
      samples.forEach((sample, index) => (error = Math.max(error, largest(sample.joints, item.samples[index].joints))));
      count += samples.length;
    }
    report.interpolate = `${count} samples, ${error.toExponential(1)} rad`;
    expect(error).toBeLessThan(1e-12);
  });

  it('accepts and rejects the same poses for the same reason', () => {
    const different = reference.check.filter((item) => (robot.check(item.joints, item.width)?.text ?? null) !== item.problem);
    const free = reference.check.filter((item) => !item.problem).length;
    report.check = `${reference.check.length} poses, ${free} free, ${different.length} different`;
    expect(different.map((item) => [item.problem, robot.check(item.joints, item.width)?.text])).toEqual([]);
  });

  it('has the same gripper geometry', () => {
    for (const item of reference.gripper) {
      expect(gripperAngle(item.width)).toBeCloseTo(item.angle, 12);
      expect(fingertipRise(item.width)).toBeCloseTo(item.rise, 12);
      if (item.width < 0.099) expect(gripperWidth(gripperAngle(item.width))).toBeCloseTo(item.width, 9);
    }
  });

  it('uses an arm_ik.wasm built from the current sources', () => {
    for (const line of readFileSync('wasm/arm_ik.sha256', 'utf8').trim().split('\n')) {
      const [hash, path] = line.split(/\s+/);
      expect(createHash('sha256').update(readFileSync(`../${path}`)).digest('hex'), path).toBe(hash);
    }
  });
});
