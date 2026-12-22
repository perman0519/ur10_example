import * as THREE from 'three';
import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { interpolate } from '../../src/planning/spline.ts';
import { matrixFromRpy, rpyFromMatrix } from '../../src/robot/math.ts';
import { home, radians } from '../../src/robot/ur10.ts';
import { setPose } from '../../src/view/meshes.ts';
import { ko } from '../../src/app/text.ts';
import { createCell, distance, type Cell } from './setup.ts';

let cell: Cell;
beforeAll(async () => {
  cell = await createCell();
});
beforeEach(() => {
  cell.session.reset();
  cell.session.setMode('joint');
});

describe('conventions', () => {
  it('gives Three.js the same rotation as the MuJoCo quaternion (w, x, y, z)', () => {
    const { model, simulation } = cell;
    const { geom_xpos, geom_xmat, xquat } = simulation.data;
    const matrix = new THREE.Matrix4();
    for (let geom = 0; geom < model.ngeom; ++geom) {
      setPose(matrix, geom_xpos, 3 * geom, geom_xmat, 9 * geom);
      const body = model.geom_bodyid[geom];
      const [w, x, y, z] = xquat.subarray(4 * body, 4 * body + 4);
      const [gw, gx, gy, gz] = model.geom_quat.subarray(4 * geom, 4 * geom + 4);
      const expected = new THREE.Quaternion(x, y, z, w).multiply(new THREE.Quaternion(gx, gy, gz, gw));
      expect(new THREE.Quaternion().setFromRotationMatrix(matrix).angleTo(expected)).toBeLessThan(1e-6);
      expect(matrix.determinant()).toBeCloseTo(1, 9);
    }
  });

  it('converts roll, pitch and yaw back and forth', () => {
    for (const rpy of [[3.1, 0.2, -2], [-0.4, 1.1, 0.7], [Math.PI, 0, 1.2]]) {
      const matrix = matrixFromRpy(rpy[0], rpy[1], rpy[2]);
      expect(distance(matrixFromRpy(...rpyFromMatrix(matrix)), matrix)).toBeLessThan(1e-9);
    }
  });
});

describe('joint mode', () => {
  it('moves the simulated joints to the sliders', () => {
    const { session, simulation, run, finish } = cell;
    session.setJoint(0, radians(15));
    session.setJoint(3, radians(-70));
    expect(session.failure).toBeNull();
    expect(distance(simulation.joints(), home)).toBeLessThan(1e-3);
    session.execute();
    finish();
    run(0.5);
    expect(distance(simulation.joints(), session.target)).toBeLessThan(1e-3);
    expect(session.message.tone).toBe('success');
  });

  it('refuses joint limits and collisions without moving', () => {
    const { session, simulation, run } = cell;
    session.setJoint(5, radians(400));
    expect(session.failure?.reason).toBe('limit');
    session.execute();
    expect(session.busy).toBe(false);
    session.reset();
    session.setJoint(1, radians(60));
    expect(session.failure).not.toBeNull();
    session.execute();
    run(0.2);
    expect(session.busy).toBe(false);
    expect(distance(simulation.joints(), home)).toBeLessThan(1e-3);
  });

  it('refuses a free target when the way there collides', () => {
    const { session, simulation, planner, run } = cell;
    const target = [...home];
    target[1] = radians(145);
    target.forEach((value, joint) => session.setJoint(joint, value));
    expect(planner.checkTarget(target, 0.1)).toBeNull();
    session.execute();
    run(0.2);
    expect(session.busy).toBe(false);
    expect(session.failure).toMatchObject({ reason: 'collision', phase: 'move' });
    expect(session.message.say(ko)).toContain('가는 길에 충돌');
    expect(distance(simulation.joints(), home)).toBeLessThan(1e-3);
  });

  it('lifts over the tray walls when the straight way is blocked', () => {
    const { planner, simulation } = cell;
    planner.setScene(simulation.objectBoxes(), null);
    const rotation = matrixFromRpy(Math.PI, 0, Math.PI / 2);
    const from = planner.solveTarget({ position: [-0.47, 0.2, 0], rotation }, home, 0.05);
    const to = planner.solveTarget({ position: [-0.44, -0.28, 0], rotation }, from.joints, 0.05);
    expect([from.state, to.state]).toEqual(['free', 'free']);
    const straight = [0, 0.25, 0.5, 0.75, 1].map((x) => from.joints.map((value, joint) => value + (to.joints[joint] - value) * x));
    expect(planner.robot.checkPath(straight, 0.4, straight.map(() => 0.05))?.kind).toBe('collision');
    const plan = planner.planMove(from.joints, to.joints, 0.05);
    expect(plan.ok).toBe(true);
  });
});

describe('playback', () => {
  it('commands exactly the curve that the collision check samples', () => {
    const { session, simulation, planner } = cell;
    session.setMode('ik');
    session.setGoal({ position: [-0.55, 0.25, 0.2], rotation: matrixFromRpy(Math.PI, 0, 0.8) });
    expect(session.failure).toBeNull();
    session.execute();
    const plan = session.plan!;
    const samples = interpolate(plan.path, plan.step);
    const commanded: number[][] = [];
    while (simulation.running) {
      simulation.step();
      commanded.push(simulation.commandedJoints);
    }
    const steps = Math.round(plan.step / simulation.timestep);
    plan.path.slice(1).forEach((joints, index) => expect(distance(commanded[(index + 1) * steps - 1], joints)).toBeLessThan(1e-9));
    let largest = 0;
    for (const { joints } of samples) largest = Math.max(largest, Math.min(...commanded.map((other) => distance(other, joints))));
    expect(largest).toBeLessThan(5e-3);
    for (const joints of commanded.filter((_, index) => index % 5 === 0)) expect(planner.checkTarget(joints, 0.1)).toBeNull();
  });
});

describe('ik mode', () => {
  it('drives the simulated TCP to reachable targets', () => {
    const { session, simulation, run, finish } = cell;
    session.setMode('ik');
    const targets: [number, number, number, number][] = [
      [-0.5, 0.0, 0.25, 0.3], [-0.65, 0.3, 0.4, 2.0], [-0.45, -0.35, 0.3, -1.0], [-0.8, 0.1, 0.55, 1.2],
    ];
    for (const [x, y, z, yaw] of targets) {
      const goal = { position: [x, y, z] as [number, number, number], rotation: matrixFromRpy(Math.PI, 0.1, yaw) };
      expect(session.setGoal(goal)).toBe('free');
      session.execute();
      finish();
      run(0.5);
      expect(distance(simulation.tool().position, goal.position)).toBeLessThan(5e-4);
      expect(distance(simulation.tool().rotation, goal.rotation)).toBeLessThan(2e-3);
    }
  });

  it('reports unreachable and colliding targets and does not start', () => {
    const { session, simulation, run } = cell;
    session.setMode('ik');
    const rotation = matrixFromRpy(Math.PI, 0, 0);
    expect(session.setGoal({ position: [-2.5, 0, 0.5], rotation })).toBe('unreachable');
    expect(session.message.say(ko)).toContain('도달할 수 없는');
    session.execute();
    expect(session.busy).toBe(false);
    session.goalToCurrent();
    expect(session.setGoal({ position: [-0.25, 0, -0.09], rotation })).toBe('blocked');
    expect(session.canExecute).toBe(false);
    session.execute();
    run(0.2);
    expect(distance(simulation.joints(), home)).toBeLessThan(1e-3);
  });
});

describe('reset, pause and stop', () => {
  const begin = () => {
    cell.session.setJoint(0, radians(40));
    cell.session.execute();
    cell.run(0.8);
    expect(cell.session.busy).toBe(true);
  };

  it('pauses at once and continues', () => {
    const { session, simulation, run, finish } = cell;
    begin();
    session.setPaused(true);
    const [time, joints] = [simulation.data.time, simulation.joints()];
    run(1);
    expect(simulation.data.time).toBe(time);
    expect(simulation.joints()).toEqual(joints);
    session.setPaused(false);
    finish();
    expect(session.message.tone).toBe('success');
  });

  it('resets at once', () => {
    begin();
    cell.session.reset();
    expect(cell.session.busy).toBe(false);
    expect(distance(cell.simulation.joints(), home)).toBe(0);
    expect(cell.simulation.data.time).toBe(0);
  });

  it('stops within 0.3 s and holds the pose', () => {
    const { session, simulation, run } = cell;
    begin();
    session.stop();
    run(0.3);
    expect(session.busy).toBe(false);
    run(0.5);
    expect(Math.max(...simulation.jointVelocities().map(Math.abs))).toBeLessThan(1e-3);
    expect(distance(simulation.joints(), simulation.commandedJoints)).toBeLessThan(1e-3);
  });
});
