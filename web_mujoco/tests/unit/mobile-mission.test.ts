import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { Mission, type MissionState } from '../../src/mobile/mission.ts';
import { dockError } from '../../src/mobile/navigator.ts';
import { MobilePlanner } from '../../src/mobile/planner.ts';
import { PlanningArms } from '../../src/mobile/planning-arms.ts';
import { readyPose, sides } from '../../src/mobile/robot.ts';
import { mobilePhysics, mobilePlanning, plates, type Plate } from '../../src/mobile/scene.ts';
import { MobileSimulation, plateRadius } from '../../src/mobile/simulation.ts';
import type { Vec3 } from '../../src/robot/math.ts';
import { nameToId } from '../../src/sim/mujoco.ts';
import { loadMobile } from './load.ts';

const standing = [Math.SQRT1_2, Math.SQRT1_2, 0, 0];
const acrossBox = [0.5, 0.5, 0.5, 0.5];
let simulation: MobileSimulation;
let mission: Mission;
let sideways: number;

beforeAll(async () => {
  const { mujoco, files } = await loadMobile();
  simulation = new MobileSimulation(mujoco, mobilePhysics(mujoco, files));
  sideways = simulation.model.jnt_qposadr[nameToId(mujoco, simulation.model, 'JOINT', 'mir')] + 1;
  mission = new Mission(simulation, new MobilePlanner(new PlanningArms(mujoco, mobilePlanning(mujoco, files))));
});
beforeEach(() => mission.reset());

function advance(until: () => boolean, each?: () => void) {
  for (const end = simulation.time + 90; simulation.time < end && !until(); ) {
    mission.think(Infinity);
    mission.step();
    each?.();
  }
  expect(until(), `still ${mission.state} ${JSON.stringify(mission.failure)}`).toBe(true);
}
const reach = (state: MissionState) => advance(() => mission.state === state || !mission.running);
const ended = () => !mission.running;
const settle = () => {
  for (let count = 0; count < 0.6 / simulation.timestep; ++count) mission.step();
};

it('drives to the workstation and fills every free slot with both arms', () => {
  const seen: MissionState[] = [];
  const together = new Set<Plate>();
  const hits = new Set<string>();
  let docked: ReturnType<typeof dockError> | null = null;
  let fastest = 0;
  mission.start();
  expect(mission.freeSlots).toBe(4);
  let before = simulation.base();
  advance(ended, () => {
    if (seen.at(-1) !== mission.state) seen.push(mission.state);
    if (mission.state === 'PLAN_DUAL_ARM_PATH') docked ??= dockError(simulation.base());
    if (mission.state === 'LIFT' && sides.every((side) => mission.contacts.held[side] === mission.target)) together.add(mission.target!);
    mission.contacts.hits.forEach((hit) => hits.add(hit));
    const now = simulation.base();
    fastest = Math.max(fastest, Math.hypot(now[0] - before[0], now[1] - before[1]) / simulation.timestep);
    before = now;
  });
  expect(mission.state).toBe('COMPLETE');
  expect(seen.slice(0, 4)).toEqual(['PREPARE_TRAVEL', 'NAVIGATE_TO_WORKSTATION', 'ALIGN_AND_DOCK', 'PLAN_DUAL_ARM_PATH']);
  const cycle = ['APPROACH', 'GRASP', 'LIFT', 'TRANSFER_TO_LEFT_BOX', 'ALIGN_SLOT', 'INSERT', 'RELEASE', 'RETRACT'];
  expect(seen.slice(4, 12)).toEqual(cycle);
  expect(seen.filter((state) => state === 'INSERT')).toHaveLength(4);
  expect(Math.hypot(docked!.along, docked!.across)).toBeLessThan(0.005);
  expect(Math.abs(docked!.heading)).toBeLessThan((0.3 * Math.PI) / 180);
  expect(fastest).toBeLessThan(1);
  expect(together.size).toBe(4);
  expect([...hits]).toEqual([]);
  expect(new Set(mission.transfers.map(({ slot }) => slot)).size).toBe(4);
  expect(simulation.storedPlates()).toHaveLength(4);
  expect(mission.freeSlots).toBe(0);
  for (const side of sides) simulation.joints(side).forEach((value, joint) => expect(Math.abs(value - readyPose[side][joint])).toBeLessThan(0.02));
}, 60_000);

it('stops at once, keeps the plate and starts over after a reset', () => {
  mission.start();
  reach('TRANSFER_TO_LEFT_BOX');
  const { target } = mission;
  mission.stop();
  expect(mission.state).toBe('STOPPED');
  settle();
  expect(simulation.halted).toBe(true);
  const joints = sides.map((side) => simulation.joints(side));
  settle();
  sides.forEach((side, index) => simulation.joints(side).forEach((value, joint) => expect(Math.abs(value - joints[index][joint])).toBeLessThan(0.002)));
  expect(mission.contacts.held).toEqual({ left: target, right: target });
  mission.reset();
  expect([mission.state, mission.target, mission.done, mission.freeSlots, mission.canStart]).toEqual(['IDLE', null, 0, 4, true]);
  mission.start();
  reach('NAVIGATE_TO_WORKSTATION');
  mission.stop();
  settle();
  const [x, y] = simulation.base();
  settle();
  expect(Math.hypot(simulation.base()[0] - x, simulation.base()[1] - y)).toBeLessThan(0.002);
});

describe('fails safely', () => {
  const failed = (kind: string) => {
    advance(ended);
    expect([mission.state, mission.failure?.kind]).toEqual(['FAILED', kind]);
    settle();
    expect(simulation.halted).toBe(true);
    expect(simulation.moving && simulation.jointSpeed('left') > 0.05).toBe(false);
  };

  it('when an arm hits something unexpected', () => {
    mission.start();
    reach('TRANSFER_TO_LEFT_BOX');
    const { position } = simulation.tool('right');
    const [x, y, z] = simulation.basePose().position;
    simulation.placePlate('plate_5', [(position[0] + x) / 2, (position[1] + y) / 2, position[2] - z > 0 ? position[2] + 0.05 : 1], standing);
    failed('contact');
  });

  it('when no arm pose reaches the slot', () => {
    const { freeSlots } = simulation;
    simulation.freeSlots = () => freeSlots.call(simulation).map((slot) => ({ ...slot, position: [slot.position[0], slot.position[1] + 0.9, slot.position[2]] as Vec3 }));
    mission.start();
    failed('reach');
    simulation.freeSlots = freeSlots;
  });

  it('when the plate is gone before the grippers close', () => {
    mission.start();
    reach('APPROACH');
    simulation.placePlate(mission.target!, [-3, 2, plateRadius], standing);
    failed('grasp');
  });

  it('when the box is already full', () => {
    simulation.slots().forEach(({ position: [x, y, z] }, index) => simulation.placePlate(plates[index], [x, y, z + plateRadius + 0.001], acrossBox));
    expect(simulation.freeSlots()).toEqual([]);
    mission.start();
    failed('slots');
  });

  it('when it cannot dock within the tolerance', () => {
    mission.start();
    reach('ALIGN_AND_DOCK');
    let pushes = 0;
    advance(ended, () => {
      if (mission.navigator?.state !== 'settling' || mission.navigator.retries < pushes) return;
      ++pushes;
      simulation.data.qpos[sideways] -= 0.05;
    });
    expect(pushes).toBe(3);
    failed('dock');
  });
});
