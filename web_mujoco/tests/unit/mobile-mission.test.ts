import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { Mission, type MissionState } from '../../src/mobile/mission.ts';
import { dockError } from '../../src/mobile/navigator.ts';
import { MobilePlanner } from '../../src/mobile/planner.ts';
import { PlanningArms } from '../../src/mobile/planning-arms.ts';
import { kindFor, kindOf, plates, radiusOf, type Plate } from '../../src/mobile/plates.ts';
import { readyPose, sides } from '../../src/mobile/robot.ts';
import { mobilePhysics, mobilePlanning } from '../../src/mobile/scene.ts';
import { MobileSimulation } from '../../src/mobile/simulation.ts';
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
  for (const end = simulation.time + 120; simulation.time < end && !until(); ) {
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

it('drives to the workstation and fills every slot of both boxes with both arms', () => {
  const seen: MissionState[] = [];
  const together = new Set<Plate>();
  const hits = new Set<string>();
  let docked: ReturnType<typeof dockError> | null = null;
  let fastest = 0;
  let sway = 0;
  mission.start();
  expect(mission.freeSlots).toBe(8);
  let before = simulation.base();
  advance(ended, () => {
    if (seen.at(-1) !== mission.state) seen.push(mission.state);
    if (mission.state === 'PLAN_DUAL_ARM_PATH') docked ??= dockError(simulation.base());
    if (mission.state === 'LIFT' && sides.every((side) => mission.contacts.held[side] === mission.target)) together.add(mission.target!);
    mission.contacts.hits.forEach((hit) => hits.add(hit));
    const now = simulation.base();
    fastest = Math.max(fastest, Math.hypot(now[0] - before[0], now[1] - before[1]) / simulation.timestep);
    if (mission.state === 'ALIGN_AND_DOCK') sway = Math.max(sway, Math.abs(now[2] - before[2]) / simulation.timestep);
    before = now;
  });
  expect(mission.state).toBe('COMPLETE');
  expect(seen.slice(0, 4)).toEqual(['PREPARE_TRAVEL', 'NAVIGATE_TO_WORKSTATION', 'ALIGN_AND_DOCK', 'PLAN_DUAL_ARM_PATH']);
  const cycle = (transfer: MissionState) => ['APPROACH', 'GRASP', 'LIFT', transfer, 'ALIGN_SLOT', 'INSERT', 'RELEASE', 'RETRACT'];
  expect(seen.slice(4, 12)).toEqual(cycle('TRANSFER_TO_LEFT_BOX'));
  expect(seen.slice(-9, -1)).toEqual(cycle('TRANSFER_TO_RIGHT_BOX'));
  expect(seen.filter((state) => state === 'INSERT')).toHaveLength(8);
  expect(Math.hypot(docked!.along, docked!.across)).toBeLessThan(0.005);
  expect(Math.abs(docked!.heading)).toBeLessThan((0.3 * Math.PI) / 180);
  expect(fastest).toBeLessThan(1);
  expect(sway).toBeLessThan((2 * Math.PI) / 180);
  expect(together.size).toBe(8);
  expect([...hits]).toEqual([]);
  expect(new Set(mission.transfers.map(({ slot }) => slot)).size).toBe(8);
  for (const { target, slot } of mission.transfers) expect(slot).toContain(kindOf(target) === 'disc' ? 'left' : 'right');
  expect(simulation.storedPlates()).toEqual(plates.filter((name) => name !== 'disc_5'));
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
  expect([mission.state, mission.target, mission.stored, mission.freeSlots, mission.canStart]).toEqual(['IDLE', null, [], 8, true]);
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
    simulation.placePlate('disc_5', [(position[0] + x) / 2, (position[1] + y) / 2, position[2] - z > 0 ? position[2] + 0.05 : 1], standing);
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
    simulation.placePlate(mission.target!, [-3, 2, radiusOf('disc')], standing);
    failed('grasp');
  });

  it('when both boxes are already full', () => {
    for (const { name, box, position: [x, y, z] } of simulation.slots()) {
      const kind = kindFor(box);
      simulation.placePlate(`${kind}_${Number(name.at(-1))}`, [x, y, z + radiusOf(kind) + 0.001], acrossBox);
    }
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
      simulation.data.qpos[sideways] -= 0.02;
    });
    expect(pushes).toBe(3);
    failed('dock');
  });
});
