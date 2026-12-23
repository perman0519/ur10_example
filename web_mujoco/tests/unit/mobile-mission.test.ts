import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { Mission, type MissionState } from '../../src/mobile/mission.ts';
import { dockError } from '../../src/mobile/navigator.ts';
import { MobilePlanner } from '../../src/mobile/planner.ts';
import { PlanningArms } from '../../src/mobile/planning-arms.ts';
import { kindFor, kindOf, plates, radiusOf, type Plate } from '../../src/mobile/plates.ts';
import { readyPose, sides } from '../../src/mobile/robot.ts';
import { dockLength } from '../../src/mobile/route.ts';
import { mobilePhysics, mobilePlanning } from '../../src/mobile/scene.ts';
import { MobileSimulation } from '../../src/mobile/simulation.ts';
import type { Vec3 } from '../../src/robot/math.ts';
import { idToName, nameToId } from '../../src/sim/mujoco.ts';
import { softwareEyes } from './depth.ts';
import { loadMobile } from './load.ts';

const standing = [Math.SQRT1_2, Math.SQRT1_2, 0, 0];
const acrossBox = [0.5, 0.5, 0.5, 0.5];
let simulation: MobileSimulation;
let mission: Mission;
let sideways: number;
let arms: number[];

beforeAll(async () => {
  const { mujoco, files } = await loadMobile();
  simulation = new MobileSimulation(mujoco, mobilePhysics(mujoco, files));
  sideways = simulation.model.jnt_qposadr[nameToId(mujoco, simulation.model, 'JOINT', 'mir')] + 1;
  arms = Array.from({ length: simulation.model.nbody }, (_, body) => body).filter((body) => /^(left|right)_(?!wheel)/.test(idToName(mujoco, simulation.model, 'BODY', body)));
  mission = new Mission(simulation, new MobilePlanner(new PlanningArms(mujoco, mobilePlanning(mujoco, files))), softwareEyes(mujoco, simulation, files, true));
});
beforeEach(() => mission.reset());

function advance(until: () => boolean, each?: () => void) {
  for (const end = simulation.time + 150; simulation.time < end && !until(); ) {
    mission.think(Infinity);
    mission.step();
    each?.();
  }
  expect(until(), `still ${mission.state} ${JSON.stringify(mission.failure)}`).toBe(true);
}
const reach = (state: MissionState) => advance(() => mission.state === state || !mission.running);
const ended = () => !mission.running;
const armReach = () => {
  const [x, y, heading] = simulation.base();
  const from = arms.map((body) => [simulation.data.xpos[3 * body] - x, simulation.data.xpos[3 * body + 1] - y]);
  const along = from.map(([dx, dy]) => Math.abs(dx * Math.cos(heading) + dy * Math.sin(heading)));
  const across = from.map(([dx, dy]) => Math.abs(dy * Math.cos(heading) - dx * Math.sin(heading)));
  return [Math.max(...along), Math.max(...across)];
};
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
  let astray = 0;
  let folded = [1, 1];
  const missed = { plates: 0, slots: 0 };
  mission.start();
  expect(mission.freeSlots).toBeNull();
  let before = simulation.base();
  advance(ended, () => {
    if (mission.state === 'NAVIGATE_TO_WORKSTATION' && seen.at(-1) !== mission.state) folded = armReach();
    if (seen.at(-1) !== mission.state) seen.push(mission.state);
    if (mission.state === 'PLAN_DUAL_ARM_PATH') docked ??= dockError(simulation.base());
    if (mission.state === 'LIFT' && sides.every((side) => mission.contacts.held[side] === mission.target)) together.add(mission.target!);
    mission.contacts.hits.forEach((hit) => hits.add(hit));
    for (const part of ['plates', 'slots'] as const) missed[part] = Math.max(missed[part], mission.accuracy?.[part] ?? 0);
    const now = simulation.base();
    fastest = Math.max(fastest, Math.hypot(now[0] - before[0], now[1] - before[1]) / simulation.timestep);
    if (mission.stage === 'NAVIGATE_TO_WORKSTATION' && now[1] > -1.3 && now[1] < -0.1) astray = Math.max(astray, Math.abs(now[0] + dockLength), Math.abs(now[2] - Math.PI / 2));
    if (mission.state === 'ALIGN_AND_DOCK') sway = Math.max(sway, Math.abs(now[2] - before[2]) / simulation.timestep);
    before = now;
  });
  expect(mission.state).toBe('COMPLETE');
  expect(seen.slice(0, 5)).toEqual(['PREPARE_TRAVEL', 'NAVIGATE_TO_WORKSTATION', 'ALIGN_AND_DOCK', 'SCAN_BOXES', 'PLAN_DUAL_ARM_PATH']);
  const cycle = (transfer: MissionState) => ['APPROACH', 'GRASP', 'LIFT', transfer, 'ALIGN_SLOT', 'INSERT', 'RELEASE', 'RETRACT'];
  expect(seen.slice(5, 13)).toEqual(cycle('TRANSFER_TO_LEFT_BOX'));
  expect(seen.slice(-10)).toEqual([...cycle('TRANSFER_TO_RIGHT_BOX'), 'CHECK_REMAINING_OBJECTS', 'COMPLETE']);
  expect(seen.filter((state) => state === 'INSERT')).toHaveLength(8);
  expect(Math.hypot(docked!.along, docked!.across)).toBeLessThan(0.005);
  expect(Math.abs(docked!.heading)).toBeLessThan((0.3 * Math.PI) / 180);
  expect(fastest).toBeLessThan(1);
  expect(folded[0]).toBeLessThan(0.35);
  expect(folded[1]).toBeLessThan(0.29);
  expect(astray).toBeGreaterThan(0);
  expect(astray).toBeLessThan(0.003);
  expect(sway).toBeLessThan((2 * Math.PI) / 180);
  expect(together.size).toBe(8);
  expect([...hits]).toEqual([]);
  expect(new Set(mission.transfers.map(({ slot }) => slot)).size).toBe(8);
  for (const { target, slot } of mission.transfers) expect(slot).toContain(kindOf(target) === 'disc' ? 'left' : 'right');
  expect(mission.stored).toEqual(plates.filter((name) => name !== 'disc_5'));
  for (const { target, slot } of mission.transfers) expect(simulation.inSlot(simulation.slots().find(({ name }) => name === slot)!, target)).toBe(true);
  expect(missed.plates).toBeLessThan(0.004);
  expect(missed.slots).toBeLessThan(0.0005);
  expect(mission.freeSlots).toBe(0);
  for (const side of sides) simulation.joints(side).forEach((value, joint) => expect(Math.abs(value - readyPose[side][joint])).toBeLessThan(0.02));
}, 120_000);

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
  expect([mission.state, mission.target, mission.stored, mission.freeSlots, mission.canStart]).toEqual(['IDLE', null, [], null, true]);
  mission.start();
  reach('NAVIGATE_TO_WORKSTATION');
  mission.stop();
  settle();
  const [x, y] = simulation.base();
  settle();
  expect(Math.hypot(simulation.base()[0] - x, simulation.base()[1] - y)).toBeLessThan(0.002);
});

it('looks down into both boxes and uses only the slots that are empty', () => {
  const seats = simulation.slots();
  for (const [name, seat] of [['disc_1', 'box_left_slot_1'], ['disc_4', 'box_left_slot_3'], ['ring_2', 'box_right_slot_2']] as const) {
    const [x, y, z] = seats.find((slot) => slot.name === seat)!.position;
    simulation.placePlate(name, [x, y, z + radiusOf(kindOf(name)) + 0.001], acrossBox);
  }
  mission.start();
  reach('APPROACH');
  const { left, right } = mission.sight.boxes;
  expect(left!.slots).toEqual(['foam', 'plate', 'foam', 'free', 'foam', 'plate', 'foam', 'free', 'foam']);
  expect(right!.slots).toEqual(['foam', 'free', 'foam', 'plate', 'foam', 'free', 'foam', 'free', 'foam']);
  expect(mission.sight.onRack().map(({ name }) => name)).toEqual(['disc_2', 'disc_3', 'disc_5', 'ring_1', 'ring_3', 'ring_4']);
  expect([mission.target, mission.slot!.name, mission.freeSlots]).toEqual(['disc_2', 'box_left_slot_2', 5]);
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
    const { sight } = mission;
    const { freeSlots } = sight;
    sight.freeSlots = () => freeSlots.call(sight).map((slot) => ({ ...slot, position: [slot.position[0], slot.position[1] + 0.9, slot.position[2]] as Vec3 }));
    mission.start();
    failed('reach');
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
    mission.start();
    failed('slots');
    expect([mission.freeSlots, mission.stored.length]).toEqual([0, 8]);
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
