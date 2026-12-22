import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { nameToId } from '../../src/sim/mujoco.ts';
import { crates, objects, rings, trays, type CrateName, type RingName } from '../../src/sim/scene.ts';
import { ko } from '../../src/app/text.ts';
import { createCell, distance, type Cell } from './setup.ts';

let cell: Cell;
beforeAll(async () => {
  cell = await createCell();
});
beforeEach(() => {
  cell.session.reset();
  cell.session.setMode('joint');
  cell.session.setMode('pick');
});

async function insert(name: RingName, crate: CrateName) {
  const { session, simulation, run, finish } = cell;
  const free = simulation.freeSlots(crate).length;
  const start = simulation.objectBox(name);
  session.selectObject(name);
  await session.deliver(crate);
  expect(session.activity, session.message.say(ko)).toBe('demo');
  let heldAll = true;
  let slip = 0;
  let lowest = Infinity;
  let grabbed: number | null = null;
  let grasp: number[] | null = null;
  const bumps = new Set<string>();
  finish(() => {
    const phase = session.phase!;
    const ring = simulation.objectBox(name);
    const { held, touching } = simulation.touch();
    for (const pair of touching) bumps.add(`${phase}: ${pair}`);
    if (phase === 'lift') grasp ??= simulation.tool().position;
    if (!['transfer', 'lower'].includes(phase)) return;
    heldAll &&= held === name;
    const gap = distance(simulation.tool().position, ring.position);
    slip = Math.max(slip, Math.abs(gap - (grabbed ??= gap)));
    if (phase === 'transfer') lowest = Math.min(lowest, ring.position[2] - ring.halfSize[0]);
  });
  expect(session.message.tone, session.message.say(ko)).toBe('success');
  expect(heldAll).toBe(true);
  expect(slip).toBeLessThan(2e-3);
  expect([...bumps]).toEqual([]);
  expect(Math.hypot(grasp![0] - start.position[0], grasp![1] - start.position[1])).toBeLessThan(3e-3);
  expect(grasp![2]).toBeGreaterThan(start.position[2] + 0.75 * start.halfSize[0]);
  expect(lowest).toBeGreaterThan(simulation.crate(crate).top + 0.01);
  expect(simulation.touch().held).toBeNull();
  const placed = simulation.objectBox(name).position;
  run(2);
  expect(simulation.slotOf(name)?.crate).toBe(crate);
  expect(distance(simulation.objectBox(name).position, placed)).toBeLessThan(1e-3);
  expect(simulation.freeSlots(crate)).toHaveLength(free - 1);
}

describe('rings from the rack into the crates', () => {
  it('starts with five standing rings and five free slots', () => {
    const { simulation, run } = cell;
    const before = rings.map((name) => simulation.objectBox(name).position);
    run(3);
    rings.forEach((name, index) => {
      expect(simulation.onRack(name)).toBe(true);
      expect(simulation.slotOf(name)).toBeNull();
      expect(distance(simulation.objectBox(name).position, before[index])).toBeLessThan(1e-3);
    });
    expect(crates.map((crate) => simulation.freeSlots(crate).length)).toEqual([3, 2]);
  });

  for (const crate of crates)
    for (const name of [rings[0], rings.at(-1)!]) it(`grasps ${name} at its top centre and inserts it into ${crate}`, () => insert(name, crate));

  it('fills every free slot, then refuses', async () => {
    const { session, simulation } = cell;
    for (const name of rings) await insert(name, simulation.freeSlots('crate_1').length ? 'crate_1' : 'crate_2');
    const slots = rings.map((name) => JSON.stringify(simulation.slotOf(name)));
    expect(new Set(slots).size).toBe(rings.length);
    session.selectObject(rings[0]);
    await session.deliver('crate_2');
    expect(session.message.say(ko)).toContain('빈칸이 없습니다');
  });

  it('takes a ring out of one crate and inserts it into the other', async () => {
    const { simulation } = cell;
    await insert(rings[0], 'crate_1');
    await insert(rings[0], 'crate_2');
    expect(simulation.freeSlots('crate_1')).toHaveLength(3);
  });

  it('notices that a ring slipped out instead of claiming success', async () => {
    const { mujoco, model, session, simulation, finish } = cell;
    const friction = model.geom_friction.slice();
    for (const pad of ['pad_left', 'pad_right']) model.geom_friction.set([1e-4, 1e-5, 1e-5], 3 * nameToId(mujoco, model, 'GEOM', pad));
    try {
      session.selectObject('ring_3');
      await session.deliver('crate_1');
      finish();
      expect(session.message.tone).toBe('error');
      expect(session.message.say(ko)).toContain('파지 실패');
      expect(simulation.slotOf('ring_3')).toBeNull();
    } finally {
      model.geom_friction.set(friction);
    }
  });

  it('keeps rings out of the trays and small objects out of the crates', async () => {
    const { session } = cell;
    for (const [item, place] of [['ring_1', trays[0]], [objects[0], crates[0]]] as const) {
      session.selectObject(item);
      await session.deliver(place);
      expect(session.activity).toBe('idle');
      expect(session.selected).toBe(item);
    }
  });

  it('sees the crates, the rack and the second table as obstacles', () => {
    const { session } = cell;
    session.setMode('ik');
    const goal = (x: number, y: number, z: number) => session.setGoal({ position: [x, y, z], rotation: [0, 1, 0, 1, 0, 0, 0, 0, -1] });
    expect(goal(-0.395, 0.6, 0.2)).toBe('blocked');
    expect(session.message.say(ko)).toContain('칸막이 상자');
    expect(goal(-0.22, -0.64, 0.1)).toBe('blocked');
    expect(session.message.say(ko)).toMatch(/랙|링/);
    expect(goal(0.15, 0.6, -0.03)).toBe('blocked');
  });
});
