import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { nameToId } from '../../src/sim/mujoco.ts';
import { crates, discs, liesOnPedestal, lyingDisc, objects, plates, rings, trays, type CrateName, type PlateName } from '../../src/sim/scene.ts';
import sizes from '../../mjcf/parts.json' with { type: 'json' };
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

async function insert(name: PlateName, crate: CrateName) {
  const { session, simulation, run, finish } = cell;
  const slots = simulation.freeSlots(crate);
  const free = slots.length;
  const start = simulation.objectBox(name);
  const lying = liesOnPedestal(start);
  const together = lying || simulation.onRack(name);
  let assistedThroughout = true;
  let handoffHeight: number | null = null;
  session.selectObject(name);
  await session.deliver(crate);
  expect(session.activity, session.message.say(ko)).toBe('demo');
  let heldAll = true;
  let slip = 0;
  let lowest = Infinity;
  let grabbed: number | null = null;
  let grasp: number[] | null = null;
  let lifted = start;
  const bumps = new Set<string>();
  finish(() => {
    const phase = session.phase!;
    const plate = simulation.objectBox(name);
    const { held, assisted, touching } = simulation.touch();
    if (together && (phase === 'lift' || phase === 'transfer')) assistedThroughout &&= held === name && assisted === name;
    if (together && phase === 'lower' && assisted !== name)
      handoffHeight ??= plate.position[2] - plate.halfSize[0] - slots[0].position[2];
    for (const pair of touching) bumps.add(`${phase}: ${pair}`);
    if (lying && phase === 'raise') heldAll &&= held === name;
    if (phase === 'lift' && !grasp) {
      grasp = simulation.tool().position;
      if (lying) lifted = plate;
    }
    if (!['transfer', 'lower'].includes(phase)) return;
    const landed = plate.position[2] - plate.halfSize[0] < slots[0].position[2] + 1e-4;
    heldAll &&= landed || held === name;
    const gap = distance(simulation.tool().position, plate.position);
    slip = Math.max(slip, Math.abs(gap - (grabbed ??= gap)));
    if (phase === 'transfer') lowest = Math.min(lowest, plate.position[2] - plate.halfSize[0]);
  });
  expect(session.message.tone, session.message.say(ko)).toBe('success');
  expect(heldAll).toBe(true);
  if (together) {
    expect(assistedThroughout).toBe(true);
    expect(handoffHeight).toBeGreaterThan(0.10);
    expect(handoffHeight).toBeLessThan(0.15);
    expect(simulation.touch().assisted).toBeNull();
  }
  expect(slip).toBeLessThan(2e-3);
  expect([...bumps]).toEqual([]);
  expect(Math.abs(lifted.rotation[8])).toBeLessThan(0.02);
  expect(Math.hypot(grasp![0] - lifted.position[0], grasp![1] - lifted.position[1])).toBeLessThan(3e-3);
  expect(grasp![2]).toBeGreaterThan(lifted.position[2] + 0.75 * lifted.halfSize[0]);
  expect(lowest).toBeGreaterThan(simulation.crate(crate).top + 0.01);
  expect(simulation.touch().held).toBeNull();
  const placed = simulation.objectBox(name).position;
  run(2);
  expect(simulation.slotOf(name)?.crate).toBe(crate);
  expect(distance(simulation.objectBox(name).position, placed)).toBeLessThan(1e-3);
  expect(simulation.freeSlots(crate)).toHaveLength(free - 1);
}

describe('rings and discs from the rack into the crates', () => {
  it('starts with five rings and two discs standing, one disc lying on its support, and seven free slots', () => {
    const { simulation, run } = cell;
    const before = plates.map((name) => simulation.objectBox(name).position);
    run(3);
    plates.forEach((name, index) => {
      expect(simulation.onRack(name)).toBe(name !== lyingDisc);
      expect(liesOnPedestal(simulation.objectBox(name))).toBe(name === lyingDisc);
      expect(simulation.slotOf(name)).toBeNull();
      expect(distance(simulation.objectBox(name).position, before[index])).toBeLessThan(1e-3);
    });
    expect(crates.map((crate) => simulation.freeSlots(crate).length)).toEqual([3, 4]);
  });

  it('weighs a disc at 3.5 kg and a ring at 1 kg, and makes the disc 5 cm smaller', () => {
    const { mujoco, model, simulation } = cell;
    const mass = (name: string) => model.body_mass[nameToId(mujoco, model, 'BODY', name)];
    for (const name of rings) expect(mass(name)).toBeCloseTo(1, 6);
    for (const name of discs) expect(mass(name)).toBeCloseTo(3.5, 6);
    expect(2 * (simulation.objectBox(rings[0]).halfSize[0] - simulation.objectBox(discs[0]).halfSize[0])).toBeCloseTo(0.05, 6);
  });

  it('has slots whose walls close in towards the floor and the middle', () => {
    const { mujoco, model, simulation } = cell;
    const { geom_xpos, geom_xmat } = simulation.data;
    const { floor, mouth } = sizes.slot;
    for (const crate of crates) {
      const body = nameToId(mujoco, model, 'BODY', crate);
      const walls = Array.from({ length: model.ngeom }, (_, geom) => geom).filter((geom) => model.geom_bodyid[geom] === body && model.geom_contype[geom]);
      const blocked = (point: number[]) => walls.some((geom) => [0, 1, 2].every((axis) =>
        Math.abs([0, 1, 2].reduce((sum, k) => sum + geom_xmat[9 * geom + 3 * k + axis] * (point[k] - geom_xpos[3 * geom + k]), 0)) <= model.geom_size[3 * geom + axis]));
      for (const { position: [x, y, z] } of simulation.freeSlots(crate)) {
        const width = (along: number, height: number) => [1, -1].reduce((sum, side) => {
          let reach = 0;
          while (reach < 0.05 && !blocked([x + side * reach, y + along, z + height])) reach += 1e-4;
          return sum + reach;
        }, 0);
        for (const along of [-0.18, 0, 0.18]) {
          const widths = [0.31, 0.2, 0.1, 0.01].map((height) => width(along, height));
          expect(widths).toEqual([...widths].sort((a, b) => b - a));
          expect(widths[0] - widths[3]).toBeGreaterThan(0.004);
        }
        expect(width(0, 0.2)).toBeLessThan(width(0.18, 0.2) - 0.002);
        expect(Math.abs(width(0, 0.01) - floor.middle)).toBeLessThan(1e-3);
        expect(Math.abs(width(0.18, 0.365) - mouth.ends)).toBeLessThan(1.5e-3);
      }
    }
  });

  for (const crate of crates)
    for (const name of [rings[0], rings.at(-1)!]) it(`grasps ${name} at its top centre and inserts it into ${crate}`, () => insert(name, crate));
  for (const crate of crates)
    for (const name of discs) it(`grasps ${name} at its top centre and inserts it into ${crate}`, () => insert(name, crate));

  it('lets a disc go above the notch, because the dividers keep the fingers from following it down', async () => {
    const { session, simulation, finish } = cell;
    const { slots: [slot], notch } = simulation.crate('crate_1');
    session.selectObject('disc_1');
    await session.deliver('crate_1');
    let gap = 0;
    let tips = Infinity;
    finish(() => {
      const { position, halfSize } = simulation.objectBox('disc_1');
      if (session.phase === 'lower') gap = position[2] - halfSize[0] - slot.position[2];
      if (['lower', 'release'].includes(session.phase!)) tips = Math.min(tips, simulation.tool().position[2]);
    });
    expect(tips).toBeGreaterThan(notch);
    expect(gap).toBeGreaterThan(0.03);
    expect(gap).toBeLessThan(0.05);
    expect(simulation.slotOf('disc_1')).toEqual({ crate: 'crate_1', slot: 0 });
    session.selectObject('disc_1');
    await session.deliver('crate_2');
    expect(session.activity).toBe('idle');
    expect(session.message.say(ko)).toContain('칸막이 상자 ↔ 그리퍼');
  });

  it('fills every free slot, then refuses', async () => {
    const { session, simulation } = cell;
    const [spare, ...others] = plates.filter((name) => name !== lyingDisc);
    const seven = [lyingDisc, ...others] as const;
    for (const name of seven) await insert(name, simulation.freeSlots('crate_1').length ? 'crate_1' : 'crate_2');
    const slots = seven.map((name) => JSON.stringify(simulation.slotOf(name)));
    expect(new Set(slots).size).toBe(seven.length);
    for (const name of [spare, discs[0]]) {
      session.selectObject(name);
      await session.deliver('crate_2');
      expect(session.message.say(ko)).toContain('빈칸이 없습니다');
    }
  });

  it('takes a ring out of one crate and inserts it into the other', async () => {
    const { simulation } = cell;
    await insert(rings[0], 'crate_1');
    await insert(rings[0], 'crate_2');
    expect(simulation.freeSlots('crate_1')).toHaveLength(3);
  });

  it('does not lift with only one gripper and requires a reset after an interrupted pick', async () => {
    const { session, simulation, finish } = cell;
    session.selectObject('disc_1');
    await session.deliver('crate_1');
    const plan = session.plan!;
    const close = plan.grips.find(({ point }) => plan.phases[point] === 'grasp')!;
    expect(close.assist).toBe(close.width);
    close.assist = 0.032;
    let lifted = false;
    finish(() => { lifted ||= session.phase === 'lift'; });
    expect(lifted).toBe(false);
    expect(simulation.onRack('disc_1')).toBe(true);
    expect(simulation.touch()).toMatchObject({ held: 'disc_1', assisted: null });
    expect(session.message.tone).toBe('error');
    expect(session.locked).toBe(true);
    session.reset();
    expect(session.locked).toBe(false);
    expect(simulation.touch()).toMatchObject({ held: null, assisted: null });
  });

  it('stops while standing the lying disc up if the fingers lose it', async () => {
    const { mujoco, model, session, simulation, finish } = cell;
    const friction = model.geom_friction.slice();
    const phases = new Set<string>();
    try {
      session.selectObject(lyingDisc);
      await session.deliver('crate_1');
      for (const pad of ['pad_left', 'pad_right']) model.geom_friction.set([0.1, 1e-5, 1e-5], 3 * nameToId(mujoco, model, 'GEOM', pad));
      finish(() => phases.add(session.phase!));
      expect(phases).toContain('raise');
      expect(phases).not.toContain('lift');
      expect(session.message.tone).toBe('error');
      expect(simulation.slotOf(lyingDisc)).toBeNull();
    } finally {
      model.geom_friction.set(friction);
    }
  });

  it('stops both arms if the helper opens during transfer', async () => {
    const { session, simulation, finish } = cell;
    session.selectObject('ring_2');
    await session.deliver('crate_2');
    const plan = session.plan!;
    const point = plan.phases.indexOf('transfer') + 10;
    plan.grips.splice(2, 0, { point, width: plan.grips[1].width, assist: 0.032 });
    let reachedSlot = false;
    finish(() => { reachedSlot ||= session.phase === 'lower'; });
    expect(reachedSlot).toBe(false);
    expect(session.message.tone).toBe('error');
    expect(simulation.slotOf('ring_2')).toBeNull();
    expect(simulation.needsReset).toBe(true);
  });

  it('keeps both grippers closed if the slot is no longer aligned at handoff', async () => {
    const { session, simulation, finish } = cell;
    session.selectObject('disc_2');
    await session.deliver('crate_2');
    session.plan!.pair!.slot.position[0] += 0.015;
    finish();
    expect(session.message.tone).toBe('error');
    expect(simulation.touch()).toMatchObject({ held: 'disc_2', assisted: 'disc_2' });
    expect(simulation.slotOf('disc_2')).toBeNull();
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

  it('drops a disc when the pads grip less than its weight needs', async () => {
    const { mujoco, model, session, finish } = cell;
    const friction = model.geom_friction.slice();
    const rub = (value: number) => ['pad_left', 'pad_right'].forEach((pad) => { model.geom_friction[3 * nameToId(mujoco, model, 'GEOM', pad)] = value; });
    try {
      for (const [name, value, tone] of [['disc_1', 0.4, 'error'], ['ring_1', 0.4, 'success'], ['disc_1', 0.7, 'success']] as const) {
        session.reset();
        rub(value);
        session.selectObject(name);
        await session.deliver('crate_2');
        finish();
        expect(session.message.tone, `${name} with friction ${value}`).toBe(tone);
      }
    } finally {
      model.geom_friction.set(friction);
    }
  });

  it('keeps plates out of the trays and small objects out of the crates', async () => {
    const { session } = cell;
    for (const [item, place] of [['ring_1', trays[0]], ['disc_1', trays[0]], [objects[0], crates[0]]] as const) {
      session.selectObject(null);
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
    expect(goal(-0.22, -0.64, 0.28)).toBe('blocked');
    expect(session.message.say(ko)).toMatch(/랙|링/);
    expect(goal(0.15, 0.6, -0.03)).toBe('blocked');
  });
});
