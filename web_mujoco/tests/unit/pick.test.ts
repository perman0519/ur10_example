import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { nameToId } from '../../src/sim/mujoco.ts';
import { bearHead, bears, objects, trays, type BearName, type ObjectName, type TrayName } from '../../src/sim/scene.ts';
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

async function deliver(name: ObjectName, tray: TrayName) {
  const { session, simulation, run, finish } = cell;
  session.selectObject(name);
  await session.deliver(tray);
  expect(session.activity, session.message.say(ko)).toBe('demo');
  const start = simulation.objectBox(name).position[2];
  let highest = 0;
  let heldAll = true;
  let slip = 0;
  let grabbed: number | null = null;
  finish(() => {
    if (session.phase !== 'transfer') return;
    highest = Math.max(highest, simulation.objectBox(name).position[2] - start);
    heldAll &&= simulation.touch().held === name;
    const gap = distance(simulation.tool().position, simulation.objectBox(name).position);
    slip = Math.max(slip, Math.abs(gap - (grabbed ??= gap)));
  });
  expect(session.message.tone, session.message.say(ko)).toBe('success');
  expect(heldAll).toBe(true);
  expect(highest).toBeGreaterThan(0.1);
  expect(slip).toBeLessThan(2e-3);
  expect(simulation.touch().held).toBeNull();
  const placed = simulation.objectBox(name).position;
  run(2);
  expect(simulation.trayOf(name)).toBe(tray);
  expect(distance(simulation.objectBox(name).position, placed)).toBeLessThan(1e-3);
}

describe('contact based pick and place', () => {
  for (const name of objects)
    for (const tray of trays) it(`carries the ${name} to ${tray} and it stays there`, () => deliver(name, tray));

  it('puts four objects into one tray and takes one out again', async () => {
    const four = objects.filter((name) => name !== 'bear_white');
    for (const name of four) await deliver(name, 'tray_green');
    await deliver('cylinder', 'tray_blue');
    expect(four.map((name) => cell.simulation.trayOf(name))).toEqual(['tray_green', 'tray_blue', 'tray_green', 'tray_green']);
  });

  it.each([['cube', 'tray_green'], ['ring_1', 'crate_1'], ['disc_2', 'crate_2']] as const)('moves the %s without stopping between the grasp and the release', async (name, place) => {
    const { session, simulation, finish } = cell;
    session.selectObject(name);
    await session.deliver(place);
    let before = simulation.tool().position;
    const speeds: number[] = [];
    finish(() => {
      const { position } = simulation.tool();
      if (['lift', 'transfer', 'lower'].includes(session.phase!)) speeds.push(distance(position, before) / 0.01);
      before = position;
    });
    const moving = speeds.slice(speeds.findIndex((speed) => speed > 0.05), speeds.findLastIndex((speed) => speed > 0.05));
    expect(moving.length).toBeGreaterThan(200);
    expect(Math.min(...moving)).toBeGreaterThan(0.03);
  });

  it('notices that an object slipped out instead of claiming success', async () => {
    const { mujoco, model, session, simulation, finish } = cell;
    const pads = ['pad_left', 'pad_right'].map((name) => nameToId(mujoco, model, 'GEOM', name));
    const friction = model.geom_friction.slice();
    for (const pad of pads) model.geom_friction.set([1e-4, 1e-5, 1e-5], 3 * pad);
    try {
      session.selectObject('cube');
      await session.deliver('tray_blue');
      finish();
      expect(session.message.tone).toBe('error');
      expect(session.message.say(ko)).toContain('파지 실패');
      expect(simulation.trayOf('cube')).toBeNull();
    } finally {
      model.geom_friction.set(friction);
    }
  });

  it('refuses a tilted object', async () => {
    const { mujoco, model, session, simulation } = cell;
    const address = model.jnt_qposadr[model.body_jntadr[nameToId(mujoco, model, 'BODY', 'cube')]];
    simulation.data.qpos.set([Math.cos(0.2), Math.sin(0.2), 0, 0], address + 3);
    mujoco.mj_forward(model, simulation.data);
    session.selectObject('cube');
    await session.deliver('tray_blue');
    expect(session.activity).toBe('idle');
    expect(session.message.say(ko)).toContain('기울어져');
  });

  for (const [first, second] of [bears, [...bears].reverse()])
    it(`takes the ${first} from the side of the ${second} by front and back, then the ${second} by its cheeks`, async () => {
      const { session, simulation, finish } = cell;
      const beside = simulation.objectBox(second).position;
      const carry = async (name: BearName, tray: TrayName) => {
        session.selectObject(name);
        await session.deliver(tray);
        const bumps = new Set<string>();
        let width = Infinity;
        let upright = 1;
        finish(() => {
          for (const pair of simulation.touch().touching) bumps.add(`${session.phase}: ${pair}`);
          if (session.phase === 'transfer') width = Math.min(width, simulation.width());
          upright = Math.min(upright, simulation.objectBox(name).rotation[8]);
        });
        const { rotation } = simulation.objectBox(name);
        expect(simulation.trayOf(name)).toBe(tray);
        expect([...bumps]).toEqual([]);
        expect(upright).toBeGreaterThan(0.999);
        expect(0.8 * rotation[1] + 0.6 * rotation[4], 'the face is turned to the viewer').toBeGreaterThan(0.5);
        return width;
      };
      expect(await carry(first, 'tray_green')).toBeCloseTo(bearHead.frontAndBack.width, 2);
      expect(distance(simulation.objectBox(second).position, beside)).toBeLessThan(1e-3);
      expect(await carry(second, 'tray_blue')).toBeCloseTo(bearHead.cheeks.width, 2);
    });

  it('still brings plates into the crates after the bears have moved', async () => {
    const { session, simulation, finish } = cell;
    await deliver('bear_brown', 'tray_green');
    await deliver('bear_white', 'tray_blue');
    for (const [name, crate] of [['ring_1', 'crate_2'], ['disc_1', 'crate_1']] as const) {
      session.selectObject(name);
      await session.deliver(crate);
      finish();
      expect(session.message.tone, session.message.say(ko)).toBe('success');
    }
    expect(bears.map((name) => simulation.trayOf(name))).toEqual(['tray_green', 'tray_blue']);
  });

  it('refuses a bear that lies on its back', async () => {
    const { mujoco, model, session, simulation } = cell;
    const address = model.jnt_qposadr[model.body_jntadr[nameToId(mujoco, model, 'BODY', 'bear_white')]];
    simulation.data.qpos.set([Math.SQRT1_2, Math.SQRT1_2, 0, 0], address + 3);
    mujoco.mj_forward(model, simulation.data);
    session.selectObject('bear_white');
    await session.deliver('tray_blue');
    expect(session.activity).toBe('idle');
    expect(session.message.say(ko)).toContain('기울어져');
  });

  it('locks the manual controls while the demo runs and resets at once', async () => {
    const { session, simulation, run } = cell;
    session.selectObject('block');
    await session.deliver('tray_blue');
    run(5);
    expect(session.activity).toBe('demo');
    const target = [...session.target];
    session.setMode('joint');
    session.setJoint(0, 1);
    session.goHome();
    expect(session.mode).toBe('pick');
    expect(session.target).toEqual(target);
    expect(session.setGripper(0)).toBe(false);
    session.reset();
    expect(session.busy).toBe(false);
    run(1);
    expect(simulation.trayOf('block')).toBeNull();
    expect(simulation.objectBox('block').position[0]).toBeCloseTo(-0.4, 3);
  });

  it('cancels planning when reset is pressed', async () => {
    const { session } = cell;
    session.selectObject('cube');
    const planning = session.deliver('tray_green');
    expect(session.activity).toBe('planning');
    session.reset();
    await planning;
    expect(session.activity).toBe('idle');
  });
});
