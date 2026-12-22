import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { nameToId } from '../../src/sim/mujoco.ts';
import { objects, trays, type ObjectName, type TrayName } from '../../src/sim/scene.ts';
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

  it('puts all objects into one tray and takes one out again', async () => {
    for (const name of objects) await deliver(name, 'tray_green');
    await deliver('cylinder', 'tray_blue');
    expect(objects.map((name) => cell.simulation.trayOf(name))).toEqual(['tray_green', 'tray_blue', 'tray_green']);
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
