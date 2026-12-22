import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { ko } from '../../src/app/text.ts';
import { radians } from '../../src/robot/ur10.ts';
import { createCell, distance, type Cell } from './setup.ts';

let cell: Cell;
beforeAll(async () => {
  cell = await createCell();
});
beforeEach(() => {
  cell.session.reset();
  cell.session.setMode('pick');
});

const practise = async () => {
  const { session, finish, run } = cell;
  session.reset();
  session.setMode('pick');
  session.selectObject('cylinder');
  await session.deliver('tray_blue');
  finish();
  session.setMode('joint');
  session.setJoint(0, radians(25));
  session.execute();
  run(0.4);
};

describe('saving the scene', () => {
  it('continues a transfer exactly where it was, whatever happened in between', async () => {
    const { session, simulation, run, finish } = cell;
    session.selectObject('cube');
    await session.deliver('tray_green');
    while (session.phase !== 'transfer') run(0.01);
    const saved = session.save();
    const { plan } = session;
    finish();
    const expected = Array.from(simulation.data.qpos as Float64Array);
    const deliveries = session.deliveries;

    await practise();
    session.restore(saved);
    expect(session.activity).toBe('demo');
    expect(session.mode).toBe('pick');
    expect(session.phase).toBe('transfer');
    expect(session.plan).toBe(plan);
    expect(simulation.touch().held).toBe('cube');
    const before = session.deliveries;
    finish();
    expect(session.deliveries).toBe(before + 1);
    expect(deliveries).toBeGreaterThan(0);
    expect(simulation.trayOf('cube')).toBe('tray_green');
    expect(simulation.trayOf('cylinder')).toBeNull();
    expect(distance(simulation.data.qpos, expected)).toBeLessThan(1e-3);
  });

  it('keeps a paused motion, an unexecuted target and the message', async () => {
    const { session, simulation, run } = cell;
    session.setMode('joint');
    session.setJoint(1, radians(-100));
    session.setGripper(0.04);
    run(1);
    const { target, message } = session;
    session.setPaused(true);
    const saved = session.save();
    await practise();
    session.restore(saved);
    expect(session.paused).toBe(true);
    expect(session.target).toEqual(target);
    expect(session.message).toBe(message);
    expect(session.busy).toBe(false);
    expect(simulation.gripperGoal).toBeCloseTo(0.04, 9);
    expect(simulation.width()).toBeCloseTo(0.04, 2);
    const still = simulation.joints();
    run(0.2);
    expect(simulation.joints()).toEqual(still);
  });

  it('cancels planning before saving, and does not start the old plan afterwards', async () => {
    const { session, run } = cell;
    session.selectObject('cube');
    const planning = session.deliver('tray_green');
    const saved = session.save();
    expect(session.message.say(ko)).toBe(ko.planCancelled);
    await planning;
    session.restore(saved);
    run(0.1);
    expect(session.activity).toBe('idle');
    expect(session.selected).toBe('cube');
  });
});

describe('knowing whether anything was changed', () => {
  it('is pristine only until the first motion, selection, mode change or gripper move', async () => {
    const { session, finish } = cell;
    expect(session.pristine).toBe(true);
    session.selectObject('cube');
    expect(session.pristine).toBe(false);
    session.selectObject('cube');
    expect(session.pristine).toBe(true);
    session.setMode('joint');
    expect(session.pristine).toBe(false);
    session.setGripper(0.05);
    session.setGripper(0.1);
    session.setMode('pick');
    expect(session.pristine).toBe(false);
    session.reset();
    expect(session.pristine).toBe(true);
    session.selectObject('cube');
    await session.deliver('tray_green');
    finish();
    expect(session.pristine).toBe(false);
  });

  it('counts only transfers that were finished', async () => {
    const { session, run, finish } = cell;
    const { deliveries } = session;
    session.selectObject('cube');
    await session.deliver('tray_green');
    run(1);
    session.stop();
    finish();
    expect(session.deliveries).toBe(deliveries);
  });
});
