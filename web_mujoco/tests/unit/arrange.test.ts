import { beforeAll, beforeEach, describe, expect, it } from 'vitest';
import { nameToId } from '../../src/sim/mujoco.ts';
import { objectKinds, spares } from '../../src/sim/scene.ts';
import { createCell, type Cell } from './setup.ts';

let cell: Cell;
beforeAll(async () => {
  cell = await createCell();
});
beforeEach(() => {
  cell.session.reset();
  cell.session.setMode('pick');
});

const at = (name: Parameters<Cell['simulation']['objectBox']>[0]) => cell.simulation.objectBox(name).position;

describe('arranging the table', () => {
  it('starts without the extra objects and keeps them parked', () => {
    const { simulation, run } = cell;
    const before = spares.map(at);
    run(2);
    expect(spares.filter((name) => simulation.isPresent(name))).toEqual([]);
    spares.forEach((name, index) => at(name).forEach((value, axis) => expect(value).toBeCloseTo(before[index][axis], 6)));
  });

  it('adds two more of every kind, standing where they were put', () => {
    const { session, simulation, run } = cell;
    for (const kind of objectKinds) session.addObject(kind);
    const added = spares.filter((name) => simulation.isPresent(name));
    expect(added.length).toBe(5);
    const before = added.map(at);
    run(1);
    added.forEach((name, index) => expect(Math.hypot(...at(name).map((value, axis) => value - before[index][axis]))).toBeLessThan(0.005));
  });

  it('delivers an added object', async () => {
    const { session, simulation, finish } = cell;
    session.addObject('cube');
    await session.deliver('tray_green');
    finish();
    expect(simulation.trayOf('cube_2')).toBe('tray_green');
  });

  it('moves an object, but not into another one or off the table', () => {
    const { session, simulation, run } = cell;
    expect(session.moveObject('cube', -0.45, 0.05)).toBe(true);
    run(0.5);
    expect(at('cube')[0]).toBeCloseTo(-0.45, 2);
    expect(at('cube')[1]).toBeCloseTo(0.05, 2);
    const [x, y] = at('cylinder');
    expect(session.moveObject('cube', x, y)).toBe(false);
    expect(session.moveObject('cube', -3, 0)).toBe(false);
    expect(at('cube')[0]).toBeCloseTo(-0.45, 2);
    expect(simulation.isPresent('cube')).toBe(true);
  });

  it('removes an object, and Reset brings the starting layout back', () => {
    const { session, simulation } = cell;
    session.addObject('block');
    session.selectObject('cube');
    session.removeSelected();
    expect(simulation.isPresent('cube')).toBe(false);
    session.reset();
    expect(simulation.isPresent('cube')).toBe(true);
    expect(simulation.isPresent('block_2')).toBe(false);
  });

  it.each([
    ['bear_brown', 'on its back', [1, 0, 0], -90], ['bear_brown', 'on its front', [1, 0, 0], 90],
    ['bear_white', 'on its side', [0, 1, 0], 90], ['bear_white', 'upside down', [1, 0, 0], 180],
    ['cylinder', 'lying', [1, 0, 0], 90],
  ] as const)('picks up the %s %s', async (name, _, axis, degrees) => {
    const { mujoco, model, session, simulation, run, finish } = cell;
    const half = (degrees * Math.PI) / 360;
    const address = model.jnt_qposadr[model.body_jntadr[nameToId(mujoco, model, 'BODY', name)]];
    simulation.data.qpos.set([-0.4, -0.06, 0.09, Math.cos(half), ...axis.map((value) => value * Math.sin(half))], address);
    for (const other of objectKinds) if (other !== name) simulation.removeObject(other);
    run(3);
    session.selectObject(name);
    await session.deliver('tray_green');
    finish();
    expect(simulation.trayOf(name)).toBe('tray_green');
  });

  it('keeps the arrangement through save and restore', () => {
    const { session, simulation } = cell;
    session.addObject('cylinder');
    const saved = session.save();
    session.reset();
    session.restore(saved);
    expect(simulation.isPresent('cylinder_2')).toBe(true);
  });
});
