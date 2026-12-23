import { Session } from '../../src/app/session.ts';
import { Planner } from '../../src/planning/planner.ts';
import { PlanningRobot } from '../../src/planning/planning-robot.ts';
import { loadArmIk } from '../../src/robot/arm-ik.ts';
import { loadForNode } from './load.ts';
import { physicsModel, planningModel } from '../../src/sim/scene.ts';
import { Simulation } from '../../src/sim/simulation.ts';
import { mountMeshes } from '../../src/sim/spec.ts';

export async function createCell() {
  const { mujoco, files, armIk } = await loadForNode();
  mountMeshes(mujoco, files);
  const model = physicsModel(mujoco, files);
  const simulation = new Simulation(mujoco, model);
  const planner = new Planner(new PlanningRobot(mujoco, planningModel(mujoco, files)), await loadArmIk(armIk));
  const session = new Session(simulation, planner);
  let now = 0;
  const run = (seconds: number, each?: () => void) => {
    for (const end = now + seconds * 1000; now < end; ) {
      now += 10;
      session.tick(now);
      each?.();
    }
  };
  const finish = (each?: () => void) => {
    for (let waited = 0; session.busy; waited += 0.01) {
      if (waited > 60) throw new Error('the motion does not end');
      run(0.01, each);
    }
  };
  session.tick(now);
  return { mujoco, files, model, simulation, planner, session, run, finish };
}

export type Cell = Awaited<ReturnType<typeof createCell>>;
export const distance = (a: ArrayLike<number>, b: ArrayLike<number>) =>
  Math.hypot(...Array.from(a, (value, index) => value - b[index]));
