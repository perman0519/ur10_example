import type { MainModule, MjData, MjModel, MjSpec, MjsElement, MjsGeom } from '@mujoco/mujoco';

export type Mujoco = MainModule;
export type { MjData, MjModel, MjSpec, MjsElement, MjsGeom };

export function nameToId(mujoco: Mujoco, model: MjModel, type: 'BODY' | 'JOINT' | 'GEOM' | 'SITE' | 'ACTUATOR', name: string): number {
  const id = mujoco.mj_name2id(model, mujoco.mjtObj[`mjOBJ_${type}`].value, name);
  if (id < 0) throw new Error(`not in the model: ${name}`);
  return id;
}

export function idToName(mujoco: Mujoco, model: MjModel, type: 'BODY' | 'GEOM', id: number): string {
  return mujoco.mj_id2name(model, mujoco.mjtObj[`mjOBJ_${type}`].value, id) ?? '';
}
