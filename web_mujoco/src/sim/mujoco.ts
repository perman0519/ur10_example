import type { MainModule, MjData, MjModel, MjSpec, MjsElement, MjsGeom } from '@mujoco/mujoco';

export type Mujoco = MainModule;
export type { MjData, MjModel, MjSpec, MjsElement, MjsGeom };

export function nameToId(mujoco: Mujoco, model: MjModel, type: 'BODY' | 'JOINT' | 'GEOM' | 'SITE' | 'ACTUATOR' | 'CAMERA', name: string): number {
  const id = mujoco.mj_name2id(model, mujoco.mjtObj[`mjOBJ_${type}`].value, name);
  if (id < 0) throw new Error(`not in the model: ${name}`);
  return id;
}

export function idToName(mujoco: Mujoco, model: MjModel, type: 'BODY' | 'GEOM' | 'SITE', id: number): string {
  const starts = { BODY: model.name_bodyadr, GEOM: model.name_geomadr, SITE: model.name_siteadr }[type];
  return model.names[starts[id]] ? mujoco.mj_id2name(model, mujoco.mjtObj[`mjOBJ_${type}`].value, id) : '';
}
