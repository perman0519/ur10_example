import * as THREE from 'three';
import { assistPrefix } from '../robot/ur10.ts';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { idToName, nameToId, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import { isBear, type BearName } from '../sim/scene.ts';
import { buildBear } from './bear.ts';
import type { Display } from './display.ts';
import type { Pinch } from './pinch.ts';

export interface GeomView {
  body: string;
  id: number;
  local: THREE.Matrix4;
  mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>;
}

export function material([r, g, b]: ArrayLike<number> & Iterable<number>, shine: number): THREE.MeshStandardMaterial {
  return new THREE.MeshStandardMaterial({
    color: new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace),
    metalness: shine > 0.45 ? 0.55 : 0.05,
    roughness: shine > 0.45 ? 0.42 : 0.6,
  });
}

export function modelMaterial(model: MjModel, geom: number): THREE.MeshStandardMaterial {
  const id = model.geom_matid[geom];
  return id >= 0
    ? material(model.mat_rgba.subarray(4 * id, 4 * id + 4), model.mat_specular[id])
    : material(model.geom_rgba.subarray(4 * geom, 4 * geom + 4), 0.3);
}

export const placed = ([px, py, pz]: Iterable<number>, [w, x, y, z]: Iterable<number>) =>
  new THREE.Matrix4().compose(new THREE.Vector3(px, py, pz), new THREE.Quaternion(x, y, z, w), new THREE.Vector3(1, 1, 1));

export function primitive(mujoco: Mujoco, model: MjModel, geom: number): THREE.BufferGeometry | null {
  const { mjGEOM_BOX, mjGEOM_CYLINDER } = mujoco.mjtGeom;
  const [a, b, c] = model.geom_size.subarray(3 * geom, 3 * geom + 3);
  if (model.geom_type[geom] === mjGEOM_BOX.value) return new RoundedBoxGeometry(2 * a, 2 * b, 2 * c, 2, Math.min(0.0015, a / 2, b / 2, c / 2));
  return model.geom_type[geom] === mjGEOM_CYLINDER.value ? new THREE.CylinderGeometry(a, a, 2 * b, 48).rotateX(Math.PI / 2) : null;
}

const tableBody = /^(table|shelf)_profile_table$/;
const tableShade = 0.4;

export function buildGeoms(mujoco: Mujoco, model: MjModel, display: Display, pinches: Record<BearName, Pinch>): GeomView[] {
  const result: GeomView[] = [];
  const show = (view: GeomView) => {
    const { body, mesh } = view;
    if (tableBody.test(body)) mesh.material.color.multiplyScalar(tableShade);
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = false;
    result.push(view);
  };
  for (const geom of display.geoms) {
    const { mesh, position, quaternion, colour, shine } = geom;
    const bodies = geom.body.startsWith('ur_') ? [geom.body, assistPrefix + geom.body.slice(3)] : [geom.body];
    for (const body of bodies) show({
      body, id: nameToId(mujoco, model, 'BODY', body), local: placed(position, quaternion),
      mesh: new THREE.Mesh(display.geometries[mesh], material(colour, shine)),
    });
  }
  for (let geom = 0; geom < model.ngeom; ++geom) {
    if (model.geom_group[geom] !== 2) continue;
    const id = model.geom_bodyid[geom];
    const body = idToName(mujoco, model, 'BODY', id);
    const local = placed(model.geom_pos.subarray(3 * geom, 3 * geom + 3), model.geom_quat.subarray(4 * geom, 4 * geom + 4));
    if (isBear(body)) {
      for (const mesh of buildBear(body, pinches[body])) show({ body, id, local, mesh });
      continue;
    }
    const geometry = primitive(mujoco, model, geom);
    if (geometry) show({ body, id, local, mesh: new THREE.Mesh(geometry, modelMaterial(model, geom)) });
  }
  return result;
}

export function setPose(matrix: THREE.Matrix4, position: ArrayLike<number>, p: number, rotation: ArrayLike<number>, r: number) {
  matrix.set(
    rotation[r], rotation[r + 1], rotation[r + 2], position[p],
    rotation[r + 3], rotation[r + 4], rotation[r + 5], position[p + 1],
    rotation[r + 6], rotation[r + 7], rotation[r + 8], position[p + 2],
    0, 0, 0, 1);
}
