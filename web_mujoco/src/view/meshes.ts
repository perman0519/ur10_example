import * as THREE from 'three';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import { idToName, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import { isBear, type BearName } from '../sim/scene.ts';
import { buildBear } from './bear.ts';
import type { Pinch } from './pinch.ts';

export interface GeomView {
  geom: number;
  body: string;
  mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>;
}

function meshGeometry(model: MjModel, id: number): THREE.BufferGeometry {
  const vertices = model.mesh_vert.subarray(3 * model.mesh_vertadr[id], 3 * (model.mesh_vertadr[id] + model.mesh_vertnum[id]));
  const normals = model.mesh_normal.subarray(3 * model.mesh_normaladr[id], 3 * (model.mesh_normaladr[id] + model.mesh_normalnum[id]));
  const first = 3 * model.mesh_faceadr[id];
  const count = 3 * model.mesh_facenum[id];
  const faces = model.mesh_face.subarray(first, first + count);
  const faceNormals = model.mesh_facenormal.subarray(first, first + count);
  const position = new Float32Array(3 * count);
  const normal = new Float32Array(3 * count);
  for (let corner = 0; corner < count; ++corner)
    for (let axis = 0; axis < 3; ++axis) {
      position[3 * corner + axis] = vertices[3 * faces[corner] + axis];
      normal[3 * corner + axis] = normals[3 * faceNormals[corner] + axis];
    }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.BufferAttribute(position, 3));
  geometry.setAttribute('normal', new THREE.BufferAttribute(normal, 3));
  return geometry;
}

function material(model: MjModel, geom: number): THREE.MeshStandardMaterial {
  const id = model.geom_matid[geom];
  const [r, g, b] = id >= 0 ? model.mat_rgba.subarray(4 * id, 4 * id + 4) : model.geom_rgba.subarray(4 * geom, 4 * geom + 4);
  const shine = id >= 0 ? model.mat_specular[id] : 0.3;
  return new THREE.MeshStandardMaterial({
    color: new THREE.Color().setRGB(r, g, b, THREE.SRGBColorSpace),
    metalness: shine > 0.45 ? 0.55 : 0.05,
    roughness: shine > 0.45 ? 0.42 : 0.6,
  });
}

const tableBody = /^(table|shelf)_profile_table$/;
const tableShade = 0.4;

export function buildGeoms(mujoco: Mujoco, model: MjModel, pinches: Record<BearName, Pinch>): GeomView[] {
  const cache = new Map<number, THREE.BufferGeometry>();
  const { mjGEOM_MESH, mjGEOM_BOX, mjGEOM_CYLINDER } = mujoco.mjtGeom;
  const result: GeomView[] = [];
  const show = (geom: number, body: string, mesh: GeomView['mesh']) => {
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = false;
    result.push({ geom, body, mesh });
  };
  for (let geom = 0; geom < model.ngeom; ++geom) {
    if (model.geom_group[geom] !== 2) continue;
    const body = idToName(mujoco, model, 'BODY', model.geom_bodyid[geom]);
    if (isBear(body)) {
      for (const mesh of buildBear(body, pinches[body])) show(geom, body, mesh);
      continue;
    }
    const [a, b, c] = model.geom_size.subarray(3 * geom, 3 * geom + 3);
    let geometry: THREE.BufferGeometry;
    if (model.geom_type[geom] === mjGEOM_MESH.value) {
      const id = model.geom_dataid[geom];
      geometry = cache.get(id) ?? meshGeometry(model, id);
      cache.set(id, geometry);
    } else if (model.geom_type[geom] === mjGEOM_BOX.value) {
      geometry = new RoundedBoxGeometry(2 * a, 2 * b, 2 * c, 2, Math.min(0.0015, a / 2, b / 2, c / 2));
    } else if (model.geom_type[geom] === mjGEOM_CYLINDER.value) {
      geometry = new THREE.CylinderGeometry(a, a, 2 * b, 48).rotateX(Math.PI / 2);
    } else continue;
    const mesh = new THREE.Mesh(geometry, material(model, geom));
    if (tableBody.test(body)) mesh.material.color.multiplyScalar(tableShade);
    show(geom, body, mesh);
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
