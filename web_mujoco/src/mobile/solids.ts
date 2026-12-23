import * as THREE from 'three';
import { mergeGeometries } from 'three/addons/utils/BufferGeometryUtils.js';
import { idToName, nameToId, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import type { Display } from '../view/display.ts';
import { material, modelMaterial, placed, primitive } from '../view/meshes.ts';

export interface Solid {
  body: string;
  id: number;
  material: string;
  mesh: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>;
}

type Look = Partial<Pick<THREE.MeshStandardMaterial, 'metalness' | 'roughness' | 'emissiveIntensity' | 'envMapIntensity'>> & { emissive?: number };
const looks: Record<string, Look> = {
  mir_light: { emissive: 0x0070ff, emissiveIntensity: 1.1, roughness: 0.4 },
  mir_cover: { metalness: 0.15, roughness: 0.46 },
  mir_bumper: { metalness: 0, roughness: 0.72 },
  mir_plate: { metalness: 0.6, roughness: 0.45 },
  shell: { metalness: 0.35, roughness: 0.5 },
  lid: { metalness: 0.35, roughness: 0.55 },
  pedestal: { metalness: 0.4, roughness: 0.5 },
  steel: { metalness: 0.7, roughness: 0.42 },
  frame: { metalness: 0, roughness: 0.5 },
  foam: { metalness: 0, roughness: 0.9 },
  spacer: { metalness: 0, roughness: 0.9 },
  machined: { metalness: 0.85, roughness: 0.32 },
  metal: { metalness: 0.9, roughness: 0.28 },
  lamp: { emissive: 0x19e07a, emissiveIntensity: 1.6 },
  stop: { roughness: 0.35 },
  hose: { roughness: 0.55 },
  ur_light: { metalness: 0.9, roughness: 0.34 },
  ur_blue: { metalness: 0, roughness: 0.42 },
  ur_grey: { metalness: 0.1, roughness: 0.55 },
  disc: { metalness: 0.8, roughness: 0.34 },
  profile: { metalness: 0.85, roughness: 0.38 },
  crate: { metalness: 0, roughness: 0.48 },
  hub: { metalness: 0.8, roughness: 0.4 },
  tyre: { roughness: 0.85 },
};

function dressed(name: string, plain: THREE.MeshStandardMaterial): THREE.MeshStandardMaterial {
  const { emissive, ...look } = looks[name] ?? {};
  Object.assign(plain, look);
  if (emissive !== undefined) plain.emissive.setHex(emissive);
  return plain;
}

export function buildSolids(mujoco: Mujoco, model: MjModel, display: Display): Solid[] {
  const groups = new Map<string, { body: string; material: string; look: THREE.MeshStandardMaterial; geometries: THREE.BufferGeometry[] }>();
  const add = (body: string, name: string, look: () => THREE.MeshStandardMaterial, geometry: THREE.BufferGeometry, local: THREE.Matrix4) => {
    const key = `${body} ${name}`;
    let group = groups.get(key);
    if (!group) groups.set(key, (group = { body, material: name, look: dressed(name, look()), geometries: [] }));
    const copy = geometry.clone().applyMatrix4(local);
    copy.deleteAttribute('uv');
    if (!copy.index) copy.setIndex(Array.from({ length: copy.attributes.position.count }, (_, vertex) => vertex));
    group.geometries.push(copy);
  };
  for (const { body, mesh, position, quaternion, colour, shine, material: name = `${colour}` } of display.geoms)
    add(body, name, () => material(colour, shine), display.geometries[mesh], placed(position, quaternion));
  for (let geom = 0; geom < model.ngeom; ++geom) {
    if (model.geom_group[geom] !== 2) continue;
    const geometry = primitive(mujoco, model, geom);
    if (!geometry) continue;
    const id = model.geom_matid[geom];
    const name = id < 0 ? 'plain' : mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_MATERIAL.value, id).replace(/^(rig|mir)_(?!light|cover|bumper|plate)/, '');
    add(idToName(mujoco, model, 'BODY', model.geom_bodyid[geom]), name, () => modelMaterial(model, geom), geometry,
      placed(model.geom_pos.subarray(3 * geom, 3 * geom + 3), model.geom_quat.subarray(4 * geom, 4 * geom + 4)));
  }
  return [...groups.values()].map(({ body, material: name, look, geometries }) => {
    const mesh = new THREE.Mesh(mergeGeometries(geometries), look);
    mesh.castShadow = mesh.receiveShadow = true;
    mesh.matrixAutoUpdate = false;
    return { body, id: nameToId(mujoco, model, 'BODY', body), material: name, mesh };
  });
}
