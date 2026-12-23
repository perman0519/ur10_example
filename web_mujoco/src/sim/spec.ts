import { gripperAngle, pad, widestGrip } from '../robot/gripper.ts';
import type { Files } from './assets.ts';
import type { MjModel, MjSpec, MjsElement, MjsGeom, Mujoco } from './mujoco.ts';

export const visualGroup = 2;
export const collisionGroup = 3;
export const gripperServo = { stiffness: 60, damping: 1.5, torque: 3.3 } as const;
const linkage = { solref: [0.004, 1], solimp: [0.99, 0.999, 0.0001] } as const;
const padContact = { solref: [0.004, 1], solimp: [0.8, 0.95, 0.001] } as const;

export function elementsOf(mujoco: Mujoco, spec: MjSpec, type: Parameters<Mujoco['mjs_firstElement']>[1]): MjsElement[] {
  const result: MjsElement[] = [];
  for (let element = mujoco.mjs_firstElement(spec, type); element; element = mujoco.mjs_nextElement(spec, element))
    result.push(element);
  return result;
}

export const geomsOf = (mujoco: Mujoco, spec: MjSpec): MjsGeom[] =>
  elementsOf(mujoco, spec, mujoco.mjtObj.mjOBJ_GEOM).map((element) => mujoco.mjs_asGeom(element)!);

export function setBits(geom: MjsGeom, contype: number, conaffinity: number, margin: number) {
  geom.contype = contype;
  geom.conaffinity = conaffinity;
  geom.margin = margin;
}

export function parse(mujoco: Mujoco, files: Files, name: string): MjSpec {
  const text = files.get(name);
  if (!text) throw new Error(`missing model file ${name}`);
  const spec = mujoco.parseXMLString(new TextDecoder().decode(text));
  dropDisplayMeshes(mujoco, spec);
  return spec;
}

function dropDisplayMeshes(mujoco: Mujoco, spec: MjSpec) {
  const used = new Set<string>();
  for (const geom of geomsOf(mujoco, spec)) {
    if (geom.type !== mujoco.mjtGeom.mjGEOM_MESH) continue;
    if (geom.group === visualGroup) mujoco.mjs_delete(spec, geom.element);
    else used.add(geom.meshname);
  }
  for (const mesh of elementsOf(mujoco, spec, mujoco.mjtObj.mjOBJ_MESH))
    if (!used.has(mujoco.mjs_getName(mesh))) mujoco.mjs_delete(spec, mesh);
}

export function attach(mujoco: Mujoco, scene: MjSpec, site: string, part: MjSpec, body: string, prefix: string) {
  const parent = mujoco.mjs_findElement(scene, mujoco.mjtObj.mjOBJ_SITE, site);
  const child = mujoco.mjs_findBody(part, body);
  if (!parent || !child || !mujoco.mjs_attach(parent, child.element, prefix, ''))
    throw new Error(`cannot attach ${body} to ${site}: ${mujoco.mjs_getError(scene)}`);
}

export function attachFrame(mujoco: Mujoco, scene: MjSpec, body: string, part: MjSpec, name: string, prefix: string) {
  const frame = mujoco.mjs_findFrame(part, name);
  if (!frame || !mujoco.mjs_attach(mujoco.mjs_findBody(scene, body)!.element, frame.element, prefix, ''))
    throw new Error(`cannot attach ${name} to ${body}: ${mujoco.mjs_getError(scene)}`);
  for (const type of [mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_SITE])
    for (const element of elementsOf(mujoco, scene, type)) {
      const given = mujoco.mjs_getName(element);
      if (given.startsWith(prefix)) mujoco.mjs_setName(element, given.slice(prefix.length));
    }
}

export function addBox(mujoco: Mujoco, scene: MjSpec, body: string, name: string, position: readonly number[], size: readonly number[]) {
  const parent = mujoco.mjs_findBody(scene, body);
  const geom = parent && mujoco.mjs_addGeom(parent, mujoco.mjs_getSpecDefault(scene)!);
  if (!geom) throw new Error(`cannot add ${name} to ${body}`);
  mujoco.mjs_setName(geom.element, name);
  geom.type = mujoco.mjtGeom.mjGEOM_BOX;
  geom.pos.set(position);
  geom.size.set(size);
  return geom;
}

export function addServo(mujoco: Mujoco, scene: MjSpec, joint: string, stiffness: number, damping: number, torque: number) {
  const actuator = mujoco.mjs_addActuator(scene, mujoco.mjs_getSpecDefault(scene)!);
  if (!actuator) throw new Error(`cannot add an actuator to ${joint}`);
  mujoco.mjs_setName(actuator.element, joint);
  actuator.target = joint;
  actuator.trntype = mujoco.mjtTrn.mjTRN_JOINT;
  actuator.gaintype = mujoco.mjtGain.mjGAIN_FIXED;
  actuator.biastype = mujoco.mjtBias.mjBIAS_AFFINE;
  actuator.gainprm[0] = stiffness;
  actuator.biasprm[1] = -stiffness;
  actuator.biasprm[2] = -damping;
  actuator.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE;
  actuator.forcerange.set([-torque, torque]);
}

export function compile(mujoco: Mujoco, scene: MjSpec): MjModel {
  const model = mujoco.mj_compile(scene);
  if (!model) throw new Error(`cannot compile the scene: ${mujoco.mjs_getError(scene)}`);
  return model;
}

export function mountMeshes(mujoco: Mujoco, files: Files) {
  for (const [name, bytes] of files) {
    if (!name.includes('/')) continue;
    const slash = name.lastIndexOf('/');
    mujoco.FS_createPath('/', name.slice(0, slash), true, true);
    mujoco.FS_createDataFile(`/${name.slice(0, slash)}`, name.slice(slash + 1), bytes, true, true, false);
  }
}

export function addPads(mujoco: Mujoco, scene: MjSpec, id: string, padPrefix: string, bit: number, mask: number) {
  const rubber = id + 'rg2_rubber';
  for (const side of ['left', 'right']) {
    const geom = addBox(mujoco, scene, `${id}rg2_${side}_finger`, padPrefix + side, pad.position, pad.halfSize);
    setBits(geom, bit, mask, 0);
    geom.group = visualGroup;
    geom.material = rubber;
    geom.condim = 6;
    geom.priority = 1;
    geom.friction.set([1.1, 0.02, 0.001]);
    geom.mass = 0.002;
    geom.solref.set(padContact.solref);
    geom.solimp.set(padContact.solimp);
  }
}

export function coupleFingers(mujoco: Mujoco, scene: MjSpec) {
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_JOINT))
    if (mujoco.mjs_getName(element).includes('_rg2_')) mujoco.mjs_asJoint(element)!.range[0] = gripperAngle(widestGrip);
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_EQUALITY)) {
    const equality = mujoco.mjs_asEquality(element)!;
    equality.solref.set(linkage.solref);
    equality.solimp.set(linkage.solimp);
  }
}
