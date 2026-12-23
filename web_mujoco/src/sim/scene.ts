import type { Files } from './assets.ts';
import type { MjModel, MjSpec, MjsElement, MjsGeom, Mujoco } from './mujoco.ts';
import partSizes from '../../mjcf/parts.json' with { type: 'json' };
import { gripperAngle, pad, widestGrip } from '../robot/gripper.ts';
import { assistPrefix, jointNames, maxTorque } from '../robot/ur10.ts';

export const bearKinds = ['bear_brown', 'bear_white'] as const;
export const objectKinds = ['cube', 'cylinder', 'block', ...bearKinds] as const;
export type ObjectKind = (typeof objectKinds)[number];
export type BearKind = (typeof bearKinds)[number];
const copies = <Name extends string>(names: readonly Name[]) => names.flatMap((name) => [`${name}_2`, `${name}_3`] as const);
export const bears = [...bearKinds, ...copies(bearKinds)] as const;
export const spares = copies(objectKinds);
export const objects = [...objectKinds, ...spares] as const;
export const trays = ['tray_green', 'tray_blue'] as const;
export const rings = ['ring_1', 'ring_2', 'ring_3', 'ring_4', 'ring_5'] as const;
export const discs = ['disc_1', 'disc_2', 'disc_3'] as const;
export const lyingDisc = 'disc_3';
export const crates = ['crate_1', 'crate_2'] as const;
export type BearName = (typeof bears)[number];
export type ObjectName = (typeof objects)[number];
export type TrayName = (typeof trays)[number];
export interface Grasp {
  axis: number;
  width: number;
  height: number;
  cost: number;
}
export type PlateKind = 'ring' | 'disc';
export type PlateName = (typeof rings)[number] | (typeof discs)[number];
export type CrateName = (typeof crates)[number];
export type ItemName = ObjectName | PlateName;
export type PlaceName = TrayName | CrateName;
export const plates: readonly PlateName[] = [...rings, ...discs];
export const items: readonly ItemName[] = [...objects, ...plates];
export const places: readonly PlaceName[] = [...trays, ...crates];

const within = <Name extends string>(names: readonly Name[]) => (name: string): name is Name => (names as readonly string[]).includes(name);
const isRing = within(rings);
export const isObject = within(objects);
export const isSpare = within(spares);
export const objectKind = (name: ObjectName) => name.replace(/_\d$/, '') as ObjectKind;
export const isBear = within(bears);
export const isPlate = within(plates);
export const kindOf = (name: PlateName): PlateKind => (isRing(name) ? 'ring' : 'disc');
export const isCrate = within(crates);
export const isItem = within(items);
export const isPlace = within(places);
export const accepts = (place: PlaceName, item: ItemName) => isCrate(place) === isPlate(item);

export const bearHead = {
  cheeks: { axis: 0, width: 0.046, height: 0.02, cost: 0 }, frontAndBack: { axis: 1, width: 0.036, height: 0.02, cost: 3 },
} as const satisfies Record<string, Grasp>;

export const bearBody = {
  core: { centre: [0, 0, -0.012], halfSize: [0.023, 0.018, 0.063] },
  spots: [
    { centre: [0, 0, 0.02], halfSize: [0.023, 0.018, 0.0165], cost: 0 },
    { centre: [0, 0, -0.03], halfSize: [0.021, 0.018, 0.026], cost: 1 },
  ],
} as const;

export const plateSize = (name: PlateName) => {
  const { outer, thickness } = partSizes[kindOf(name)];
  return { radius: outer / 2, thickness };
};
export const crateSize = {
  top: partSizes.crate.height + partSizes.rim.above,
  notch: partSizes.crate.dividerTop - Math.sqrt(partSizes.notch.radius ** 2 - pad.halfSize[0] ** 2),
  slotPitch: (partSizes.crate.width - 2 * partSizes.crate.wall) / partSizes.crate.slots,
} as const;

const { position: rackPosition, length: rackLength, width: rackWidth } = partSizes.rack;
export const rackSize = {
  x: { centre: rackPosition[0], half: rackLength / 2 }, y: { centre: rackPosition[1], half: rackWidth / 2 }, top: rackPosition[2],
} as const;

const { position: [pedestalX, pedestalY, pedestalFoot], height: pedestalHeight, turn: pedestalTurn, length: pedestalLength } = partSizes.pedestal;
export const pedestalSize = {
  centre: [pedestalX, pedestalY], top: pedestalFoot + pedestalHeight, half: pedestalLength / 2, yaw: (pedestalTurn * Math.PI) / 180,
} as const;
export const liesOnPedestal = (
  { position: [x, y, z], rotation, halfSize: [, , half] }: { position: readonly number[]; rotation: ArrayLike<number>; halfSize: readonly number[] },
) => Math.hypot(x - pedestalSize.centre[0], y - pedestalSize.centre[1]) < 0.02 && Math.abs(z - half - pedestalSize.top) < 0.005 && Math.abs(rotation[8]) > Math.cos(Math.PI / 90);

export const servo = {
  stiffness: [12000, 12000, 8000, 2500, 2000, 1000],
  damping: [900, 900, 500, 120, 90, 45],
} as const;
export const gripperServo = { stiffness: 60, damping: 1.5, torque: 3.3 } as const;
const linkage = { solref: [0.004, 1], solimp: [0.99, 0.999, 0.0001] } as const;
const padContact = { solref: [0.004, 1], solimp: [0.8, 0.95, 0.001] } as const;

export const planLimits = {
  tableClearance: 0.03,
  obstacleClearance: 0.006,
  fixtureClearance: 0.003,
  largestObstacle: 0.1,
} as const;

const visualGroup = 2;
const collisionGroup = 3;
const partPrefix = 'part_';

function elementsOf(mujoco: Mujoco, spec: MjSpec, type: Parameters<Mujoco['mjs_firstElement']>[1]): MjsElement[] {
  const result: MjsElement[] = [];
  for (let element = mujoco.mjs_firstElement(spec, type); element; element = mujoco.mjs_nextElement(spec, element))
    result.push(element);
  return result;
}

const geomsOf = (mujoco: Mujoco, spec: MjSpec): MjsGeom[] =>
  elementsOf(mujoco, spec, mujoco.mjtObj.mjOBJ_GEOM).map((element) => mujoco.mjs_asGeom(element)!);

function setBits(geom: MjsGeom, contype: number, conaffinity: number, margin: number) {
  geom.contype = contype;
  geom.conaffinity = conaffinity;
  geom.margin = margin;
}

function parse(mujoco: Mujoco, files: Files, name: string): MjSpec {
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

function table(mujoco: Mujoco, files: Files, purpose: 'physics' | 'planning', floor: boolean): MjSpec {
  const spec = parse(mujoco, files, 'profile_table.xml');
  for (const geom of geomsOf(mujoco, spec)) {
    const name = mujoco.mjs_getName(geom.element);
    if (geom.group === collisionGroup) setBits(geom, 2, 2, purpose === 'planning' ? planLimits.tableClearance : 0);
    else if (name === 'floor' && floor) setBits(geom, 2, 2, 0);
  }
  return spec;
}

function attachParts(mujoco: Mujoco, scene: MjSpec, part: MjSpec) {
  const frame = mujoco.mjs_findFrame(part, 'parts');
  if (!frame || !mujoco.mjs_attach(mujoco.mjs_findBody(scene, 'world')!.element, frame.element, partPrefix, ''))
    throw new Error(`cannot attach the parts: ${mujoco.mjs_getError(scene)}`);
  for (const type of [mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_SITE])
    for (const element of elementsOf(mujoco, scene, type)) {
      const name = mujoco.mjs_getName(element);
      if (name.startsWith(partPrefix)) mujoco.mjs_setName(element, name.slice(partPrefix.length));
    }
}

function attach(mujoco: Mujoco, scene: MjSpec, site: string, part: MjSpec, body: string, prefix: string) {
  const parent = mujoco.mjs_findElement(scene, mujoco.mjtObj.mjOBJ_SITE, site);
  const child = mujoco.mjs_findBody(part, body);
  if (!parent || !child || !mujoco.mjs_attach(parent, child.element, prefix, ''))
    throw new Error(`cannot attach ${body} to ${site}: ${mujoco.mjs_getError(scene)}`);
}

function assemble(mujoco: Mujoco, files: Files, purpose: 'physics' | 'planning', reference = false): MjSpec {
  const scene = parse(mujoco, files, 'cell.xml');
  attachParts(mujoco, scene, parse(mujoco, files, 'parts.xml'));
  attach(mujoco, scene, 'table_mount', table(mujoco, files, purpose, purpose === 'physics'), 'profile_table', 'table_');
  attach(mujoco, scene, 'shelf_mount', table(mujoco, files, purpose, false), 'profile_table', 'shelf_');
  if (reference) {
    mujoco.mjs_delete(scene, mujoco.mjs_findBody(scene, 'stand')!.element);
    attachArm(mujoco, files, scene, 'robot_mount', 'ur_', 4, 3);
  } else {
    for (const side of ['left', 'right']) {
      const [bit, mask] = side === 'left' ? [4, 3 | 16] : [16, 3 | 4 | (purpose === 'physics' ? 8 : 0)];
      const id = side === 'left' ? 'ur_' : assistPrefix;
      attachArm(mujoco, files, scene, side + '_mount', id, bit, mask);
      if (purpose === 'physics') actuate(mujoco, scene, id, side === 'left' ? 'pad_' : 'assist_pad_', bit, mask);
    }
  }
  return scene;
}

function attachArm(mujoco: Mujoco, files: Files, scene: MjSpec, mount: string, id: string, bit: number, mask: number) {
  const arm = parse(mujoco, files, 'ur10_cb3.xml');
  const gripper = parse(mujoco, files, 'rg2.xml');

  for (const geom of geomsOf(mujoco, arm)) if (geom.group === collisionGroup) setBits(geom, 1, 3, 0);
  for (const geom of geomsOf(mujoco, gripper)) if (geom.group === collisionGroup) setBits(geom, bit, mask, 0);
  mujoco.mjs_delete(gripper, mujoco.mjs_findElement(gripper, mujoco.mjtObj.mjOBJ_GEOM, 'camera')!);

  attach(mujoco, scene, mount, arm, 'base_link_inertia', id);
  attach(mujoco, scene, id + 'tool0', gripper, 'base', id + 'rg2_');
}

function addBox(mujoco: Mujoco, scene: MjSpec, body: string, name: string, position: readonly number[], size: readonly number[]) {
  const parent = mujoco.mjs_findBody(scene, body);
  const geom = parent && mujoco.mjs_addGeom(parent, mujoco.mjs_getSpecDefault(scene)!);
  if (!geom) throw new Error(`cannot add ${name} to ${body}`);
  mujoco.mjs_setName(geom.element, name);
  geom.type = mujoco.mjtGeom.mjGEOM_BOX;
  geom.pos.set(position);
  geom.size.set(size);
  return geom;
}

function addServo(mujoco: Mujoco, scene: MjSpec, joint: string, stiffness: number, damping: number, torque: number) {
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

function compile(mujoco: Mujoco, scene: MjSpec): MjModel {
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

export function physicsModel(mujoco: Mujoco, files: Files): MjModel {
  const scene = assemble(mujoco, files, 'physics');
  return finishPhysics(mujoco, scene);
}

function actuate(mujoco: Mujoco, scene: MjSpec, id: string, padPrefix: string, bit: number, mask: number) {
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
  jointNames.forEach((name, joint) =>
    addServo(mujoco, scene, id + name, servo.stiffness[joint], servo.damping[joint], maxTorque[joint]));
  addServo(mujoco, scene, id + 'rg2_left_outer', gripperServo.stiffness, gripperServo.damping, gripperServo.torque);
}

function finishPhysics(mujoco: Mujoco, scene: MjSpec) {
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_BODY))
    if (mujoco.mjs_getName(element).startsWith('ur_')) mujoco.mjs_asBody(element)!.gravcomp = 1;
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_JOINT))
    if (mujoco.mjs_getName(element).includes('_rg2_')) mujoco.mjs_asJoint(element)!.range[0] = gripperAngle(widestGrip);
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_EQUALITY)) {
    const equality = mujoco.mjs_asEquality(element)!;
    equality.solref.set(linkage.solref);
    equality.solimp.set(linkage.solimp);
  }
  return compile(mujoco, scene);
}

export function planningModel(mujoco: Mujoco, files: Files, reference = false): MjModel {
  const scene = assemble(mujoco, files, 'planning', reference);
  scene.compiler.discardvisual = true;
  const bodyOf = (geom: MjsGeom) => mujoco.mjs_getName(mujoco.mjs_getParent(geom.element)!.element);
  const fixed: readonly string[] = [...places, 'rack', 'pedestal'];
  const all = geomsOf(mujoco, scene);
  for (const geom of all)
    if (geom.contype && fixed.includes(bodyOf(geom))) setBits(geom, 2, 2, planLimits.fixtureClearance);
  const samples = [rings[0], discs[0]].map((name) =>
    [`carried_${kindOf(name)}`, all.filter((geom) => geom.contype && bodyOf(geom) === name)] as const);
  for (const name of objects) {
    const old = mujoco.mjs_findBody(scene, name)!;
    mujoco.mjs_delete(scene, old.element);
    const body = mujoco.mjs_addBody(mujoco.mjs_findBody(scene, 'world')!, mujoco.mjs_getSpecDefault(scene)!)!;
    mujoco.mjs_setName(body.element, name);
    body.mocap = true;
    body.pos.set([0, 0, -5]);
    const geom = addBox(mujoco, scene, name, name, [0, 0, 0], Array(3).fill(planLimits.largestObstacle));
    setBits(geom, 2, 2, planLimits.obstacleClearance);
  }
  const holder = (name: string) => {
    const body = mujoco.mjs_addBody(mujoco.mjs_findBody(scene, 'ur_rg2_base')!, mujoco.mjs_getSpecDefault(scene)!)!;
    mujoco.mjs_setName(body.element, name);
  };
  holder('carried');
  setBits(addBox(mujoco, scene, 'carried', 'carried', [0, 0, 0], Array(3).fill(planLimits.largestObstacle)), 0, 3, 0);
  for (const [body, solids] of samples) {
    holder(body);
    solids.forEach((solid, index) => {
      const copy = addBox(mujoco, scene, body, `${body}_${index}`, [...solid.pos], [...solid.size]);
      copy.quat.set([...solid.quat]);
      setBits(copy, 0, 3, 0);
    });
  }
  for (const name of plates) {
    const body = mujoco.mjs_findBody(scene, name)!;
    mujoco.mjs_delete(scene, mujoco.mjs_firstChild(body, mujoco.mjtObj.mjOBJ_JOINT, 0)!);
    body.mocap = true;
    for (const geom of geomsOf(mujoco, scene)) if (geom.contype && bodyOf(geom) === name) setBits(geom, 2, 2, planLimits.obstacleClearance);
  }
  return compile(mujoco, scene);
}
