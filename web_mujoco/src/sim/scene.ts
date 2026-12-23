import type { Files } from './assets.ts';
import type { MjModel, MjSpec, MjsGeom, Mujoco } from './mujoco.ts';
import { addBox, addPads, addServo, attach, attachFrame, collisionGroup, compile, coupleFingers, elementsOf, geomsOf, gripperServo, parse, setBits } from './spec.ts';
import partSizes from '../../mjcf/parts.json' with { type: 'json' };
import { pad } from '../robot/gripper.ts';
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

export const planLimits = {
  tableClearance: 0.03,
  obstacleClearance: 0.006,
  fixtureClearance: 0.003,
  largestObstacle: 0.1,
} as const;


function table(mujoco: Mujoco, files: Files, purpose: 'physics' | 'planning', floor: boolean): MjSpec {
  const spec = parse(mujoco, files, 'profile_table.xml');
  for (const geom of geomsOf(mujoco, spec)) {
    const name = mujoco.mjs_getName(geom.element);
    if (geom.group === collisionGroup) setBits(geom, 2, 2, purpose === 'planning' ? planLimits.tableClearance : 0);
    else if (name === 'floor' && floor) setBits(geom, 2, 2, 0);
  }
  return spec;
}

function assemble(mujoco: Mujoco, files: Files, purpose: 'physics' | 'planning', reference = false): MjSpec {
  const scene = parse(mujoco, files, 'cell.xml');
  attachFrame(mujoco, scene, 'world', parse(mujoco, files, 'parts.xml'), 'parts', 'part_');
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

export function physicsModel(mujoco: Mujoco, files: Files): MjModel {
  const scene = assemble(mujoco, files, 'physics');
  return finishPhysics(mujoco, scene);
}

function actuate(mujoco: Mujoco, scene: MjSpec, id: string, padPrefix: string, bit: number, mask: number) {
  addPads(mujoco, scene, id, padPrefix, bit, mask);
  jointNames.forEach((name, joint) =>
    addServo(mujoco, scene, id + name, servo.stiffness[joint], servo.damping[joint], maxTorque[joint]));
  addServo(mujoco, scene, id + 'rg2_left_outer', gripperServo.stiffness, gripperServo.damping, gripperServo.torque);
}

function finishPhysics(mujoco: Mujoco, scene: MjSpec) {
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_BODY))
    if (mujoco.mjs_getName(element).startsWith('ur_')) mujoco.mjs_asBody(element)!.gravcomp = 1;
  coupleFingers(mujoco, scene);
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
