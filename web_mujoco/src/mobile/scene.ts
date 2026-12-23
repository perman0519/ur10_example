import { gripperServo } from '../sim/spec.ts';
import type { Files } from '../sim/assets.ts';
import type { MjModel, MjsGeom, MjSpec, Mujoco } from '../sim/mujoco.ts';
import { addBox, addPads, addServo, attach, attachFrame, collisionGroup, compile, coupleFingers, elementsOf, geomsOf, parse, setBits } from '../sim/spec.ts';
import { jointNames } from '../robot/ur10.ts';
import { kindFor, plates } from './plates.ts';
import { cameraId, cameraNames, depthCamera, mounts, mountTurn } from './sensors.ts';
import { armServo, maxTorque, prefixOf, sides, wheel, wheels, type Side } from './robot.ts';

export const bit = { fixture: 1, body: 2, left: 4, right: 8, leftHand: 16, rightHand: 32, plate: 64, wheel: 128 } as const;
const arms = bit.left | bit.right;
const hands = bit.leftHand | bit.rightHand;
export const everything = bit.fixture | bit.body | arms | hands | bit.plate;
const handBit = (side: Side) => (side === 'left' ? bit.leftHand : bit.rightHand);
export const basePrefix = 'mir_';
const clearance = { fixture: 0.003, body: 0.012, arm: 0.012, hand: 0.004 } as const;

function addRobot(mujoco: Mujoco, files: Files, scene: MjSpec, purpose: 'physics' | 'planning') {
  const base = parse(mujoco, files, 'mir250.xml');
  const rig = parse(mujoco, files, 'rig.xml');
  const margin = purpose === 'planning' ? clearance.body : 0;
  for (const geom of [...geomsOf(mujoco, base), ...geomsOf(mujoco, rig)]) {
    if (geom.group !== collisionGroup) continue;
    if (mujoco.mjs_getName(geom.element).endsWith('_tread')) setBits(geom, bit.wheel, bit.fixture, 0);
    else setBits(geom, bit.body, bit.fixture | arms | hands | bit.plate, margin);
  }
  attachFrame(mujoco, scene, 'world', base, 'robot', basePrefix);
  attachFrame(mujoco, scene, 'mir', rig, 'rig', 'rig_');
  for (const side of sides) {
    const id = prefixOf(side);
    const arm = parse(mujoco, files, 'ur7e.xml');
    const hand = parse(mujoco, files, 'rg2.xml');
    const reach = purpose === 'planning' ? clearance.arm : 0;
    for (const geom of geomsOf(mujoco, arm)) if (geom.group === collisionGroup) setBits(geom, bit[side], everything, reach);
    for (const geom of geomsOf(mujoco, hand)) if (geom.group === collisionGroup) setBits(geom, handBit(side), everything & ~handBit(side), purpose === 'planning' ? clearance.hand : 0);
    mujoco.mjs_delete(hand, mujoco.mjs_findElement(hand, mujoco.mjtObj.mjOBJ_GEOM, 'camera')!);
    attach(mujoco, scene, id + 'mount', arm, 'base_link_inertia', id);
    attach(mujoco, scene, id + 'tool0', hand, 'base', id + 'rg2_');
  }
}

function factory(mujoco: Mujoco, files: Files, purpose: 'physics' | 'planning'): MjSpec {
  const spec = parse(mujoco, files, 'factory.xml');
  for (const geom of geomsOf(mujoco, spec)) {
    const name = mujoco.mjs_getName(geom.element);
    if (name === 'floor') setBits(geom, bit.fixture, everything | bit.wheel, 0);
    else if (geom.group === collisionGroup && plates.some((plate) => plate === bodyOf(mujoco, geom))) setBits(geom, bit.plate, everything, 0);
    else if (geom.group === collisionGroup) setBits(geom, bit.fixture, everything & ~bit.fixture, purpose === 'planning' ? clearance.fixture : 0);
  }
  return spec;
}

function addCameras(mujoco: Mujoco, scene: MjSpec) {
  const { mjCAMOUT_RGB, mjCAMOUT_DEPTH } = mujoco.mjtCamOutBit;
  for (const name of cameraNames) {
    const { body, position } = mounts[name];
    const camera = mujoco.mjs_addCamera(mujoco.mjs_findBody(scene, body)!, mujoco.mjs_getSpecDefault(scene)!)!;
    mujoco.mjs_setName(camera.element, cameraId(name));
    camera.pos.set(position);
    camera.quat.set(mountTurn);
    camera.fovy = depthCamera.depthFov;
    camera.resolution.set([depthCamera.width, depthCamera.height]);
    camera.output = mjCAMOUT_RGB.value | mjCAMOUT_DEPTH.value;
  }
}

const bodyOf = (mujoco: Mujoco, geom: MjsGeom) => mujoco.mjs_getName(mujoco.mjs_getParent(geom.element)!.element);

export function mobilePhysics(mujoco: Mujoco, files: Files): MjModel {
  const scene = factory(mujoco, files, 'physics');
  addRobot(mujoco, files, scene, 'physics');
  const base = mujoco.mjs_addFreeJoint(mujoco.mjs_findBody(scene, 'mir')!)!;
  mujoco.mjs_setName(base.element, 'mir');
  for (const side of sides) {
    const id = prefixOf(side);
    addPads(mujoco, scene, id, `${id}pad_`, handBit(side), everything & ~handBit(side));
    jointNames.forEach((name, joint) => addServo(mujoco, scene, id + name, armServo.stiffness[joint], armServo.damping[joint], maxTorque[joint]));
    addServo(mujoco, scene, id + 'rg2_left_outer', gripperServo.stiffness, gripperServo.damping, gripperServo.torque);
  }
  for (const name of wheels) addServo(mujoco, scene, basePrefix + name, wheel.stiffness, wheel.damping, wheel.torque);
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_BODY))
    if (/^(left|right)_(shoulder|upper|forearm|wrist|rg2)/.test(mujoco.mjs_getName(element))) mujoco.mjs_asBody(element)!.gravcomp = 1;
  coupleFingers(mujoco, scene);
  addCameras(mujoco, scene);
  return compile(mujoco, scene);
}

export function mobilePlanning(mujoco: Mujoco, files: Files): MjModel {
  const scene = factory(mujoco, files, 'planning');
  scene.compiler.discardvisual = true;
  addRobot(mujoco, files, scene, 'planning');
  mujoco.mjs_findBody(scene, 'mir')!.mocap = true;
  for (const element of elementsOf(mujoco, scene, mujoco.mjtObj.mjOBJ_BODY))
    if (/^(left|right)_wheel$|_caster$/.test(mujoco.mjs_getName(element))) mujoco.mjs_delete(scene, element);
  for (const side of sides) {
    const samples = geomsOf(mujoco, scene).filter((geom) => geom.contype && bodyOf(mujoco, geom) === `${kindFor(side)}_1`);
    const carried = mujoco.mjs_addBody(mujoco.mjs_findBody(scene, `${prefixOf(side)}rg2_base`)!, mujoco.mjs_getSpecDefault(scene)!)!;
    mujoco.mjs_setName(carried.element, `carried_${side}`);
    samples.forEach((sample, index) => {
      const copy = addBox(mujoco, scene, `carried_${side}`, `carried_${side}_${index}`, [...sample.pos], [...sample.size]);
      copy.quat.set([...sample.quat]);
      copy.group = collisionGroup;
    });
  }
  for (const name of plates) {
    const body = mujoco.mjs_findBody(scene, name)!;
    mujoco.mjs_delete(scene, mujoco.mjs_firstChild(body, mujoco.mjtObj.mjOBJ_JOINT, 0)!);
    body.mocap = true;
  }
  return compile(mujoco, scene);
}
