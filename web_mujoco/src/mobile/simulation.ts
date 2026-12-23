import sizes from '../../mjcf/parts.json' with { type: 'json' };
import { duration, sampleAt, segmentAt, type Path } from '../planning/spline.ts';
import { fingerJoints, gripperAngle, pad } from '../robot/gripper.ts';
import { column, norm, rotateBack, subtract, type Vec3 } from '../robot/math.ts';
import { jointNames } from '../robot/ur10.ts';
import { idToName, nameToId, type MjData, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import type { Pose } from './planning-arms.ts';
import { kindOf, plateThickness, plates, radiusOf, type Plate } from './plates.ts';
import { armServo, both, prefixOf, readyPose, sides, wheel, wheels, type Both, type Side } from './robot.ts';
import { startPose, type Pose2 } from './route.ts';
import { basePrefix } from './scene.ts';

export interface Grip {
  point: number;
  side: Side;
  width: number;
}

export interface ArmMotion<Phase extends string = string> {
  paths: Both<Path>;
  step: number;
  phases: readonly Phase[];
  grips: readonly Grip[];
}

export interface Slot extends Pose {
  name: string;
  box: Side;
}

export interface Contacts {
  held: Both<Plate | null>;
  hits: string[];
}

export const openWidth = plateThickness + 0.02;
const parkedWidth = 0.05;
const gripperSpeed = 0.12;
const stopTime = 0.4;
const slotPitch = (sizes.crate.width - 2 * sizes.crate.wall) / sizes.crate.slots;
const seated = { along: 0.03, side: slotPitch / 2, rise: 0.012, lean: Math.sin((6 * Math.PI) / 180) } as const;
const none = (): number[] => jointNames.map(() => 0);

export class MobileSimulation {
  readonly model: MjModel;
  readonly data: MjData;
  readonly timestep: number;
  private readonly mujoco: Mujoco;
  private readonly baseAddress: number;
  private readonly baseBody: number;
  private readonly jointAddress: Both<number[]>;
  private readonly jointDof: Both<number[]>;
  private readonly fingerAddress: Both<number[]>;
  private readonly armControls: Both<number>;
  private readonly fingerControl: Both<number>;
  private readonly wheelControls: number[];
  private readonly wheelAddress: number[];
  private readonly toolSite: Both<number>;
  private readonly padGeoms: Both<number[]>;
  private readonly plateBody: Record<Plate, number>;
  private readonly slotSites: number[];
  private readonly geomPlate: (Plate | null)[];
  private readonly geomRobot: boolean[];
  private readonly labels: string[];
  private command = both(none);
  private commandWidth = both<number>(() => parkedWidth);
  private goalWidth = both<number>(() => parkedWidth);
  private wheelAngle = [0, 0];
  private wheelSpeed = [0, 0];
  private motion: ArmMotion | null = null;
  private motionTime = 0;
  private rate = 1;
  private halting = false;
  private nextGrip = 0;
  holdAt: number | null = null;

  constructor(mujoco: Mujoco, model: MjModel) {
    this.mujoco = mujoco;
    this.model = model;
    this.data = new mujoco.MjData(model);
    this.timestep = model.opt.timestep;
    const id = (type: 'BODY' | 'JOINT' | 'SITE' | 'GEOM' | 'ACTUATOR', name: string) => nameToId(mujoco, model, type, name);
    const address = (name: string) => model.jnt_qposadr[id('JOINT', name)] as number;
    this.baseAddress = address('mir');
    this.baseBody = id('BODY', 'mir');
    this.jointAddress = both((side) => jointNames.map((name) => address(prefixOf(side) + name)));
    this.jointDof = both((side) => jointNames.map((name) => model.jnt_dofadr[id('JOINT', prefixOf(side) + name)] as number));
    this.fingerAddress = both((side) => fingerJoints.map((name) => address(`${prefixOf(side)}rg2_${name}`)));
    this.armControls = both((side) => id('ACTUATOR', prefixOf(side) + jointNames[0]));
    this.fingerControl = both((side) => id('ACTUATOR', `${prefixOf(side)}rg2_left_outer`));
    this.wheelControls = wheels.map((name) => id('ACTUATOR', basePrefix + name));
    this.wheelAddress = wheels.map((name) => address(basePrefix + name));
    this.toolSite = both((side) => id('SITE', `${prefixOf(side)}rg2_tcp`));
    this.padGeoms = both((side) => ['left', 'right'].map((finger) => id('GEOM', `${prefixOf(side)}pad_${finger}`)));
    this.plateBody = Object.fromEntries(plates.map((name) => [name, id('BODY', name)])) as Record<Plate, number>;
    this.slotSites = Array.from({ length: model.nsite }, (_, site) => site).filter((site) => /^box_(left|right)_slot_\d+$/.test(idToName(mujoco, model, 'SITE', site)));
    const bodies = Array.from(model.geom_bodyid as Int32Array, (body) => idToName(mujoco, model, 'BODY', body));
    this.geomPlate = bodies.map((body) => plates.find((name) => name === body) ?? null);
    this.geomRobot = Array.from(model.geom_bodyid as Int32Array, (body) => model.body_rootid[body] === this.baseBody);
    this.labels = bodies.map((body, geom) => (body === 'world' ? idToName(mujoco, model, 'GEOM', geom) : body));
    this.reset();
  }

  reset() {
    this.mujoco.mj_resetData(this.model, this.data);
    const { qpos } = this.data;
    const [x, y, heading] = startPose;
    qpos.set([x, y, 0, Math.cos(heading / 2), 0, 0, Math.sin(heading / 2)], this.baseAddress);
    for (const side of sides) {
      this.jointAddress[side].forEach((address, joint) => (qpos[address] = readyPose[side][joint]));
      for (const address of this.fingerAddress[side]) qpos[address] = gripperAngle(parkedWidth);
    }
    this.command = both((side) => [...readyPose[side]]);
    this.commandWidth = both(() => parkedWidth);
    this.goalWidth = both(() => parkedWidth);
    this.wheelAngle = [0, 0];
    this.wheelSpeed = [0, 0];
    this.motion = null;
    this.holdAt = null;
    this.halting = false;
    this.rate = 1;
    this.writeControls(both(none));
    this.mujoco.mj_forward(this.model, this.data);
  }

  start(motion: ArmMotion) {
    if (this.motion) throw new Error('the arms are already moving');
    this.motion = motion;
    this.motionTime = 0;
    this.nextGrip = 0;
    this.holdAt = null;
  }

  drive(speed: number, turn: number) {
    this.wheelSpeed = [-1, 1].map((side) => (speed + (side * turn * wheel.track) / 2) / wheel.radius);
  }

  halt() {
    this.halting = true;
  }

  step() {
    let velocity = both(none);
    if (this.halting) this.rate = Math.max(0, this.rate - this.timestep / stopTime);
    if (this.motion) {
      const { paths, step, grips } = this.motion;
      const end = duration(paths.left, step);
      const limit = this.holdAt === null ? end : Math.min(end, this.holdAt * step);
      const moving = this.motionTime < limit;
      this.motionTime = Math.max(this.motionTime, Math.min(this.motionTime + this.rate * this.timestep, limit));
      const samples = both((side) => sampleAt(paths[side], step, this.motionTime));
      this.command = both((side) => samples[side].joints);
      if (moving) velocity = both((side) => samples[side].velocity.map((value) => value * this.rate));
      while (!this.halting && this.nextGrip < grips.length && this.motionTime >= grips[this.nextGrip].point * step - 1e-9) {
        const { side, width } = grips[this.nextGrip++];
        this.goalWidth[side] = width;
      }
      if (this.motionTime >= end && this.holdAt === null) this.motion = null;
    }
    for (const side of sides) {
      const change = this.goalWidth[side] - this.commandWidth[side];
      this.commandWidth[side] += Math.sign(change) * Math.min(Math.abs(change), gripperSpeed * this.timestep);
    }
    this.wheelSpeed.forEach((speed, index) => (this.wheelAngle[index] += speed * this.rate * this.timestep));
    this.writeControls(velocity);
    this.mujoco.mj_step(this.model, this.data);
  }

  private writeControls(velocity: Both<number[]>) {
    const { ctrl } = this.data;
    for (const side of sides) {
      this.command[side].forEach((value, joint) =>
        (ctrl[this.armControls[side] + joint] = value + (armServo.damping[joint] / armServo.stiffness[joint]) * velocity[side][joint]));
      ctrl[this.fingerControl[side]] = gripperAngle(this.commandWidth[side]);
    }
    this.wheelControls.forEach((control, index) =>
      (ctrl[control] = this.wheelAngle[index] + (wheel.damping / wheel.stiffness) * this.wheelSpeed[index] * this.rate));
  }

  get moving(): boolean {
    return this.motion !== null;
  }

  get halted(): boolean {
    return this.halting && this.rate === 0;
  }

  get time(): number {
    return this.data.time;
  }

  get progress(): { phase: string; point: number; time: number; duration: number } | null {
    if (!this.motion) return null;
    const { paths, step, phases } = this.motion;
    const point = segmentAt(paths.left, step, this.motionTime);
    return { phase: phases[point], point, time: this.motionTime, duration: duration(paths.left, step) };
  }

  commanded(): Both<number[]> {
    return both((side) => [...this.command[side]]);
  }

  widths(): Both<number> {
    return { ...this.goalWidth };
  }

  joints(side: Side): number[] {
    return this.jointAddress[side].map((address) => this.data.qpos[address]);
  }

  opening(side: Side): number {
    const { geom_xpos, site_xmat } = this.data;
    const [left, right] = this.padGeoms[side];
    const site = 9 * this.toolSite[side];
    const closing = column(site_xmat.subarray(site, site + 9), 1);
    return closing.reduce((sum, value, axis) => sum + value * (geom_xpos[3 * right + axis] - geom_xpos[3 * left + axis]), 0) - 2 * pad.halfSize[1];
  }

  private body(id: number): Pose {
    const { xpos, xmat } = this.data;
    return { position: Array.from(xpos.subarray(3 * id, 3 * id + 3)) as Vec3, rotation: Array.from(xmat.subarray(9 * id, 9 * id + 9)) };
  }

  base(): Pose2 {
    const { qpos } = this.data;
    const [x, y, , w, a, b, c] = qpos.subarray(this.baseAddress, this.baseAddress + 7);
    return [x, y, Math.atan2(2 * (w * c + a * b), 1 - 2 * (b * b + c * c))];
  }

  basePose(): Pose {
    return this.body(this.baseBody);
  }

  baseSpeed(): number {
    const { qvel } = this.data;
    const heading = this.base()[2];
    const dof = this.model.body_dofadr[this.baseBody];
    return qvel[dof] * Math.cos(heading) + qvel[dof + 1] * Math.sin(heading);
  }

  jointSpeed(side: Side): number {
    return Math.max(...this.jointDof[side].map((dof) => Math.abs(this.data.qvel[dof])));
  }

  wheelTurns(): number[] {
    return this.wheelAddress.map((address) => this.data.qpos[address]);
  }

  tool(side: Side): Pose {
    const { site_xpos, site_xmat } = this.data;
    const site = this.toolSite[side];
    return { position: Array.from(site_xpos.subarray(3 * site, 3 * site + 3)) as Vec3, rotation: Array.from(site_xmat.subarray(9 * site, 9 * site + 9)) };
  }

  plate(name: Plate): Pose {
    return this.body(this.plateBody[name]);
  }

  homeOf(name: Plate): Vec3 {
    const address = this.model.jnt_qposadr[this.model.body_jntadr[this.plateBody[name]]];
    return Array.from(this.model.qpos0.subarray(address, address + 3)) as Vec3;
  }

  inHand({ target, lead, grasp, source }: { target: Plate; lead: Side; grasp: Both<Pose>; source: Pose }): number {
    const tool = this.tool(lead);
    const expected = rotateBack(grasp[lead].rotation, subtract(source.position, grasp[lead].position));
    return norm(subtract(rotateBack(tool.rotation, subtract(this.plate(target).position, tool.position)), expected));
  }

  plateSpeed(name: Plate): number {
    const dof = this.model.body_dofadr[this.plateBody[name]];
    return Math.hypot(...this.data.qvel.subarray(dof, dof + 3));
  }

  placePlate(name: Plate, position: Vec3, quaternion: readonly number[]) {
    const joint = this.model.body_jntadr[this.plateBody[name]];
    this.data.qpos.set([...position, ...quaternion], this.model.jnt_qposadr[joint]);
    this.data.qvel.fill(0, this.model.jnt_dofadr[joint], this.model.jnt_dofadr[joint] + 6);
    this.mujoco.mj_forward(this.model, this.data);
  }

  slots(): Slot[] {
    const { site_xpos, site_xmat } = this.data;
    return this.slotSites.map((site) => {
      const name = idToName(this.mujoco, this.model, 'SITE', site);
      const position = Array.from(site_xpos.subarray(3 * site, 3 * site + 3)) as Vec3;
      return { name, box: name.split('_')[1] as Side, position, rotation: Array.from(site_xmat.subarray(9 * site, 9 * site + 9)) };
    });
  }

  fromSlot(slot: Slot, name: Plate): { along: number; side: number; rise: number; lean: number } {
    const { position, rotation } = this.plate(name);
    const [along, side, height] = rotateBack(slot.rotation, subtract(position, slot.position));
    const [, normal] = rotateBack(slot.rotation, column(rotation, 2));
    return { along: Math.abs(along), side: Math.abs(side), rise: height - radiusOf(kindOf(name)), lean: Math.sqrt(Math.max(0, 1 - normal ** 2)) };
  }

  inSlot(slot: Slot, name: Plate): boolean {
    const { along, side, rise, lean } = this.fromSlot(slot, name);
    return along < seated.along && side < seated.side && Math.abs(rise) < seated.rise && lean < seated.lean;
  }

  storedPlates(): Plate[] {
    const slots = this.slots();
    return plates.filter((name) => slots.some((slot) => this.inSlot(slot, name)));
  }

  freeSlots(): Slot[] {
    return this.slots().filter((slot) => !plates.some((name) => {
      const { along, side, rise } = this.fromSlot(slot, name);
      const across = 2 * radiusOf(kindOf(name));
      return along < across && side < slotPitch && rise < across;
    }));
  }

  contacts(): Contacts {
    const { ncon } = this.data;
    const pads = both((side) => this.padGeoms[side].map(() => new Set<Plate>()));
    const hits = new Set<string>();
    if (ncon > 0) {
      const contacts = this.data.contact;
      for (let index = 0; index < contacts.size(); ++index) {
        const contact = contacts.get(index)!;
        const { dist } = contact;
        const [a, b] = contact.geom;
        contact.delete();
        if (dist >= 0 || (!this.geomRobot[a] && !this.geomRobot[b])) continue;
        const plate = this.geomPlate[a] ?? this.geomPlate[b];
        const robot = this.geomRobot[a] ? a : b;
        const gripping = plate !== null && sides.some((side) => {
          const finger = this.padGeoms[side].indexOf(robot);
          if (finger >= 0) pads[side][finger].add(plate);
          return finger >= 0;
        });
        if (gripping || /_(tread|roll)$/.test(idToName(this.mujoco, this.model, 'GEOM', robot))) continue;
        hits.add([this.labels[a], this.labels[b]].sort().join(' / '));
      }
      contacts.delete();
    }
    return { held: both((side) => [...pads[side][0]].find((name) => pads[side][1].has(name)) ?? null), hits: [...hits].sort() };
  }
}
