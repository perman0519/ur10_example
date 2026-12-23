import type { BoxPose } from '../planning/planning-robot.ts';
import { duration, sampleAt, segmentAt, type Path } from '../planning/spline.ts';
import { fingerJoints, gripperAngle, pad, widestGrip } from '../robot/gripper.ts';
import { column, rotateBack, subtract, type Vec3 } from '../robot/math.ts';
import { assistHome, assistPrefix, home, jointNames, type Joints } from '../robot/ur10.ts';
import { idToName, nameToId, type MjData, type MjModel, type Mujoco } from './mujoco.ts';
import {
  bearHead, crates, crateSize, isBear, isPlate, isSpare, items, objects, objectKind, pedestalSize, places, plates, plateSize, rackSize, servo, trays,
  type CrateName, type ItemName, type ObjectKind, type ObjectName, type PlaceName, type PlateName, type TrayName,
} from './scene.ts';

export interface Motion<Phase extends string = string> {
  path: Path;
  step: number;
  phases: Phase[];
  grips: { point: number; width: number; assist?: number }[];
  pair?: {
    path: Path;
    widths: number[];
    target: PlateName;
    slot: Slot;
    raise?: number;
    lift: number;
    handoff: number;
    release: number;
  };
}

export type Outcome = 'finished' | 'stopped' | 'lost';

const gripperSpeed = 0.08;
const stopTime = 0.25;
const contactGrace = 0.01;
const singleGrace = 0.03;
const spawnAreas = [
  { x: [-0.52, -0.22], y: [-0.12, 0.05], room: 0.03 },
  { x: [-0.62, -0.1], y: [-0.36, 0.3], room: 0.01 },
] as const;
const spawn = { step: 0.02, centre: [-0.42, -0.05], underDisc: 0.24 } as const;
const resting = 0.001;
const trayFloor = 0.004;
const spawnHeading = -0.75;
const parking = [10, 12, 5] as const;
const trayInside = { x: 0.11, y: 0.09, rise: 0.02 } as const;
const plateInside = { along: 0.03, rise: 0.01, lean: Math.sin((5 * Math.PI) / 180) } as const;

export interface Slot {
  position: Vec3;
  rotation: readonly number[];
}

export interface SavedSimulation {
  state: number[];
  command: number[];
  commandWidth: number;
  goalWidth: number;
  assistCommand: number[];
  assistWidth: number;
  assistGoal: number;
  motion: Motion | null;
  motionTime: number;
  rate: number;
  stopping: boolean;
  nextGrip: number;
  untouched: boolean;
  lastGrip: number;
  needsReset: boolean;
  present: ObjectName[];
}

export class Simulation {
  readonly model: MjModel;
  readonly data: MjData;
  readonly timestep: number;
  private readonly mujoco: Mujoco;
  private readonly jointAddress: number[];
  private readonly jointDof: number[];
  private readonly fingerAddress: number[];
  private readonly assistJoints: number[];
  private readonly assistFingers: number[];
  private readonly assistPads: number[];
  private assistCommand = [...assistHome];
  private assistWidth: number = widestGrip;
  private assistGoal: number = widestGrip;
  private readonly toolSite: number;
  private readonly tableTops: number[];
  private readonly itemBody: Record<ItemName, number>;
  private readonly placeBody: Record<PlaceName, number>;
  private readonly slotSites: Record<CrateName, number[]>;
  private readonly padGeoms: [number, number];
  private readonly itemGeoms: boolean[];
  private readonly geomLabels: string[];
  private readonly robotGeoms: boolean[];
  private command: number[] = [...home];
  private commandWidth: number = widestGrip;
  private goalWidth: number = widestGrip;
  private motion: Motion | null = null;
  private motionTime = 0;
  private rate = 1;
  private stopping = false;
  private nextGrip = 0;
  private lastGrip = -Infinity;
  private lastHeld: { name: ItemName; time: number } | null = null;
  needsReset = false;
  untouched = true;
  onMotionEnd: (outcome: Outcome) => void = () => {};

  constructor(mujoco: Mujoco, model: MjModel) {
    this.mujoco = mujoco;
    this.model = model;
    this.data = new mujoco.MjData(model);
    this.tableTops = ['table_top', 'shelf_top'].map((name) => nameToId(mujoco, model, 'GEOM', name));
    this.timestep = model.opt.timestep;
    const joints = jointNames.map((name) => nameToId(mujoco, model, 'JOINT', `ur_${name}`));
    this.jointAddress = joints.map((id) => model.jnt_qposadr[id]);
    this.jointDof = joints.map((id) => model.jnt_dofadr[id]);
    this.fingerAddress = fingerJoints
      .map((name) => model.jnt_qposadr[nameToId(mujoco, model, 'JOINT', `ur_rg2_${name}`)]);
    const address = (name: string) => model.jnt_qposadr[nameToId(mujoco, model, 'JOINT', assistPrefix + name)];
    this.assistJoints = jointNames.map(address);
    this.assistFingers = fingerJoints.map((name) => address('rg2_' + name));
    this.assistPads = ['assist_pad_left', 'assist_pad_right'].map((name) => nameToId(mujoco, model, 'GEOM', name));
    this.toolSite = nameToId(mujoco, model, 'SITE', 'ur_rg2_tcp');
    const bodies = <Name extends string>(names: readonly Name[]) =>
      Object.fromEntries(names.map((name) => [name, nameToId(mujoco, model, 'BODY', name)])) as Record<Name, number>;
    this.itemBody = bodies(items);
    this.placeBody = bodies(places);
    const siteNames = Array.from({ length: model.nsite }, (_, site) => idToName(mujoco, model, 'SITE', site));
    this.slotSites = Object.fromEntries(crates.map((crate) =>
      [crate, siteNames.flatMap((name, site) => (name.startsWith(`${crate}_slot_`) ? [site] : []))])) as Record<CrateName, number[]>;
    this.padGeoms = [nameToId(mujoco, model, 'GEOM', 'pad_left'), nameToId(mujoco, model, 'GEOM', 'pad_right')];
    const itemBodies = Object.values(this.itemBody);
    this.itemGeoms = Array.from(model.geom_bodyid as Int32Array, (body) => itemBodies.includes(body));
    const bodyOf = (geom: number) => idToName(mujoco, model, 'BODY', model.geom_bodyid[geom]);
    this.robotGeoms = Array.from({ length: model.ngeom }, (_, geom) => bodyOf(geom).startsWith('ur_'));
    this.geomLabels = Array.from({ length: model.ngeom }, (_, geom) => {
      const body = bodyOf(geom);
      return body === 'world' ? idToName(mujoco, model, 'GEOM', geom) : body.replace(/^ur_/, '');
    });
    this.reset();
  }

  reset() {
    this.mujoco.mj_resetData(this.model, this.data);
    for (const name of objects) this.setParked(name, isSpare(name));
    this.motion = null;
    this.stopping = false;
    this.untouched = true;
    this.needsReset = false;
    this.lastGrip = -Infinity;
    this.lastHeld = null;
    this.command = [...home];
    this.commandWidth = this.goalWidth = widestGrip;
    const qpos = this.data.qpos;
    this.jointAddress.forEach((address, joint) => (qpos[address] = home[joint]));
    const angle = gripperAngle(widestGrip);
    for (const address of this.fingerAddress) qpos[address] = angle;
    this.assistCommand = [...assistHome];
    this.assistWidth = this.assistGoal = widestGrip;
    this.assistJoints.forEach((address, j) => (qpos[address] = assistHome[j]));
    for (const address of this.assistFingers) qpos[address] = angle;
    this.writeControls(this.command, home.map(() => 0));
    this.mujoco.mj_forward(this.model, this.data);
  }

  save(): SavedSimulation {
    const { command, commandWidth, goalWidth, motion, motionTime, rate, stopping, nextGrip, untouched } = this;
    const signature = this.mujoco.mjtState.mjSTATE_INTEGRATION.value;
    const buffer = new this.mujoco.DoubleBuffer(this.mujoco.mj_stateSize(this.model, signature));
    this.mujoco.mj_getState(this.model, this.data, buffer, signature);
    const state = Array.from(buffer.GetView() as Float64Array);
    buffer.delete();
    return {
      state, command: [...command], commandWidth, goalWidth, motion, motionTime, rate, stopping, nextGrip, untouched,
      assistCommand: [...this.assistCommand], assistWidth: this.assistWidth, assistGoal: this.assistGoal,
      lastGrip: this.lastGrip, needsReset: this.needsReset, present: objects.filter((name) => this.isPresent(name)),
    };
  }

  restore({ state, command, present, ...rest }: SavedSimulation) {
    this.mujoco.mj_resetData(this.model, this.data);
    for (const name of objects) this.setParked(name, !present.includes(name));
    this.mujoco.mj_setState(this.model, this.data, state, this.mujoco.mjtState.mjSTATE_INTEGRATION.value);
    this.mujoco.mj_forward(this.model, this.data);
    Object.assign(this, rest, { command: [...command], lastHeld: null });
  }

  step() {
    let velocity = this.command.map(() => 0);
    let assistVelocity: number[] | undefined;
    if (this.motion) {
      const { motion } = this;
      if (this.stopping) this.rate = Math.max(0, this.rate - this.timestep / stopTime);
      const next = Math.min(this.motionTime + this.rate * this.timestep, duration(motion.path, motion.step));
      if (motion.pair && !this.stopping && !this.canAdvance(motion.pair, motion.step, next)) {
        this.needsReset = true;
        this.motion = null;
        this.onMotionEnd('lost');
        return;
      }
      this.motionTime = next;
      const sample = sampleAt(motion.path, motion.step, this.motionTime);
      this.command = sample.joints;
      velocity = sample.velocity.map((value) => value * this.rate);
      if (motion.pair) {
        const support = sampleAt(motion.pair.path, motion.step, this.motionTime);
        this.assistCommand = support.joints;
        assistVelocity = support.velocity.map((v) => v * this.rate);
      }
      while (!this.stopping && this.nextGrip < motion.grips.length &&
             this.motionTime >= (motion.grips[this.nextGrip].point - 1) * motion.step) {
        const event = motion.grips[this.nextGrip++];
        this.goalWidth = event.width;
        if (event.assist !== undefined) this.assistGoal = event.assist;
      }
    }
    const change = this.goalWidth - this.commandWidth;
    this.commandWidth += Math.sign(change) * Math.min(Math.abs(change), gripperSpeed * this.timestep);
    const assistChange = this.assistGoal - this.assistWidth;
    this.assistWidth += Math.sign(assistChange) * Math.min(Math.abs(assistChange), gripperSpeed * this.timestep);
    this.writeControls(this.command, velocity, assistVelocity);
    this.mujoco.mj_step(this.model, this.data);
    if (this.motion && (this.stopping ? this.rate === 0 : this.motionTime >= duration(this.motion.path, this.motion.step))) {
      if (this.stopping && this.motion.pair) this.needsReset = true;
      const outcome = this.stopping ? 'stopped' : 'finished';
      this.motion = null;
      this.stopping = false;
      this.onMotionEnd(outcome);
    }
  }

  private canAdvance(pair: NonNullable<Motion['pair']>, step: number, next: number) {
    const { target, slot, raise = pair.lift, lift, handoff, release } = pair;
    const at = (point: number) => (point - 1) * step;
    const settling = 0.05;
    if (next < at(raise) - settling || this.motionTime >= at(release)) return true;
    const { held, assisted } = this.contacts();
    const together = next >= at(lift) - settling && this.motionTime < at(handoff);
    const secure = held === target && (!together || assisted === target);
    if (secure) this.lastGrip = this.motionTime;
    if ([raise, lift].some((point) => next >= at(point) - settling && this.motionTime < at(point))) return secure;
    if ((together && next >= at(handoff)) || next >= at(release)) {
      const { along, side, rise, normal } = this.plateFrom(slot, target);
      return secure && along < 0.02 && side < 0.005 && rise < (together ? 0.19 : 0.055) &&
        rise > -plateInside.rise && normal > Math.cos(Math.PI / 90);
    }
    return this.motionTime - this.lastGrip < contactGrace;
  }

  private writeControls(joints: Joints, velocity: Joints, assistVelocity?: Joints) {
    const ctrl = this.data.ctrl;
    joints.forEach((value, joint) =>
      (ctrl[joint] = value + (servo.damping[joint] / servo.stiffness[joint]) * velocity[joint]));
    ctrl[6] = gripperAngle(this.commandWidth);
    this.assistCommand.forEach((value, j) =>
      (ctrl[7 + j] = value + (servo.damping[j] / servo.stiffness[j]) * (assistVelocity?.[j] ?? 0)));
    ctrl[13] = gripperAngle(this.assistWidth);
  }

  start(motion: Motion) {
    if (this.motion) throw new Error('a motion is already running');
    this.untouched = false;
    this.lastGrip = -Infinity;
    this.motion = motion;
    this.motionTime = 0;
    this.nextGrip = 0;
    this.rate = 1;
    this.stopping = false;
  }

  stop() {
    if (this.motion) this.stopping = true;
  }

  get running(): boolean {
    return this.motion !== null;
  }

  get progress(): { phase: string; point: number; time: number; duration: number } | null {
    if (!this.motion) return null;
    const { path, step, phases } = this.motion;
    const point = segmentAt(path, step, this.motionTime);
    return { phase: phases[point], point, time: this.motionTime, duration: duration(path, step) };
  }

  setGripper(width: number) {
    this.untouched = false;
    this.goalWidth = width;
  }

  get gripperGoal(): number {
    return this.goalWidth;
  }

  get commandedJoints(): number[] {
    return [...this.command];
  }

  joints(): number[] {
    const qpos = this.data.qpos;
    return this.jointAddress.map((address) => qpos[address]);
  }

  jointVelocities(): number[] {
    const qvel = this.data.qvel;
    return this.jointDof.map((address) => qvel[address]);
  }

  width(): number {
    const { geom_xpos, site_xmat } = this.data;
    const [left, right] = this.padGeoms;
    const closing = column(site_xmat.subarray(9 * this.toolSite, 9 * this.toolSite + 9), 1);
    return closing.reduce((sum, value, axis) => sum + value * (geom_xpos[3 * right + axis] - geom_xpos[3 * left + axis]), 0)
      - 2 * pad.halfSize[1];
  }

  tool(): { position: Vec3; rotation: number[] } {
    const { site_xpos, site_xmat } = this.data;
    const site = this.toolSite;
    return {
      position: [site_xpos[3 * site], site_xpos[3 * site + 1], site_xpos[3 * site + 2]],
      rotation: Array.from(site_xmat.subarray(9 * site, 9 * site + 9)),
    };
  }

  private bodyPose(body: number): { position: Vec3; rotation: number[] } {
    const { xpos, xmat } = this.data;
    return {
      position: [xpos[3 * body], xpos[3 * body + 1], xpos[3 * body + 2]],
      rotation: Array.from(xmat.subarray(9 * body, 9 * body + 9)),
    };
  }

  objectBox(name: ItemName): BoxPose {
    const pose = this.bodyPose(this.itemBody[name]);
    if (isPlate(name)) {
      const { radius, thickness } = plateSize(name);
      return { ...pose, halfSize: [radius, radius, thickness / 2] };
    }
    const geom = this.model.body_geomadr[this.itemBody[name]];
    const size = this.model.geom_size.subarray(3 * geom, 3 * geom + 3);
    const round = this.model.geom_type[geom] === this.mujoco.mjtGeom.mjGEOM_CYLINDER.value;
    const box: BoxPose = { ...pose, halfSize: round ? [size[0], size[0], size[1]] : [size[0], size[1], size[2]], round };
    return isBear(name) ? { ...box, grasps: Object.values(bearHead), bottom: this.lowestPoint(this.itemBody[name]) } : box;
  }

  private lowestPoint(body: number): number {
    const { geom_type, geom_size, geom_contype, body_geomadr, body_geomnum } = this.model;
    const { geom_xpos, geom_xmat } = this.data;
    const { mjGEOM_ELLIPSOID, mjGEOM_CYLINDER } = this.mujoco.mjtGeom;
    let lowest = Infinity;
    for (let geom = body_geomadr[body]; geom < body_geomadr[body] + body_geomnum[body]; ++geom) {
      if (!geom_contype[geom]) continue;
      const [a, b, c] = geom_size.subarray(3 * geom, 3 * geom + 3);
      const [x, y, z] = geom_xmat.subarray(9 * geom + 6, 9 * geom + 9);
      const reach = geom_type[geom] === mjGEOM_ELLIPSOID.value ? Math.hypot(a * x, b * y, c * z)
        : geom_type[geom] === mjGEOM_CYLINDER.value ? a * Math.hypot(x, y) + b * Math.abs(z)
        : a * Math.abs(x) + b * Math.abs(y) + c * Math.abs(z);
      lowest = Math.min(lowest, geom_xpos[3 * geom + 2] - reach);
    }
    return lowest;
  }

  objectBoxes(): Record<ItemName, BoxPose> {
    return Object.fromEntries(items.map((name) => [name, this.objectBox(name)])) as Record<ItemName, BoxPose>;
  }

  objectSpeed(name: ItemName): number {
    const dof = this.model.body_dofadr[this.itemBody[name]];
    return Math.hypot(...this.data.qvel.subarray(dof, dof + 3));
  }

  isPresent(name: ObjectName): boolean {
    return this.model.body_gravcomp[this.itemBody[name]] === 0;
  }

  private setParked(name: ObjectName, parked: boolean) {
    this.model.body_gravcomp[this.itemBody[name]] = parked ? 1 : 0;
  }

  private writePose(name: ObjectName, position: readonly number[], quaternion: readonly number[]) {
    const joint = this.model.body_jntadr[this.itemBody[name]];
    const [address, dof] = [this.model.jnt_qposadr[joint], this.model.jnt_dofadr[joint]];
    this.data.qpos.set([...position, ...quaternion], address);
    this.data.qvel.fill(0, dof, dof + 6);
    this.data.qacc_warmstart.fill(0, dof, dof + 6);
  }

  private trayAt(x: number, y: number, border = 0): TrayName | undefined {
    return trays.find((name) => {
      const { position, rotation } = this.tray(name);
      const [dx, dy] = rotateBack(rotation, subtract([x, y, position[2]], position));
      return Math.abs(dx) < trayInside.x + border && Math.abs(dy) < trayInside.y + border;
    });
  }

  private surfaceAt(x: number, y: number): number | null {
    const tray = this.trayAt(x, y);
    if (tray) return this.tray(tray).position[2] + trayFloor;
    const { geom_xpos } = this.data;
    const top = this.tableTops.find((geom) =>
      [x, y].every((value, axis) => Math.abs(value - geom_xpos[3 * geom + axis]) < this.model.geom_size[3 * geom + axis]));
    return top === undefined ? null : geom_xpos[3 * top + 2] + this.model.geom_size[3 * top + 2];
  }

  moveObject(name: ObjectName, x: number, y: number, yaw?: number): boolean {
    const surface = this.surfaceAt(x, y);
    if (surface === null) return false;
    const body = this.itemBody[name];
    const joint = this.model.body_jntadr[body];
    const address = this.model.jnt_qposadr[joint];
    const before = Array.from(this.data.qpos.subarray(address, address + 7) as Float64Array);
    const wasParked = !this.isPresent(name);
    const { rotation, halfSize } = this.objectBox(name);
    const heading = yaw ?? Math.atan2(rotation[3], rotation[0]);
    this.setParked(name, false);
    this.writePose(name, [x, y, surface + halfSize[2] + resting], [Math.cos(heading / 2), 0, 0, Math.sin(heading / 2)]);
    this.mujoco.mj_forward(this.model, this.data);
    const blocked = this.contactPairs().some((pair) => pair.some((geom) => this.model.geom_bodyid[geom] === body));
    if (blocked) {
      this.setParked(name, wasParked);
      this.writePose(name, before.slice(0, 3), before.slice(3));
      this.mujoco.mj_forward(this.model, this.data);
      return false;
    }
    this.untouched = false;
    this.lastHeld = null;
    return true;
  }

  addObject(kind: ObjectKind): ObjectName | null {
    const name = objects.find((each) => objectKind(each) === kind && !this.isPresent(each));
    if (!name) return null;
    const { step, centre, underDisc } = spawn;
    const radius = (each: ObjectName) => Math.hypot(...this.objectBox(each).halfSize.slice(0, 2));
    const others = objects.filter((each) => each !== name && this.isPresent(each));
    const distance = ([i, j]: readonly number[]) => Math.hypot(i - centre[0], j - centre[1]);
    for (const { x, y, room } of spawnAreas) {
      const spots: [number, number][] = [];
      for (let i = x[0]; i <= x[1]; i += step)
        for (let j = y[0]; j <= y[1]; j += step)
          if (Math.hypot(i - pedestalSize.centre[0], j - pedestalSize.centre[1]) > underDisc && !this.trayAt(i, j, radius(name))) spots.push([i, j]);
      spots.sort((a, b) => distance(a) - distance(b));
      const free = spots.some(([i, j]) => others.every((other) => {
        const [ox, oy] = this.objectBox(other).position;
        return Math.hypot(i - ox, j - oy) > radius(name) + radius(other) + room;
      }) && this.moveObject(name, i, j, isBear(name) ? spawnHeading : 0));
      if (free) return name;
    }
    return null;
  }

  removeObject(name: ObjectName) {
    const index = objects.indexOf(name);
    this.setParked(name, true);
    this.writePose(name, [parking[0] + 0.5 * index, parking[1], parking[2]], [1, 0, 0, 0]);
    this.mujoco.mj_forward(this.model, this.data);
    this.untouched = false;
    this.lastHeld = null;
  }

  tray(name: TrayName) {
    return this.bodyPose(this.placeBody[name]);
  }

  trayOf(name: ObjectName): TrayName | null {
    const { position, rotation, halfSize } = this.objectBox(name);
    const below = halfSize.reduce((sum, half, axis) => sum + Math.abs(rotation[6 + axis]) * half, 0);
    return trays.find((tray) => {
      const pose = this.tray(tray);
      const [x, y, z] = rotateBack(pose.rotation, subtract(position, pose.position));
      return Math.abs(x) < trayInside.x && Math.abs(y) < trayInside.y && z > 0 && z - below < trayInside.rise;
    }) ?? null;
  }

  private slots(crate: CrateName): Slot[] {
    const { site_xpos, site_xmat } = this.data;
    return this.slotSites[crate].map((site) => ({
      position: [site_xpos[3 * site], site_xpos[3 * site + 1], site_xpos[3 * site + 2]],
      rotation: Array.from(site_xmat.subarray(9 * site, 9 * site + 9)),
    }));
  }

  private plateFrom(slot: Slot, name: PlateName) {
    const { position, rotation } = this.bodyPose(this.itemBody[name]);
    const [along, side, height] = rotateBack(slot.rotation, subtract(position, slot.position));
    const [, normal] = rotateBack(slot.rotation, column(rotation, 2));
    return { along: Math.abs(along), side: Math.abs(side), rise: height - plateSize(name).radius, normal: Math.abs(normal) };
  }

  slotOf(name: PlateName): { crate: CrateName; slot: number } | null {
    for (const crate of crates) {
      const slot = this.slots(crate).findIndex((each) => {
        const { along, side, rise, normal } = this.plateFrom(each, name);
        return along < plateInside.along && side < crateSize.slotPitch / 4 && Math.abs(rise) < plateInside.rise && Math.sqrt(1 - Math.min(1, normal) ** 2) < plateInside.lean;
      });
      if (slot >= 0) return { crate, slot };
    }
    return null;
  }

  freeSlots(crate: CrateName): Slot[] {
    return this.slots(crate).filter((slot) => !plates.some((name) => {
      const { along, side, rise } = this.plateFrom(slot, name);
      const height = 2 * plateSize(name).radius;
      return along < height && side < crateSize.slotPitch && rise < height;
    }));
  }

  onRack(name: PlateName): boolean {
    const { x, y, top } = rackSize;
    const [px, py, pz] = this.bodyPose(this.itemBody[name]).position;
    return Math.abs(px - x.centre) < x.half && Math.abs(py - y.centre) < y.half && Math.abs(pz - top - plateSize(name).radius) < plateInside.rise;
  }

  crate(name: CrateName): { slots: Slot[]; top: number; notch: number } {
    const floor = this.bodyPose(this.placeBody[name]).position[2];
    return { slots: this.freeSlots(name), top: floor + crateSize.top, notch: floor + crateSize.notch };
  }

  placeOf(name: ItemName): PlaceName | null {
    return isPlate(name) ? this.slotOf(name)?.crate ?? null : this.trayOf(name);
  }

  private contactPairs(): [number, number][] {
    if (this.data.ncon === 0) return [];
    const contacts = this.data.contact;
    const pairs: [number, number][] = [];
    for (let index = 0; index < contacts.size(); ++index) {
      const contact = contacts.get(index)!;
      if (contact.dist < 0) pairs.push([contact.geom[0], contact.geom[1]]);
      contact.delete();
    }
    contacts.delete();
    return pairs;
  }

  touch() {
    const measured = this.contacts();
    const motion = this.motion;
    const pair = motion?.pair;
    if (pair && this.motionTime - this.lastGrip < contactGrace && this.motionTime < (pair.release - 1) * motion.step) {
      measured.held ??= pair.target;
      if (this.motionTime >= (pair.lift - 1) * motion.step && this.motionTime < (pair.handoff - 1) * motion.step) measured.assisted ??= pair.target;
    }
    if (pair) return measured;
    const { time } = this.data;
    if (measured.held) this.lastHeld = { name: measured.held, time };
    else if (motion && this.lastHeld && time - this.lastHeld.time < singleGrace) measured.held = this.lastHeld.name;
    return measured;
  }

  private contacts() {
    const pairs = this.contactPairs();
    const heldBy = (pads: number[]) => {
      const touched = pads.map((pad) =>
        new Set(pairs.filter((pair) => pair.includes(pad)).map(([a, b]) => this.geomLabels[a === pad ? b : a])));
      return items.find((name) => touched.every((labels) => labels.has(name))) ?? null;
    };
    const held = heldBy(this.padGeoms);
    const assisted = heldBy(this.assistPads);
    const touching = new Set<string>();
    for (const [a, b] of pairs) {
      if (!this.robotGeoms[a] && !this.robotGeoms[b]) continue;
      if ([...this.padGeoms, ...this.assistPads].some((pad) => pad === a || pad === b) && (this.itemGeoms[a] || this.itemGeoms[b])) continue;
      touching.add([this.geomLabels[a], this.geomLabels[b]].sort().join(' / '));
    }
    return { held, assisted, touching: [...touching] };
  }
}
