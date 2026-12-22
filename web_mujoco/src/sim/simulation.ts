import type { BoxPose } from '../planning/planning-robot.ts';
import { duration, sampleAt, segmentAt, type Path } from '../planning/spline.ts';
import { fingerJoints, gripperAngle, pad, widestGrip } from '../robot/gripper.ts';
import { column, rotateBack, subtract, type Vec3 } from '../robot/math.ts';
import { home, jointNames, type Joints } from '../robot/ur10.ts';
import { idToName, nameToId, type MjData, type MjModel, type Mujoco } from './mujoco.ts';
import { objects, servo, trays, type ObjectName, type TrayName } from './scene.ts';

export interface Motion<Phase extends string = string> {
  path: Path;
  step: number;
  phases: Phase[];
  grips: { point: number; width: number }[];
}

export type Outcome = 'finished' | 'stopped';

const gripperSpeed = 0.08;
const stopTime = 0.25;
const trayInside = { x: 0.11, y: 0.09, top: 0.035 } as const;

export class Simulation {
  readonly model: MjModel;
  readonly data: MjData;
  readonly timestep: number;
  private readonly mujoco: Mujoco;
  private readonly jointAddress: number[];
  private readonly jointDof: number[];
  private readonly fingerAddress: number[];
  private readonly toolSite: number;
  private readonly objectBody: Record<ObjectName, number>;
  private readonly trayBody: Record<TrayName, number>;
  private readonly padGeoms: [number, number];
  private readonly objectGeoms: number[];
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
  onMotionEnd: (outcome: Outcome) => void = () => {};

  constructor(mujoco: Mujoco, model: MjModel) {
    this.mujoco = mujoco;
    this.model = model;
    this.data = new mujoco.MjData(model);
    this.timestep = model.opt.timestep;
    const joints = jointNames.map((name) => nameToId(mujoco, model, 'JOINT', `ur_${name}`));
    this.jointAddress = joints.map((id) => model.jnt_qposadr[id]);
    this.jointDof = joints.map((id) => model.jnt_dofadr[id]);
    this.fingerAddress = fingerJoints
      .map((name) => model.jnt_qposadr[nameToId(mujoco, model, 'JOINT', `ur_rg2_${name}`)]);
    this.toolSite = nameToId(mujoco, model, 'SITE', 'ur_rg2_tcp');
    const bodies = <Name extends string>(names: readonly Name[]) =>
      Object.fromEntries(names.map((name) => [name, nameToId(mujoco, model, 'BODY', name)])) as Record<Name, number>;
    this.objectBody = bodies(objects);
    this.trayBody = bodies(trays);
    this.padGeoms = [nameToId(mujoco, model, 'GEOM', 'pad_left'), nameToId(mujoco, model, 'GEOM', 'pad_right')];
    this.objectGeoms = objects.map((name) => nameToId(mujoco, model, 'GEOM', name));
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
    this.motion = null;
    this.stopping = false;
    this.command = [...home];
    this.commandWidth = this.goalWidth = widestGrip;
    const qpos = this.data.qpos;
    this.jointAddress.forEach((address, joint) => (qpos[address] = home[joint]));
    const angle = gripperAngle(widestGrip);
    for (const address of this.fingerAddress) qpos[address] = angle;
    this.writeControls(this.command, home.map(() => 0));
    this.mujoco.mj_forward(this.model, this.data);
  }

  step() {
    let velocity = this.command.map(() => 0);
    if (this.motion) {
      const { motion } = this;
      if (this.stopping) this.rate = Math.max(0, this.rate - this.timestep / stopTime);
      this.motionTime = Math.min(this.motionTime + this.rate * this.timestep, duration(motion.path, motion.step));
      const sample = sampleAt(motion.path, motion.step, this.motionTime);
      this.command = sample.joints;
      velocity = sample.velocity.map((value) => value * this.rate);
      while (!this.stopping && this.nextGrip < motion.grips.length &&
             this.motionTime >= (motion.grips[this.nextGrip].point - 1) * motion.step)
        this.goalWidth = motion.grips[this.nextGrip++].width;
    }
    const change = this.goalWidth - this.commandWidth;
    this.commandWidth += Math.sign(change) * Math.min(Math.abs(change), gripperSpeed * this.timestep);
    this.writeControls(this.command, velocity);
    this.mujoco.mj_step(this.model, this.data);
    if (this.motion && (this.stopping ? this.rate === 0 : this.motionTime >= duration(this.motion.path, this.motion.step))) {
      const outcome = this.stopping ? 'stopped' : 'finished';
      this.motion = null;
      this.stopping = false;
      this.onMotionEnd(outcome);
    }
  }

  private writeControls(joints: Joints, velocity: readonly number[]) {
    const ctrl = this.data.ctrl;
    joints.forEach((value, joint) =>
      (ctrl[joint] = value + (servo.damping[joint] / servo.stiffness[joint]) * velocity[joint]));
    ctrl[6] = gripperAngle(this.commandWidth);
  }

  start(motion: Motion) {
    if (this.motion) throw new Error('a motion is already running');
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

  objectBox(name: ObjectName): BoxPose {
    const geom = this.model.body_geomadr[this.objectBody[name]];
    const size = this.model.geom_size.subarray(3 * geom, 3 * geom + 3);
    const round = this.model.geom_type[geom] === this.mujoco.mjtGeom.mjGEOM_CYLINDER.value;
    return { ...this.bodyPose(this.objectBody[name]), halfSize: round ? [size[0], size[0], size[1]] : [size[0], size[1], size[2]] };
  }

  objectBoxes(): Record<ObjectName, BoxPose> {
    return Object.fromEntries(objects.map((name) => [name, this.objectBox(name)])) as Record<ObjectName, BoxPose>;
  }

  objectSpeed(name: ObjectName): number {
    const dof = this.model.body_dofadr[this.objectBody[name]];
    return Math.hypot(...this.data.qvel.subarray(dof, dof + 3));
  }

  tray(name: TrayName) {
    return this.bodyPose(this.trayBody[name]);
  }

  trayOf(name: ObjectName): TrayName | null {
    const { position } = this.objectBox(name);
    return trays.find((tray) => {
      const pose = this.tray(tray);
      const [x, y, z] = rotateBack(pose.rotation, subtract(position, pose.position));
      return Math.abs(x) < trayInside.x && Math.abs(y) < trayInside.y && z > 0 && z < trayInside.top + 0.02;
    }) ?? null;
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

  touch(): { held: ObjectName | null; touching: string[] } {
    const pairs = this.contactPairs();
    const touched = this.padGeoms.map((pad) =>
      new Set(pairs.filter((pair) => pair.includes(pad)).map(([a, b]) => this.geomLabels[a === pad ? b : a])));
    const held = objects.find((name) => touched.every((labels) => labels.has(name))) ?? null;
    const touching = new Set<string>();
    for (const [a, b] of pairs) {
      if (!this.robotGeoms[a] && !this.robotGeoms[b]) continue;
      if (this.padGeoms.some((pad) => pad === a || pad === b) && this.objectGeoms.some((geom) => geom === a || geom === b)) continue;
      touching.add([this.geomLabels[a], this.geomLabels[b]].sort().join(' / '));
    }
    return { held, touching: [...touching] };
  }
}
