import { ArmKinematics, type Problem } from '../planning/planning-robot.ts';
import { interpolate, type Path } from '../planning/spline.ts';
import { gripperAngle, fingerJoints } from '../robot/gripper.ts';
import { quaternionFromMatrix, type Mat3, type Vec3 } from '../robot/math.ts';
import { jointNames, type Joints } from '../robot/ur10.ts';
import { idToName, nameToId, type MjData, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import { plates, type Plate } from './plates.ts';
import { both, otherSide, prefixOf, sides, type Both, type Side } from './robot.ts';
import { bit, everything } from './scene.ts';

export interface Pose {
  position: Vec3;
  rotation: Mat3;
}

const away: Vec3 = [0, 0, -5];
const touching = 0.0004;
const outstretched: Joints = [0, -Math.PI / 2, 0, 0, 0, 0];

export class PlanningArms {
  readonly arms: Both<ArmKinematics>;
  private readonly mujoco: Mujoco;
  private readonly model: MjModel;
  private readonly data: MjData;
  private readonly baseMocap: number;
  private readonly plateMocap: Record<Plate, number>;
  private readonly carried: Both<number>;
  private readonly toolSite: Both<number>;
  private readonly joints: Both<number[]>;
  private readonly fingers: Both<number[]>;
  private readonly labels: string[];
  private readonly plateGeoms: boolean[];
  private readonly armOf: (Side | null)[];

  constructor(mujoco: Mujoco, model: MjModel) {
    this.mujoco = mujoco;
    this.model = model;
    this.data = new mujoco.MjData(model);
    this.arms = both((side) => new ArmKinematics(mujoco, model, prefixOf(side), this.data));
    const mocap = (name: string) => model.body_mocapid[nameToId(mujoco, model, 'BODY', name)] as number;
    this.baseMocap = mocap('mir');
    this.plateMocap = Object.fromEntries(plates.map((name) => [name, mocap(name)])) as Record<Plate, number>;
    this.carried = both((side) => nameToId(mujoco, model, 'BODY', `carried_${side}`));
    this.toolSite = both((side) => nameToId(mujoco, model, 'SITE', `${prefixOf(side)}rg2_tcp`));
    const address = (name: string) => model.jnt_qposadr[nameToId(mujoco, model, 'JOINT', name)] as number;
    this.joints = both((side) => jointNames.map((name) => address(prefixOf(side) + name)));
    this.fingers = both((side) => fingerJoints.map((name) => address(`${prefixOf(side)}rg2_${name}`)));
    const bodies = Array.from(model.geom_bodyid as Int32Array, (body) => idToName(mujoco, model, 'BODY', body));
    this.labels = bodies.map((body, geom) => (body === 'world' ? idToName(mujoco, model, 'GEOM', geom) : body));
    this.plateGeoms = bodies.map((body) => body.startsWith('carried_') || plates.some((plate) => plate === body));
    this.armOf = bodies.map((body) => (/_(controller|wheel)$/.test(body) ? null : sides.find((side) => body.startsWith(prefixOf(side))) ?? null));
    this.setCarried(null);
    this.setPlates({});
  }

  private setMocap(id: number, { position, rotation }: Pose) {
    this.data.mocap_pos.set(position, 3 * id);
    this.data.mocap_quat.set(quaternionFromMatrix(rotation), 4 * id);
  }

  setBase(pose: Pose) {
    this.setMocap(this.baseMocap, pose);
    this.mujoco.mj_kinematics(this.model, this.data);
  }

  setPlates(poses: Partial<Record<Plate, Pose>>) {
    for (const name of plates) this.setMocap(this.plateMocap[name], poses[name] ?? { position: away, rotation: [1, 0, 0, 0, 1, 0, 0, 0, 1] });
  }

  setCarried(held: { side: Side; fromTool: Pose } | null) {
    const { model } = this;
    for (const side of sides) {
      const [type, affinity] = held?.side === side ? [bit.plate, everything & ~(bit.leftHand | bit.rightHand)] : [0, 0];
      const carried = this.carried[side];
      model.body_contype[carried] = type;
      model.body_conaffinity[carried] = affinity;
      const first = model.body_geomadr[carried];
      for (let geom = first; geom < first + model.body_geomnum[carried]; ++geom) {
        model.geom_contype[geom] = type;
        model.geom_conaffinity[geom] = affinity;
      }
    }
    if (!held) return;
    const { side, fromTool } = held;
    model.body_pos.set(fromTool.position.map((value, axis) => value + model.site_pos[3 * this.toolSite[side] + axis]), 3 * this.carried[side]);
    model.body_quat.set(quaternionFromMatrix(fromTool.rotation), 4 * this.carried[side]);
  }

  place(joints: Both<Joints>, widths: Both<number>) {
    const { qpos } = this.data;
    for (const side of sides) {
      this.joints[side].forEach((address, joint) => (qpos[address] = joints[side][joint]));
      const angle = gripperAngle(widths[side]);
      for (const address of this.fingers[side]) qpos[address] = angle;
    }
    this.mujoco.mj_kinematics(this.model, this.data);
  }

  check(joints: Both<Joints>, widths: Both<number>): Problem | null {
    for (const side of sides) {
      const { lower, upper } = this.arms[side];
      if (joints[side].some((value, joint) => value < lower[joint] || value > upper[joint])) return { kind: 'limit', text: `${side} arm outside joint limits` };
    }
    this.place(joints, widths);
    const pairs = this.collisions();
    return pairs.length ? { kind: 'collision', text: `collision: ${pairs.slice(0, 3).join(', ')}`, pairs } : null;
  }

  checkAlone(side: Side, joints: Joints, width: number): Problem | null {
    const other = otherSide(side);
    const problem = this.check({ [side]: joints, [other]: outstretched } as Both<Joints>, { [side]: width, [other]: width } as Both<number>);
    if (problem?.kind !== 'collision') return problem;
    const pairs = problem.pairs!.filter((pair) => !pair.split(' / ').some((name) => name.startsWith(prefixOf(other))));
    return pairs.length ? { ...problem, pairs } : null;
  }

  private collisions(): string[] {
    this.mujoco.mj_collision(this.model, this.data);
    if (this.data.ncon === 0) return [];
    const result = new Set<string>();
    const contacts = this.data.contact;
    for (let index = 0; index < contacts.size(); ++index) {
      const contact = contacts.get(index)!;
      const { dist, includemargin } = contact;
      const [first, second] = contact.geom;
      contact.delete();
      const loose = this.plateGeoms[first] || this.plateGeoms[second];
      const sameArm = this.armOf[first] !== null && this.armOf[first] === this.armOf[second];
      if (loose ? dist > -touching : dist >= (sameArm ? 0 : includemargin)) continue;
      result.add([this.labels[first], this.labels[second]].sort().join(' / '));
    }
    contacts.delete();
    return [...result].sort();
  }

  *scan(paths: Both<Path>, widths: Both<readonly number[]>, step: number, enter?: (point: number) => void): Generator<void, (Problem & { point: number }) | null> {
    let last = -1;
    let checks = 0;
    const joined = paths.left.map((joints, point) => [...joints, ...paths.right[point]]);
    for (const { joints, point } of interpolate(joined, step)) {
      if (point !== last) enter?.((last = point));
      const problem = this.check({ left: joints.slice(0, 6), right: joints.slice(6) }, { left: widths.left[point], right: widths.right[point] });
      if (problem) return { ...problem, point };
      if (++checks % 25 === 0) yield;
    }
    return null;
  }

  bodyPoses(joints: Both<Joints>, widths: Both<number>): Map<string, { position: Vec3; rotation: number[] }> {
    this.place(joints, widths);
    const { xpos, xmat } = this.data;
    return new Map(Array.from({ length: this.model.nbody }, (_, id) => [idToName(this.mujoco, this.model, 'BODY', id), {
      position: [xpos[3 * id], xpos[3 * id + 1], xpos[3 * id + 2]] as Vec3, rotation: Array.from(xmat.subarray(9 * id, 9 * id + 9) as Float64Array),
    }]));
  }

  dispose() {
    for (const side of sides) this.arms[side].dispose();
    this.data.delete();
  }
}
