import { fingerJoints, fingertipRise, gripperAngle, widestGrip } from '../robot/gripper.ts';
import { multiply, norm, quaternionFromMatrix, rotate, rotationVector, solveLinear, subtract, transpose, type Mat3, type Vec3 } from '../robot/math.ts';
import { assistHome, assistPrefix, jointNames, type Joints } from '../robot/ur10.ts';
import { idToName, nameToId, type MjData, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import { isPlate, items, kindOf, objects, planLimits, type Grasp, type ItemName, type ObjectName, type PlateKind } from '../sim/scene.ts';
import { interpolate, type Path } from './spline.ts';

export interface BoxPose {
  position: Vec3;
  rotation: Mat3;
  halfSize: Vec3;
  grasps?: readonly Grasp[];
  round?: boolean;
  bottom?: number;
}

export interface IkOptions {
  iterations: number;
  positionTolerance: number;
  rotationTolerance: number;
  damping: number;
  advance: (joints: Joints, step: Joints) => number[];
}

export interface IkResult {
  joints: number[];
  error: number;
  turn: number;
}

export interface Carried {
  name: ItemName;
  pose: BoxPose;
  allowance: number;
}

export interface Problem {
  kind: 'collision' | 'limit' | 'low';
  text: string;
  pairs?: string[];
}

const lowestLink = 0.05;
const lowestFingertip = -0.004;
const fingerClearance = 0.003;
const heightChecked = ['forearm_link', 'wrist_1_link', 'wrist_2_link', 'wrist_3_link'];
const carriedMargin = 0.02;

export const plannerIk: Omit<IkOptions, 'iterations'> = {
  positionTolerance: 2e-5,
  rotationTolerance: 2e-4,
  damping: 1e-4,
  advance: (joints, step) => joints.map((value, joint) => value + Math.min(Math.max(step[joint], -0.2), 0.2)),
};

export class ArmKinematics {
  readonly lower: number[] = [];
  readonly upper: number[] = [];
  protected readonly mujoco: Mujoco;
  protected readonly model: MjModel;
  protected readonly data: MjData;
  protected readonly jointAddress: number[];
  protected readonly jointDof: number[];
  protected readonly fingerAddress: number[];
  protected readonly heightBodies: number[];
  protected readonly toolSite: number;
  private readonly linear;
  private readonly angular;
  private readonly base: number;
  private readonly ownsData: boolean;

  constructor(mujoco: Mujoco, model: MjModel, prefix = 'ur_', data?: MjData) {
    this.mujoco = mujoco;
    this.model = model;
    this.ownsData = !data;
    this.data = data ?? new mujoco.MjData(model);
    this.base = nameToId(mujoco, model, 'BODY', prefix + 'base_link_inertia');
    const joints = jointNames.map((name) => nameToId(mujoco, model, 'JOINT', prefix + name));
    this.jointAddress = joints.map((id) => model.jnt_qposadr[id]);
    this.jointDof = joints.map((id) => model.jnt_dofadr[id]);
    for (const id of joints) {
      this.lower.push(model.jnt_range[2 * id]);
      this.upper.push(model.jnt_range[2 * id + 1]);
    }
    this.fingerAddress = fingerJoints.map((name) => model.jnt_qposadr[nameToId(mujoco, model, 'JOINT', prefix + 'rg2_' + name)]);
    this.heightBodies = heightChecked.map((name) => nameToId(mujoco, model, 'BODY', prefix + name));
    this.toolSite = nameToId(mujoco, model, 'SITE', prefix + 'rg2_tcp');
    this.linear = new mujoco.DoubleBuffer(3 * model.nv);
    this.angular = new mujoco.DoubleBuffer(3 * model.nv);
  }

  toBase(position: Vec3, rotation: Mat3) {
    const { xpos, xmat } = this.data;
    const inverse = transpose(xmat.subarray(9 * this.base, 9 * this.base + 9));
    return { position: rotate(inverse, subtract(position, xpos.subarray(3 * this.base))), rotation: multiply(inverse, rotation) };
  }

  place(joints: Joints, width?: number) {
    const qpos = this.data.qpos;
    this.jointAddress.forEach((address, joint) => (qpos[address] = joints[joint]));
    if (width !== undefined) {
      const angle = gripperAngle(width);
      for (const address of this.fingerAddress) qpos[address] = angle;
    }
    this.mujoco.mj_kinematics(this.model, this.data);
  }

  tool(): Vec3 {
    const xpos = this.data.site_xpos;
    return [xpos[3 * this.toolSite], xpos[3 * this.toolSite + 1], xpos[3 * this.toolSite + 2]];
  }

  toolRotation(): number[] {
    return Array.from(this.data.site_xmat.subarray(9 * this.toolSite, 9 * this.toolSite + 9));
  }

  solve(seed: Joints, position: ArrayLike<number>, rotation: Mat3, options: IkOptions): IkResult {
    let joints = [...seed];
    let offset: Vec3 = [0, 0, 0];
    let turn: Vec3 = [0, 0, 0];
    for (let iteration = 0; iteration < options.iterations; ++iteration) {
      this.place(joints);
      this.mujoco.mj_comPos(this.model, this.data);
      const current = this.toolRotation();
      offset = subtract(position, this.tool());
      turn = rotate(current, rotationVector(multiply(transpose(current), rotation)));
      if (norm(offset) < options.positionTolerance && norm(turn) < options.rotationTolerance) break;
      this.mujoco.mj_jacSite(this.model, this.data, this.linear, this.angular, this.toolSite);
      const rows = [this.linear.GetView(), this.angular.GetView()].flatMap((view) =>
        [0, 1, 2].map((row) => this.jointDof.map((dof) => view[row * this.model.nv + dof] as number)));
      const damped = rows.map((a, i) => rows.map((b, k) =>
        a.reduce((sum, value, joint) => sum + value * b[joint], i === k ? options.damping : 0)));
      const weights = solveLinear(damped, [...offset, ...turn]);
      const step = joints.map((_, joint) => rows.reduce((sum, row, index) => sum + row[joint] * weights[index], 0));
      joints = options.advance(joints, step);
    }
    return { joints, error: norm(offset), turn: norm(turn) };
  }

  checkPose(joints: Joints, width: number): Problem | null {
    this.place(joints, width);
    const tip = this.tool()[2] + fingertipRise(width) * -this.toolRotation()[8];
    const mm = (value: number) => (value * 1000).toFixed(0);
    if (tip < lowestFingertip) return { kind: 'low', text: `fingertips too low: ${mm(tip)} mm < ${mm(lowestFingertip)} mm` };
    const lowest = Math.min(...this.heightBodies.map((body) => this.data.xpos[3 * body + 2]));
    if (lowest < lowestLink) return { kind: 'low', text: `target too low: ${mm(lowest)} mm < zmin ${mm(lowestLink)} mm` };
    if (joints.some((value, joint) => value < this.lower[joint] || value > this.upper[joint]))
      return { kind: 'limit', text: 'target outside joint limits' };
    return null;
  }

  dispose() {
    this.linear.delete();
    this.angular.delete();
    if (this.ownsData) this.data.delete();
  }
}

export class PlanningRobot extends ArmKinematics {
  readonly assist?: ArmKinematics;
  private readonly carriedBox: number;
  private readonly carriedPlate: Record<PlateKind, number>;
  private readonly carriedGeoms: boolean[];
  private readonly obstacleGeom: Record<ObjectName, number>;
  private readonly obstacleMocap: Record<ItemName, number>;
  private readonly bodyNames: string[];
  private readonly labels: string[];
  private carriedAllowance = 0;

  constructor(mujoco: Mujoco, model: MjModel) {
    super(mujoco, model);
    if (mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY.value, assistPrefix + 'base_link_inertia') >= 0) {
      this.assist = new ArmKinematics(mujoco, model, assistPrefix, this.data);
      this.assist.place(assistHome, widestGrip);
    }
    this.carriedBox = nameToId(mujoco, model, 'BODY', 'carried');
    this.carriedPlate = { ring: nameToId(mujoco, model, 'BODY', 'carried_ring'), disc: nameToId(mujoco, model, 'BODY', 'carried_disc') };
    const carriedBodies = [this.carriedBox, ...Object.values(this.carriedPlate)];
    this.carriedGeoms = Array.from(model.geom_bodyid as Int32Array, (body) => carriedBodies.includes(body));
    this.obstacleGeom = Object.fromEntries(objects.map((name) => [name, nameToId(mujoco, model, 'GEOM', name)])) as Record<ObjectName, number>;
    this.obstacleMocap = Object.fromEntries(items.map((name) => [name, model.body_mocapid[nameToId(mujoco, model, 'BODY', name)]])) as Record<ItemName, number>;
    this.bodyNames = Array.from({ length: model.nbody }, (_, id) => idToName(mujoco, model, 'BODY', id).replace(/^ur_/, ''));
    this.labels = Array.from({ length: model.ngeom }, (_, id) => {
      const body = idToName(mujoco, model, 'BODY', model.geom_bodyid[id]);
      return body.startsWith('ur_') ? body.slice(3) : idToName(mujoco, model, 'GEOM', id) || body;
    });
    this.setCarried(null);
    this.setObstacles({});
    this.place(jointNames.map(() => 0), widestGrip);
  }

  override dispose() {
    this.assist?.dispose();
    super.dispose();
  }

  bodyPoses(joints: Joints, width: number): Map<string, { position: Vec3; rotation: number[] }> {
    this.place(joints, width);
    const { xpos, xmat } = this.data;
    return new Map(this.bodyNames.map((name, id) => [name, {
      position: [xpos[3 * id], xpos[3 * id + 1], xpos[3 * id + 2]] as Vec3,
      rotation: Array.from(xmat.subarray(9 * id, 9 * id + 9) as Float64Array),
    }]));
  }

  setObstacles(boxes: Partial<Record<ItemName, BoxPose>>) {
    for (const name of items) {
      const mocap = this.obstacleMocap[name];
      const box = boxes[name];
      if (!box) {
        this.data.mocap_pos.set([0, 0, -5], 3 * mocap);
        continue;
      }
      if (!isPlate(name)) this.model.geom_size.set(box.halfSize.map((size) => Math.min(size, planLimits.largestObstacle)), 3 * this.obstacleGeom[name]);
      this.data.mocap_pos.set(box.position, 3 * mocap);
      this.data.mocap_quat.set(quaternionFromMatrix(box.rotation), 4 * mocap);
    }
  }

  private setSolid(body: number, solid: boolean) {
    const { model } = this;
    const first = model.body_geomadr[body];
    model.body_contype[body] = solid ? 8 : 0;
    model.body_conaffinity[body] = solid ? 3 : 0;
    model.body_margin[body] = solid ? carriedMargin : 0;
    for (let geom = first; geom < first + model.body_geomnum[body]; ++geom) {
      model.geom_contype[geom] = solid ? 8 : 0;
      model.geom_conaffinity[geom] = solid ? 3 : 0;
      model.geom_margin[geom] = solid ? carriedMargin : 0;
    }
  }

  setCarried(carried: Carried | null) {
    const { model } = this;
    const body = !carried ? null : isPlate(carried.name) ? this.carriedPlate[kindOf(carried.name)] : this.carriedBox;
    for (const each of [this.carriedBox, ...Object.values(this.carriedPlate)]) this.setSolid(each, each === body);
    if (!carried || body === null) return;
    const { position, rotation, halfSize } = carried.pose;
    this.carriedAllowance = carried.allowance;
    if (body === this.carriedBox) model.geom_size.set(halfSize, 3 * model.body_geomadr[body]);
    const site = this.toolSite;
    model.body_pos.set([0, 1, 2].map((axis) => model.site_pos[3 * site + axis] + position[axis]), 3 * body);
    model.body_quat.set(quaternionFromMatrix(rotation), 4 * body);
  }

  private collisions(): string[] {
    this.mujoco.mj_collision(this.model, this.data);
    if (this.data.ncon === 0) return [];
    const result = new Set<string>();
    const contacts = this.data.contact;
    for (let index = 0; index < contacts.size(); ++index) {
      const contact = contacts.get(index)!;
      const { dist, includemargin } = contact;
      const [geom1, geom2] = contact.geom;
      contact.delete();
      if (dist >= includemargin) continue;
      const [first, second] = [this.labels[geom1], this.labels[geom2]].sort();
      if (this.carriedGeoms[geom1] || this.carriedGeoms[geom2]) {
        if (dist >= this.carriedAllowance) continue;
      } else if (/^rg2_.*_finger$/.test(first) && second === 'table_top' && dist > fingerClearance) continue;
      result.add(`${first} / ${second}`);
    }
    contacts.delete();
    return [...result].sort();
  }

  check(joints: Joints, width: number): Problem | null {
    const problem = this.checkPose(joints, width);
    if (problem) return problem;
    const pairs = this.collisions();
    return pairs.length ? { kind: 'collision', text: `collision: ${pairs.slice(0, 3).join(', ')}`, pairs } : null;
  }

  checkPath(path: Path, step: number, widths: readonly number[], enter?: (point: number) => void, pair?: { path: Path; widths: number[] }): (Problem & { point: number }) | null {
    let last = -1;
    const combined = pair ? path.map((joints, i) => [...joints, ...pair.path[i]]) : path;
    for (const { joints, point } of interpolate(combined, step)) {
      if (point !== last) enter?.((last = point));
      const support = pair && this.assist?.checkPose(joints.slice(6), pair.widths[point]);
      const problem = support || this.check(pair ? joints.slice(0, 6) : joints, widths[point]);
      if (problem) return { ...problem, point };
    }
    return null;
  }
}
