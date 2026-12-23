import type { ArmPoses } from '../robot/arm-ik.ts';
import { fingertipRise, pad, widestGrip } from '../robot/gripper.ts';
import { add, axes, column, dot, multiply, norm, rotate, rotateBack, scale, subtract, transpose, type Mat3, type Vec3 } from '../robot/math.ts';
import { assistHome, type Joints } from '../robot/ur10.ts';
import { bearBody, isPlate, liesOnPedestal, rackSize, items, type ItemName } from '../sim/scene.ts';
import type { Motion } from '../sim/simulation.ts';
import { plannerIk, type BoxPose, type PlanningRobot, type Problem } from './planning-robot.ts';
import { cooperativePick } from './dual.ts';
import { biggestTurn, easeTime, join, sweep, turn } from './smooth.ts';
import type { Path } from './spline.ts';

export type Phase = 'rise' | 'approach' | 'descend' | 'grasp' | 'raise' | 'lift' | 'transfer' | 'lower' | 'release' | 'retreat' | 'return' | 'move';
type Load = 'waiting' | 'between' | 'carriedLow' | 'carried' | 'placed';

export interface Plan extends Motion<Phase> {
  widths: number[];
}

export interface PickPlan extends Plan {
  target: ItemName;
  placed: BoxPose;
}

export interface Goal {
  position: Vec3;
  rotation: Mat3;
}

export type Destination = { kind: 'tray'; pose: Goal } | { kind: 'crate'; slots: Goal[]; top: number; notch: number };

export type Scene = Record<ItemName, BoxPose>;

export interface Failure {
  reason: Problem['kind'] | 'unreachable' | 'tilted' | 'wide' | 'full';
  pairs?: string[];
  distance?: number;
  phase?: Phase;
}
export type Result<Value> = { ok: true; value: Value } | { ok: false; failure: Failure };

export type TargetSolution =
  | { state: 'free'; joints: number[] }
  | { state: 'blocked'; joints: number[]; failure: Failure }
  | { state: 'unreachable'; joints: number[]; failure: Failure };

const planStep = 0.05;
const blended = 0.5;
const toolLength = 0.2312;
const reachTolerance = 1e-3;
const turnTolerance = 5e-3;
const mostPoses = 4;
const mostPaths = 60;
const cableTurn = (200 * Math.PI) / 180;
const transits = [0.18, 0.24, 0.32];
const rimClearances = [0.02, 0.035];
const plateGrip = 0.033;
const plateSpread = 0.02;
const slotCost = 0.5;
const turnedAwayCost = 4;
const tipClearance = 0.005;
const faceLevel = Math.sin((12 * Math.PI) / 180);
const releaseClearance = 0.002;
const notchClearance = 0.01;
const squeeze = 0.01;
const spread = 0.03;
const sideMargin = 0.005;
const pause = { grasp: 0.6, release: 0.4 } as const;
const upright = Math.cos((5 * Math.PI) / 180);
const lean = Math.sin((5 * Math.PI) / 180);
const down: Vec3 = [0, 0, -1];
const tray = { x: 0.11, y: 0.09, floor: 0.004, wallGap: 0.004, neighbourGap: 0.005, grid: 0.005 } as const;
const hand = { closing: 0.03, across: 0.0175 } as const;

const fail = (failure: Failure): { ok: false; failure: Failure } => ({ ok: false, failure });
const failureOf = ({ kind, pairs }: Problem, phase?: Phase): Failure => ({ reason: kind, pairs, phase });
const seenFrom = (tool: Goal, box: BoxPose): BoxPose => ({
  position: rotateBack(tool.rotation, subtract(box.position, tool.position)),
  rotation: multiply(transpose(tool.rotation), box.rotation), halfSize: box.halfSize,
});
const standing = ([x, y]: Vec3): Mat3 => [x, 0, y, y, 0, -x, 0, 1, 0];

function nearest(joints: Joints, to: Joints): number[] {
  return joints.map((value, joint) =>
    joint === 2 ? value : value - 2 * Math.PI * Math.round((value - to[joint]) / (2 * Math.PI)));
}

interface Grip {
  goal: Goal;
  width: number;
  open: number;
  command?: number;
  cost: number;
  held: BoxPose;
}

interface Place {
  goal: Goal;
  placed: BoxPose;
  cost: number;
}

interface Task {
  grips: Grip[];
  heights: number[];
  places: (grip: Grip) => Place[];
}

export class Planner {
  maxVelocity = 1.1;
  linearSpeed = 0.25;
  readonly robot: PlanningRobot;
  private readonly armPoses: ArmPoses;

  constructor(robot: PlanningRobot, armPoses: ArmPoses) {
    this.robot = robot;
    this.armPoses = armPoses;
  }

  private jointMove(from: Joints, to: Joints): Path {
    return turn(from, to, easeTime(biggestTurn(from, to), this.maxVelocity, 0.8), planStep);
  }

  private vertical(from: Joints, height: number): Path | null {
    this.robot.place(from);
    const position = this.robot.tool();
    const rotation = this.robot.toolRotation();
    const path: Path = [];
    let joints = [...from];
    for (const x of sweep(easeTime(Math.abs(height), this.linearSpeed, 0.8), planStep)) {
      const result = this.robot.solve(joints, add(position, [0, 0, height * x]), rotation, { iterations: 60, ...plannerIk });
      if (result.error > reachTolerance) return null;
      joints = result.joints;
      path.push(joints);
    }
    return path;
  }

  private solutions(goal: Goal): number[][] {
    const approach: Vec3 = [goal.rotation[2], goal.rotation[5], goal.rotation[8]];
    const flange = subtract(goal.position, approach.map((value) => value * toolLength));
    const base = this.robot.toBase(flange, goal.rotation);
    return this.armPoses(base.position, base.rotation)
      .map((seed) => this.robot.solve(seed, goal.position, goal.rotation, { iterations: 100, ...plannerIk }))
      .filter(({ error, turn }) => error <= reachTolerance && turn <= turnTolerance)
      .map(({ joints }) => joints);
  }

  private poses(solutions: number[][], near: Joints, width: number): number[][] {
    return solutions
      .map((solution) => {
        const joints = nearest(solution, near);
        if (Math.abs(joints[5]) > cableTurn) joints[5] -= Math.sign(joints[5]) * 2 * Math.PI;
        return joints;
      })
      .filter((joints) => Math.abs(joints[5]) <= cableTurn && !this.robot.check(joints, width))
      .sort((a, b) => biggestTurn(near, a) - biggestTurn(near, b))
      .slice(0, mostPoses);
  }

  setScene(scene: Scene, held: { name: ItemName; tool: Goal } | null) {
    const others: Partial<Scene> = { ...scene };
    if (held) delete others[held.name];
    this.robot.setObstacles(others);
    this.robot.setCarried(held && { name: held.name, pose: seenFrom(held.tool, scene[held.name]), allowance: -0.001 });
  }

  solveTarget(goal: Goal, near: Joints, width: number): TargetSolution {
    const direct = this.robot.solve(near, goal.position, goal.rotation, { iterations: 60, ...plannerIk });
    const candidates = direct.error <= reachTolerance && direct.turn <= turnTolerance ? [direct.joints] : [];
    const problems: { joints: number[]; problem: Problem }[] = [];
    const tryAll = (list: number[][]) => {
      for (const joints of list) {
        const problem = this.robot.check(joints, width);
        if (!problem) return joints;
        problems.push({ joints, problem });
      }
      return null;
    };
    let free = tryAll(candidates);
    if (!free) {
      const rest = this.solutions(goal).map((joints) => nearest(joints, near));
      rest.sort((a, b) => biggestTurn(near, a) - biggestTurn(near, b));
      free = tryAll(rest);
    }
    if (free) return { state: 'free', joints: free };
    if (problems.length) {
      const { joints, problem } = problems[0];
      return { state: 'blocked', joints, failure: failureOf(problem) };
    }
    return {
      state: 'unreachable', joints: [...near], failure: { reason: 'unreachable', distance: direct.error },
    };
  }

  checkTarget(joints: Joints, width: number): Failure | null {
    const problem = this.robot.check(joints, width);
    return problem && failureOf(problem);
  }

  planMove(start: Joints, goal: Joints, width: number): Result<Plan> {
    const problem = this.robot.check(goal, width);
    if (problem) return fail(failureOf(problem));
    const turnFirst = [goal[0], ...start.slice(1)];
    const foldFirst = [start[0], ...goal.slice(1)];
    const routes: (() => Path[] | null)[] = [
      () => [this.jointMove(start, goal)],
      () => [this.jointMove(start, turnFirst), this.jointMove(turnFirst, goal)],
      () => [this.jointMove(start, foldFirst), this.jointMove(foldFirst, goal)],
      ...[0.08, 0.16].map((height) => () => {
        const up = this.vertical(start, height);
        return up && [up, this.jointMove(up.at(-1)!, goal)];
      }),
      ...[0.12, 0.24].map((height) => () => {
        const up = this.vertical(start, height);
        const over = this.vertical(goal, height);
        if (!up || !over) return null;
        return [up, this.jointMove(up.at(-1)!, over.at(-1)!), [...over.slice(0, -1).reverse(), [...goal]]];
      }),
    ];
    let first: Problem | null = null;
    for (const route of routes) {
      const parts = route();
      if (!parts) continue;
      for (const share of parts.length > 1 ? [blended, 0] : [0]) {
        const path: Path = [[...start]];
        parts.forEach((part, index) => join(path, part, index ? Math.floor(share * Math.min(parts[index - 1].length, part.length)) : 0));
        const widths = path.map(() => width);
        const blocked = this.robot.checkPath(path, planStep, widths);
        if (!blocked) return { ok: true, value: { path, step: planStep, widths, phases: path.map(() => 'move' as const), grips: [] } };
        first ??= blocked;
      }
    }
    return fail(failureOf(first!, 'move'));
  }

  private fallenGrips(box: BoxPose): Result<Grip[]> {
    const axes3 = [0, 1, 2].map((axis) => column(box.rotation, axis));
    const [first, second, long] = axes3;
    const core = box.round ? { centre: [0, 0, 0] as Vec3, halfSize: box.halfSize } : bearBody.core;
    const spots = box.round ? [{ ...core, cost: 0 }] : bearBody.spots;
    const level = ([x, y]: Vec3): Vec3 => [x / Math.hypot(x, y), y / Math.hypot(x, y), 0];
    const directions: Vec3[] = Math.hypot(long[0], long[1]) > 0.3 ? [level([-long[1], long[0], 0])] : [];
    if (!box.round) directions.push(...[first, second].filter((face) => Math.abs(face[2]) < faceLevel).map(level));
    const at = (local: readonly number[]) => add(box.position, rotate(box.rotation, local as Vec3));
    const centre = at(core.centre);
    const half = (direction: Vec3) => {
      if (!box.round) return axes3.reduce((sum, axis, k) => sum + Math.abs(dot(direction, axis)) * core.halfSize[k], 0);
      const along = Math.abs(dot(direction, long));
      return box.halfSize[2] * along + box.halfSize[0] * Math.sqrt(Math.max(0, 1 - along ** 2));
    };
    const top = centre[2] + half([0, 0, 1]);
    const bottom = box.bottom ?? centre[2] - half([0, 0, 1]);
    const result: Grip[] = [];
    for (const spot of spots) {
      const point = at(spot.centre);
      const narrowest = 2 * Math.min(spot.halfSize[0], spot.halfSize[1]);
      for (const closing of directions) {
        const width = box.round ? 2 * box.halfSize[0]
          : 2 * [0, 1].reduce((sum, k) => sum + Math.abs(dot(closing, axes3[k])) * spot.halfSize[k], 0);
        const tip = Math.max(bottom + tipClearance, point[2] - pad.halfSize[2]);
        const across: Vec3 = [-closing[1], closing[0], 0];
        const held: BoxPose = {
          position: [centre[0], centre[1], (top + bottom) / 2], rotation: axes(across, [0, 0, 1]),
          halfSize: [half(across), half(closing), (top - bottom) / 2],
        };
        for (const side of [1, -1]) {
          const rotation = axes(scale(across, side), down);
          const position: Vec3 = [point[0], point[1], tip - fingertipRise(width)];
          result.push({
            goal: { position, rotation }, width, command: narrowest - squeeze, open: Math.min(widestGrip, width + spread),
            cost: spot.cost, held: seenFrom({ position, rotation }, held),
          });
        }
      }
    }
    return result.length ? { ok: true, value: result } : fail({ reason: 'tilted' });
  }

  private grips(box: BoxPose): Result<Grip[]> {
    if ((box.grasps || box.round) && (box.grasps ? box.rotation[8] : Math.abs(box.rotation[8])) < upright) return this.fallenGrips(box);
    const vertical = [0, 1, 2].find((axis) => Math.abs(box.rotation[6 + axis]) > upright);
    const { grasps } = box;
    if (vertical === undefined) return fail({ reason: 'tilted' });
    const bottom = box.position[2] - box.halfSize[vertical];
    const result: Grip[] = [];
    const ways = grasps ?? [0, 1, 2].map((axis) => ({ axis, width: 2 * box.halfSize[axis], height: 0, cost: 0 }));
    for (const { axis: closing, width, height, cost } of ways) {
      const outside = 2 * box.halfSize[closing];
      if (closing === vertical || outside + 2 * sideMargin > widestGrip) continue;
      const tip = Math.max(bottom + tipClearance, box.position[2] + height - pad.halfSize[2]);
      const across = 3 - closing - vertical;
      for (const side of [1, -1]) {
        const x: Vec3 = [side * box.rotation[across], side * box.rotation[3 + across], 0];
        const length = Math.hypot(x[0], x[1]);
        const rotation = axes([x[0] / length, x[1] / length, 0], down);
        const position: Vec3 = [box.position[0], box.position[1], tip - fingertipRise(width)];
        result.push({
          goal: { position, rotation }, width, open: Math.min(widestGrip, outside + spread), cost,
          held: seenFrom({ position, rotation }, box),
        });
      }
    }
    return result.length ? { ok: true, value: result } : fail({ reason: 'wide' });
  }

  private plateGrips(plate: BoxPose): Result<Grip[]> {
    const normal = column(plate.rotation, 2);
    if (Math.abs(normal[2]) > lean) return fail({ reason: 'tilted' });
    const [radius, , halfThickness] = plate.halfSize;
    const width = 2 * halfThickness;
    const upward = subtract([0, 0, 1], scale(normal, normal[2]));
    const held = add(plate.position, scale(upward, (radius - plateGrip) / norm(upward)));
    const level = Math.hypot(normal[0], normal[1]);
    const across: Vec3 = [-normal[1] / level, normal[0] / level, 0];
    const hanging: BoxPose = {
      position: [held[0], held[1], held[2] - (radius - plateGrip)], rotation: standing(across), halfSize: plate.halfSize,
    };
    return {
      ok: true,
      value: [1, -1].map((side) => {
        const rotation = axes(scale(across, side), down);
        const position: Vec3 = [held[0], held[1], held[2] - fingertipRise(width)];
        return { goal: { position, rotation }, width, open: width + plateSpread, cost: 0, held: seenFrom({ position, rotation }, hanging) };
      }),
    };
  }

  private platePlaces(grip: Grip, slots: Goal[], lowestTips: number): Place[] {
    const [radius] = grip.held.halfSize;
    return slots.flatMap((slot, order) => [1, -1].map((side) => {
      const rotation = axes(scale(column(slot.rotation, 0), side), down);
      const seated = add(slot.position, [0, 0, radius]);
      const drop = Math.max(releaseClearance, lowestTips - (seated[2] + radius - plateGrip));
      const position = add(seated, [0, 0, drop]);
      return {
        goal: { position: subtract(position, rotate(rotation, grip.held.position)), rotation },
        placed: { position: seated, rotation: multiply(rotation, grip.held.rotation), halfSize: grip.held.halfSize },
        cost: slotCost * order,
      };
    }));
  }

  private task(target: BoxPose, others: BoxPose[], destination: Destination): Result<Task> {
    if (destination.kind === 'crate') {
      const grips = this.plateGrips(target);
      if (!grips.ok) return grips;
      const [{ width }] = grips.value;
      const hanging = 2 * target.halfSize[0] - plateGrip - fingertipRise(width);
      return {
        ok: true,
        value: {
          grips: grips.value, heights: rimClearances.map((clearance) => destination.top + clearance + hanging),
          places: (grip) => this.platePlaces(grip, destination.slots, destination.notch + notchClearance),
        },
      };
    }
    const grips = this.grips(target);
    if (!grips.ok) return grips;
    return {
      ok: true,
      value: {
        grips: grips.value, heights: (target.grasps ? [...transits].reverse() : transits).map((transit) => destination.pose.position[2] + transit),
        places: (grip) => this.places(grip, target, destination.pose, others),
      },
    };
  }

  private places(grip: Grip, box: BoxPose, destination: Goal, others: BoxPose[]): Place[] {
    const extent = (rotation: Mat3, half: Vec3, axis: number) =>
      [0, 1, 2].reduce((sum, k) => sum + Math.abs(rotation[3 * axis + k]) * half[k], 0);
    const neighbours = others.map((other) => {
      const [x, y] = rotateBack(destination.rotation, subtract(other.position, destination.position));
      const rotation = multiply(transpose(destination.rotation), other.rotation);
      return { x, y, halfX: extent(rotation, other.halfSize, 0), halfY: extent(rotation, other.halfSize, 1) };
    }).filter(({ x, y, halfX, halfY }) => Math.abs(x) - halfX < tray.x && Math.abs(y) - halfY < tray.y);
    const result: Place[] = [];
    for (let quarter = 0; quarter < 4; ++quarter) {
      const heading = (quarter * Math.PI) / 2;
      const local = axes([Math.cos(heading), Math.sin(heading), 0], down);
      const turned = multiply(local, grip.held.rotation);
      const closing = grip.open / 2 + hand.closing;
      const alongX = quarter % 2 === 1;
      const { halfSize } = grip.held;
      const halfX = Math.max(extent(turned, halfSize, 0), alongX ? closing : hand.across);
      const halfY = Math.max(extent(turned, halfSize, 1), alongX ? hand.across : closing);
      const halfZ = extent(turned, halfSize, 2);
      const limit = tray.x - tray.wallGap - halfX;
      if (limit < 0 || tray.y - tray.wallGap - halfY < 0) continue;
      const y = box.grasps && !neighbours.length && destination.position[1] > 0
        ? -Math.min(0.032, tray.y - tray.wallGap - halfY) : 0;
      let found = 0;
      for (let dx = 0; dx <= 2 * limit && found < 2; dx += tray.grid) {
        const x = destination.position[1] < 0 || (box.grasps && neighbours.length) ? limit - dx : dx - limit;
        const clear = neighbours.every((other) =>
          Math.abs(x - other.x) >= halfX + other.halfX + tray.neighbourGap ||
          Math.abs(y - other.y) >= halfY + other.halfY + tray.neighbourGap);
        if (!clear) continue;
        ++found;
        const middle: Vec3 = [x, y, tray.floor + releaseClearance + halfZ];
        const rotation = multiply(destination.rotation, local);
        const position = add(destination.position, rotate(destination.rotation, middle));
        const placed = { position, rotation: multiply(rotation, grip.held.rotation), halfSize };
        const facing = grip.command === undefined ? dot(column(box.rotation, 1), column(placed.rotation, 1)) : 1;
        result.push({
          goal: { position: subtract(position, rotate(rotation, grip.held.position)), rotation }, placed,
          cost: (alongX ? 1.5 : 0) + 0.5 * found + (box.grasps ? turnedAwayCost * (1 - facing) : 0),
        });
      }
    }
    return result;
  }

  async planPick(start: Joints, startWidth: number, target: ItemName, destination: Destination, scene: Scene, breathe: () => Promise<void>): Promise<Result<PickPlan>> {
    const others = Object.fromEntries(items.filter((name) => name !== target).map((name) => [name, scene[name]])) as Partial<Scene>;
    let reason: Failure | null = null;
    if (destination.kind === 'crate' && isPlate(target) && (liesOnPedestal(scene[target]) ||
        Math.abs(scene[target].position[1] - rackSize.y.centre) < rackSize.y.half)) {
      if (!destination.slots.length) return fail({ reason: 'full' });
      try {
        for (const slot of destination.slots) {
          await breathe();
          const result = cooperativePick(this.robot, start, target, scene[target], slot, destination, startWidth);
          if (!result) continue;
          const { plan, tool } = result;
          const problem = this.checkPick(plan, seenFrom(tool, scene[target]), scene, others);
          if (!problem) return { ok: true, value: plan };
          reason ??= failureOf(problem, plan.phases[problem.point]);
        }
        return fail(reason ?? { reason: 'unreachable' });
      } finally {
        this.robot.assist?.place(assistHome, widestGrip);
      }
    }
    const task = this.task(scene[target], Object.values(others), destination);
    if (!task.ok) return task;
    const { grips, heights, places: placesFor } = task.value;
    for (const height of heights) {
      const options: { cost: number; grip: Grip; place: Place; above: number[]; over: number[] }[] = [];
      let placesFound = false;
      for (const grip of grips) {
        await breathe();
        this.robot.setCarried(null);
        this.robot.setObstacles(scene);
        const raised = { ...grip.goal, position: [grip.goal.position[0], grip.goal.position[1], height] as Vec3 };
        const above = this.poses(this.solutions(raised), start, grip.open);
        const places = placesFor(grip);
        placesFound ||= places.length > 0;
        this.robot.setObstacles(others);
        const feasible = above.filter((joints) => {
          const down = this.vertical(joints, grip.goal.position[2] - height);
          if (!down) return false;
          const problem = this.robot.checkPath([joints, ...down], planStep, [joints, ...down].map(() => grip.open));
          if (problem) reason ??= failureOf(problem, 'descend');
          return !problem;
        });
        if (!feasible.length) continue;
        for (const place of places) {
          const over = this.solutions({ ...place.goal, position: [place.goal.position[0], place.goal.position[1], height] });
          for (const first of feasible)
            for (const second of this.poses(over, first, grip.width))
              options.push({ cost: biggestTurn(start, first) + biggestTurn(first, second) + grip.cost + place.cost, grip, place, above: first, over: second });
        }
      }
      if (!placesFound) return fail({ reason: 'full' });
      options.sort((a, b) => a.cost - b.cost);
      for (const option of options.slice(0, mostPaths)) {
        for (const share of [blended, 0])
          for (const back of ['direct', 'via'] as const) {
            await breathe();
            const plan = this.assemble(start, startWidth, target, option, height, back, share);
            if (!plan) {
              reason ??= { reason: 'unreachable' };
              break;
            }
            const problem = this.checkPick(plan, option.grip.held, scene, others);
            if (!problem) return { ok: true, value: plan };
            reason ??= failureOf(problem, plan.phases[problem.point]);
            if (plan.phases[problem.point] !== 'return') break;
          }
      }
    }
    return fail(reason ?? { reason: 'unreachable' });
  }

  private assemble(start: Joints, startWidth: number, target: ItemName, option: { grip: Grip; place: Place; above: number[]; over: number[] }, height: number, back: 'direct' | 'via', share: number): PickPlan | null {
    const { grip, place, above, over } = option;
    const plan: PickPlan = { path: [[...start]], step: planStep, widths: [startWidth], phases: ['approach'], grips: [], target, placed: place.placed };
    let width = startWidth;
    let moving = 0;
    const append = (path: Path, phase: Phase) => {
      const overlap = Math.floor(share * Math.min(moving, path.length));
      join(plan.path, path, overlap);
      moving = path.length;
      const from = plan.phases.length - Math.floor(overlap / 2);
      plan.phases.length = from;
      while (plan.phases.length < plan.path.length) plan.phases.push(phase);
      while (plan.widths.length < plan.path.length) plan.widths.push(width);
    };
    const last = () => plan.path.at(-1)!;
    const hold = (command: number, reached: number, phase: 'grasp' | 'release') => {
      plan.grips.push({ point: plan.path.length, width: command });
      width = reached;
      moving = 0;
      append(Array.from({ length: Math.round(pause[phase] / planStep) }, () => [...last()]), phase);
      moving = 0;
    };
    const straight = (distance: number, phase: Phase) => {
      const path = this.vertical(last(), distance);
      if (path) append(path, phase);
      return path !== null;
    };
    this.robot.place(start);
    const rise = height - this.robot.tool()[2];
    if (rise > 0.01 && !straight(rise, 'rise')) return null;
    plan.grips.push({ point: plan.path.length, width: grip.open });
    width = grip.open;
    append(this.jointMove(last(), above), 'approach');
    if (!straight(grip.goal.position[2] - height, 'descend')) return null;
    hold(grip.command ?? grip.width - squeeze, grip.width, 'grasp');
    if (!straight(height - grip.goal.position[2], 'lift')) return null;
    append(this.jointMove(last(), over), 'transfer');
    if (!straight(place.goal.position[2] - height, 'lower')) return null;
    hold(grip.open, grip.open, 'release');
    if (!straight(height - place.goal.position[2], 'retreat')) return null;
    if (back === 'via') append(this.jointMove(last(), above), 'return');
    append(this.jointMove(last(), start), 'return');
    return plan;
  }

  private checkPick(plan: PickPlan, held: BoxPose, scene: Scene, others: Partial<Scene>) {
    const loads: Record<Phase, Load> = {
      move: 'waiting', rise: 'waiting', approach: 'waiting', descend: 'between', grasp: 'between', raise: 'carriedLow', lift: 'carriedLow',
      transfer: 'carried', lower: 'carriedLow', release: 'between', retreat: 'between', return: 'placed',
    };
    let current: Load | null = null;
    const enter = (point: number) => {
      const load = loads[plan.phases[point]];
      if (load === current) return;
      current = load;
      const carried = load === 'carried' || load === 'carriedLow';
      this.robot.setObstacles(load === 'waiting' ? scene : load === 'placed' ? { ...others, [plan.target]: plan.placed } : others);
      this.robot.setCarried(carried ? { name: plan.target, pose: held, allowance: load === 'carried' ? 0.01 : -0.001 } : null);
    };
    return this.robot.checkPath(plan.path, plan.step, plan.widths, enter, plan.pair);
  }
}
