import layout from '../../mjcf/mobile.json' with { type: 'json' };
import sizes from '../../mjcf/parts.json' with { type: 'json' };
import type { Problem } from '../planning/planning-robot.ts';
import { biggestTurn, ease, easeTime, join, topJointSpeed, turn } from '../planning/smooth.ts';
import type { Path } from '../planning/spline.ts';
import type { ArmPoses } from '../robot/arm-ik.ts';
import { add, column, multiply, rotate, scale, subtract, transpose, type Mat3, type Vec3 } from '../robot/math.ts';
import { radians, type Joints } from '../robot/ur10.ts';
import { ur7e, urPoses } from '../robot/ur-ik.ts';
import type { PlanningArms, Pose } from './planning-arms.ts';
import { kindOf, leadOf, plateThickness, radiusOf, type Plate } from './plates.ts';
import { both, otherSide, readyPose, sides, type Both, type Side } from './robot.ts';
import { openWidth, type ArmMotion, type Grip, type Slot } from './simulation.ts';

export type ArmPhase = 'approach' | 'grasp' | 'lift' | 'transfer' | 'align' | 'insert' | 'release' | 'retract';

export interface TransferPlan extends ArmMotion<ArmPhase> {
  target: Plate;
  slot: Slot;
  lead: Side;
  widths: Both<number[]>;
  marks: { held: number; aligned: number; handoff: number; released: number };
  grasp: Both<Pose>;
  source: Pose;
  seated: Pose;
  margin: number;
}

export interface PlanFailure {
  kind: 'reach' | 'collision' | 'limit';
  detail: string;
}

export type Planned<Value> = { ok: true; value: Value } | { ok: false; failure: PlanFailure };

export interface TransferRequest {
  base: Pose;
  plates: Partial<Record<Plate, Pose>>;
  target: Plate;
  slots: readonly Slot[];
  start: Both<Joints>;
  widths: Both<number>;
}

interface Shape {
  radius: number;
  grip: number;
  travel: number;
}

interface Hold {
  around: number;
  tilt: number;
  grip: number;
}

interface Stance {
  centre: Vec3;
  yaw: number;
}

interface Course {
  at: (time: number) => Stance;
  seconds: number;
  over: number;
  aligned: number;
  handoff: number;
  leaving: number;
}

interface Candidate {
  hold: Hold;
  flip: number;
  approach: Path;
  carry: Path;
  retreat: Path;
  cost: number;
  margin: number;
}

const step = 0.05;
const bite = 0.034;
const squeeze = plateThickness - 0.01;
const topHolds = [[0, 0], [0, 6], [0, -6]];
const sideHolds = [[-45, -15], [-35, -15], [-45, -5], [-55, -15], [-35, -25]];
const reachIn = 0.1;
const sideways = 0.7;
const rise = 0.13;
const partings = [{ back: 0.09, up: 0.08 }, { back: 0.05, up: 0.11 }, { back: 0, up: 0.13 }] as const;
const partingLength = 0.13;
const seatGap = 0.002;
const helperAbove = { opening: 0.156, waiting: 0.046 } as const;
const clear = 0.01;
const stray = 0.0025;
const strayAlong = 0.03;
const rackEdge = layout.rack.position[2] + sizes.rack.pin.height;
const boxEdge = Math.max(...sides.map((side) => layout.boxes[side].position[2])) + sizes.crate.height + sizes.rim.above;
const speed = { joints: 1.1, wrist: 1.9, near: 0.3, vertical: 0.4, across: 0.7, spin: 1, insert: 0.17 } as const;
const overlap = { near: 0.5, insert: 0.4, homeward: 0.5 } as const;
const pause = { closeEarly: 0.1, grasp: 0.15, open: 0.15, release: 0.15 } as const;
const biggestJump = 0.35;
const comfortable = 0.3;
const points = (seconds: number) => Math.max(1, Math.round(seconds / step));
const elbow = 2;
const near = (joints: Joints, to: Joints) => joints.map((value, joint) => (joint === elbow ? value : value - 2 * Math.PI * Math.round((value - to[joint]) / (2 * Math.PI))));
const poses: ArmPoses = urPoses(ur7e);
const toolLength = 0.2312;

function shapeOf(name: Plate): Shape {
  const radius = radiusOf(kindOf(name));
  return { radius, grip: radius - bite, travel: Math.max(rackEdge, boxEdge) + 0.03 + radius };
}

function handPose({ centre, yaw }: Stance, { around, tilt, grip }: Hold, flip: number, above = 0, back = 0): Pose {
  const along: Vec3 = [Math.cos(yaw), Math.sin(yaw), 0];
  const y: Vec3 = [-Math.sin(yaw) * flip, Math.cos(yaw) * flip, 0];
  const mix = (angle: number, length: number): Vec3 => [along[0] * Math.sin(angle) * length, along[1] * Math.sin(angle) * length, Math.cos(angle) * length];
  const z = mix(tilt, -1);
  const x: Vec3 = [y[1] * z[2] - y[2] * z[1], y[2] * z[0] - y[0] * z[2], y[0] * z[1] - y[1] * z[0]];
  return {
    position: add(add(centre, mix(around, grip)), [-along[0] * back, -along[1] * back, above]),
    rotation: [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]],
  };
}

const platePose = ({ centre, yaw }: Stance): Pose => {
  const [c, s] = [Math.cos(yaw), Math.sin(yaw)];
  return { position: centre, rotation: [c, 0, s, s, 0, -c, 0, 1, 0] };
};

const headingOf = (axis: Vec3, towards: number) => {
  const angle = Math.atan2(axis[1], axis[0]);
  return angle - Math.PI * Math.round((angle - towards) / Math.PI);
};

const firstTime = (from: number, until: number, reached: (time: number) => boolean) => {
  for (let time = from; time < until; time += 0.01) if (reached(time)) return time;
  return until;
};

function carryCourse(base: Pose, source: Stance, target: Stance, { radius, grip, travel }: Shape, slower: number): Course {
  const polar = ({ centre }: Stance) => {
    const [x, y] = [centre[0] - base.position[0], centre[1] - base.position[1]];
    return { angle: Math.atan2(y, x), reach: Math.hypot(x, y) };
  };
  const [from, to] = [polar(source), polar(target)];
  const centreFor = (above: number) => boxEdge + above - grip * Math.cos(radians(sideHolds[0][0]));
  const wait = centreFor(helperAbove.waiting);
  const lowering = wait - target.centre[2];
  const seconds = {
    up: slower * easeTime(travel - source.centre[2], speed.vertical, 0.7),
    across: slower * Math.max(1.5, easeTime(Math.abs(to.angle - from.angle) * Math.max(from.reach, to.reach), speed.across, 0), easeTime(Math.abs(target.yaw - source.yaw), speed.spin, 0)),
    down: slower * easeTime(travel - wait, speed.vertical, 0.6),
    insert: slower * easeTime(lowering, speed.insert, 0.8),
  };
  const flat = (part: number): Stance => {
    const angle = from.angle + (to.angle - from.angle) * part;
    const reach = from.reach + (to.reach - from.reach) * part;
    return { centre: [base.position[0] + reach * Math.cos(angle), base.position[1] + reach * Math.sin(angle), 0], yaw: source.yaw + (target.yaw - source.yaw) * part };
  };
  const off = (part: number, end: Stance, room: number) => {
    const { centre, yaw } = flat(part);
    const [dx, dy] = [centre[0] - end.centre[0], centre[1] - end.centre[1]];
    const [c, s] = [Math.cos(end.yaw), Math.sin(end.yaw)];
    return Math.abs(-dx * s + dy * c) > stray || Math.abs(dx * c + dy * s) > room || Math.abs(yaw - end.yaw) * radius > stray;
  };
  const free = firstTime(0, seconds.up, (time) => source.centre[2] + (travel - source.centre[2]) * ease(time / seconds.up) - radius > rackEdge + clear);
  const leaves = firstTime(0, seconds.across, (time) => off(ease(time / seconds.across), source, stray));
  const acrossAt = Math.max(0, free - leaves);
  const arrives = acrossAt + firstTime(0, seconds.across, (time) => !off(ease(time / seconds.across), target, strayAlong));
  const enters = firstTime(0, seconds.down, (time) => travel - (travel - wait) * ease(time / seconds.down) - radius < boxEdge + clear);
  const downAt = Math.max(seconds.up, arrives - enters);
  const insertAt = downAt + seconds.down - overlap.insert * seconds.insert;
  const at = (time: number): Stance => {
    const { centre, yaw } = flat(ease((time - acrossAt) / seconds.across));
    const height = source.centre[2] + (travel - source.centre[2]) * ease(time / seconds.up) -
      (travel - wait) * ease((time - downAt) / seconds.down) - lowering * ease((time - insertAt) / seconds.insert);
    return { centre: [centre[0], centre[1], height], yaw };
  };
  const end = insertAt + seconds.insert;
  return { at, seconds: end, over: acrossAt, aligned: downAt + enters, leaving: downAt, handoff: firstTime(downAt, end, (time) => at(time).centre[2] < centreFor(helperAbove.opening)) };
}

export class MobilePlanner {
  readonly arms: PlanningArms;

  constructor(arms: PlanningArms) {
    this.arms = arms;
  }

  private solutions(side: Side, { position, rotation }: Pose, to: Joints): number[][] {
    const flange = subtract(position, scale(column(rotation, 2), toolLength));
    const goal = this.arms.arms[side].toBase(flange, rotation);
    return poses(goal.position, goal.rotation).map((joints) => near(joints, to));
  }

  private follow(side: Side, seed: Joints, goals: Pose[]): Path | null {
    const path: Path = [];
    let last = seed;
    for (const goal of goals) {
      let best: number[] | null = null;
      let least = biggestJump;
      for (const joints of this.solutions(side, goal, last)) {
        const change = biggestTurn(last, joints);
        if (change < least) [best, least] = [joints, change];
      }
      if (!best) return null;
      path.push((last = best));
    }
    return path;
  }

  private *candidates(side: Side, leads: boolean, { grip }: Shape, source: Stance, course: Course, start: Both<Joints>): Generator<void, Candidate[]> {
    const found: Candidate[] = [];
    const times = Array.from({ length: Math.ceil(course.seconds / step - 1e-9) }, (_, index) => (index + 1) * step);
    const reaching = Math.max(0.7, easeTime(reachIn, speed.near, 0));
    const back = Array.from({ length: points(reaching) }, (_, index) => reachIn * ease((index + 1) / points(reaching)));
    const leaving = easeTime(partingLength, speed.vertical, 0.9);
    for (const [around, tilt] of leads ? topHolds : sideHolds) for (const flip of [1, -1]) {
      const hold: Hold = { around: radians(around), tilt: radians(tilt), grip };
      const goals = leads ? [times.map((time) => handPose(course.at(time), hold, flip))] : partings.map((parting) => this.helping(course, hold, flip, parting, leaving));
      for (const first of this.solutions(side, handPose(source, hold, flip), readyPose[side])) {
        yield;
        const outward = this.follow(side, first, back.map((distance) => handPose(source, hold, flip, distance, leads ? 0 : sideways * distance)));
        if (!outward) continue;
        const approach = [...outward.reverse(), first];
        const tried = goals.map((each) => this.leave(side, leads, approach, this.follow(side, first, each), back, course, hold, flip)).find((path) => path !== null);
        if (!tried) continue;
        const { carry, retreat } = tried;
        const margin = Math.min(...[...approach, ...carry].map((joints) => Math.abs(Math.sin(joints[4]))));
        const travel = carry.reduce((sum, joints, index) => sum + (index ? biggestTurn(carry[index - 1], joints) : 0), 0);
        found.push({
          hold, flip, approach, carry, retreat, margin,
          cost: biggestTurn(start[side], approach[0]) + travel + biggestTurn((retreat.at(-1) ?? carry.at(-1))!, readyPose[side]) + 12 * Math.max(0, comfortable - margin),
        });
      }
    }
    return found.sort((a, b) => a.cost - b.cost);
  }

  private leave(side: Side, leads: boolean, approach: Path, carry: Path | null, back: number[], course: Course, hold: Hold, flip: number): { carry: Path; retreat: Path } | null {
    if (!carry) return null;
    const retreat = !leads ? [] : this.follow(side, carry.at(-1)!, back.map((distance) => handPose(course.at(course.seconds), hold, flip, (distance * rise) / reachIn)));
    if (!retreat) return null;
    const sampled = [carry.at(-1)!, ...[...retreat, ...approach, ...carry].filter((_, index) => index % 5 === 0)];
    return sampled.some((joints) => this.arms.checkAlone(side, joints, openWidth)) ? null : { carry, retreat };
  }

  private helping(course: Course, hold: Hold, flip: number, { back, up }: (typeof partings)[number], leaving: number): Pose[] {
    const from = course.handoff + pause.open;
    const end = Math.max(course.seconds, from + leaving);
    const sinking = course.at(from).centre[2] - course.at(course.seconds).centre[2];
    return Array.from({ length: Math.ceil(end / step - 1e-9) }, (_, index) => {
      const time = (index + 1) * step;
      const part = ease((time - from) / leaving);
      return handPose(course.at(Math.min(time, course.seconds)), hold, flip, (up + sinking) * part, back * part);
    });
  }

  *planTransfer(request: TransferRequest): Generator<void, Planned<TransferPlan>> {
    const { base, plates, target, slots, start } = request;
    const { arms } = this;
    arms.setBase(base);
    arms.setCarried(null);
    arms.setPlates({ ...plates, [target]: undefined });
    const plate = plates[target]!;
    const shape = shapeOf(target);
    const lead = leadOf(kindOf(target));
    const facing = Math.atan2(base.rotation[3], base.rotation[0]);
    const normal = column(plate.rotation, 2);
    const source: Stance = { centre: plate.position, yaw: headingOf([normal[1], -normal[0], 0], facing) };
    let failure: PlanFailure = { kind: 'reach', detail: target };
    for (const slot of slots) {
      const outwards = Math.atan2(slot.position[1] - base.position[1], slot.position[0] - base.position[0]);
      const goal: Stance = { centre: add(slot.position, [0, 0, shape.radius + seatGap]), yaw: headingOf(column(slot.rotation, 0), outwards) };
      let slower = 1;
      for (let round = 0; round < 3; ++round) {
        const course = carryCourse(base, source, goal, shape, slower);
        const search = (side: Side) => this.candidates(side, side === lead, shape, source, course, start);
        const found = { left: yield* search('left'), right: yield* search('right') };
        const unreached = sides.find((side) => !found[side].length);
        if (unreached) {
          failure = { kind: 'reach', detail: `${unreached} arm: ${target} → ${slot.name}` };
          break;
        }
        const few = both((side) => found[side].slice(0, side === lead ? 12 : 16));
        const pairs = few.left.flatMap((left) => few.right.map((right) => ({ left, right })))
          .sort((a, b) => a.left.cost + a.right.cost - b.left.cost - b.right.cost);
        let hurried = 0;
        for (const pair of pairs) {
          const top = Math.max(...sides.map((side) => topJointSpeed(pair[side].carry, step)));
          if (top > speed.wrist * 1.02) {
            hurried = hurried ? Math.min(hurried, top) : top;
            continue;
          }
          for (const via of [false, true]) {
            const plan = this.compose(request, lead, source, course, goal, slot, pair, via);
            const problem = yield* this.inspect(request, plan, source, goal);
            if (!problem) return { ok: true, value: plan };
            failure = { kind: problem.kind === 'limit' ? 'limit' : 'collision', detail: `${plan.phases[problem.point]}: ${problem.text}` };
            if (plan.phases[problem.point] !== 'approach') break;
          }
        }
        if (!hurried) break;
        slower *= (hurried / speed.wrist) * 1.03;
      }
    }
    return { ok: false, failure };
  }

  private compose({ target, start, widths: before }: TransferRequest, lead: Side, source: Stance, course: Course, goal: Stance, slot: Slot, pair: Both<Candidate>, via: boolean): TransferPlan {
    const helper = otherSide(lead);
    const paths = both((side): Path => [[...start[side]]]);
    const go = (goals: Both<Joints>, blend: number) => {
      const seconds = Math.max(...sides.map((side) => easeTime(biggestTurn(paths[side].at(-1)!, goals[side]), speed.joints, 1)));
      for (const side of sides) join(paths[side], turn(paths[side].at(-1)!, goals[side], seconds, step), blend);
    };
    if (via) go(readyPose, 0);
    go(both((side) => pair[side].approach[0]), via ? 8 : 0);
    const nearing = pair.left.approach.length - 1;
    for (const side of sides) join(paths[side], pair[side].approach.slice(1), Math.round(overlap.near * nearing));
    const reached = paths.left.length - 1;
    const hold = (path: Path, count: number) => {
      for (let index = 0; index < count; ++index) path.push(path.at(-1)!);
    };
    for (const side of sides) hold(paths[side], points(pause.grasp));
    const held = paths.left.length - 1;
    for (const side of sides) paths[side].push(...pair[side].carry);
    const placed = paths.left.length - 1;
    const at = (time: number) => held + Math.ceil(time / step - 1e-9);
    hold(paths[lead], points(pause.release));
    const released = paths[lead].length - 1;
    paths[lead].push(...pair[lead].retreat);
    const home = (side: Side, blend: number) => {
      const from = paths[side].at(-1)!;
      join(paths[side], turn(from, readyPose[side], easeTime(biggestTurn(from, readyPose[side]), speed.joints, 1), step), Math.round(blend));
    };
    home(lead, overlap.homeward * pair[lead].retreat.length);
    home(helper, overlap.homeward * points(partingLength / speed.vertical));
    const last = Math.max(paths.left.length, paths.right.length);
    for (const side of sides) hold(paths[side], last - paths[side].length);

    const marks = { held, aligned: at(course.aligned), handoff: at(course.handoff), released };
    const phaseAt = (point: number): ArmPhase =>
      point <= reached ? 'approach' : point <= held ? 'grasp' : point <= at(course.over) + points(0.5) ? 'lift' : point <= at(course.leaving) ? 'transfer'
        : point <= marks.handoff ? 'align' : point <= placed ? 'insert' : point <= released ? 'release' : 'retract';
    const closing = reached - points(pause.closeEarly);
    const grips: Grip[] = [
      ...sides.map((side) => ({ point: 0, side, width: openWidth })), ...sides.map((side) => ({ point: closing, side, width: squeeze })),
      { point: marks.handoff, side: helper, width: openWidth }, { point: placed, side: lead, width: openWidth },
    ];
    const until = both((side) => (side === lead ? placed : marks.handoff));
    return {
      paths, step, target, slot, lead, marks, grips,
      phases: paths.left.map((_, point) => phaseAt(point)),
      widths: both((side) => paths[side].map((_, point) => (point === 0 ? before[side] : point > reached && point <= until[side] ? plateThickness : openWidth))),
      grasp: both((side) => handPose(source, pair[side].hold, pair[side].flip)),
      source: platePose(source), seated: platePose(goal), margin: Math.min(pair.left.margin, pair.right.margin),
    };
  }

  private *inspect({ plates }: TransferRequest, plan: TransferPlan, source: Stance, goal: Stance): Generator<void, (Problem & { point: number }) | null> {
    const { arms } = this;
    const { target, lead, marks, grasp } = plan;
    const others = { ...plates, [target]: undefined };
    const standing = platePose(source);
    const inverse = transpose(grasp[lead].rotation as Mat3);
    const fromTool: Pose = { position: rotate(inverse, subtract(standing.position, grasp[lead].position)), rotation: multiply(inverse, standing.rotation) };
    arms.setCarried(null);
    arms.setPlates(plates);
    const problem = yield* arms.scan(plan.paths, plan.widths, plan.step, (point) => {
      if (point === marks.held + 1) {
        arms.setPlates(others);
        arms.setCarried({ side: lead, fromTool });
      } else if (point === marks.released + 1) {
        arms.setCarried(null);
        arms.setPlates({ ...others, [target]: platePose(goal) });
      }
    });
    arms.setCarried(null);
    return problem;
  }

  *planMove(base: Pose, plates: Partial<Record<Plate, Pose>>, start: Both<Joints>, goals: Both<Joints>, widths: Both<number>): Generator<void, Planned<ArmMotion<'approach'>>> {
    const { arms } = this;
    arms.setBase(base);
    arms.setPlates(plates);
    arms.setCarried(null);
    const seconds = Math.max(...sides.map((side) => easeTime(biggestTurn(start[side], goals[side]), speed.joints, 1.2)));
    const paths = both((side): Path => [[...start[side]], ...turn(start[side], goals[side], seconds, step)]);
    const problem = yield* arms.scan(paths, both((side) => paths[side].map(() => widths[side])), step);
    if (problem) return { ok: false, failure: { kind: problem.kind === 'limit' ? 'limit' : 'collision', detail: problem.text } };
    return { ok: true, value: { paths, step, phases: paths.left.map(() => 'approach' as const), grips: [] } };
  }
}

export function finish<Value>(work: Generator<void, Value>): Value {
  for (;;) {
    const { done, value } = work.next();
    if (done) return value;
  }
}
