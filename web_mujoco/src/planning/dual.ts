import { add, axes, matrixFromRpy, multiply, rotate, scale, subtract, type Mat3, type Vec3 } from '../robot/math.ts';
import { assistHome, home, radians, type Joints } from '../robot/ur10.ts';
import { plannerIk, type ArmKinematics, type PlanningRobot, type BoxPose } from './planning-robot.ts';
import type { Goal, Phase, PickPlan } from './planner.ts';
import { liesOnPedestal, pedestalSize, plateSize, rings, type PlateName } from '../sim/scene.ts';
import { widestGrip } from '../robot/gripper.ts';
import { biggestTurn, ease, easeMoment, easeTime, glide, glideTo, join, topJointSpeed, turn, type Glide } from './smooth.ts';
import type { Path } from './spline.ts';

const step = 0.05;
const points = (seconds: number) => Math.round(seconds / step);
const angle = radians(20);
const sin = Math.sin(angle), cos = Math.cos(angle);
const mainRotation = axes([0, cos, -sin], [0, -sin, -cos]);
const assistRotation = axes([0, cos, sin], [0, sin, -cos]);
const flat = Math.PI / 2;
const high = 0.61;
const clearOfRims = 0.59;
const handoffHeight = 0.12;
const letGoHeight = 0.165;
const helperRise = 0.11;
const speed = { joints: 0.9, wrist: 1.8, vertical: 0.38, across: 0.6, insert: 0.16, spin: 1, raise: 1.1 } as const;
const overlap = { descend: 0.5, insert: 0.4, homeward: 0.5 } as const;
const pause = { closeEarly: 0.15, grasp: 0.4, open: 0.2, release: 0.35 } as const;
const astray = { x: 0.004, y: 0.03, above: 0.01 } as const;
const slideIn = 0.04;
const swoop = { tilt: radians(40), out: 0.06, up: 0.14 } as const;
const pivotGap = 0.002;
const helperLag = 0.45;
const rackTop = 2 * plateSize(rings[0]).radius;
const standingPlate: Mat3 = [0, 0, 1, 1, 0, 0, 0, 1, 0];

interface Stance {
  centre: Vec3;
  tilt: number;
  yaw: number;
}

interface Arm {
  robot: ArmKinematics;
  offset: Vec3;
  rotation: Mat3;
}

interface Pickup {
  main: Path;
  other: Path;
  source: Vec3;
  yaw: number;
  edge: number;
  riseTime: number;
  above: Joints;
  marks: [Phase, number][];
  closed: { main: number; other: number };
  raise?: number;
}

const upright = (centre: Vec3, yaw = 0): Stance => ({ centre, tilt: 0, yaw });

function handPose({ offset, rotation }: Arm, { centre, tilt, yaw }: Stance): Goal {
  const turned = matrixFromRpy(0, tilt, yaw);
  return { position: add(centre, rotate(turned, offset)), rotation: multiply(turned, rotation) };
}

function follow(arm: Arm, seed: Joints, course: (time: number) => Stance, seconds: number): Path | null {
  const path: Path = [];
  for (let i = 1; i <= Math.ceil(seconds / step - 1e-9); ++i) {
    const { position, rotation } = handPose(arm, course(i * step));
    const { joints, error, turn } = arm.robot.solve(path.at(-1) ?? seed, position, rotation, { ...plannerIk, iterations: 40 });
    if (error > 0.0001 || turn > 0.001) return null;
    path.push(joints);
  }
  return path;
}

const between = (from: Stance, to: Stance) => (part: number): Stance => ({
  centre: add(from.centre, scale(subtract(to.centre, from.centre), part)),
  tilt: from.tilt + (to.tilt - from.tilt) * part, yaw: from.yaw + (to.yaw - from.yaw) * part,
});

const lead = (arm: Arm, seed: Joints, from: Stance, to: Stance): Joints | undefined => follow(arm, seed, between(from, to), 1)?.at(-1);

function reach(arm: Arm, rest: Joints, to: Stance): Joints | undefined {
  const middle = upright([-0.50, 0, high]);
  const near = lead(arm, rest, middle, middle);
  return near && lead(arm, near, middle, to);
}

function paced(arms: Arm[], seeds: Joints[], wanted: number, course: (progress: number) => Stance) {
  const plan = (seconds: number) => {
    const paths = arms.map((arm, i) => follow(arm, seeds[i], (time) => course(ease(time / seconds)), seconds));
    return paths.every((path) => path !== null) ? paths : null;
  };
  const paths = plan(wanted);
  if (!paths) return null;
  const slower = Math.max(1, ...paths.map((path) => topJointSpeed(path, step) / speed.wrist));
  const seconds = Math.ceil((wanted * slower) / step) * step;
  const result = plan(seconds);
  return result && { paths: result, seconds, slower };
}

const vertical = (arms: Arm[], seeds: Joints[], from: Vec3, to: Vec3, yaw = 0) =>
  paced(arms, seeds, easeTime(Math.abs(to[2] - from[2]), speed.vertical, 0.6), (part) => upright(add(from, scale(subtract(to, from), part)), yaw));

function hold(path: Path, seconds: number) {
  for (let i = 0; i < points(seconds); ++i) path.push(path.at(-1)!);
}

function fromRack(primary: Arm, helper: Arm, start: Joints, source: Vec3): Pickup | null {
  const over: Vec3 = [source[0], source[1], high];
  const mainAbove = reach(primary, home, upright(over)), helperAbove = reach(helper, assistHome, upright(over));
  const down = mainAbove && helperAbove && vertical([primary, helper], [mainAbove, helperAbove], over, source);
  if (!down) return null;
  const main: Path = [[...start]], other: Path = [[...assistHome]];
  const approach = easeTime(Math.max(biggestTurn(start, mainAbove), biggestTurn(assistHome, helperAbove)), speed.joints, 1);
  join(main, turn(start, mainAbove, approach, step), 0);
  join(other, turn(assistHome, helperAbove, approach, step), 0);
  const entering = points(overlap.descend * down.seconds);
  const descend = main.length - Math.round(entering / 2);
  join(main, down.paths[0], entering);
  join(other, down.paths[1], entering);
  const grasp = main.length - points(pause.closeEarly);
  hold(main, pause.grasp);
  hold(other, pause.grasp);
  return {
    main, other, source, yaw: 0, edge: rackTop, riseTime: down.seconds, above: mainAbove,
    marks: [['approach', descend], ['descend', grasp], ['grasp', main.length]], closed: { main: grasp, other: grasp },
  };
}

function fromPedestal(primary: Arm, helper: Arm, start: Joints, box: BoxPose, top: number): Pickup | null {
  const { yaw, half, centre: [x, y] } = pedestalSize;
  const thick = box.halfSize[2];
  const outward: Vec3 = [Math.cos(yaw), Math.sin(yaw), 0];
  const lying = box.position;
  const lever = half + (lying[0] - x) * outward[0] + (lying[1] - y) * outward[1];
  const raising = (part: number): Stance => {
    const lift = flat * part;
    const gap = thick + pivotGap * (1 - Math.cos(lift));
    return {
      centre: add(add(lying, scale(outward, lever * Math.cos(lift) - gap * Math.sin(lift) - lever)), [0, 0, lever * Math.sin(lift) + gap * Math.cos(lift) - thick]),
      tilt: flat - lift, yaw,
    };
  };
  const { centre: source } = raising(1);
  const over: Vec3 = [source[0], source[1], high];
  const outside: Stance = { centre: add(lying, scale(outward, slideIn)), tilt: flat, yaw };
  const overhead: Stance = { centre: add(add(outside.centre, scale(outward, swoop.out)), [0, 0, swoop.up]), tilt: swoop.tilt, yaw };

  const mainAbove = reach(primary, home, upright(over, yaw)), helperAbove = reach(helper, assistHome, upright(over, yaw));
  const down = mainAbove && helperAbove && vertical([primary, helper], [mainAbove, helperAbove], over, source, yaw);
  const lowered = down && follow(primary, down.paths[0].at(-1)!, (time) => raising(1 - time / 2), 2)?.at(-1);
  const ready = lowered && lead(primary, lowered, raising(0), outside);
  const first = ready && lead(primary, ready, outside, overhead);
  if (!down || !first) return null;
  const swing = paced([primary], [first], 1.2, between(overhead, outside));
  const slide = swing && paced([primary], [swing.paths[0].at(-1)!], 0.9, between(outside, raising(0)));
  const raised = slide && paced([primary], [slide.paths[0].at(-1)!], easeTime(flat, speed.raise, 1), raising);
  if (!raised) return null;

  const main: Path = [[...start]], other: Path = [[...assistHome]];
  join(main, turn(start, first, easeTime(biggestTurn(start, first), speed.joints, 1), step), 0);
  join(main, swing.paths[0], points(overlap.descend * swing.seconds));
  const entering = points(overlap.descend * slide.seconds);
  const descend = main.length - Math.round(entering / 2);
  join(main, slide.paths[0], entering);
  const grasp = main.length - points(pause.closeEarly);
  hold(main, pause.grasp);
  const raise = main.length;
  main.push(...raised.paths[0]);
  const standing = main.length;
  hold(main, helperLag);

  const approach = turn(assistHome, helperAbove, easeTime(biggestTurn(assistHome, helperAbove), speed.joints, 1), step);
  const entry = points(overlap.descend * down.seconds);
  hold(other, Math.max(0, (main.length - 1 - approach.length - down.paths[1].length + entry) * step));
  join(other, approach, 0);
  join(other, down.paths[1], entry);
  while (main.length < other.length) main.push(main.at(-1)!);
  const helped = other.length - points(pause.closeEarly);
  hold(main, pause.grasp);
  hold(other, pause.grasp);
  return {
    main, other, source, yaw, edge: top, riseTime: down.seconds, above: mainAbove, raise,
    marks: [['approach', descend], ['descend', grasp], ['grasp', raise], ['raise', standing], ['grasp', main.length]],
    closed: { main: grasp, other: helped },
  };
}

export function cooperativePick(
  robot: PlanningRobot, start: Joints, target: PlateName, box: BoxPose, slot: Goal, { top, notch }: { top: number; notch: number }, startWidth: number,
): { plan: PickPlan; tool: Goal } | null {
  if (!robot.assist) return null;
  const [radius, , halfThickness] = box.halfSize;
  const width = halfThickness * 2;
  const open = width + 0.020;
  const squeeze = width - 0.010;
  const primary: Arm = { robot, offset: [0, 0, radius - 0.034], rotation: mainRotation };
  const helper: Arm = { robot: robot.assist, offset: scale([0, -sin, cos], radius - 0.031), rotation: assistRotation };
  const lying = liesOnPedestal(box);
  const pickup = lying ? fromPedestal(primary, helper, start, box, top) : fromRack(primary, helper, start, box.position);
  if (!pickup) return null;
  const { main, other, source, yaw, closed, marks } = pickup;
  const lift = main.length;

  const seated = add(slot.position, [0, 0, radius]);
  const above: Vec3 = [source[0], source[1], high];
  const over: Vec3 = [seated[0], seated[1], high];
  const handoffAt = add(seated, [0, 0, handoffHeight]);
  const final = add(seated, [0, 0, Math.max(0.002, notch + 0.012 - seated[2] - primary.offset[2])]);
  const overSlot = lead(primary, pickup.above, upright(above, yaw), upright(over));
  const bottom = overSlot && lead(primary, overSlot, upright(over), upright(final));
  const retreating = bottom && vertical([primary], [bottom], final, over);
  if (!retreating) return null;

  const up: Glide = { at: 0, seconds: pickup.riseTime, by: subtract(above, source) };
  const across = glide(0, subtract(over, above), speed.across, Math.max(1, easeTime(Math.abs(yaw), speed.spin, 0)));
  const strayed = across.seconds * easeMoment(Math.min(
    astray.x / Math.abs(across.by[0]), astray.y / Math.abs(across.by[1]), astray.x / (radius * Math.abs(yaw))));
  const passing = (move: Glide, edge: number) => move.seconds * easeMoment((high - radius - astray.above - edge) / Math.abs(move.by[2]));
  across.at = up.seconds - passing(up, pickup.edge) - strayed;
  const lower = glide(0, subtract(handoffAt, over), speed.vertical / retreating.slower, 0.6);
  lower.at = across.at + across.seconds - strayed - passing(lower, top);
  const insert = glide(0, subtract(final, handoffAt), speed.insert, 0.8);
  insert.at = lower.at + lower.seconds - overlap.insert * insert.seconds;
  const seconds = insert.at + insert.seconds;
  const carry = [up, across, lower, insert];
  const carrying = (glides: Glide[]) => (time: number) =>
    upright(glideTo(source, glides, time), yaw * (1 - ease((time - across.at) / across.seconds)));
  let letGo = across.at + across.seconds;
  while (glideTo(source, carry, letGo)[2] > seated[2] + letGoHeight) letGo += step;
  const away = glide(letGo + pause.open, [0, 0, helperRise + handoffAt[2] - final[2]], speed.vertical, 0.8);
  const carried = follow(primary, main.at(-1)!, carrying(carry), seconds);
  const helped = follow(helper, other.at(-1)!, carrying([...carry, away]), Math.max(seconds, away.at + away.seconds));
  if (!carried || !helped) return null;
  main.push(...carried);
  other.push(...helped);
  const handoff = lift + points(letGo);
  const release = main.length;
  hold(main, pause.release);
  const retreat = main.length;

  join(main, retreating.paths[0], 0);
  const homeward = (path: Path, to: Joints, seconds: number) => {
    const from = path.at(-1)!;
    join(path, turn(from, to, easeTime(biggestTurn(from, to), speed.joints, 1), step), points(overlap.homeward * seconds));
  };
  const returning = main.length - points((overlap.homeward * retreating.seconds) / 2);
  homeward(main, start, retreating.seconds);
  homeward(other, assistHome, away.seconds);
  const last = Math.max(main.length, other.length);
  for (const path of [main, other]) while (path.length < last) path.push(path.at(-1)!);

  const phaseAt = (point: number): Phase => {
    if (point < lift) return marks.find(([, end]) => point < end)![0];
    if (point < release) {
      const time = (point - lift + 1) * step;
      const lowest = Math.min(...[time - step, time].map((end) => glideTo(source, carry, end)[2]));
      return lowest > clearOfRims ? 'transfer' : time < across.at + across.seconds / 2 ? 'lift' : 'lower';
    }
    return point < retreat ? 'release' : point < returning ? 'retreat' : 'return';
  };
  const holding = (from: number, to: number) => main.map((_, point) => (point >= from && point < to ? width : open));
  const together = closed.main === closed.other;
  const plan: PickPlan = {
    path: main, step, phases: main.map((_, point) => phaseAt(point)), widths: holding(closed.main, release).with(0, startWidth),
    grips: [
      { point: 1, width: open, assist: open }, { point: closed.main, width: squeeze, assist: together ? squeeze : open },
      ...(together ? [] : [{ point: closed.other, width: squeeze, assist: squeeze }]),
      { point: handoff, width: squeeze, assist: open }, { point: release, width: open, assist: open },
    ],
    target, placed: { ...box, position: seated, rotation: standingPlate },
    pair: { path: other, widths: holding(closed.other, handoff).with(0, widestGrip), target, slot, raise: pickup.raise, lift, handoff, release },
  };
  const hand = handPose(primary, lying ? { centre: box.position, tilt: flat, yaw } : upright(source));
  return { plan, tool: hand };
}
