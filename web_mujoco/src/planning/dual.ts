import { add, axes, scale, subtract, type Mat3, type Vec3 } from '../robot/math.ts';
import { assistHome, home, radians, type Joints } from '../robot/ur10.ts';
import { plannerIk, type ArmKinematics, type PlanningRobot, type BoxPose } from './planning-robot.ts';
import type { Goal, Phase, PickPlan } from './planner.ts';
import { plateSize, rings, type PlateName } from '../sim/scene.ts';
import { biggestTurn, easeMoment, easeTime, glide, glideTo, join, topJointSpeed, turn, type Glide } from './smooth.ts';
import type { Path } from './spline.ts';

const step = 0.05;
const points = (seconds: number) => Math.round(seconds / step);
const angle = radians(20);
const sin = Math.sin(angle), cos = Math.cos(angle);
const mainRotation = axes([0, cos, -sin], [0, -sin, -cos]);
const assistRotation = axes([0, cos, sin], [0, sin, -cos]);
const middle: Vec3 = [-0.50, 0, 0.61];
const high = 0.61;
const clearOfRims = 0.59;
const handoffHeight = 0.12;
const letGoHeight = 0.165;
const helperRise = 0.11;
const speed = { joints: 0.9, wrist: 1.8, vertical: 0.38, across: 0.6, insert: 0.16 } as const;
const overlap = { descend: 0.5, insert: 0.4, homeward: 0.5 } as const;
const astray = { x: 0.004, y: 0.03, above: 0.01 } as const;
const rackTop = 2 * plateSize(rings[0]).radius;
const pause = { closeEarly: 0.15, grasp: 0.4, open: 0.2, release: 0.35 } as const;

interface Arm {
  robot: ArmKinematics;
  offset: Vec3;
  rotation: Mat3;
}

function follow({ robot, offset, rotation }: Arm, seed: Joints, from: Vec3, glides: Glide[], seconds: number): Path | null {
  const path: Path = [];
  for (let i = 1; i <= Math.ceil(seconds / step - 1e-9); ++i) {
    const { joints, error, turn } = robot.solve(
      path.at(-1) ?? seed, add(glideTo(from, glides, i * step), offset), rotation, { ...plannerIk, iterations: 40 });
    if (error > 0.0001 || turn > 0.001) return null;
    path.push(joints);
  }
  return path;
}

export function cooperativePick(
  robot: PlanningRobot, start: Joints, target: PlateName, box: BoxPose, slot: Goal, { top, notch }: { top: number; notch: number }, startWidth: number,
): { plan: PickPlan; tool: Goal } | null {
  if (!robot.assist) return null;
  const [radius, , halfThickness] = box.halfSize;
  const width = halfThickness * 2;
  const open = width + 0.020;
  const squeeze = width - 0.010;
  const mainOffset: Vec3 = [0, 0, radius - 0.034];
  const primary: Arm = { robot, offset: mainOffset, rotation: mainRotation };
  const helper: Arm = { robot: robot.assist, offset: scale([0, -sin, cos], radius - 0.031), rotation: assistRotation };
  const source = box.position;
  const above: Vec3 = [source[0], source[1], high];
  const seated = add(slot.position, [0, 0, radius]);
  const over: Vec3 = [seated[0], seated[1], high];
  const handoffAt = add(seated, [0, 0, handoffHeight]);
  const final = add(seated, [0, 0, Math.max(0.002, notch + 0.012 - seated[2] - mainOffset[2])]);

  const lead = (arm: Arm, seed: Joints, from: Vec3, to: Vec3) => follow(arm, seed, from, [{ at: 0, seconds: 0.5, by: subtract(to, from) }], 0.5)?.at(-1);
  const reach = (arm: Arm, seed: Joints) => {
    const near = lead(arm, seed, middle, middle);
    return near && lead(arm, near, middle, above);
  };
  const vertical = (arms: Arm[], seeds: Joints[], from: Vec3, to: Vec3) => {
    const plan = (seconds: number) => arms.map((arm, i) => follow(arm, seeds[i], from, [{ at: 0, seconds, by: subtract(to, from) }], seconds));
    const wanted = easeTime(Math.abs(to[2] - from[2]), speed.vertical, 0.6);
    const paths = plan(wanted);
    if (!paths.every((path) => path !== null)) return null;
    const slower = Math.max(1, ...paths.map((path) => topJointSpeed(path, step) / speed.wrist));
    const seconds = Math.ceil((wanted * slower) / step) * step;
    const result = plan(seconds);
    return result.every((path) => path !== null) ? { paths: result, seconds, slower } : null;
  };

  const mainAbove = reach(primary, home), helperAbove = reach(helper, assistHome);
  if (!mainAbove || !helperAbove) return null;
  const down = vertical([primary, helper], [mainAbove, helperAbove], above, source);
  if (!down) return null;
  const main: Path = [[...start]], other: Path = [[...assistHome]];
  const hold = (path: Path, seconds: number) => {
    for (let i = 0; i < points(seconds); ++i) path.push(path.at(-1)!);
  };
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
  const lift = main.length;

  const overSlot = lead(primary, mainAbove, above, over);
  const bottom = overSlot && lead(primary, overSlot, over, final);
  const retreating = bottom && vertical([primary], [bottom], final, over);
  if (!retreating) return null;
  const up: Glide = { at: 0, seconds: down.seconds, by: subtract(above, source) };
  const across = glide(0, subtract(over, above), speed.across, 1);
  const strayed = across.seconds * easeMoment(Math.min(astray.x / Math.abs(across.by[0]), astray.y / Math.abs(across.by[1])));
  const passing = (move: Glide, edge: number) => move.seconds * easeMoment((high - radius - astray.above - edge) / Math.abs(move.by[2]));
  across.at = up.seconds - passing(up, rackTop) - strayed;
  const lower = glide(0, subtract(handoffAt, over), speed.vertical / retreating.slower, 0.6);
  lower.at = across.at + across.seconds - strayed - passing(lower, top);
  const insert = glide(0, subtract(final, handoffAt), speed.insert, 0.8);
  insert.at = lower.at + lower.seconds - overlap.insert * insert.seconds;
  const seconds = insert.at + insert.seconds;
  const carry = [up, across, lower, insert];
  let letGo = across.at + across.seconds;
  while (glideTo(source, carry, letGo)[2] > seated[2] + letGoHeight) letGo += step;
  const away = glide(letGo + pause.open, [0, 0, helperRise + handoffAt[2] - final[2]], speed.vertical, 0.8);
  const carried = follow(primary, main.at(-1)!, source, carry, seconds);
  const helped = follow(helper, other.at(-1)!, source, [...carry, away], Math.max(seconds, away.at + away.seconds));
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
    if (point < descend) return 'approach';
    if (point < grasp) return 'descend';
    if (point < lift) return 'grasp';
    if (point < release) {
      const time = (point - lift + 1) * step;
      const lowest = Math.min(...[time - step, time].map((end) => glideTo(source, carry, end)[2]));
      return lowest > clearOfRims ? 'transfer' : time < across.at + across.seconds / 2 ? 'lift' : 'lower';
    }
    return point < retreat ? 'release' : point < returning ? 'retreat' : 'return';
  };
  const holding = (from: number, to: number) => main.map((_, point) => (point >= from && point < to ? width : open));
  const plan: PickPlan = {
    path: main, step, phases: main.map((_, point) => phaseAt(point)), widths: holding(grasp, release).with(0, startWidth),
    grips: [
      { point: 1, width: open, assist: open }, { point: grasp, width: squeeze, assist: squeeze },
      { point: handoff, width: squeeze, assist: open }, { point: release, width: open, assist: open },
    ],
    target, placed: { ...box, position: seated },
    pair: { path: other, widths: holding(grasp, handoff), target, slot, lift, handoff, release },
  };
  return { plan, tool: { position: add(source, mainOffset), rotation: mainRotation } };
}
