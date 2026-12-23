import sizes from '../../mjcf/parts.json' with { type: 'json' };
import { add, rotate, type Vec3 } from '../robot/math.ts';
import type { Joints } from '../robot/ur10.ts';
import type { Mark } from './cameras.ts';
import type { Clock } from './clock.ts';
import type { Mission } from './mission.ts';
import { slotMouth } from './perception.ts';
import type { Pose } from './planning-arms.ts';
import { kindOf, radiusOf } from './plates.ts';
import type { Both } from './robot.ts';
import { routeLength, routePoses } from './route.ts';
import type { MobileViewer } from './viewer.ts';

const marking = { found: '#ffffff', chosen: '#ff3bd4' } as const;
const circle = ({ position, rotation }: Pose, radius: number): Vec3[] => Array.from({ length: 73 }, (_, step) => {
  const angle = (step * Math.PI) / 36;
  return add(position, rotate(rotation, [radius * Math.cos(angle), radius * Math.sin(angle), 0]));
});

export class Overlay {
  ghost = true;
  route = true;
  private readonly mission: Mission;
  private readonly viewer: MobileViewer;
  private readonly clock: Clock;
  private drawn: object | null = null;
  private passed = 0;
  private marked = '';

  constructor(mission: Mission, viewer: MobileViewer, clock: Clock) {
    this.mission = mission;
    this.viewer = viewer;
    this.clock = clock;
    viewer.showRoute(routePoses);
  }

  private goal(): { joints: Both<Joints>; widths: Both<number> } | null {
    const { state, running, plan, destination, simulation } = this.mission;
    if (!running) return null;
    if (destination) return { joints: destination, widths: simulation.widths() };
    if (!plan) return null;
    const { held, aligned, released } = plan.marks;
    const last = plan.paths.left.length - 1;
    const point = state === 'APPROACH' || state === 'GRASP' ? held : state === 'LIFT' || state === 'TRANSFER_TO_LEFT_BOX' || state === 'TRANSFER_TO_RIGHT_BOX' || state === 'ALIGN_SLOT' ? aligned
      : state === 'INSERT' || state === 'RELEASE' ? released : last;
    return { joints: { left: plan.paths.left[point], right: plan.paths.right[point] }, widths: { left: plan.widths.left[point], right: plan.widths.right[point] } };
  }

  private pose() {
    const { mission, viewer } = this;
    if (mission.planning) return;
    const goal = this.ghost ? this.goal() : null;
    const same = goal ? goal.joints.left : null;
    if (same === this.drawn) return;
    this.drawn = same;
    if (goal) mission.planner.arms.setBase(mission.simulation.basePose());
    viewer.showGhost(goal && mission.planner.arms.bodyPoses(goal.joints, goal.widths));
  }

  private mark() {
    const { sight, stage, target, slot, plan, accuracy } = this.mission;
    const carried = plan && stage !== 'APPROACH' && stage !== 'GRASP' ? target : null;
    const state = `${accuracy?.plates} ${sight.stored.length} ${target} ${slot?.name} ${carried}`;
    if (state === this.marked) return;
    this.marked = state;
    const found = sight.onRack().filter(({ name }) => name !== carried).flatMap(({ name, pose }): Mark[] => {
      const kind = kindOf(name);
      const colour = name === target ? marking.chosen : marking.found;
      return (kind === 'ring' ? [radiusOf(kind), sizes.ring.inner / 2] : [radiusOf(kind)]).map((radius) => ({ colour, points: circle(pose, radius) }));
    });
    const free = sight.slots().filter(({ state: seen }) => seen === 'free')
      .map(({ name, box, index }): Mark => ({ colour: name === slot?.name ? marking.chosen : marking.found, points: slotMouth(sight.boxes[box]!.pose, index) }));
    this.viewer.cameras.marks = [...found, ...free];
  }

  update() {
    const { mission, viewer } = this;
    const { state, stage, navigator, running, plan, target } = mission;
    this.pose();
    this.mark();
    if (stage === 'IDLE' || stage === 'PREPARE_TRAVEL') this.passed = 0;
    else if (navigator) this.passed = navigator.travelled / routeLength;
    else if (running) this.passed = 1;
    viewer.planned = this.route;
    viewer.passRoute(this.passed);
    viewer.highlight(running ? target : null);
    viewer.showSeat(running && plan && state !== 'RETRACT' && state !== 'CHECK_REMAINING_OBJECTS' ? plan : null);
    viewer.setLamp(state === 'FAILED' || state === 'STOPPED' ? 'failed' : this.clock.paused ? 'paused' : 'ready');
  }
}
