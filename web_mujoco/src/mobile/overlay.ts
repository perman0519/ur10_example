import type { Joints } from '../robot/ur10.ts';
import type { Clock } from './clock.ts';
import type { Mission } from './mission.ts';
import type { Both } from './robot.ts';
import type { MobileViewer } from './viewer.ts';

export class Overlay {
  ghost = true;
  route = true;
  private readonly mission: Mission;
  private readonly viewer: MobileViewer;
  private readonly clock: Clock;
  private drawn: object | null = null;
  private passed = 0;

  constructor(mission: Mission, viewer: MobileViewer, clock: Clock) {
    this.mission = mission;
    this.viewer = viewer;
    this.clock = clock;
    viewer.showRoute(mission.route.poses);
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

  update() {
    const { mission, viewer } = this;
    const { state, stage, navigator, route, running, plan, target } = mission;
    this.pose();
    if (stage === 'IDLE' || stage === 'PREPARE_TRAVEL') this.passed = 0;
    else if (navigator) this.passed = navigator.travelled / route.length;
    else if (running) this.passed = 1;
    viewer.planned = this.route;
    viewer.passRoute(this.passed);
    viewer.highlight(running ? target : null);
    viewer.showSeat(running && plan && state !== 'RETRACT' && state !== 'CHECK_REMAINING_OBJECTS' ? plan : null);
    viewer.setLamp(state === 'FAILED' || state === 'STOPPED' ? 'failed' : this.clock.paused ? 'paused' : 'ready');
  }
}
