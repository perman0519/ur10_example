import { norm, subtract } from '../robot/math.ts';
import type { Joints } from '../robot/ur10.ts';
import { dockTolerance, Navigator } from './navigator.ts';
import type { Eyes } from './perception.ts';
import type { Pose } from './planning-arms.ts';
import type { ArmPhase, MobilePlanner, Planned, TransferPlan } from './planner.ts';
import { both, sides, travelPose, viewPose, type Both } from './robot.ts';
import { cornerReach, dockPose, smoothTrack, waypoints, wrap } from './route.ts';
import { kindOf, leadOf, plateThickness, plates, type Plate } from './plates.ts';
import { Sight } from './sight.ts';
import type { ArmMotion, Contacts, MobileSimulation, Slot } from './simulation.ts';

export const missionStates = [
  'IDLE', 'PREPARE_TRAVEL', 'NAVIGATE_TO_WORKSTATION', 'ALIGN_AND_DOCK', 'SCAN_BOXES', 'DETECT_TARGET', 'PLAN_DUAL_ARM_PATH', 'APPROACH', 'GRASP', 'LIFT',
  'TRANSFER_TO_LEFT_BOX', 'TRANSFER_TO_RIGHT_BOX', 'ALIGN_SLOT', 'INSERT', 'RELEASE', 'RETRACT', 'CHECK_REMAINING_OBJECTS', 'COMPLETE', 'STOPPED', 'FAILED',
] as const;
export type MissionState = (typeof missionStates)[number];

export type FailureKind = 'reach' | 'collision' | 'limit' | 'contact' | 'grasp' | 'lost' | 'slip' | 'alignment' | 'seat' | 'plate' | 'slots' | 'dock' | 'box';
export interface Failure {
  kind: FailureKind;
  detail: string;
}

const phaseState: Record<Exclude<ArmPhase, 'transfer'>, MissionState> = {
  approach: 'APPROACH', grasp: 'GRASP', lift: 'LIFT', align: 'ALIGN_SLOT', insert: 'INSERT', release: 'RELEASE', retract: 'RETRACT',
};
const transferTo = { left: 'TRANSFER_TO_LEFT_BOX', right: 'TRANSFER_TO_RIGHT_BOX' } as const;
const watchEvery = 5;
const gripSettle = 0.12;
const gripPatience = 1.2;
const seatPatience = 1.5;
const contactGrace = 0.06;
const calm = 0.02;
const slipLimit = 0.012;
const slot = { side: 0.0045, lean: Math.sin((2 * Math.PI) / 180), along: 0.03 } as const;

type Work = Generator<'waiting' | void, () => void>;

export interface Accuracy {
  plates: number | null;
  slots: number;
}

export class Mission {
  state: MissionState = 'IDLE';
  stage: MissionState = 'IDLE';
  failure: Failure | null = null;
  target: Plate | null = null;
  slot: Slot | null = null;
  plan: TransferPlan | null = null;
  destination: Both<Joints> | null = null;
  sight: Sight;
  accuracy: Accuracy | null = null;
  elapsed = 0;
  transfers: { target: Plate; slot: string; drift: number }[] = [];
  contacts: Contacts = { held: both(() => null), hits: [] };
  navigator: Navigator | null = null;
  readonly slotCount: number;
  readonly route = smoothTrack(waypoints, cornerReach);
  readonly simulation: MobileSimulation;
  readonly planner: MobilePlanner;
  private readonly eyes: Eyes;
  private seat: Slot | null = null;
  private work: Work | null = null;
  private afterMotion: (() => void) | null = null;
  private count = 0;
  private waited = 0;
  private secure = 0;
  private lastHeld = both(() => 0);
  private gate: 'grasp' | 'release' | null = null;

  constructor(simulation: MobileSimulation, planner: MobilePlanner, eyes: Eyes) {
    this.simulation = simulation;
    this.planner = planner;
    this.eyes = eyes;
    this.slotCount = simulation.slots().length;
    this.sight = this.unseen();
  }

  private unseen(): Sight {
    return new Sight(Object.fromEntries(plates.map((name) => [name, this.simulation.plate(name)])) as Record<Plate, Pose>);
  }

  get stored(): readonly Plate[] {
    return this.sight.stored;
  }

  get freeSlots(): number | null {
    return this.sight.looked ? this.sight.freeSlots().length : null;
  }

  get running(): boolean {
    return !['IDLE', 'COMPLETE', 'STOPPED', 'FAILED'].includes(this.state);
  }

  get planning(): boolean {
    return this.work !== null;
  }

  get canStart(): boolean {
    return this.state === 'IDLE';
  }

  start() {
    if (!this.canStart) return;
    this.enter('PREPARE_TRAVEL');
    this.moveArms(travelPose, () => {
      this.navigator = new Navigator();
      this.enter('NAVIGATE_TO_WORKSTATION');
    });
  }

  stop() {
    if (this.running) this.end('STOPPED');
  }

  reset() {
    this.simulation.reset();
    Object.assign(this, {
      state: 'IDLE', stage: 'IDLE', failure: null, target: null, slot: null, plan: null, destination: null, sight: this.unseen(), accuracy: null, seat: null, elapsed: 0, transfers: [], contacts: { held: both(() => null), hits: [] },
      navigator: null, work: null, afterMotion: null, count: 0, waited: 0, secure: 0, gate: null, lastHeld: both(() => 0),
    });
  }

  think(milliseconds: number) {
    const { work } = this;
    if (!work) return;
    const until = performance.now() + milliseconds;
    do {
      const { done, value } = work.next();
      if (value === 'waiting') return;
      if (!done) continue;
      this.work = null;
      value();
      return;
    } while (performance.now() < until);
  }

  step() {
    const { simulation } = this;
    if (this.running) this.elapsed += simulation.timestep;
    if (this.navigator && this.running) this.steer();
    simulation.step();
    if (++this.count % watchEvery === 0) this.contacts = simulation.contacts();
    if (!this.running) return;
    if (this.contacts.hits.length) return this.fail('contact', this.contacts.hits.slice(0, 2).join(', '));
    if (this.plan) this.watch(this.plan);
    if (this.running && this.afterMotion && !simulation.moving) {
      const next = this.afterMotion;
      this.afterMotion = null;
      next();
    }
  }

  private enter(state: MissionState) {
    this.state = this.stage = state;
  }

  private end(state: 'STOPPED' | 'FAILED') {
    this.state = state;
    this.work = null;
    this.afterMotion = null;
    this.navigator = null;
    this.simulation.halt();
  }

  private fail(kind: FailureKind, detail = '') {
    this.failure = { kind, detail };
    this.end('FAILED');
  }

  private run<Value>(work: Generator<void, Planned<Value>>, use: (value: Value) => void) {
    const fail = (kind: FailureKind, detail: string) => this.fail(kind, detail);
    this.work = (function* (): Work {
      const result = yield* work;
      return () => (result.ok ? use(result.value) : fail(result.failure.kind, result.failure.detail));
    })();
  }

  private follow(motion: ArmMotion, then: () => void) {
    this.simulation.start(motion);
    this.afterMotion = then;
  }

  private moveArms(goals: Both<Joints>, then: () => void) {
    const { simulation, planner } = this;
    this.destination = goals;
    this.run(planner.planMove(simulation.basePose(), this.sight.obstacles(), simulation.commanded(), goals, simulation.widths()), (motion) => this.follow(motion, () => {
      this.destination = null;
      then();
    }));
  }

  private steer() {
    const { simulation } = this;
    const navigator = this.navigator!;
    const { speed, turn } = navigator.update(simulation.base(), simulation.timestep);
    simulation.drive(speed, turn);
    if (navigator.state === 'travelling') return;
    if (this.state === 'NAVIGATE_TO_WORKSTATION') this.enter('ALIGN_AND_DOCK');
    if (navigator.state === 'failed') this.fail('dock');
    else if (navigator.state === 'docked') {
      this.navigator = null;
      this.enter('SCAN_BOXES');
      this.moveArms(viewPose, () => this.look(true));
    }
  }

  private look(fromAbove: boolean) {
    const { eyes, sight } = this;
    const use = () => {
      this.accuracy = this.score();
      this.detect();
    };
    const fail = (kind: FailureKind, detail: string) => this.fail(kind, detail);
    this.work = (function* (): Work {
      const shot = eyes.look();
      while (!shot.pictures) yield 'waiting';
      const problem = yield* sight.take(shot.pictures, fromAbove);
      return () => (problem ? fail(problem.kind, problem.detail) : use());
    })();
  }

  private score(): Accuracy {
    const { simulation, sight } = this;
    const mean = (misses: number[]) => misses.reduce((sum, miss) => sum + miss, 0) / misses.length;
    const standing = sight.onRack();
    const slots = new Map(simulation.slots().map(({ name, position }) => [name, position]));
    return {
      plates: standing.length ? mean(standing.map(({ name, pose }) => norm(subtract(pose.position, simulation.plate(name).position)))) : null,
      slots: mean(sight.slots().map(({ name, position }) => norm(subtract(position, slots.get(name)!)))),
    };
  }

  private detect() {
    const { simulation } = this;
    this.enter('DETECT_TARGET');
    this.target = this.slot = this.plan = null;
    const [x, y, heading] = simulation.base();
    if (Math.hypot(x - dockPose[0], y - dockPose[1]) > 2 * dockTolerance.position || Math.abs(wrap(heading - dockPose[2])) > 2 * dockTolerance.heading)
      return this.fail('dock');
    const { sight, stored } = this;
    const waiting = plates.filter((name) => !stored.includes(name));
    const free = sight.freeSlots();
    const slotsFor = (name: Plate) => free.filter(({ box }) => box === leadOf(kindOf(name)));
    const movable = waiting.filter((name) => slotsFor(name).length);
    if (!movable.length) return waiting.length && !this.transfers.length ? this.fail('slots') : this.enter('COMPLETE');
    const target = movable.find((name) => sight.canGrasp(name));
    if (!target) return this.fail('plate', movable[0]);
    this.target = target;
    this.enter('PLAN_DUAL_ARM_PATH');
    const request = {
      base: simulation.basePose(), plates: sight.obstacles(), target, slots: slotsFor(target), start: simulation.commanded(), widths: simulation.widths(),
    };
    this.run(this.planner.planTransfer(request), (plan) => {
      this.plan = plan;
      this.slot = plan.slot;
      this.seat = simulation.slots().find(({ name }) => name === plan.slot.name)!;
      this.waited = this.secure = 0;
      this.gate = 'grasp';
      this.lastHeld = both(() => 0);
      this.follow(plan, () => this.check(plan));
      simulation.holdAt = plan.marks.held;
    });
  }

  private watch(plan: TransferPlan) {
    const { simulation } = this;
    const { progress } = simulation;
    if (!progress) return;
    const phase = progress.phase as ArmPhase;
    const next = phase === 'transfer' ? transferTo[plan.lead] : phaseState[phase];
    if (next !== this.state && this.state !== 'CHECK_REMAINING_OBJECTS') this.enter(next);
    const { target, marks, step } = plan;
    const { held } = this.contacts;
    const { time } = progress;
    const at = (point: number) => point * step;
    for (const side of sides) if (held[side] === target) this.lastHeld[side] = simulation.time;

    if (this.gate === 'grasp') {
      if (time < at(marks.held)) return;
      this.waited += simulation.timestep;
      this.secure = sides.every((side) => held[side] === target && Math.abs(simulation.opening(side) - plateThickness) < 0.004) ? this.secure + simulation.timestep : 0;
      if (this.secure > gripSettle) {
        this.gate = null;
        this.waited = this.secure = 0;
        simulation.holdAt = marks.released;
      } else if (this.waited > gripPatience) this.fail('grasp', sides.filter((side) => held[side] !== target).join(', '));
      return;
    }
    if (time < at(marks.released) - 0.3) {
      const helping = time < at(marks.handoff);
      const lost = sides.find((side) => (side === plan.lead || helping) && simulation.time - this.lastHeld[side] > contactGrace);
      if (lost) return this.fail('lost', lost);
      if (this.count % watchEvery !== 0) return;
      if (simulation.inHand(plan) > slipLimit) return this.fail('slip', `${(simulation.inHand(plan) * 1000).toFixed(0)} mm`);
      if (time > at(marks.aligned) - 0.05 && time < at(marks.aligned)) {
        const { side, lean, along } = simulation.fromSlot(this.seat!, target);
        if (side > slot.side || lean > slot.lean || along > slot.along) return this.fail('alignment', `${(side * 1000).toFixed(1)} mm`);
      }
      return;
    }
    if (time < at(marks.released) || simulation.holdAt === null) return;
    this.waited += simulation.timestep;
    const free = sides.every((side) => held[side] === null) && simulation.inSlot(this.seat!, target) && simulation.plateSpeed(target) < calm;
    this.secure = free ? this.secure + simulation.timestep : 0;
    if (this.secure > gripSettle) simulation.holdAt = null;
    else if (this.waited > seatPatience) this.fail('seat', target);
  }

  private check(plan: TransferPlan) {
    this.enter('CHECK_REMAINING_OBJECTS');
    const { simulation } = this;
    const { target, slot: { name } } = plan;
    if (!simulation.inSlot(this.seat!, target)) return this.fail('seat', target);
    this.transfers.push({ target, slot: name, drift: simulation.fromSlot(this.seat!, target).side });
    this.sight.put(target, name);
    this.plan = null;
    this.look(false);
  }
}
