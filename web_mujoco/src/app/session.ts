import type { Destination, Planner, Goal, Failure, Phase, PickPlan, Plan, Result, TargetSolution } from '../planning/planner.ts';
import { home, type Joints } from '../robot/ur10.ts';
import { accepts, isCrate, isObject, kindOf, lyingDisc, plates, type ItemName, type ObjectKind, type ObjectName, type PlaceName, type PlateKind, type PlateName } from '../sim/scene.ts';
import type { Outcome, SavedSimulation, Simulation } from '../sim/simulation.ts';
import type { Words } from './text.ts';

export type Mode = 'joint' | 'ik' | 'pick';
export type Activity = 'idle' | 'planning' | 'manual' | 'demo';
export type Tone = 'info' | 'success' | 'error';

export interface Message {
  tone: Tone;
  say: (words: Words) => string;
}

type Demo = { plan: PickPlan; place: PlaceName; lost: boolean };

export interface SavedSession {
  simulation: SavedSimulation;
  demo: Demo | null;
  fields: Pick<Session, 'mode' | 'activity' | 'message' | 'target' | 'goal' | 'failure' | 'selected' | 'plan'>;
  paused: boolean;
}

const longestCatchUp = 0.05;
const cancelled = Symbol('cancelled');

export class Session {
  mode: Mode = 'pick';
  activity: Activity = 'idle';
  paused = false;
  message: Message = this.guide();
  target: number[];
  goal: Goal;
  failure: Failure | null = null;
  selected: ItemName | null = null;
  plan: Plan | null = null;
  realTime = 1;
  readonly simulation: Simulation;
  readonly planner: Planner;
  deliveries = 0;
  private demo: Demo | null = null;
  private generation = 0;
  private lastTick: number | null = null;
  private owed = 0;
  private window = { wall: 0, simulated: 0 };

  constructor(simulation: Simulation, planner: Planner) {
    this.simulation = simulation;
    this.planner = planner;
    this.target = [...home];
    this.goal = simulation.tool();
    simulation.onMotionEnd = (outcome) => this.motionEnded(outcome);
  }

  get busy(): boolean {
    return this.activity !== 'idle';
  }

  get pristine(): boolean {
    return this.simulation.untouched && !this.busy && !this.paused && this.mode === 'pick' && !this.selected;
  }

  get reached(): boolean {
    const joints = this.simulation.joints();
    return this.target.every((value, joint) => Math.abs(value - joints[joint]) < 2e-3);
  }

  get canExecute(): boolean {
    return !this.locked && !this.paused && this.mode !== 'pick' && !this.failure && !this.reached;
  }

  tick(now: number) {
    const elapsed = this.lastTick === null ? 0 : (now - this.lastTick) / 1000;
    this.lastTick = now;
    const start = this.simulation.data.time;
    if (!this.paused) {
      this.owed = Math.min(this.owed + elapsed, longestCatchUp);
      while (this.owed >= this.simulation.timestep) {
        this.simulation.step();
        this.owed -= this.simulation.timestep;
      }
      this.watchGrasp();
    }
    this.window.wall += elapsed;
    this.window.simulated += Math.max(0, this.simulation.data.time - start);
    if (this.window.wall > 0.5) {
      this.realTime = this.window.simulated / this.window.wall;
      this.window = { wall: 0, simulated: 0 };
    }
  }

  private watchGrasp() {
    const { demo } = this;
    if (!demo || demo.plan.pair || demo.lost || this.simulation.progress?.phase !== 'transfer') return;
    if (this.simulation.touch().held === demo.plan.target) return;
    demo.lost = true;
    this.simulation.stop();
  }

  private motionEnded(outcome: Outcome) {
    const { demo } = this;
    this.demo = null;
    this.plan = null;
    this.activity = 'idle';
    this.syncTarget();
    if (!demo) {
      this.message = outcome === 'finished'
        ? { tone: 'success', say: (words) => words.arrived }
        : { tone: 'info', say: (words) => words.stopped };
      return;
    }
    const { plan: { target }, place, lost } = demo;
    if (this.simulation.needsReset) {
      this.message = { tone: outcome === 'lost' ? 'error' : 'info', say: (words) => words.pairStopped(outcome === 'lost') };
      return;
    }
    const { held, assisted } = this.simulation.touch();
    if (lost) this.message = { tone: 'error', say: (words) => words.lost(target) };
    else if (outcome === 'stopped') this.message = { tone: 'info', say: (words) => words.demoStopped };
    else if (this.simulation.placeOf(target) === place && !held && !assisted) {
      ++this.deliveries;
      this.message = { tone: 'success', say: (words) => words.delivered(target, place) };
    } else this.message = { tone: 'error', say: (words) => words.missed(target, place) };
  }

  get locked(): boolean {
    return this.busy || this.simulation.needsReset;
  }

  get canArrange(): boolean {
    return !this.locked && !this.paused && this.mode === 'pick';
  }

  moveObject(name: ObjectName, x: number, y: number): boolean {
    if (!this.canArrange || !this.simulation.isPresent(name)) return false;
    const { held, assisted } = this.simulation.touch();
    if (held === name || assisted === name) return false;
    if (!this.simulation.moveObject(name, x, y)) return false;
    this.syncTarget();
    return true;
  }

  addObject(kind: ObjectKind) {
    if (!this.canArrange) return;
    const name = this.simulation.addObject(kind);
    this.selected = name;
    this.syncTarget();
    this.message = name
      ? { tone: 'info', say: (words) => words.added(name) }
      : { tone: 'error', say: (words) => words.noRoom(kind) };
  }

  removeSelected() {
    const name = this.selected;
    if (!this.canArrange || !name || !isObject(name)) return;
    const { held, assisted } = this.simulation.touch();
    if (held === name || assisted === name) {
      this.message = { tone: 'error', say: (words) => words.handsFull };
      return;
    }
    this.simulation.removeObject(name);
    this.selected = null;
    this.syncTarget();
    this.message = { tone: 'info', say: (words) => words.removed(name) };
  }

  private refreshScene() {
    const { held } = this.simulation.touch();
    this.planner.setScene(this.simulation.objectBoxes(), held && { name: held, tool: this.simulation.tool() });
  }

  private syncTarget() {
    this.target = this.simulation.commandedJoints;
    this.refreshScene();
    this.planner.robot.place(this.target);
    this.goal = { position: this.planner.robot.tool(), rotation: this.planner.robot.toolRotation() };
    this.failure = null;
  }

  guide(): Message {
    const { mode } = this;
    return { tone: 'info', say: (words) => words.guide[mode] };
  }

  setMode(mode: Mode) {
    if (this.locked || mode === this.mode) return;
    this.mode = mode;
    this.selected = null;
    this.syncTarget();
    this.message = this.guide();
  }

  setJoint(joint: number, value: number) {
    if (this.locked) return;
    this.target = this.target.map((old, index) => (index === joint ? value : old));
    this.refreshScene();
    this.failure = this.planner.checkTarget(this.target, this.simulation.gripperGoal);
    this.planner.robot.place(this.target);
    this.goal = { position: this.planner.robot.tool(), rotation: this.planner.robot.toolRotation() };
    this.describeTarget();
  }

  setGoal(goal: Goal): TargetSolution['state'] | null {
    if (this.locked) return null;
    this.goal = goal;
    this.refreshScene();
    const solution = this.planner.solveTarget(goal, this.target, this.simulation.gripperGoal);
    this.target = solution.joints;
    this.failure = solution.state === 'free' ? null : solution.failure;
    this.describeTarget();
    return solution.state;
  }

  goalToCurrent() {
    if (this.locked) return;
    this.syncTarget();
    this.message = { tone: 'info', say: (words) => words.targetReset };
  }

  private describeTarget() {
    const { failure } = this;
    this.message = failure
      ? { tone: 'error', say: (words) => words.failure(failure) }
      : { tone: 'info', say: (words) => words.targetFree };
  }

  setGripper(width: number): boolean {
    if (this.locked) return false;
    this.refreshScene();
    if (this.planner.checkTarget(this.simulation.commandedJoints, width)?.reason === 'low') {
      this.message = { tone: 'error', say: (words) => words.fingersLow };
      return false;
    }
    this.simulation.setGripper(width);
    return true;
  }

  execute() {
    if (this.canExecute) this.moveTo(this.target);
  }

  goHome() {
    if (this.locked || this.paused) return;
    this.syncTarget();
    if (home.every((value, joint) => Math.abs(value - this.target[joint]) < 1e-6)) {
      this.message = { tone: 'info', say: (words) => words.alreadyHome };
      return;
    }
    this.moveTo(home);
  }

  private moveTo(joints: Joints) {
    this.refreshScene();
    const result = this.planner.planMove(this.simulation.commandedJoints, joints, this.simulation.gripperGoal);
    if (!result.ok) {
      const { failure } = result;
      this.failure = failure;
      this.message = { tone: 'error', say: (words) => words.refused(failure) };
      return;
    }
    this.target = [...joints];
    this.plan = result.value;
    this.activity = 'manual';
    this.message = { tone: 'info', say: (words) => words.moving };
    this.simulation.start(result.value);
  }

  nextPlate(kind: PlateKind): PlateName {
    const same = plates.filter((name) => kindOf(name) === kind && name !== lyingDisc);
    return same.find((name) => name === this.selected) ?? same.find((name) => this.simulation.onRack(name)) ?? same[0];
  }

  selectObject(name: ItemName | null) {
    if (this.locked || this.mode !== 'pick') return;
    if (name && isObject(name) && !this.simulation.isPresent(name)) return;
    const selected = this.selected === name ? null : name;
    this.selected = selected;
    this.message = selected ? { tone: 'info', say: (words) => words.choosePlace(selected) } : this.guide();
  }

  private destination(place: PlaceName): Destination {
    return isCrate(place)
      ? { kind: 'crate', ...this.simulation.crate(place) }
      : { kind: 'tray', pose: this.simulation.tray(place) };
  }

  async deliver(place: PlaceName) {
    const target = this.selected;
    if (this.locked || this.paused || this.mode !== 'pick') return;
    if (!target) {
      this.message = { tone: 'info', say: (words) => words.pickFirst };
      return;
    }
    if (!accepts(place, target)) {
      this.message = { tone: 'info', say: (words) => words.choosePlace(target) };
      return;
    }
    const { held, assisted } = this.simulation.touch();
    if (held || assisted) {
      this.message = { tone: 'error', say: (words) => words.handsFull };
      return;
    }
    const generation = ++this.generation;
    this.activity = 'planning';
    this.message = { tone: 'info', say: (words) => words.searching };
    const breathe = async () => {
      await new Promise<void>((resolve) => setTimeout(resolve));
      if (generation !== this.generation) throw cancelled;
    };
    let result: Result<PickPlan>;
    try {
      await breathe();
      result = await this.planner.planPick(
        this.simulation.commandedJoints, this.simulation.gripperGoal, target, this.destination(place),
        this.simulation.objectBoxes(), breathe);
    } catch (error) {
      if (error === cancelled) return;
      throw error;
    }
    this.activity = 'idle';
    this.selected = null;
    if (!result.ok) {
      const { failure } = result;
      this.message = { tone: 'error', say: (words) => words.refused(failure) };
      return;
    }
    this.plan = result.value;
    this.demo = { plan: result.value, place, lost: false };
    this.activity = 'demo';
    this.message = { tone: 'info', say: (words) => words.delivering(target, place) };
    this.simulation.start(result.value);
  }

  stop() {
    if (this.activity === 'planning') {
      ++this.generation;
      this.activity = 'idle';
      this.message = { tone: 'info', say: (words) => words.planCancelled };
    }
    this.simulation.stop();
    this.paused = false;
  }

  setPaused(paused: boolean) {
    this.paused = paused;
    this.owed = 0;
  }

  reset() {
    ++this.generation;
    this.demo = null;
    this.plan = null;
    this.activity = 'idle';
    this.selected = null;
    this.setPaused(false);
    this.simulation.reset();
    this.syncTarget();
    this.message = { tone: 'info', say: (words) => words.restored };
  }

  save(): SavedSession {
    if (this.activity === 'planning') this.stop();
    const { mode, activity, message, target, goal, failure, selected, plan, demo, paused } = this;
    return {
      simulation: this.simulation.save(), demo: demo && { ...demo }, paused,
      fields: { mode, activity, message, target, goal, failure, selected, plan },
    };
  }

  restore({ simulation, demo, paused, fields }: SavedSession) {
    ++this.generation;
    this.simulation.restore(simulation);
    this.demo = demo && { ...demo };
    Object.assign(this, fields);
    this.setPaused(paused);
    this.refreshScene();
  }

  get phase(): Phase | null {
    return (this.simulation.progress?.phase as Phase | undefined) ?? null;
  }
}
