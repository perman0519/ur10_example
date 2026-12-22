import type { Planner, Goal, Failure, Phase, PickPlan, Plan, Result, TargetSolution } from '../planning/planner.ts';
import { home, type Joints } from '../robot/ur10.ts';
import type { ObjectName, TrayName } from '../sim/scene.ts';
import type { Outcome, Simulation } from '../sim/simulation.ts';
import { failureText, objectText, trayText } from './text.ts';

export type Mode = 'joint' | 'ik' | 'pick';
export type Activity = 'idle' | 'planning' | 'manual' | 'demo';
export type Tone = 'info' | 'success' | 'error';

export interface Message {
  tone: Tone;
  text: string;
}

const longestCatchUp = 0.05;
const cancelled = Symbol('cancelled');

export class Session {
  mode: Mode = 'joint';
  activity: Activity = 'idle';
  paused = false;
  message: Message = { tone: 'info', text: '슬라이더로 목표 자세를 정하고 실행을 누르세요.' };
  target: number[];
  goal: Goal;
  failure: Failure | null = null;
  selected: ObjectName | null = null;
  plan: Plan | null = null;
  realTime = 1;
  readonly simulation: Simulation;
  readonly planner: Planner;
  private demo: { plan: PickPlan; tray: TrayName; lost: boolean } | null = null;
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

  get reached(): boolean {
    const joints = this.simulation.joints();
    return this.target.every((value, joint) => Math.abs(value - joints[joint]) < 2e-3);
  }

  get canExecute(): boolean {
    return !this.busy && !this.paused && this.mode !== 'pick' && !this.failure && !this.reached;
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
    if (!demo || demo.lost || this.simulation.progress?.phase !== 'transfer') return;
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
        ? { tone: 'success', text: '목표 자세에 도착했습니다.' }
        : { tone: 'info', text: '정지했습니다. 현재 자세를 유지합니다.' };
      return;
    }
    const name = objectText[demo.plan.target];
    if (demo.lost) this.message = { tone: 'error', text: `파지 실패: ${name}이(가) 손가락 사이에 없습니다.` };
    else if (outcome === 'stopped') this.message = { tone: 'info', text: '데모를 중지했습니다. 현재 자세를 유지합니다.' };
    else if (this.simulation.trayOf(demo.plan.target) === demo.tray && this.simulation.touch().held === null)
      this.message = { tone: 'success', text: `${name} → ${trayText[demo.tray]} 배치 완료` };
    else this.message = { tone: 'error', text: `배치 실패: ${name}이(가) ${trayText[demo.tray]} 안에 없습니다.` };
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

  setMode(mode: Mode) {
    if (this.busy || mode === this.mode) return;
    this.mode = mode;
    this.selected = null;
    this.syncTarget();
    this.message = {
      tone: 'info',
      text: {
        joint: '슬라이더로 목표 자세를 정하고 실행을 누르세요.',
        ik: '3D 핸들을 끌거나 좌표를 입력해 목표를 정하세요.',
        pick: '옮길 물체를 고르고 상자를 선택하세요.',
      }[mode],
    };
  }

  setJoint(joint: number, value: number) {
    if (this.busy) return;
    this.target = this.target.map((old, index) => (index === joint ? value : old));
    this.refreshScene();
    this.failure = this.planner.checkTarget(this.target, this.simulation.gripperGoal);
    this.planner.robot.place(this.target);
    this.goal = { position: this.planner.robot.tool(), rotation: this.planner.robot.toolRotation() };
    this.describeTarget();
  }

  setGoal(goal: Goal): TargetSolution['state'] | null {
    if (this.busy) return null;
    this.goal = goal;
    this.refreshScene();
    const solution = this.planner.solveTarget(goal, this.target, this.simulation.gripperGoal);
    this.target = solution.joints;
    this.failure = solution.state === 'free' ? null : solution.failure;
    this.describeTarget();
    return solution.state;
  }

  goalToCurrent() {
    if (this.busy) return;
    this.syncTarget();
    this.message = { tone: 'info', text: '목표를 현재 TCP로 되돌렸습니다.' };
  }

  private describeTarget() {
    this.message = this.failure
      ? { tone: 'error', text: failureText(this.failure) }
      : { tone: 'info', text: '목표에 갈 수 있습니다. 실행을 누르세요.' };
  }

  setGripper(width: number): boolean {
    if (this.busy) return false;
    this.refreshScene();
    if (this.planner.checkTarget(this.simulation.commandedJoints, width)?.reason === 'low') {
      this.message = { tone: 'error', text: '이 폭에서는 손끝이 작업대에 닿습니다.' };
      return false;
    }
    this.simulation.setGripper(width);
    return true;
  }

  execute() {
    if (this.canExecute) this.moveTo(this.target);
  }

  goHome() {
    if (this.busy || this.paused) return;
    this.syncTarget();
    if (home.every((value, joint) => Math.abs(value - this.target[joint]) < 1e-6)) {
      this.message = { tone: 'info', text: '이미 Home 자세입니다.' };
      return;
    }
    this.moveTo(home);
  }

  private moveTo(joints: Joints) {
    this.refreshScene();
    const result = this.planner.planMove(this.simulation.commandedJoints, joints, this.simulation.gripperGoal);
    if (!result.ok) {
      this.failure = result.failure;
      this.message = { tone: 'error', text: `실행하지 않았습니다. ${failureText(result.failure)}` };
      return;
    }
    this.target = [...joints];
    this.plan = result.value;
    this.activity = 'manual';
    this.message = { tone: 'info', text: '충돌 검사를 통과한 경로로 이동합니다.' };
    this.simulation.start(result.value);
  }

  selectObject(name: ObjectName | null) {
    if (this.busy || this.mode !== 'pick') return;
    this.selected = this.selected === name ? null : name;
    this.message = this.selected
      ? { tone: 'info', text: `${objectText[this.selected]}을(를) 놓을 상자를 선택하세요.` }
      : { tone: 'info', text: '옮길 물체를 고르고 상자를 선택하세요.' };
  }

  async deliver(tray: TrayName) {
    const target = this.selected;
    if (this.busy || this.paused || this.mode !== 'pick') return;
    if (!target) {
      this.message = { tone: 'info', text: '먼저 옮길 물체를 고르세요.' };
      return;
    }
    if (this.simulation.touch().held) {
      this.message = { tone: 'error', text: '그리퍼가 물체를 잡고 있습니다. Joint 모드에서 그리퍼를 먼저 여세요.' };
      return;
    }
    const generation = ++this.generation;
    this.activity = 'planning';
    this.message = { tone: 'info', text: '충돌 없는 경로를 찾는 중입니다.' };
    const breathe = async () => {
      await new Promise<void>((resolve) => setTimeout(resolve));
      if (generation !== this.generation) throw cancelled;
    };
    let result: Result<PickPlan>;
    try {
      await breathe();
      result = await this.planner.planPick(
        this.simulation.commandedJoints, this.simulation.gripperGoal, target, this.simulation.tray(tray),
        this.simulation.objectBoxes(), breathe);
    } catch (error) {
      if (error === cancelled) return;
      throw error;
    }
    this.activity = 'idle';
    this.selected = null;
    if (!result.ok) {
      this.message = { tone: 'error', text: `실행하지 않았습니다. ${failureText(result.failure)}` };
      return;
    }
    this.plan = result.value;
    this.demo = { plan: result.value, tray, lost: false };
    this.activity = 'demo';
    this.message = { tone: 'info', text: `${objectText[target]} → ${trayText[tray]}` };
    this.simulation.start(result.value);
  }

  stop() {
    if (this.activity === 'planning') {
      ++this.generation;
      this.activity = 'idle';
      this.message = { tone: 'info', text: '경로 계획을 취소했습니다.' };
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
    this.message = { tone: 'info', text: '초기 상태로 되돌렸습니다.' };
  }

  get phase(): Phase | null {
    return (this.simulation.progress?.phase as Phase | undefined) ?? null;
  }
}
