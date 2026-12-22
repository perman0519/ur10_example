import loadMujoco from '@mujoco/mujoco';
import mujocoWasm from '@mujoco/mujoco/mujoco.wasm?url';
import armIkWasm from '../wasm/arm_ik.wasm?url';
import { Panel } from './app/panel.ts';
import { Drawer } from './app/drawer.ts';
import { Session } from './app/session.ts';
import { registerShortcuts } from './app/shortcuts.ts';
import { en, ko, preferredWords, rememberLanguage } from './app/text.ts';
import { Planner, type Goal, type Plan } from './planning/planner.ts';
import { PlanningRobot } from './planning/planning-robot.ts';
import { interpolate } from './planning/spline.ts';
import { loadArmIk } from './robot/arm-ik.ts';
import { download, unpackAssets } from './sim/assets.ts';
import { mountMeshes, objects, physicsModel, planningModel, trays, type ObjectName, type TrayName } from './sim/scene.ts';
import { Simulation } from './sim/simulation.ts';
import { Viewer, type ViewName } from './view/viewer.ts';

const loading = document.getElementById('loading')!;
const loadingText = document.getElementById('loading-text')!;
const loadingBar = document.getElementById('loading-bar') as HTMLProgressElement;
const words = preferredWords();
const painted = () => new Promise<void>((resolve) => setTimeout(resolve, 30));

function webgl2(): boolean {
  return document.createElement('canvas').getContext('webgl2') !== null;
}

async function start() {
  if (!webgl2()) throw new Error(words.noWebgl);
  loadingText.textContent = words.downloading;
  const progress = [0, 0];
  const track = (index: number) => (fraction: number) => {
    progress[index] = fraction;
    loadingBar.value = 0.7 * progress[0] + 0.25 * progress[1];
  };
  const [wasmBinary, pack, armIk] = await Promise.all([
    download(mujocoWasm, track(0)),
    download(`${import.meta.env.BASE_URL}generated/models.bin`, track(1)),
    download(armIkWasm, () => {}),
  ]);
  loadingText.textContent = words.preparing;
  await painted();
  const [mujoco, files, armPoses] = await Promise.all([loadMujoco({ wasmBinary }), unpackAssets(pack), loadArmIk(armIk)]);
  mountMeshes(mujoco, files);
  const model = physicsModel(mujoco, files);
  const simulation = new Simulation(mujoco, model);
  const planner = new Planner(new PlanningRobot(mujoco, planningModel(mujoco, files)), armPoses);
  const session = new Session(simulation, planner);
  session.reset();
  session.message = session.guide();

  const viewer = new Viewer(document.getElementById('view')!, mujoco, model);
  const panel = new Panel(session, words, (mode) => viewer.setGizmoMode(mode));
  const controls = document.getElementById('panel')!;
  const grip = document.getElementById('grip') as HTMLButtonElement;
  new Drawer(controls, grip, document.getElementById('drawer')!, [grip, document.getElementById('tabs')!, document.getElementById('message')!]);
  document.getElementById('language')!.addEventListener('click', () => {
    panel.translate(panel.words === ko ? en : ko);
    rememberLanguage(panel.words.language);
  });
  registerShortcuts();
  for (const button of document.querySelectorAll<HTMLButtonElement>('[data-view]'))
    button.addEventListener('click', () => viewer.look(button.dataset.view as ViewName));
  viewer.setGizmoMode('translate');

  let wanted: Goal | null = null;
  viewer.onGoal = (goal) => (wanted = goal);
  viewer.canPick = () => session.mode === 'pick' && !session.busy;
  viewer.onPick = (name) => {
    if (name && (objects as readonly string[]).includes(name)) session.selectObject(name as ObjectName);
    else if (name && (trays as readonly string[]).includes(name)) void session.deliver(name as TrayName);
    panel.update();
  };

  let shownPlan: Plan | null = null;
  let frames = 0;
  let counted = performance.now();
  let refreshed = 0;
  const frame = (now: number) => {
    requestAnimationFrame(frame);
    if (wanted) {
      session.setGoal(wanted);
      wanted = null;
    }
    const manual = session.mode !== 'pick';
    const showGhost = manual && panel.ghost.checked && !session.reached;
    viewer.showGhost(
      showGhost ? planner.robot.bodyPoses(session.target, simulation.gripperGoal) : null,
      showGhost ? planner.robot.bodyPoses(simulation.joints(), simulation.gripperGoal) : null,
      session.failure !== null);
    viewer.showGoal(session.mode === 'ik' && !session.busy ? session.goal : null);
    viewer.highlight(session.selected, session.mode !== 'pick' || session.busy ? [] : session.selected ? trays : objects);
    if (session.plan !== shownPlan) {
      shownPlan = session.plan;
      viewer.showTrail(shownPlan && interpolate(shownPlan.path, shownPlan.step).map(({ joints }) => {
        planner.robot.place(joints);
        return planner.robot.tool();
      }));
    }
    viewer.cover(controls.getBoundingClientRect());
    viewer.render(simulation.data);
    ++frames;
    if (now - refreshed > 80) {
      refreshed = now;
      panel.update();
    }
    if (now - counted > 500) {
      panel.showRates((frames * 1000) / (now - counted));
      frames = 0;
      counted = now;
    }
  };
  setInterval(() => session.tick(performance.now()), 4);
  requestAnimationFrame(frame);
  panel.update();
  Object.assign(window, { ur10: { session, simulation, planner, viewer } });
  loading.hidden = true;
  document.getElementById('app')!.dataset.ready = 'true';
}

start().catch((error: unknown) => {
  console.error(error);
  loading.dataset.failed = 'true';
  loadingBar.hidden = true;
  loadingText.textContent = words.startFailed(error instanceof Error ? error.message : String(error));
});
