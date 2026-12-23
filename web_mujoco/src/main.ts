import loadMujoco from '@mujoco/mujoco';
import mujocoWasm from '@mujoco/mujoco/mujoco.wasm?url';
import armIkWasm from '../wasm/arm_ik.wasm?url';
import modelsPack from '../generated/models.bin?url';
import { Panel } from './app/panel.ts';
import { Drawer } from './app/drawer.ts';
import { Session } from './app/session.ts';
import { registerShortcuts } from './app/shortcuts.ts';
import { en, ko, preferredWords, rememberLanguage, type Language } from './app/text.ts';
import { Planner, type Goal, type Plan } from './planning/planner.ts';
import { PlanningRobot } from './planning/planning-robot.ts';
import { interpolate } from './planning/spline.ts';
import { loadArmIk } from './robot/arm-ik.ts';
import { download, unpackAssets } from './sim/assets.ts';
import { accepts, isItem, isObject, isPlace, items, physicsModel, places, planningModel } from './sim/scene.ts';
import { Simulation } from './sim/simulation.ts';
import { mountMeshes } from './sim/spec.ts';
import { Tour } from './tour/tour.ts';
import { isFirstVisit } from './tour/visits.ts';
import { readDisplay } from './view/display.ts';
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
    loadingBar.value = 0.6 * progress[0] + 0.35 * progress[1];
  };
  const [wasmBinary, pack, armIk] = await Promise.all([
    download(mujocoWasm, import.meta.env.MUJOCO_BYTES, track(0)),
    download(modelsPack, import.meta.env.MODELS_BYTES, track(1)),
    download(armIkWasm, 0, () => {}),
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

  const viewer = new Viewer(document.getElementById('view')!, mujoco, model, readDisplay(files.get('display.bin')!));
  const panel = new Panel(session, words, (mode) => viewer.setGizmoMode(mode));
  const controls = document.getElementById('panel')!;
  const grip = document.getElementById('grip') as HTMLButtonElement;
  const drawer = new Drawer(controls, grip, document.getElementById('drawer')!, [grip, document.getElementById('tabs')!, document.getElementById('message')!]);
  const speak = (language: Language) => {
    panel.translate(language === 'ko' ? ko : en);
    rememberLanguage(language);
  };
  document.getElementById('language')!.addEventListener('click', () => speak(panel.words === ko ? 'en' : 'ko'));
  registerShortcuts();
  for (const button of document.querySelectorAll<HTMLButtonElement>('[data-view]'))
    button.addEventListener('click', () => viewer.look(button.dataset.view as ViewName));
  viewer.setGizmoMode('translate');
  const tour = new Tour({ session, viewer, drawer, words: () => panel.words, speak, changed: () => panel.update() });
  document.getElementById('help')!.addEventListener('click', () => tour.start());

  let wanted: Goal | null = null;
  viewer.onGoal = (goal) => (wanted = goal);
  viewer.canPick = () => session.mode === 'pick' && !session.locked;
  viewer.canMove = (name) => isObject(name) && session.canArrange && simulation.isPresent(name);
  viewer.onMove = (name, x, y) => {
    if (isObject(name)) session.moveObject(name, x, y);
    panel.update();
  };
  viewer.isShown = (body) => !isObject(body) || simulation.isPresent(body);
  viewer.onPick = (name) => {
    if (name && isItem(name)) session.selectObject(name);
    else if (name && isPlace(name)) void session.deliver(name);
    panel.update();
  };

  let shownPlan: Plan | null = null;
  let frames = 0;
  let counted = performance.now();
  let refreshed = 0;
  let due = 0;
  const frame = (now: number) => {
    requestAnimationFrame(frame);
    if (now < due - 2) return;
    due = Math.max(due + 1000 / 60, now);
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
    viewer.showGoal(session.mode === 'ik' && !session.locked ? session.goal : null);
    const { selected } = session;
    viewer.highlight(selected, session.mode !== 'pick' || session.locked ? [] : selected ? places.filter((place) => accepts(place, selected)) : items);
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
    if (tour.active) tour.update(now);
  };
  setInterval(() => session.tick(performance.now()), 4);
  requestAnimationFrame(frame);
  panel.update();
  Object.assign(window, { ur10: { session, simulation, planner, viewer } });
  loading.hidden = true;
  document.getElementById('app')!.dataset.ready = 'true';
  if (isFirstVisit()) tour.start();
}

start().catch((error: unknown) => {
  console.error(error);
  loading.dataset.failed = 'true';
  loadingBar.hidden = true;
  loadingText.textContent = words.startFailed(error instanceof Error ? error.message : String(error));
});
