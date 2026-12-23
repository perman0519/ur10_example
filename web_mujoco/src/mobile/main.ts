import loadMujoco from '@mujoco/mujoco';
import mujocoWasm from '@mujoco/mujoco/mujoco.wasm?url';
import mobilePack from '../../generated/mobile.bin?url';
import { Drawer } from '../app/drawer.ts';
import { missionShortcuts, registerShortcuts } from '../app/shortcuts.ts';
import { preferredWords, rememberLanguage } from '../app/text.ts';
import { download, unpackAssets } from '../sim/assets.ts';
import { mountMeshes } from '../sim/spec.ts';
import { readDisplay } from '../view/display.ts';
import { CameraPanel } from './camera-panel.ts';
import { Clock } from './clock.ts';
import { Mission } from './mission.ts';
import { Overlay } from './overlay.ts';
import { MissionPanel } from './panel.ts';
import { MobilePlanner } from './planner.ts';
import { PlanningArms } from './planning-arms.ts';
import { mobilePhysics, mobilePlanning } from './scene.ts';
import { MobileSimulation } from './simulation.ts';
import { en, ko } from './text.ts';
import { MobileViewer, type MobileView } from './viewer.ts';

const element = <Type extends HTMLElement>(id: string) => document.getElementById(id) as Type;
const loading = element('loading');
const loadingText = element('loading-text');
const loadingBar = element<HTMLProgressElement>('loading-bar');
let words = preferredWords().language === 'ko' ? ko : en;
const thinking = 6;
const painted = () => new Promise<void>((resolve) => setTimeout(resolve, 30));

async function start() {
  if (document.createElement('canvas').getContext('webgl2') === null) throw new Error(words.noWebgl);
  loadingText.textContent = words.downloading;
  const progress = [0, 0];
  const track = (index: number) => (fraction: number) => {
    progress[index] = fraction;
    loadingBar.value = 0.6 * progress[0] + 0.35 * progress[1];
  };
  const [wasmBinary, pack] = await Promise.all([
    download(mujocoWasm, import.meta.env.MUJOCO_BYTES, track(0)), download(mobilePack, import.meta.env.MOBILE_BYTES, track(1)),
  ]);
  loadingText.textContent = words.preparing;
  await painted();
  const [mujoco, files] = await Promise.all([loadMujoco({ wasmBinary }), unpackAssets(pack)]);
  mountMeshes(mujoco, files);
  const model = mobilePhysics(mujoco, files);
  const simulation = new MobileSimulation(mujoco, model);
  const viewer = new MobileViewer(element('view'), mujoco, model, readDisplay(files.get('display.bin')!));
  const planner = new MobilePlanner(new PlanningArms(mujoco, mobilePlanning(mujoco, files)));
  const mission = new Mission(simulation, planner, { look: () => viewer.shoot(simulation.data) });
  const clock = new Clock();
  const overlay = new Overlay(mission, viewer, clock);
  const cameras = new CameraPanel(element('cameras'), viewer.cameras, element('stage'), element('camera-block'));
  const panel = new MissionPanel(mission, clock, words);

  const grip = element<HTMLButtonElement>('grip');
  new Drawer(element('panel'), grip, element('drawer'), [element('message'), grip]);
  const press = (id: string, action: () => void) => element(id).addEventListener('click', () => {
    action();
    panel.update();
  });
  press('language', () => {
    words = words === ko ? en : ko;
    rememberLanguage(words.language);
    panel.speak(words);
  });
  press('execute', () => mission.start());
  press('pause', () => (clock.paused = !clock.paused));
  press('stop', () => {
    mission.stop();
    clock.paused = false;
  });
  press('reset', () => {
    clock.reset();
    mission.reset();
  });
  for (const button of document.querySelectorAll<HTMLButtonElement>('[data-factor]')) button.addEventListener('click', () => {
    clock.factor = Number(button.dataset.factor);
    panel.update();
  });
  const toggle = (id: string, apply: (on: boolean) => void) => {
    const box = element<HTMLInputElement>(id);
    box.addEventListener('change', () => apply(box.checked));
    apply(box.checked);
  };
  toggle('follow', (on) => (viewer.following = on));
  toggle('route', (on) => (overlay.route = on));
  toggle('ghost', (on) => (overlay.ghost = on));
  toggle('inside', (on) => viewer.showInside(on));
  toggle('feeds', (on) => (cameras.open = on));
  for (const button of document.querySelectorAll<HTMLButtonElement>('[data-view]')) button.addEventListener('click', () => viewer.look(button.dataset.view as MobileView));
  registerShortcuts(missionShortcuts);

  let frames = 0;
  let counted = performance.now();
  let updated = 0;
  let due = 0;
  const frame = (now: number) => {
    requestAnimationFrame(frame);
    if (now < due - 2) return;
    due = Math.max(due + 1000 / 60, now);
    viewer.cover(element('panel').getBoundingClientRect());
    overlay.update();
    viewer.render(simulation.data);
    ++frames;
    if (now - updated > 80) {
      updated = now;
      panel.update();
      cameras.update();
    }
    if (now - counted < 500) return;
    element('fps').textContent = ((frames * 1000) / (now - counted)).toFixed(0);
    frames = 0;
    counted = now;
  };
  setInterval(() => {
    if (!clock.paused) mission.think(thinking);
    clock.tick(performance.now(), simulation.timestep, () => mission.step());
  }, 4);
  requestAnimationFrame(frame);
  Object.assign(window, { mobile: { mission, simulation, viewer, clock } });
  loading.hidden = true;
  element('app').dataset.ready = 'true';
}

start().catch((error: unknown) => {
  console.error(error);
  loading.dataset.failed = 'true';
  loadingBar.hidden = true;
  loadingText.textContent = words.startFailed(error instanceof Error ? error.message : String(error));
});
