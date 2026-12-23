import loadMujoco from '@mujoco/mujoco';
import mujocoWasm from '@mujoco/mujoco/mujoco.wasm?url';
import mobilePack from '../../generated/mobile.bin?url';
import { Drawer } from '../app/drawer.ts';
import { preferredWords, rememberLanguage } from '../app/text.ts';
import { download, unpackAssets } from '../sim/assets.ts';
import { mountMeshes } from '../sim/spec.ts';
import { readDisplay } from '../view/display.ts';
import { Clock } from './clock.ts';
import { mobilePhysics } from './scene.ts';
import { MobileSimulation } from './simulation.ts';
import { en, ko, type PageText, type Words } from './text.ts';
import { MobileViewer, type MobileView } from './viewer.ts';

const element = <Type extends HTMLElement>(id: string) => document.getElementById(id) as Type;
const loading = element('loading');
const loadingText = element('loading-text');
const loadingBar = element<HTMLProgressElement>('loading-bar');
let words = preferredWords().language === 'ko' ? ko : en;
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
  const clock = new Clock();

  const grip = element<HTMLButtonElement>('grip');
  new Drawer(element('panel'), grip, element('drawer'), [grip]);
  const update = () => {
    element('pause').setAttribute('aria-pressed', String(clock.paused));
    element('pause').querySelector('span')!.textContent = clock.paused ? words.page.resume : words.page.pause;
  };
  const speak = (next: Words) => {
    words = next;
    document.documentElement.lang = words.language;
    document.title = words.page.title;
    for (const node of document.querySelectorAll<HTMLElement>('[data-text]')) node.textContent = words.page[node.dataset.text as PageText];
    for (const node of document.querySelectorAll<HTMLElement>('[data-label]')) node.ariaLabel = words.page[node.dataset.label as PageText];
    element('language').querySelector('span')!.textContent = words.language === 'ko' ? 'EN' : '한국어';
    rememberLanguage(words.language);
    update();
  };
  element('language').addEventListener('click', () => speak(words === ko ? en : ko));
  element('pause').addEventListener('click', () => {
    clock.paused = !clock.paused;
    update();
  });
  element('reset').addEventListener('click', () => {
    clock.reset();
    simulation.reset();
    update();
  });
  const inside = element<HTMLInputElement>('inside');
  inside.addEventListener('change', () => viewer.showInside(inside.checked));
  for (const button of document.querySelectorAll<HTMLButtonElement>('[data-view]')) button.addEventListener('click', () => viewer.look(button.dataset.view as MobileView));

  let frames = 0;
  let counted = performance.now();
  const frame = (now: number) => {
    requestAnimationFrame(frame);
    viewer.cover(element('panel').getBoundingClientRect());
    viewer.render(simulation.data);
    ++frames;
    if (now - counted < 500) return;
    element('fps').textContent = ((frames * 1000) / (now - counted)).toFixed(0);
    element('rate').textContent = clock.paused ? '–' : `${clock.realTime.toFixed(2)}×`;
    frames = 0;
    counted = now;
  };
  setInterval(() => clock.tick(performance.now(), simulation.timestep, () => simulation.step()), 4);
  requestAnimationFrame(frame);
  speak(words);
  Object.assign(window, { mobile: { simulation, viewer, clock } });
  loading.hidden = true;
  element('app').dataset.ready = 'true';
}

start().catch((error: unknown) => {
  console.error(error);
  loading.dataset.failed = 'true';
  loadingBar.hidden = true;
  loadingText.textContent = words.startFailed(error instanceof Error ? error.message : String(error));
});
