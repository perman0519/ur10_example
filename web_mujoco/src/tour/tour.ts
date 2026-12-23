import type { Drawer } from '../app/drawer.ts';
import type { SavedSession, Session } from '../app/session.ts';
import type { Language, Words } from '../app/text.ts';
import type { CameraPose } from '../view/stage.ts';
import type { Viewer } from '../view/viewer.ts';
import { around, grow, intersect, type Box } from './boxes.ts';
import { Overlay, type Content, type Spot } from './overlay.ts';
import { steps, type Scene, type Step, type Target, type View } from './steps.ts';
import { languageNames, tourWords } from './text.ts';
import { rememberVisit } from './visits.ts';

const spotMargin = { wide: 5, compact: 3 } as const;
const sceneMargin = 10;
const smallestSpot = 44;
const screenEdge = 2;
const lookAgain = 200;
const alwaysOpen = ['#grip', '#pause', '#stop'];

const find = (selector: string) => document.querySelector<HTMLElement>(selector);
const findAll = (selector: string) => [...document.querySelectorAll<HTMLElement>(selector)].filter(visible);
const visible = (element: HTMLElement | null): element is HTMLElement => element !== null && element.getClientRects().length > 0;
const last = steps.length - 1;
const languages: readonly Language[] = ['ko', 'en'];

export interface Parts {
  session: Session;
  viewer: Viewer;
  drawer: Drawer;
  words: () => Words;
  speak: (language: Language) => void;
  changed: () => void;
}

export class Tour {
  private readonly parts: Parts;
  private overlay: Overlay | null = null;
  private index = 0;
  private readonly did = new Set<string>();
  private checks: { name: string; passed: () => boolean }[] = [];
  private advanceAt = Infinity;
  private kept: { session: SavedSession; camera: CameraPose } | null = null;
  private cube = { visible: true, checked: -Infinity };
  private scrolled = '';
  private touch = false;

  constructor(parts: Parts) {
    this.parts = parts;
  }

  get active(): boolean {
    return this.overlay !== null;
  }

  start() {
    if (this.overlay) return this.overlay.focus();
    this.did.clear();
    this.kept = null;
    this.touch = matchMedia('(pointer: coarse)').matches;
    this.overlay = new Overlay((name) => this.press(name), (type) => (this.touch = type !== 'mouse'));
    this.go(0);
    this.update(performance.now());
    this.overlay.focus('begin');
  }

  private stop() {
    const { session, viewer, changed } = this.parts;
    rememberVisit(this.index === last ? 'completed' : 'skipped');
    this.overlay?.remove();
    this.overlay = null;
    if (this.kept) {
      session.restore(this.kept.session);
      viewer.aim(this.kept.camera);
      this.kept = null;
    }
    changed();
    find('#drawer .body')!.scrollTop = 0;
    find('#help')?.focus({ preventScroll: true });
  }

  private press(name: string) {
    const { session, speak, changed } = this.parts;
    const language = languages.find((each) => name === `speak-${each}`);
    if (language) speak(language);
    else if (name === 'begin') {
      this.setAside();
      this.go(1);
    } else if (name === 'next' || name === 'skip') this.go(this.index + 1);
    else if (name === 'previous') this.go(this.index - 1);
    else if (name === 'retry') session.reset();
    else if (name !== 'escape' || !session.busy) this.stop();
    changed();
    this.update(performance.now());
  }

  private setAside() {
    const { session, viewer } = this.parts;
    if (session.pristine || this.kept) return;
    this.kept = { session: session.save(), camera: viewer.pose() };
    session.reset();
    session.setMode('pick');
    viewer.look('start');
  }

  private go(index: number) {
    const { session, viewer, drawer, changed } = this.parts;
    this.index = Math.min(Math.max(index, 0), last);
    this.advanceAt = Infinity;
    const step = steps[this.index];
    if (step.picks) {
      session.setMode('pick');
      if (!this.completed(step)) viewer.look('start');
    }
    changed();
    this.cube.checked = -Infinity;
    const scene = this.look(performance.now());
    this.checks = Object.entries(step.checks).filter(([name]) => !this.did.has(name)).map(([name, begin]) => ({ name, passed: begin(scene) }));
    if (this.inDrawer(this.view(step, scene))) drawer.expand();
  }

  private completed(step: Step): boolean {
    return Object.keys(step.checks).every((name) => this.did.has(name));
  }

  private inDrawer({ spots }: View): boolean {
    return spots.some((spot) => typeof spot === 'string' && find(spot)?.closest('#drawer'));
  }

  private sees(name: 'cube'): boolean {
    const { session, viewer } = this.parts;
    const { x, y } = viewer.screenPosition(session.simulation.objectBox(name).position);
    const stage = this.stageBox(find('#panel')!.getBoundingClientRect());
    return stage !== null && intersect(stage, { left: x, top: y, right: x + 1, bottom: y + 1 }) !== null && viewer.pickAt({ clientX: x, clientY: y }) === name;
  }

  private look(now: number): Scene {
    const { session, viewer, drawer, words } = this.parts;
    if (now - this.cube.checked > lookAgain) this.cube = { visible: this.sees('cube'), checked: now };
    return {
      session, viewer, words: words(), tour: tourWords[words().language],
      touch: this.touch, compact: drawer.usable, kept: this.kept !== null,
      cubeVisible: this.cube.visible, did: this.did,
    };
  }

  private view(step: Step, scene: Scene): View {
    const { session, tour } = scene;
    if (step.picks && session.mode !== 'pick')
      return session.busy ? { spots: ['#view', '#stop'], task: tour.wait } : { spots: ['#tab-pick'], task: tour.openTab };
    if (step.picks && session.paused) return { spots: ['#pause'], task: tour.resume };
    return step.view(scene);
  }

  update(now: number): void {
    const { overlay, parts: { drawer } } = this;
    if (!overlay) return;
    const step = steps[this.index];
    const before = this.completed(step);
    this.checks = this.checks.filter(({ name, passed }) => {
      if (passed()) this.did.add(name);
      return !this.did.has(name);
    });
    if (!before && this.completed(step) && step.advanceAfter) this.advanceAt = now + step.advanceAfter;
    if (now >= this.advanceAt) {
      this.go(this.index + 1);
      return this.update(now);
    }

    const scene = this.look(now);
    const view = this.view(step, scene);
    const panel = find('#panel')!.getBoundingClientRect();
    const stage = this.stageBox(panel);
    const folded = drawer.usable && !drawer.open && this.inDrawer(view);
    overlay.update(now, this.content(step, view, scene, folded), this.locate(folded ? [...view.spots, '#grip'] : view.spots, stage), {
      scene: stage, panel, centred: this.index === 0 && !scene.compact, open: alwaysOpen.flatMap(findAll).map((element) => element.getBoundingClientRect()),
    });
    this.reveal(view.spots);
  }

  private stageBox(panel: Box): Box | null {
    const stage = find('#view')!.getBoundingClientRect();
    const beside = panel.left >= stage.right - 1;
    const box = beside ? stage : { left: stage.left, top: stage.top, right: stage.right, bottom: Math.min(stage.bottom, panel.top) };
    return grow(box, -spotMargin.wide);
  }

  private locate(targets: readonly Target[], stage: Box | null): Spot[] {
    const { viewer, drawer } = this.parts;
    return targets.flatMap((target): Spot[] => {
      if (typeof target !== 'string') {
        const box = viewer.outline(target.bodies);
        if (!box || !stage) return [];
        const spare = (length: number) => Math.max(sceneMargin, (smallestSpot - length) / 2);
        const wide = spare(box.right - box.left);
        const tall = spare(box.bottom - box.top);
        const inside = intersect({ left: box.left - wide, top: box.top - tall, right: box.right + wide, bottom: box.bottom + tall }, stage);
        return inside ? [{ key: target.name, box: inside, scene: true }] : [];
      }
      if (target === '#view') return stage ? [{ key: target, box: stage, scene: true }] : [];
      const elements = findAll(target);
      if (!elements.length) return [];
      const [element] = elements;
      const margin = drawer.usable ? spotMargin.compact : spotMargin.wide;
      let box: Box | null = grow(elements.map((each): Box => each.getBoundingClientRect()).reduce(around), margin);
      for (const frame of ['.body', '#drawer']) {
        const holder = element.closest(frame);
        if (holder && box) box = intersect(box, holder.getBoundingClientRect());
      }
      const { clientWidth, clientHeight } = document.documentElement;
      box &&= intersect(box, { left: screenEdge, top: screenEdge, right: clientWidth - screenEdge, bottom: clientHeight - screenEdge });
      return box && box.bottom - box.top > 2 * margin ? [{ key: target, box }] : [];
    });
  }

  private reveal(targets: readonly Target[]) {
    const wanted = targets.filter((target) => typeof target === 'string').join();
    if (wanted === this.scrolled) return;
    this.scrolled = wanted;
    const element = targets.map((target) => (typeof target === 'string' ? find(target) : null)).find((each) => visible(each) && each.closest('.body'));
    const holder = element?.closest('.body');
    if (!element || !holder) return;
    const [inner, outer] = [element.getBoundingClientRect(), holder.getBoundingClientRect()];
    const above = inner.top - spotMargin.wide - outer.top;
    const below = inner.bottom + spotMargin.wide - outer.bottom;
    if (above < 0 || below > 0) holder.scrollTop += above < 0 || inner.height > outer.height ? above : below;
  }

  private content(step: Step, view: View, { session, tour, words }: Scene, folded: boolean): Content {
    const { title, text, done: doneText } = tour.steps[step.name];
    const practising = Object.keys(step.checks).length > 0;
    const done = this.completed(step);
    const first = this.index === 0;
    const buttons: Content['buttons'] = first
      ? [{ name: 'leave-tour', text: tour.skipTour }, { name: 'begin', text: tour.begin, primary: true }]
      : [
          ...(view.retry ? [{ name: 'retry', text: tour.retry }] : []),
          { name: 'previous', text: tour.previous },
          ...(done ? [] : [{ name: 'skip', text: tour.skipStep }]),
          this.index === last ? { name: 'finish', text: tour.finish, primary: true } : { name: 'next', text: tour.next, primary: true, disabled: !done },
        ];
    return {
      count: `${this.index + 1} / ${steps.length}`, progress: (this.index + 1) / steps.length, title, text,
      points: view.points ?? [], task: practising ? { text: (done ? doneText : view.task) ?? '', done } : null, buttons,
      leave: first || this.index === last ? null : tour.leave, hint: folded ? tour.openPanel : view.hint ?? null,
      alert: step.picks && session.message.tone === 'error' ? session.message.say(words) : null,
      languages: first ? { label: tour.language, options: languages.map((name) => ({ name, text: languageNames[name], chosen: name === words.language })) } : null,
    };
  }
}
