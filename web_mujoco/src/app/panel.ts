import { matrixFromRpy, rpyFromMatrix, type Vec3 } from '../robot/math.ts';
import { degrees, jointLabels, radians } from '../robot/ur10.ts';
import { accepts, isCrate, isObject, isPlate, kindOf, liesOnPedestal, lyingDisc, objectKind, objectKinds, objects, places, plates, type ObjectKind, type ObjectName, type PlaceName, type PlateKind } from '../sim/scene.ts';
import type { Mode, Session } from './session.ts';
import { phaseSteps, type PageText, type Words } from './text.ts';

const element = <Type extends HTMLElement>(id: string) => document.getElementById(id) as Type;
const setText = (node: HTMLElement, text: string) => {
  if (node.textContent !== text) node.textContent = text;
};
const plateKinds: readonly PlateKind[] = ['ring', 'disc'];
type Choice = ObjectName | PlateKind | typeof lyingDisc | PlaceName;
const swatches: Record<Exclude<Choice, ObjectName> | ObjectKind, string> = {
  cube: '#e34a33', cylinder: '#f2b329', block: '#855ccc', bear_brown: '#cf9f78', bear_white: '#f3ede2', ring: '#45474f', disc: '#78828f', disc_3: '#78828f',
  tray_green: '#2e9e6b', tray_blue: '#336bc7', crate_1: '#1a3ddb', crate_2: '#1a3ddb',
};
const poseFields = [['X', 'mm'], ['Roll', '°'], ['Y', 'mm'], ['Pitch', '°'], ['Z', 'mm'], ['Yaw', '°']] as const;
const tenths = (value: number) => (Math.round(value * 10) / 10 || 0).toFixed(1);
const angle = (value: number) => tenths(value <= -179.95 ? value + 360 : value);
const poseOrder = [0, 3, 1, 4, 2, 5];
const poseNames = ['X', 'Y', 'Z', 'Roll', 'Pitch', 'Yaw'];

export class Panel {
  readonly ghost = element<HTMLInputElement>('ghost');
  words: Words;
  private readonly session: Session;
  private readonly sliders: { range: HTMLInputElement; number: HTMLInputElement; track: HTMLElement }[] = [];
  private readonly poseInputs: HTMLInputElement[] = [];
  private readonly width = element<HTMLInputElement>('width');
  private readonly choices = new Map<Choice, HTMLButtonElement>();
  private readonly adders = new Map<ObjectKind, HTMLButtonElement>();
  private readonly tabs = [...document.querySelectorAll<HTMLButtonElement>('[data-mode]')];

  constructor(session: Session, words: Words, onGizmoMode: (mode: 'translate' | 'rotate') => void) {
    this.session = session;
    this.words = words;
    this.buildSliders();
    this.buildPose();
    this.buildChoices();
    element('steps').append(...phaseSteps.map(() => document.createElement('li')));
    for (const tab of this.tabs) tab.addEventListener('click', () => this.change(() => session.setMode(tab.dataset.mode as Mode)));
    element('execute').addEventListener('click', () => this.change(() => session.execute()));
    element('pause').addEventListener('click', () => this.change(() => session.setPaused(!session.paused)));
    element('stop').addEventListener('click', () => this.change(() => session.stop()));
    element('home').addEventListener('click', () => this.change(() => session.goHome()));
    element('reset').addEventListener('click', () => this.change(() => session.reset()));
    element('goal-reset').addEventListener('click', () => this.change(() => session.goalToCurrent()));
    this.width.addEventListener('input', () => this.change(() => session.setGripper(Number(this.width.value) / 1000)));
    const gizmos = [...document.querySelectorAll<HTMLButtonElement>('[data-gizmo]')];
    for (const button of gizmos)
      button.addEventListener('click', () => {
        for (const other of gizmos) other.setAttribute('aria-pressed', String(other === button));
        onGizmoMode(button.dataset.gizmo as 'translate' | 'rotate');
      });
    this.translate(words);
  }

  translate(words: Words) {
    this.words = words;
    document.documentElement.lang = words.language;
    document.title = words.page.title;
    for (const node of document.querySelectorAll<HTMLElement>('[data-text]')) setText(node, words.page[node.dataset.text as PageText]);
    for (const node of document.querySelectorAll<HTMLElement>('[data-label]')) node.ariaLabel = words.page[node.dataset.label as PageText];
    setText(element('language').querySelector('span')!, words.language === 'ko' ? 'EN' : '한국어');
    [...element('steps').children].forEach((item, index) => (item.textContent = words.steps[index]));
    this.sliders.forEach(({ number }, joint) => (number.ariaLabel = words.jointAngle(`J${joint + 1} ${jointLabels[joint]}`)));
    this.poseInputs.forEach((input, index) => (input.ariaLabel = words.goalField(poseNames[index])));
    for (const name of objects) setText(this.choices.get(name)!.querySelector('span')!, words.objectName(name));
    for (const kind of objectKinds) setText(this.adders.get(kind)!.querySelector('span')!, `+ ${words.objects[kind]}`);
    for (const kind of plateKinds) setText(this.choices.get(kind)!.querySelector('span')!, words.plates[kind]);
    setText(this.choices.get(lyingDisc)!.querySelector('span')!, words.objects[lyingDisc]);
    for (const name of places) setText(this.choices.get(name)!.querySelector('span')!, words.trays[name]);
    this.update();
  }

  private change(action: () => void) {
    action();
    this.update();
  }

  private buildSliders() {
    const { lower, upper } = this.session.planner.robot;
    jointLabels.forEach((label, joint) => {
      const row = document.createElement('div');
      row.className = 'slider';
      const [low, high] = [Math.round(degrees(lower[joint])), Math.round(degrees(upper[joint]))];
      row.innerHTML = `
        <label for="slider-${joint}">J${joint + 1} ${label}</label>
        <span class="number"><input id="value-${joint}" type="number" min="${low}" max="${high}" step="0.1" /><span>°</span></span>
        <div class="track"><input id="slider-${joint}" type="range" min="${low}" max="${high}" step="0.5" /></div>`;
      element('sliders').append(row);
      const range = row.querySelector<HTMLInputElement>('[type=range]')!;
      const number = row.querySelector<HTMLInputElement>('[type=number]')!;
      range.addEventListener('input', () => this.change(() => this.session.setJoint(joint, radians(Number(range.value)))));
      number.addEventListener('change', () => {
        if (number.value !== '') this.change(() => this.session.setJoint(joint, radians(Number(number.value))));
      });
      this.sliders.push({ range, number, track: row.querySelector<HTMLElement>('.track')! });
    });
  }

  private buildPose() {
    poseFields.forEach(([label, unit], position) => {
      const index = poseOrder[position];
      const row = document.createElement('label');
      row.innerHTML = `${label}<span class="number"><input id="goal-${index}" type="number" step="${unit === 'mm' ? 5 : 1}" /><span>${unit}</span></span>`;
      element('pose').append(row);
      const input = row.querySelector('input')!;
      input.addEventListener('change', () => {
        if (input.value === '') return;
        const { position: place, rotation } = this.session.goal;
        const pose = [...place, ...rpyFromMatrix(rotation)];
        pose[index] = index < 3 ? Number(input.value) / 1000 : radians(Number(input.value));
        this.change(() => this.session.setGoal({ position: pose.slice(0, 3) as Vec3, rotation: matrixFromRpy(pose[3], pose[4], pose[5]) }));
      });
      this.poseInputs[index] = input;
    });
  }

  private buildChoices() {
    const add = (name: Choice, parent: string, action: () => void) => {
      const button = document.createElement('button');
      button.type = 'button';
      button.dataset.name = name;
      button.innerHTML = `<i style="--swatch:${swatches[isObject(name) ? objectKind(name) : name]}"></i><span></span><small></small>`;
      button.addEventListener('click', () => this.change(action));
      element(parent).append(button);
      this.choices.set(name, button);
    };
    for (const name of objects) add(name, 'objects', () => this.session.selectObject(name));
    for (const kind of plateKinds) add(kind, 'objects', () => this.session.selectObject(this.session.nextPlate(kind)));
    add(lyingDisc, 'objects', () => this.session.selectObject(lyingDisc));
    for (const name of places) add(name, 'trays', () => void this.session.deliver(name));
    for (const kind of objectKinds) {
      const button = document.createElement('button');
      button.type = 'button';
      button.dataset.add = kind;
      button.innerHTML = `<i style="--swatch:${swatches[kind]}"></i><span></span>`;
      button.addEventListener('click', () => this.change(() => this.session.addObject(kind)));
      element('adders').append(button);
      this.adders.set(kind, button);
    }
    element('remove').addEventListener('click', () => this.change(() => this.session.removeSelected()));
  }

  update() {
    const { session, words } = this;
    const { simulation, mode, activity, paused } = session;
    const manual = mode !== 'pick';
    for (const tab of this.tabs) {
      const selected = tab.dataset.mode === mode;
      tab.setAttribute('aria-selected', String(selected));
      tab.disabled = session.locked && !selected;
      element(`mode-${tab.dataset.mode}`).hidden = !selected;
      element<HTMLFieldSetElement>(`mode-${tab.dataset.mode}`).disabled = session.locked;
    }
    element('gripper').hidden = !manual;
    element<HTMLFieldSetElement>('gripper').disabled = session.locked;
    element('ghost-row').hidden = !manual;
    element('execute').hidden = !manual;
    element<HTMLButtonElement>('execute').disabled = !session.canExecute;
    element<HTMLButtonElement>('stop').disabled = !session.busy;
    element<HTMLButtonElement>('home').disabled = session.locked || paused;
    const pause = element('pause');
    pause.setAttribute('aria-pressed', String(paused));
    setText(pause.querySelector('span')!, paused ? words.page.resume : words.page.pause);

    const message = element('message');
    message.dataset.tone = session.message.tone;
    setText(message, session.message.say(words));

    const joints = simulation.joints();
    const { lower, upper } = session.planner.robot;
    this.sliders.forEach(({ range, number, track }, joint) => {
      const value = degrees(session.target[joint]);
      if (document.activeElement !== range || session.busy) range.value = String(value);
      if (document.activeElement !== number) number.value = tenths(value);
      track.style.setProperty('--actual', ((joints[joint] - lower[joint]) / (upper[joint] - lower[joint])).toFixed(4));
    });
    const goal = [...session.goal.position.map((value) => value * 1000), ...rpyFromMatrix(session.goal.rotation).map(degrees)];
    this.poseInputs.forEach((input, index) => {
      if (document.activeElement !== input) input.value = index < 3 ? tenths(goal[index]) : angle(goal[index]);
    });
    const opening = simulation.width();
    this.width.value = String(Math.round(simulation.gripperGoal * 1000));
    this.width.parentElement!.style.setProperty('--actual', Math.min(1, Math.max(0, opening / 0.1)).toFixed(4));
    setText(element('width-now'), `${(opening * 1000).toFixed(1)} mm`);

    for (const name of objects) {
      const button = this.choices.get(name)!;
      button.hidden = !simulation.isPresent(name);
      button.setAttribute('aria-pressed', String(session.selected === name));
      const tray = simulation.trayOf(name);
      setText(button.querySelector('small')!, tray ? words.trays[tray] : simulation.objectBox(name).position[2] > -0.1 ? words.onTable : words.onFloor);
    }
    for (const kind of objectKinds)
      this.adders.get(kind)!.disabled = !session.canArrange || objects.every((name) => objectKind(name) !== kind || simulation.isPresent(name));
    const { selected } = session;
    element<HTMLButtonElement>('remove').disabled = !session.canArrange || !selected || !isObject(selected);
    const flat = this.choices.get(lyingDisc)!;
    flat.setAttribute('aria-pressed', String(selected === lyingDisc));
    const crate = simulation.slotOf(lyingDisc)?.crate;
    setText(flat.querySelector('small')!, crate ? words.trays[crate] : liesOnPedestal(simulation.objectBox(lyingDisc)) ? words.onPedestal : words.onTable);
    const kind = selected && isPlate(selected) && selected !== lyingDisc ? kindOf(selected) : undefined;
    for (const each of plateKinds) {
      const button = this.choices.get(each)!;
      button.setAttribute('aria-pressed', String(each === kind));
      setText(button.querySelector('small')!, words.onRack(plates.filter((name) => kindOf(name) === each && simulation.onRack(name)).length));
    }
    for (const name of places) {
      const button = this.choices.get(name)!;
      button.disabled = !selected || !accepts(name, selected) || session.locked || paused;
      if (isCrate(name)) setText(button.querySelector('small')!, words.freeSlots(simulation.freeSlots(name).length));
    }

    const phase = session.phase;
    const label = element('phase');
    label.dataset.phase = phase ?? '';
    label.dataset.activity = activity;
    setText(label, paused ? words.paused(phase) : activity === 'planning' ? words.planning : phase ? words.phases[phase] : words.idle);
    const steps = element('steps');
    steps.hidden = manual;
    const current = activity === 'demo' && phase ? phaseSteps.findIndex((phases) => phases.includes(phase)) : -1;
    [...steps.children].forEach((item, index) => {
      (item as HTMLElement).dataset.state = current < 0 ? '' : index < current ? 'done' : index === current ? 'now' : '';
    });

    const { held, assisted, touching } = simulation.touch();
    const contact = element('contact');
    contact.dataset.tone = touching.length ? 'alert' : 'ok';
    const item = held ?? assisted;
    setText(contact, touching.length ? words.collision(touching) : item ? words.holding(item, held === assisted) : words.noContact);

    const { position, rotation } = simulation.tool();
    const rpy = rpyFromMatrix(rotation).map(degrees);
    for (let axis = 0; axis < 3; ++axis) {
      setText(element(`tcp-${axis}`), `${tenths(position[axis] * 1000)} mm`);
      setText(element(`tcp-${axis + 3}`), `${angle(rpy[axis])}°`);
    }
    joints.forEach((value, joint) => setText(element(`joint-${joint}`), `${tenths(degrees(value))}°`));
  }

  showRates(fps: number) {
    setText(element('fps'), fps.toFixed(0));
    setText(element('speed'), this.session.paused ? '–' : `${this.session.realTime.toFixed(2)}×`);
  }
}
