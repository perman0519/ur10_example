import sizes from '../../mjcf/parts.json' with { type: 'json' };
import type { Clock } from './clock.ts';
import type { Mission, MissionState } from './mission.ts';
import { dockError } from './navigator.ts';
import { kindOf, kinds, plates, type Kind, type Plate } from './plates.ts';
import { sides } from './robot.ts';
import { routeLength } from './route.ts';
import type { PageText, Words } from './text.ts';

const driving: MissionState[][] = [['PREPARE_TRAVEL'], ['NAVIGATE_TO_WORKSTATION'], ['ALIGN_AND_DOCK'], ['SCAN_BOXES']];
const handling: MissionState[][] = [
  ['PLAN_DUAL_ARM_PATH', 'DETECT_TARGET'], ['APPROACH'], ['GRASP'], ['LIFT'], ['TRANSFER_TO_LEFT_BOX', 'TRANSFER_TO_RIGHT_BOX'], ['ALIGN_SLOT'], ['INSERT'], ['RELEASE'], ['RETRACT'], ['CHECK_REMAINING_OBJECTS'],
];
const all = [...driving, ...handling];
const element = <Type extends HTMLElement>(id: string) => document.getElementById(id) as Type;
const numberOf = (name: string) => Number(name.split('_').at(-1));
const clockText = (seconds: number) => `${Math.floor(seconds / 60)}:${String(Math.floor(seconds % 60)).padStart(2, '0')}`;
const millimetres = (metres: number) => (metres * 1000).toFixed(1);
const countOf = (names: readonly Plate[]) => Object.fromEntries(kinds.map((kind) => [kind, names.filter((name) => kindOf(name) === kind).length])) as Record<Kind, number>;
const total = countOf(plates);
const set = (id: string, text: string) => {
  const node = element(id);
  if (node.textContent !== text) node.textContent = text;
};

export class MissionPanel {
  private words: Words;
  private readonly mission: Mission;
  private readonly clock: Clock;

  constructor(mission: Mission, clock: Clock, words: Words) {
    this.mission = mission;
    this.clock = clock;
    this.words = words;
    element('drive-steps').append(...driving.map(() => document.createElement('li')));
    element('arm-steps').append(...handling.map(() => document.createElement('li')));
    for (const side of sides) element(`${side}-slots`).append(...Array.from({ length: sizes.crate.slots }, () => document.createElement('i')));
    this.speak(words);
  }

  speak(words: Words) {
    this.words = words;
    document.documentElement.lang = words.language;
    document.title = words.page.title;
    for (const node of document.querySelectorAll<HTMLElement>('[data-text]')) node.textContent = words.page[node.dataset.text as PageText];
    for (const node of document.querySelectorAll<HTMLElement>('[data-label]')) node.ariaLabel = words.page[node.dataset.label as PageText];
    element('language').querySelector('span')!.textContent = words.language === 'ko' ? 'EN' : '한국어';
    this.items().forEach((item, index) => (item.textContent = words.states[all[index][0]]));
    this.update();
  }

  private items = () => [...element('drive-steps').children, ...element('arm-steps').children] as HTMLElement[];

  private message(): [tone: 'info' | 'error' | 'success', text: string] {
    const { mission, words } = this;
    const { state, failure, navigator, target, slot } = mission;
    switch (state) {
      case 'IDLE': return ['info', words.idle];
      case 'PREPARE_TRAVEL': return ['info', words.folding];
      case 'NAVIGATE_TO_WORKSTATION': return ['info', words.driving((navigator?.remaining ?? 0).toFixed(1))];
      case 'ALIGN_AND_DOCK': return ['info', navigator?.retries ? words.dockingAgain : words.docking];
      case 'SCAN_BOXES': return ['info', words.scanning];
      case 'DETECT_TARGET': case 'CHECK_REMAINING_OBJECTS': return ['info', words.checking];
      case 'PLAN_DUAL_ARM_PATH': return ['info', words.planning(target!)];
      case 'COMPLETE': return ['success', words.complete(countOf(mission.transfers.map((transfer) => transfer.target)), countOf(plates.filter((name) => !mission.stored.includes(name))))];
      case 'STOPPED': return ['info', words.stopped];
      case 'FAILED': return ['error', words.failed(words.failures[failure!.kind](failure!.detail))];
      default: return ['info', words.working(target!, slot!.box, numberOf(slot!.name))];
    }
  }

  private sight() {
    const { mission: { sight, accuracy }, words } = this;
    set('rack-sight', sight.looked ? words.counted(countOf(sight.onRack().map(({ name }) => name))) : words.unseen);
    for (const side of sides) {
      const slots = sight.boxes[side]?.slots;
      [...element(`${side}-slots`).children].forEach((cell, index) => ((cell as HTMLElement).dataset.slot = slots?.[index] ?? 'unknown'));
      set(`${side}-sight`, slots ? words.emptySlots(slots.filter((state) => state === 'free').length) : words.unseen);
    }
    set('sight-miss', accuracy ? words.miss(accuracy.plates === null ? '–' : millimetres(accuracy.plates), millimetres(accuracy.slots)) : '');
  }

  private steps() {
    const { state, stage } = this.mission;
    const now = all.findIndex((group) => group.includes(stage));
    this.items().forEach((item, index) => {
      const mark = state === 'COMPLETE' || index < now ? 'done' : index > now ? 'next' : state === 'FAILED' ? 'failed' : 'now';
      item.dataset.state = mark;
      if (mark === 'now') item.setAttribute('aria-current', 'step');
      else item.removeAttribute('aria-current');
    });
  }

  update() {
    const { mission, words, clock } = this;
    const { simulation, contacts, failure } = mission;
    const [tone, text] = this.message();
    element('message').dataset.tone = tone;
    set('message', text);
    this.steps();
    set('phase', words.states[mission.state]);
    set('state', mission.state);
    const hit = failure?.kind === 'contact' ? failure.detail : contacts.hits.join(', ');
    set('contact', hit ? hit.split(', ')[0].split(' / ').map(words.part).join(' – ') : words.noContact);
    element('contact').dataset.tone = hit ? 'alert' : 'ok';

    const done = countOf(mission.stored);
    for (const kind of kinds) set(`${kind}s`, `${done[kind]} / ${total[kind]}`);
    set('slots', `${mission.freeSlots ?? '–'} / ${mission.slotCount}`);
    this.sight();
    set('elapsed', clockText(mission.elapsed));
    for (const side of sides) {
      const held = contacts.held[side];
      set(`${side}-state`, !clock.paused && simulation.jointSpeed(side) > 0.02 ? words.moving : words.still);
      set(`${side}-width`, `${(simulation.opening(side) * 1000).toFixed(0)} mm`);
      set(`${side}-held`, held ? words.plate(held) : words.empty);
      simulation.joints(side).forEach((value, joint) => set(`${side}-${joint}`, `${((value * 180) / Math.PI).toFixed(1)}°`));
    }
    const [x, y, heading] = simulation.base();
    const miss = dockError(simulation.base());
    const away = Math.hypot(miss.along, miss.across);
    set('amr-x', `${x.toFixed(3)} m`);
    set('amr-y', `${y.toFixed(3)} m`);
    set('amr-heading', `${((heading * 180) / Math.PI).toFixed(1)}°`);
    set('amr-speed', `${(clock.paused ? 0 : simulation.baseSpeed()).toFixed(2).replace('-0.00', '0.00')} m/s`);
    set('amr-remaining', `${(mission.stage === 'IDLE' || mission.stage === 'PREPARE_TRAVEL' ? routeLength : mission.navigator?.remaining ?? (away < 0.05 ? 0 : away)).toFixed(2)} m`);
    set('amr-offset', away < 0.05 ? `${(away * 1000).toFixed(1)} mm` : '–');

    element<HTMLButtonElement>('execute').disabled = !mission.canStart || clock.paused;
    element<HTMLButtonElement>('stop').disabled = !mission.running;
    element('pause').setAttribute('aria-pressed', String(clock.paused));
    element('pause').querySelector('span')!.textContent = clock.paused ? words.page.resume : words.page.pause;
    for (const button of document.querySelectorAll<HTMLElement>('[data-factor]')) button.setAttribute('aria-pressed', String(Number(button.dataset.factor) === clock.factor));
    set('rate', clock.paused ? '–' : `${clock.realTime.toFixed(2)}×`);
  }
}
