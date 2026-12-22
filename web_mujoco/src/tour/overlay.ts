import { grow, intersect, placeBubble, separate, type Box, type Size } from './boxes.ts';

export interface Point {
  term: string;
  text: string;
  done?: boolean;
}

export interface Content {
  count: string;
  progress: number;
  title: string;
  text: string;
  points: Point[];
  task: { text: string; done: boolean } | null;
  hint: string | null;
  alert: string | null;
  buttons: { name: string; text: string; primary?: boolean; disabled?: boolean }[];
  leave: string | null;
  languages: { label: string; options: { name: string; text: string; chosen: boolean }[] } | null;
}

export interface Spot {
  key: string;
  box: Box;
  scene?: boolean;
}

export interface Scenery {
  scene: Box | null;
  panel: Box;
  open: readonly Box[];
  centred: boolean;
}

const svg = 'http://www.w3.org/2000/svg';
const settling = 90;
const entrance = 26;
const corner = 9;
const sides = ['left', 'top', 'right', 'bottom'] as const;

const node = <Tag extends keyof HTMLElementTagNameMap>(tag: Tag, className: string, text = '') => {
  const element = document.createElement(tag);
  if (className) element.className = className;
  if (text) element.textContent = text;
  return element;
};
const shape = <Tag extends keyof SVGElementTagNameMap>(tag: Tag, attributes: Record<string, string>) => {
  const element = document.createElementNS(svg, tag);
  for (const [name, value] of Object.entries(attributes)) element.setAttribute(name, value);
  return element;
};
const outline = ({ left, top, right, bottom }: Box) => `M${left} ${top}H${right}V${bottom}H${left}Z`;

export class Overlay {
  private readonly root = node('div', 'tour');
  private readonly holes = shape('g', {});
  private readonly rings = shape('g', { class: 'tour-rings' });
  private readonly guard = shape('path', { class: 'tour-guard', 'fill-rule': 'evenodd' });
  private readonly bubble = node('section', 'tour-bubble');
  private readonly body = node('div', 'tour-body');
  private readonly task = node('p', 'tour-task');
  private readonly buttons = node('div', 'tour-buttons');
  private readonly count = node('span', 'tour-count');
  private readonly leave = node('button', 'tour-leave');
  private readonly languages = node('div', 'tour-languages segments');
  private readonly calm = matchMedia('(prefers-reduced-motion: reduce)');
  private readonly listening = new AbortController();
  private spots: { key: string; offset: Box; drawn: Box | null; hole: SVGRectElement; ring: SVGRectElement }[] = [];
  private shown = '';
  private guarded = '';
  private at: { x: number; y: number } | null = null;
  private last = 0;

  constructor(press: (name: string) => void, pointer: (type: string) => void) {
    const defs = shape('defs', {});
    const mask = shape('mask', { id: 'tour-mask', maskUnits: 'userSpaceOnUse', x: '0', y: '0', width: '100%', height: '100%' });
    mask.append(shape('rect', { width: '100%', height: '100%', fill: '#fff' }), this.holes);
    defs.append(mask);
    const picture = shape('svg', { class: 'tour-picture', 'aria-hidden': 'true' });
    picture.append(defs, shape('rect', { class: 'tour-shade', width: '100%', height: '100%', mask: 'url(#tour-mask)' }), this.rings, this.guard);

    const { signal } = this.listening;
    this.bubble.setAttribute('role', 'dialog');
    this.bubble.setAttribute('aria-labelledby', 'tour-title');
    this.bubble.setAttribute('aria-describedby', 'tour-text');
    this.bubble.tabIndex = -1;
    this.task.setAttribute('role', 'status');
    this.leave.type = 'button';
    this.leave.dataset.tour = 'leave';
    const head = node('header', '');
    this.languages.setAttribute('role', 'group');
    head.append(this.count, this.languages, this.leave);
    this.bubble.append(head, this.body, this.task, this.buttons);
    this.bubble.addEventListener('click', (event) => {
      const button = (event.target as HTMLElement).closest<HTMLButtonElement>('[data-tour]');
      if (!button) return;
      if (event.detail > 0) button.blur();
      press(button.dataset.tour!);
    }, { signal });
    this.bubble.addEventListener('keydown', (event) => {
      const onButton = (event.target as HTMLElement).matches('button');
      if (event.key === 'Escape') press('escape');
      else if (!onButton || (event.key !== 'Enter' && event.key !== ' ')) return;
      event.stopPropagation();
    }, { signal });
    window.addEventListener('pointerdown', ({ pointerType }) => pointer(pointerType), { signal, capture: true });
    this.root.append(picture, this.bubble);
    document.body.append(this.root);
  }

  remove() {
    this.listening.abort();
    this.root.remove();
  }

  focus(name?: string) {
    (name ? this.bubble.querySelector<HTMLElement>(`[data-tour=${name}]`) ?? this.bubble : this.bubble).focus({ preventScroll: true });
  }

  update(now: number, content: Content, spots: readonly Spot[], scenery: Scenery) {
    const screen = { width: document.documentElement.clientWidth, height: document.documentElement.clientHeight };
    this.write(content);
    this.light(now, spots);
    this.block(scenery, spots);
    this.put({ width: this.bubble.offsetWidth, height: this.bubble.offsetHeight }, screen, spots, scenery);
  }

  private write(content: Content) {
    const wanted = JSON.stringify(content);
    if (wanted === this.shown) return;
    this.shown = wanted;
    const { title, text, points, task, hint, alert, buttons, leave, languages, count, progress } = content;
    this.count.textContent = count;
    this.bubble.style.setProperty('--progress', progress.toFixed(4));
    this.leave.textContent = leave;
    this.leave.hidden = leave === null;
    this.languages.hidden = languages === null;
    if (languages) {
      this.languages.ariaLabel = languages.label;
      languages.options.forEach(({ name, text: label, chosen }, index) => {
        const button = (this.languages.children[index] ?? this.languages.appendChild(node('button', ''))) as HTMLButtonElement;
        button.type = 'button';
        button.dataset.tour = `speak-${name}`;
        button.lang = name;
        button.textContent = label;
        button.setAttribute('aria-pressed', String(chosen));
      });
    }

    const heading = node('h2', '', title);
    heading.id = 'tour-title';
    const lead = node('p', '', text);
    lead.id = 'tour-text';
    const list = node('dl', '');
    for (const { term, text: meaning, done } of points) {
      const name = node('dt', '', term);
      if (done !== undefined) name.dataset.done = String(done);
      list.append(name, node('dd', '', meaning));
    }
    this.body.replaceChildren(heading, lead, ...(points.length ? [list] : []), ...(hint ? [node('p', 'tour-hint', hint)] : []),
      ...(alert ? [node('p', 'tour-alert', alert)] : []));

    this.task.hidden = task === null;
    this.task.dataset.done = String(task?.done ?? false);
    if (this.task.textContent !== (task?.text ?? '')) this.task.textContent = task?.text ?? '';

    const old = new Map([...this.buttons.querySelectorAll('button')].map((button) => [button.dataset.tour!, button]));
    const focused = this.buttons.contains(document.activeElement) ? document.activeElement as HTMLButtonElement : null;
    const next = buttons.map(({ name, text: label, primary, disabled }) => {
      const button = old.get(name) ?? node('button', '');
      button.type = 'button';
      button.dataset.tour = name;
      button.textContent = label;
      button.className = primary ? 'primary' : '';
      button.disabled = disabled ?? false;
      return button;
    });
    if (next.length !== old.size || next.some((button, index) => this.buttons.children[index] !== button)) this.buttons.replaceChildren(...next);
    if (!focused) return;
    if (!focused.isConnected || focused.disabled) this.focus();
    else if (focused !== document.activeElement) focused.focus({ preventScroll: true });
  }

  private light(now: number, spots: readonly Spot[]) {
    const fade = this.calm.matches ? 0 : Math.exp(-Math.min(100, now - this.last) / settling);
    this.last = now;
    if (spots.length !== this.spots.length || spots.some(({ key }, index) => key !== this.spots[index].key)) {
      const before = this.spots;
      this.spots = spots.map(({ key, box }, index) => {
        const same = before.find((spot) => spot.key === key) ?? before[index];
        const from = same?.drawn ?? grow(box, entrance);
        const hole = shape('rect', { rx: String(corner), fill: '#000' });
        const ring = shape('rect', { rx: String(corner), 'data-spot': key });
        const offset = Object.fromEntries(sides.map((side) => [side, from[side] - box[side]])) as unknown as Box;
        return { key, offset, drawn: null, hole, ring };
      });
      this.holes.replaceChildren(...this.spots.map(({ hole }) => hole));
      this.rings.replaceChildren(...this.spots.map(({ ring }) => ring));
    }
    this.spots.forEach((spot, index) => {
      const { box } = spots[index];
      const drawn = {} as Box;
      for (const side of sides) {
        spot.offset[side] = Math.abs(spot.offset[side]) < 0.5 ? 0 : spot.offset[side] * fade;
        drawn[side] = Math.round((box[side] + spot.offset[side]) * 4) / 4;
      }
      if (sides.every((side) => spot.drawn?.[side] === drawn[side])) return;
      spot.drawn = drawn;
      for (const rect of [spot.hole, spot.ring]) {
        rect.setAttribute('x', String(drawn.left));
        rect.setAttribute('y', String(drawn.top));
        rect.setAttribute('width', String(Math.max(0, drawn.right - drawn.left)));
        rect.setAttribute('height', String(Math.max(0, drawn.bottom - drawn.top)));
      }
    });
  }

  private block({ panel, open }: Scenery, spots: readonly Spot[]) {
    const holes = separate([...spots.filter(({ scene }) => !scene).map(({ box }) => box), ...open]
      .flatMap((box) => intersect(box, panel) ?? []));
    const path = outline(panel) + holes.map(outline).join('');
    if (path === this.guarded) return;
    this.guarded = path;
    this.guard.setAttribute('d', path);
  }

  private put(size: Size, screen: Size, spots: readonly Spot[], { scene, panel, centred }: Scenery) {
    const avoid = spots.filter(({ key }) => key !== '#view').map(({ box }) => box);
    const { x, y } = placeBubble(size, screen, { avoid, scene, panel, centred }, this.at);
    if (this.at && this.at.x === x && this.at.y === y) return;
    this.bubble.style.transform = `translate(${x}px, ${y}px)`;
    if (!this.at) requestAnimationFrame(() => (this.root.dataset.shown = 'true'));
    this.at = { x, y };
  }
}
