const dragStart = 6;
const flick = 0.35;

export class Drawer {
  private readonly panel: HTMLElement;
  private readonly grip: HTMLButtonElement;
  private readonly content: HTMLElement;
  private openness = 1;
  private drag: { pointer: number; from: number; y: number; time: number; speed: number; moving: boolean; openness: number } | null = null;
  private swallowClick = false;

  constructor(panel: HTMLElement, grip: HTMLButtonElement, content: HTMLElement, handles: HTMLElement[]) {
    this.panel = panel;
    this.grip = grip;
    this.content = content;
    for (const handle of handles) handle.addEventListener('pointerdown', (event) => this.press(event));
    window.addEventListener('pointerdown', () => (this.swallowClick = false), true);
    window.addEventListener('pointermove', (event) => this.move(event));
    window.addEventListener('pointerup', (event) => this.release(event));
    window.addEventListener('pointercancel', (event) => this.release(event));
    window.addEventListener('click', (event) => {
      if (!this.swallowClick) return;
      this.swallowClick = false;
      event.stopPropagation();
      event.preventDefault();
    }, true);
    window.addEventListener('resize', () => (this.content.inert = !this.open && this.usable));
    grip.addEventListener('click', () => this.settle(!this.open));
    this.settle(true);
  }

  get open(): boolean {
    return this.panel.dataset.drawer !== 'closed';
  }

  expand() {
    if (!this.open) this.settle(true);
  }

  get usable(): boolean {
    return this.grip.offsetParent !== null;
  }

  private press(event: PointerEvent) {
    if (this.drag || !this.usable) return;
    const { pointerId: pointer, clientY: y, timeStamp: time } = event;
    this.drag = { pointer, from: y, y, time, speed: 0, moving: false, openness: this.openness };
  }

  private move({ pointerId, clientY, timeStamp }: PointerEvent) {
    const { drag } = this;
    if (drag?.pointer !== pointerId) return;
    if (!drag.moving && Math.abs(clientY - drag.from) < dragStart) return;
    if (!drag.moving) {
      drag.moving = true;
      this.panel.dataset.dragging = 'true';
      this.content.inert = false;
    }
    if (timeStamp > drag.time) drag.speed = (clientY - drag.y) / (timeStamp - drag.time);
    drag.y = clientY;
    drag.time = timeStamp;
    this.show(drag.openness - (clientY - drag.from) / this.content.scrollHeight);
  }

  private release({ pointerId, timeStamp, type }: PointerEvent) {
    const { drag } = this;
    if (drag?.pointer !== pointerId) return;
    this.drag = null;
    if (!drag.moving) return;
    delete this.panel.dataset.dragging;
    this.swallowClick = type === 'pointerup';
    const speed = timeStamp - drag.time < 80 ? drag.speed : 0;
    this.settle(Math.abs(speed) > flick ? speed < 0 : this.openness > 0.5);
  }

  private show(openness: number) {
    this.openness = Math.min(1, Math.max(0, openness));
    this.panel.style.setProperty('--openness', this.openness.toFixed(4));
  }

  private settle(open: boolean) {
    this.show(open ? 1 : 0);
    this.panel.dataset.drawer = open ? 'open' : 'closed';
    this.grip.setAttribute('aria-expanded', String(open));
    this.content.inert = !open && this.usable;
  }
}
