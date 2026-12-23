import { depthScale, type CameraMode, type DepthCameras } from './cameras.ts';
import { cameraNames, type CameraName } from './sensors.ts';

const small = matchMedia('(max-width: 860px), (max-height: 520px)');

export class CameraPanel {
  private readonly root: HTMLElement;
  private readonly cameras: DepthCameras;

  constructor(root: HTMLElement, cameras: DepthCameras, stage: HTMLElement, panel: HTMLElement) {
    this.root = root;
    this.cameras = cameras;
    const seen = new IntersectionObserver((entries) => {
      for (const { target, isIntersecting } of entries) cameras.show((target as HTMLElement).dataset.feed as CameraName, isIntersecting);
    });
    for (const canvas of root.querySelectorAll<HTMLCanvasElement>('[data-feed]')) {
      cameras.connect(canvas.dataset.feed as CameraName, canvas);
      seen.observe(canvas);
    }
    const scale = root.querySelector<HTMLElement>('.scale div')!;
    scale.style.setProperty('--shades', depthScale.gradient);
    scale.append(...depthScale.marks.map(({ metres, at }) => {
      const mark = document.createElement('span');
      mark.textContent = `${metres}`;
      mark.style.left = `${100 * at}%`;
      return mark;
    }));
    for (const button of root.querySelectorAll<HTMLButtonElement>('[data-mode]')) button.addEventListener('click', () => this.look(button.dataset.mode as CameraMode));
    const place = () => (small.matches ? panel.append(root) : stage.append(root));
    small.addEventListener('change', place);
    place();
    this.look(cameras.mode);
  }

  set open(open: boolean) {
    this.root.hidden = !open;
  }

  private look(mode: CameraMode) {
    this.cameras.mode = this.root.dataset.shows = mode;
    for (const button of this.root.querySelectorAll<HTMLButtonElement>('[data-mode]')) button.setAttribute('aria-pressed', String(button.dataset.mode === mode));
  }

  update() {
    if (this.root.hidden || this.cameras.mode !== 'depth') return;
    for (const name of cameraNames) {
      const metres = this.cameras.middle(name);
      document.getElementById(`${name}-range`)!.textContent = metres === null ? '–' : `${metres.toFixed(2)} m`;
    }
  }
}
