import * as THREE from 'three';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { nameToId, type MjData, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import { setPose } from '../view/meshes.ts';
import { cameraId, cameraNames, depthCamera, type CameraName } from './sensors.ts';

export type CameraMode = 'depth' | 'color';

const { width, height, rate, nearest, farthest } = depthCamera;
const smoothFrame = 25;
const shown = { near: 0.2, far: 4 };
const shades = ['#1a1f8f', '#1f6fe0', '#19c3d6', '#45d65b', '#f2e23a', '#f58a1f', '#c3201c'];
const nearness = (metres: number) => (1 / shown.near - 1 / metres) / (1 / shown.near - 1 / shown.far);
export const depthScale = { gradient: `linear-gradient(90deg, ${shades.join(', ')})`, marks: [0.2, 0.3, 0.5, 1, 4].map((metres) => ({ metres, at: nearness(metres) })) };

function depthPalette(): Uint32Array {
  const stops = shades.map((shade) => new THREE.Color(shade).convertLinearToSRGB());
  const pixel = new Uint8ClampedArray(4);
  const colours = new Uint32Array(farthest * 1000 + 1);
  for (let mm = 0; mm < colours.length; ++mm) {
    const place = THREE.MathUtils.clamp(nearness(mm / 1000), 0, 1) * (stops.length - 1);
    const stop = Math.min(stops.length - 2, Math.floor(place));
    const { r, g, b } = stops[stop].clone().lerp(stops[stop + 1], place - stop);
    pixel.set(mm === 0 ? [0, 0, 0, 255] : [255 * r, 255 * g, 255 * b, 255]);
    colours[mm] = new Uint32Array(pixel.buffer)[0];
  }
  return colours;
}

const rangeMaterial = () => new THREE.ShaderMaterial({
  blending: THREE.NoBlending,
  side: THREE.DoubleSide,
  vertexShader: `
    varying float range;
    void main() {
      #include <begin_vertex>
      #include <project_vertex>
      range = -mvPosition.z;
    }`,
  fragmentShader: `
    varying float range;
    void main() {
      float mm = range < ${nearest.toFixed(3)} || range > ${farthest.toFixed(3)} ? 0.0 : floor(range * 1000.0 + 0.5);
      gl_FragColor = vec4(floor(mm / 256.0), mod(mm, 256.0), 0.0, 255.0) / 255.0;
    }`,
});

class Feed {
  visible = false;
  busy = false;
  due = 0;
  readonly eye = new THREE.PerspectiveCamera(depthCamera.depthFov, width / height, 0.02, 40);
  readonly pixels = new Uint8Array(4 * width * height);
  readonly depth = new Uint16Array(width * height);
  readonly image = new ImageData(width, height);
  readonly id: number;
  context: CanvasRenderingContext2D | null = null;

  constructor(id: number) {
    this.id = id;
    this.eye.matrixAutoUpdate = false;
  }
}

export class DepthCameras {
  mode: CameraMode = 'depth';
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly lit: THREE.MeshStandardMaterial[];
  private readonly feeds: Record<CameraName, Feed>;
  private readonly range = rangeMaterial();
  private readonly palette = depthPalette();
  private readonly output = new OutputPass();
  private readonly light = new THREE.WebGLRenderTarget(width, height, { type: THREE.HalfFloatType, samples: 4 });
  private readonly target = new THREE.WebGLRenderTarget(width, height, { minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter });
  private last = 0;

  constructor(renderer: THREE.WebGLRenderer, scene: THREE.Scene, mujoco: Mujoco, model: MjModel, lit: THREE.MeshStandardMaterial[]) {
    this.renderer = renderer;
    this.scene = scene;
    this.lit = lit;
    this.output.renderToScreen = false;
    this.feeds = Object.fromEntries(cameraNames.map((name) => [name, new Feed(nameToId(mujoco, model, 'CAMERA', cameraId(name)))])) as Record<CameraName, Feed>;
  }

  connect(name: CameraName, canvas: HTMLCanvasElement) {
    Object.assign(canvas, { width, height });
    this.feeds[name].context = canvas.getContext('2d');
  }

  show(name: CameraName, visible: boolean) {
    this.feeds[name].visible = visible;
  }

  middle(name: CameraName): number | null {
    return this.feeds[name].depth[width * (height / 2) + width / 2] / 1000 || null;
  }

  update(data: MjData) {
    const now = performance.now();
    const most = now - this.last < smoothFrame ? 2 : 1;
    this.last = now;
    const ready = Object.values(this.feeds).filter(({ visible, busy, due }) => visible && !busy && now >= due).sort((a, b) => a.due - b.due).slice(0, most);
    if (!ready.length) return;
    const { shadowMap } = this.renderer;
    shadowMap.autoUpdate = false;
    for (const feed of ready) {
      feed.due = now + 1000 / rate - 3;
      void this.take(feed, data);
    }
    shadowMap.autoUpdate = true;
  }

  private async take(feed: Feed, data: MjData) {
    const { renderer, mode, target } = this;
    const { eye, id, pixels } = feed;
    feed.busy = true;
    setPose(eye.matrix, data.cam_xpos, 3 * id, data.cam_xmat, 9 * id);
    eye.matrixWorldNeedsUpdate = true;
    eye.fov = mode === 'depth' ? depthCamera.depthFov : depthCamera.colorFov;
    eye.updateProjectionMatrix();
    if (mode === 'depth') this.drawDepth(eye);
    else this.drawColor(eye);
    const reading = renderer.readRenderTargetPixelsAsync(target, 0, 0, width, height, pixels);
    renderer.setRenderTarget(null);
    await reading;
    feed.busy = false;
    if (mode === this.mode) this.paint(feed);
  }

  private drawDepth(eye: THREE.Camera) {
    const { renderer, scene } = this;
    const { background } = scene;
    Object.assign(scene, { background: null, overrideMaterial: this.range });
    renderer.setRenderTarget(this.target);
    renderer.render(scene, eye);
    Object.assign(scene, { background, overrideMaterial: null });
  }

  private drawColor(eye: THREE.Camera) {
    const { renderer, scene, lit } = this;
    const glow = lit.map(({ emissiveIntensity }) => emissiveIntensity);
    for (const material of lit) material.emissiveIntensity = 0;
    renderer.setRenderTarget(this.light);
    renderer.render(scene, eye);
    lit.forEach((material, index) => (material.emissiveIntensity = glow[index]));
    this.output.render(renderer, this.target, this.light, 0, false);
  }

  private paint({ pixels, depth, image, context }: Feed) {
    const colours = new Uint32Array(image.data.buffer);
    const read = new Uint32Array(pixels.buffer);
    for (let row = 0; row < height; ++row) {
      const [from, to] = [(height - 1 - row) * width, row * width];
      if (this.mode === 'color') {
        colours.set(read.subarray(from, from + width), to);
        continue;
      }
      for (let column = 0; column < width; ++column) {
        const mm = (pixels[4 * (from + column)] << 8) | pixels[4 * (from + column) + 1];
        depth[to + column] = mm;
        colours[to + column] = this.palette[mm];
      }
    }
    context?.putImageData(image, 0, 0);
  }
}
