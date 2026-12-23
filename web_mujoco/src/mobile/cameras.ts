import * as THREE from 'three';
import { OutputPass } from 'three/addons/postprocessing/OutputPass.js';
import { nameToId, type MjData, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import type { Vec3 } from '../robot/math.ts';
import { setPose } from '../view/meshes.ts';
import type { DepthPicture, Eyes, Pictures } from './perception.ts';
import { cameraId, cameraNames, depthCamera, type CameraName } from './sensors.ts';

export type CameraMode = 'depth' | 'color';

export interface Mark {
  points: readonly Vec3[];
  colour: string;
}

const { width, height, rate, nearest, farthest } = depthCamera;
const smoothFrame = 25;
const hiddenBehind = 0.03;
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
  readonly eye = cameraEye();
  readonly pixels = new Uint8Array(4 * width * height);
  readonly depth = new Uint16Array(width * height);
  readonly image = new ImageData(width, height);
  readonly id: number;
  context: CanvasRenderingContext2D | null = null;

  constructor(id: number) {
    this.id = id;
  }
}

const cameraEye = () => {
  const eye = new THREE.PerspectiveCamera(depthCamera.depthFov, width / height, 0.02, 40);
  eye.matrixAutoUpdate = false;
  return eye;
};

function depthFrom(pixels: Uint8Array, depth = new Uint16Array(width * height)): Uint16Array {
  for (let row = 0; row < height; ++row) {
    const [from, to] = [(height - 1 - row) * width, row * width];
    for (let column = 0; column < width; ++column) depth[to + column] = (pixels[4 * (from + column)] << 8) | pixels[4 * (from + column) + 1];
  }
  return depth;
}

export class DepthCameras {
  mode: CameraMode = 'depth';
  marks: readonly Mark[] = [];
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene: THREE.Scene;
  private readonly lit: THREE.MeshStandardMaterial[];
  private readonly feeds: Record<CameraName, Feed>;
  private readonly still = cameraEye();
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
    this.withoutShadows(() => {
      for (const feed of ready) {
        feed.due = now + 1000 / rate - 3;
        void this.take(feed, data);
      }
    });
  }

  shoot(data: MjData): ReturnType<Eyes['look']> {
    const shot: ReturnType<Eyes['look']> = { pictures: null };
    this.withoutShadows(() => {
      const taken = cameraNames.map(async (name) => {
        const { id } = this.feeds[name];
        const position = Array.from(data.cam_xpos.subarray(3 * id, 3 * id + 3)) as Vec3;
        const rotation = Array.from(data.cam_xmat.subarray(9 * id, 9 * id + 9)) as number[];
        this.aim(this.still, data, id, 'depth');
        this.drawDepth(this.still);
        return [name, { position, rotation, depth: depthFrom(await this.read(new Uint8Array(4 * width * height))) }] as const;
      });
      void Promise.all(taken).then((pictures) => (shot.pictures = Object.fromEntries(pictures) as Record<string, DepthPicture> as Pictures));
    });
    return shot;
  }

  private withoutShadows(draw: () => void) {
    const { shadowMap } = this.renderer;
    shadowMap.autoUpdate = false;
    draw();
    shadowMap.autoUpdate = true;
  }

  private aim(eye: THREE.PerspectiveCamera, data: MjData, id: number, mode: CameraMode) {
    setPose(eye.matrix, data.cam_xpos, 3 * id, data.cam_xmat, 9 * id);
    eye.matrixWorldNeedsUpdate = true;
    eye.fov = mode === 'depth' ? depthCamera.depthFov : depthCamera.colorFov;
    eye.updateProjectionMatrix();
  }

  private read(pixels: Uint8Array): Promise<Uint8Array> {
    const reading = this.renderer.readRenderTargetPixelsAsync(this.target, 0, 0, width, height, pixels);
    this.renderer.setRenderTarget(null);
    return reading as Promise<Uint8Array>;
  }

  private async take(feed: Feed, data: MjData) {
    const { mode } = this;
    const { eye, id, pixels } = feed;
    feed.busy = true;
    this.aim(eye, data, id, mode);
    if (mode === 'depth') this.drawDepth(eye);
    else this.drawColor(eye);
    await this.read(pixels);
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

  private paint(feed: Feed) {
    const { pixels, depth, image, context } = feed;
    const colours = new Uint32Array(image.data.buffer);
    if (this.mode === 'color') {
      const read = new Uint32Array(pixels.buffer);
      for (let row = 0; row < height; ++row) colours.set(read.subarray((height - 1 - row) * width, (height - row) * width), row * width);
    } else depthFrom(pixels, depth).forEach((mm, pixel) => (colours[pixel] = this.palette[mm]));
    if (!context) return;
    context.putImageData(image, 0, 0);
    if (this.mode === 'depth') this.outline(feed, context);
  }

  private outline({ eye, depth }: Feed, context: CanvasRenderingContext2D) {
    const look = eye.matrixWorld.clone().invert();
    const point = new THREE.Vector3();
    context.lineJoin = 'round';
    for (const { points, colour } of this.marks) {
      const path = new Path2D();
      let drawing = false;
      for (const at of points) {
        point.set(...at).applyMatrix4(look);
        const range = -point.z;
        point.applyMatrix4(eye.projectionMatrix);
        const [x, y] = [((point.x + 1) * width) / 2, ((1 - point.y) * height) / 2];
        const inside = range > depthCamera.nearest && x >= 0 && x < width && y >= 0 && y < height;
        const measured = inside ? depth[Math.floor(y) * width + Math.floor(x)] / 1000 : 0;
        const visible = inside && measured > range - hiddenBehind;
        if (visible && drawing) path.lineTo(x, y);
        else if (visible) path.moveTo(x, y);
        drawing = visible;
      }
      for (const [stroke, thickness] of [['rgb(0 0 0 / 0.65)', 4.5], [colour, 2]] as const) {
        context.strokeStyle = stroke;
        context.lineWidth = thickness;
        context.stroke(path);
      }
    }
  }
}
