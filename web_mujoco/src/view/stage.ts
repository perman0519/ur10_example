import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';

const tallestView = 38;
const narrowestView = 46;
const coverMargin = 40;

export interface Viewpoint {
  position: THREE.Vector3;
  target: THREE.Vector3;
}

export interface CameraPose extends Viewpoint {
  azimuth: number;
  polar: number;
  distance: number;
  jumps: number;
}

export interface StageOptions<View extends string> {
  views: Record<View, Viewpoint>;
  start: View;
  backdrop: number;
  fog: readonly [number, number];
  far: number;
  distance: readonly [number, number];
  sun: { position: readonly [number, number, number]; target: readonly [number, number, number]; reach: number; far: number };
  fill: readonly [number, number, number];
}

export class Stage<View extends string> {
  readonly canvas: HTMLCanvasElement;
  protected readonly renderer: THREE.WebGLRenderer;
  protected readonly scene = new THREE.Scene();
  protected readonly camera: THREE.PerspectiveCamera;
  protected readonly orbit: OrbitControls;
  protected readonly sun = new THREE.DirectionalLight(0xffffff, 2.1);
  private readonly views: Record<View, Viewpoint>;
  private size = { width: 1, height: 1 };
  private covered = 0;
  private sink = 0;
  private jumps = 0;

  constructor(container: HTMLElement, options: StageOptions<View>) {
    this.views = options.views;
    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    this.canvas = this.renderer.domElement;
    this.canvas.setAttribute('role', 'img');
    this.canvas.dataset.label = 'view';
    container.append(this.canvas);

    this.scene.background = new THREE.Color(options.backdrop);
    this.scene.fog = new THREE.Fog(options.backdrop, ...options.fog);
    const environment = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = environment.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.55;
    environment.dispose();
    this.addLights(options);

    this.camera = new THREE.PerspectiveCamera(38, 1, 0.02, options.far);
    this.camera.up.set(0, 0, 1);
    this.orbit = new OrbitControls(this.camera, this.canvas);
    this.orbit.enableDamping = true;
    this.orbit.dampingFactor = 0.12;
    [this.orbit.minDistance, this.orbit.maxDistance] = options.distance;
    this.orbit.maxPolarAngle = Math.PI * 0.62;
    this.look(options.start);
    new ResizeObserver(() => this.resize(container)).observe(container);
    this.resize(container);
  }

  private addLights({ sun: { position, target, reach, far }, fill: from }: StageOptions<View>) {
    const { sun } = this;
    sun.position.set(...position);
    sun.target.position.set(...target);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -reach, right: reach, top: reach, bottom: -reach, near: 0.5, far });
    sun.shadow.bias = -0.0002;
    sun.shadow.normalBias = 0.004;
    const fill = new THREE.DirectionalLight(0xcfe0ee, 0.7);
    fill.position.set(...from);
    this.scene.add(sun, sun.target, fill);
  }

  private resize(container: HTMLElement) {
    const { clientWidth: width, clientHeight: height } = container;
    if (!width || !height) return;
    this.renderer.setSize(width, height);
    this.size = { width, height };
    this.sink = parseFloat(getComputedStyle(container).getPropertyValue('--sink')) || 0;
    this.frameView();
  }

  cover(panel: DOMRect) {
    const { left, right, bottom } = this.canvas.getBoundingClientRect();
    const covered = panel.left < right - 1 && panel.right > left + 1 ? Math.max(0, bottom - panel.top) : 0;
    if (covered === this.covered) return;
    this.covered = covered;
    this.frameView();
  }

  private frameView() {
    const { width, height } = this.size;
    const visible = Math.max(1, height - this.covered);
    const fitWidth = 2 * Math.atan((Math.tan(THREE.MathUtils.degToRad(narrowestView) / 2) * visible) / width);
    this.camera.fov = Math.max(tallestView, THREE.MathUtils.radToDeg(fitWidth));
    this.camera.setViewOffset(width, visible, 0, -this.sink, width, height);
    this.renderer.setScissorTest(this.covered > 0);
    const hidden = THREE.MathUtils.clamp(this.covered - coverMargin, 0, height);
    this.renderer.setScissor(0, hidden, width, height - hidden);
  }

  look(view: View) {
    this.aim(this.views[view]);
  }

  aim({ position, target }: Viewpoint) {
    ++this.jumps;
    this.orbit.enableDamping = false;
    this.orbit.update();
    this.orbit.enableDamping = true;
    this.camera.position.copy(position);
    this.orbit.target.copy(target);
    this.orbit.update();
  }

  pose(): CameraPose {
    const { orbit, camera, jumps } = this;
    return {
      position: camera.position.clone(), target: orbit.target.clone(),
      azimuth: orbit.getAzimuthalAngle(), polar: orbit.getPolarAngle(), distance: orbit.getDistance(), jumps,
    };
  }

  screenPosition(position: ArrayLike<number>): { x: number; y: number } {
    const bounds = this.canvas.getBoundingClientRect();
    this.camera.updateMatrixWorld();
    const point = new THREE.Vector3(position[0], position[1], position[2]).project(this.camera);
    return { x: bounds.left + ((point.x + 1) / 2) * bounds.width, y: bounds.top + ((1 - point.y) / 2) * bounds.height };
  }
}
