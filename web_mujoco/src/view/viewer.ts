import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TransformControls } from 'three/addons/controls/TransformControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import type { Goal } from '../planning/planner.ts';
import type { Vec3 } from '../robot/math.ts';
import type { MjData, MjModel, Mujoco } from '../sim/mujoco.ts';
import { bears, isItem, isPlace, type BearName, type ItemName, type PlaceName } from '../sim/scene.ts';
import type { Display } from './display.ts';
import { FurShells } from './fabric.ts';
import { buildGeoms, setPose, type GeomView } from './meshes.ts';
import { Pinch } from './pinch.ts';

export type Pickable = ItemName | PlaceName;
type BodyPoses = Map<string, { position: Vec3; rotation: number[] }>;

const backdrop = 0xdfe5e8;
const ghostFree = new THREE.Color(0x1fa566);
const ghostBlocked = new THREE.Color(0xd63a2f);
const highlight = new THREE.Color(0xffffff);
const tallestView = 38;
const narrowestView = 46;
const coverMargin = 40;
const viewpoints = {
  start: { position: new THREE.Vector3(-2.93, -1.8, 1.85), target: new THREE.Vector3(0.01, -0.15, 0.64) },
  top: { position: new THREE.Vector3(-0.253, 0.12, 3), target: new THREE.Vector3(-0.25, 0.12, 0) },
  front: { position: new THREE.Vector3(-3.15, 0.12, 0.4), target: new THREE.Vector3(-0.24, 0.12, 0.4) },
  side: { position: new THREE.Vector3(-0.25, -2.9, 0.4), target: new THREE.Vector3(-0.25, 0, 0.4) },
};
export type ViewName = keyof typeof viewpoints;

export interface CameraPose {
  position: THREE.Vector3;
  target: THREE.Vector3;
  azimuth: number;
  polar: number;
  distance: number;
  jumps: number;
}

const isPickable = (name: string): name is Pickable => isItem(name) || isPlace(name);

export class Viewer {
  readonly canvas: HTMLCanvasElement;
  onPick: (name: Pickable | null) => void = () => {};
  onGoal: (goal: Goal) => void = () => {};
  private readonly renderer: THREE.WebGLRenderer;
  private readonly scene = new THREE.Scene();
  private readonly camera = new THREE.PerspectiveCamera(38, 1, 0.02, 30);
  private readonly orbit: OrbitControls;
  private readonly gizmo: TransformControls;
  private readonly handle = new THREE.Object3D();
  private readonly geoms: GeomView[];
  private readonly furs: FurShells[] = [];
  private readonly pinches: Record<BearName, Pinch>;
  private readonly ghost = new Map<string, THREE.Group>();
  private readonly ghostRoot = new THREE.Group();
  private readonly ghostMaterial: THREE.MeshStandardMaterial;
  private readonly trail: THREE.Line<THREE.BufferGeometry, THREE.LineBasicMaterial>;
  private readonly raycaster = new THREE.Raycaster();
  private readonly place = new THREE.Vector3();
  private readonly calm = matchMedia('(prefers-reduced-motion: reduce)');
  private hovered: Pickable | null = null;
  private pressed: { x: number; y: number } | null = null;
  canPick: () => boolean = () => false;
  canMove: (name: Pickable) => boolean = () => false;
  onMove: (name: Pickable, x: number, y: number) => void = () => {};
  isShown: (body: string) => boolean = () => true;
  private drag: { name: Pickable; pointer: number; plane: THREE.Plane; offset: THREE.Vector3; x: number; y: number; moved: boolean } | null = null;
  private size = { width: 1, height: 1 };
  private covered = 0;
  private sink = 0;
  private jumps = 0;

  constructor(container: HTMLElement, mujoco: Mujoco, model: MjModel, display: Display) {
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

    this.scene.background = new THREE.Color(backdrop);
    this.scene.fog = new THREE.Fog(backdrop, 4, 9);
    const environment = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = environment.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.55;
    environment.dispose();
    this.addLights();
    this.addFloor();

    this.pinches = Object.fromEntries(bears.map((name) => [name, new Pinch(mujoco, model, name)])) as Record<BearName, Pinch>;
    this.geoms = buildGeoms(mujoco, model, display, this.pinches);
    for (const { mesh, body } of this.geoms) {
      mesh.userData.name = body;
      this.scene.add(mesh);
      this.furs.push(...mesh.children.filter((child) => child instanceof FurShells));
    }

    this.ghostMaterial = new THREE.MeshStandardMaterial({ transparent: true, opacity: 0.32, depthWrite: false, roughness: 0.5 });
    this.buildGhost();
    this.scene.add(this.ghostRoot);

    this.trail = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x1b6ca8, transparent: true, opacity: 0.85 }));
    this.trail.frustumCulled = false;
    this.scene.add(this.trail);

    this.camera.up.set(0, 0, 1);
    this.orbit = new OrbitControls(this.camera, this.canvas);
    this.orbit.enableDamping = true;
    this.orbit.dampingFactor = 0.12;
    this.orbit.minDistance = 0.4;
    this.orbit.maxDistance = 5;
    this.orbit.maxPolarAngle = Math.PI * 0.62;
    this.look('start');

    this.scene.add(this.handle);
    this.gizmo = new TransformControls(this.camera, this.canvas);
    this.gizmo.setSize(0.85);
    this.gizmo.addEventListener('dragging-changed', ({ value }) => (this.orbit.enabled = !value));
    this.gizmo.addEventListener('objectChange', () => this.onGoal(this.handleGoal()));
    this.scene.add(this.gizmo.getHelper());
    this.showGoal(null);

    this.canvas.addEventListener('pointerdown', (event) => this.grab(event), { capture: true });
    this.canvas.addEventListener('pointermove', (event) => this.pull(event));
    for (const type of ['pointerup', 'pointercancel'] as const)
      this.canvas.addEventListener(type, (event) => this.drop(event));
    this.canvas.addEventListener('pointerdown', (event) => (this.pressed = { x: event.clientX, y: event.clientY }));
    this.canvas.addEventListener('pointerup', (event) => {
      const moved = this.pressed ? Math.hypot(event.clientX - this.pressed.x, event.clientY - this.pressed.y) : Infinity;
      this.pressed = null;
      if (this.canPick() && moved < 6) this.onPick(this.pickAt(event));
    });
    this.canvas.addEventListener('pointermove', (event) => {
      if (event.pointerType !== 'touch') this.hovered = this.canPick() && !this.pressed ? this.pickAt(event) : null;
      this.canvas.style.cursor = this.hovered ? 'pointer' : 'grab';
    });
    new ResizeObserver(() => this.resize(container)).observe(container);
    this.resize(container);
  }

  private grab(event: PointerEvent) {
    if (this.drag || !event.isPrimary || event.button !== 0 || !this.canPick()) return;
    const hit = this.hit(event);
    const name = hit?.object.userData.name;
    if (!hit || !name || !this.canMove(name)) return;
    const geom = this.geoms.find(({ mesh }) => mesh === hit.object)!;
    const offset = new THREE.Vector3().setFromMatrixPosition(geom.mesh.matrix).sub(hit.point);
    const plane = new THREE.Plane(new THREE.Vector3(0, 0, 1), -hit.point.z);
    this.drag = { name, pointer: event.pointerId, plane, offset, x: event.clientX, y: event.clientY, moved: false };
    this.orbit.enabled = false;
    this.canvas.setPointerCapture(event.pointerId);
  }

  private pull(event: PointerEvent) {
    const { drag } = this;
    if (!drag || event.pointerId !== drag.pointer) return;
    drag.moved ||= Math.hypot(event.clientX - drag.x, event.clientY - drag.y) >= 6;
    if (!drag.moved) return;
    this.cast(event);
    const point = this.raycaster.ray.intersectPlane(drag.plane, new THREE.Vector3());
    if (point) this.onMove(drag.name, point.x + drag.offset.x, point.y + drag.offset.y);
  }

  private drop(event: PointerEvent) {
    if (event.pointerId !== this.drag?.pointer) return;
    this.drag = null;
    this.orbit.enabled = true;
  }

  private addLights() {
    const sun = new THREE.DirectionalLight(0xffffff, 2.1);
    sun.position.set(-1.6, -1.4, 3.2);
    sun.target.position.set(-0.25, 0, 0);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -1.6, right: 1.6, top: 1.6, bottom: -1.6, near: 0.5, far: 7 });
    sun.shadow.bias = -0.0002;
    sun.shadow.normalBias = 0.004;
    const fill = new THREE.DirectionalLight(0xcfe0ee, 0.7);
    fill.position.set(1.5, 2, 1.5);
    this.scene.add(sun, sun.target, fill);
  }

  private addFloor() {
    const height = -0.7965;
    const floor = new THREE.Mesh(new THREE.CircleGeometry(9, 64), new THREE.MeshStandardMaterial({ color: 0xd3dade, roughness: 0.95 }));
    floor.position.z = height;
    floor.receiveShadow = true;
    const grid = new THREE.GridHelper(12, 48, 0xaab6bd, 0xc2ccd1);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = height + 0.001;
    this.scene.add(floor, grid);
  }

  private buildGhost() {
    for (const { local, body, mesh } of this.geoms) {
      if (!body.startsWith('ur_') || body.startsWith('ur_right_')) continue;
      const name = body.replace(/^ur_/, '');
      let group = this.ghost.get(name);
      if (!group) {
        group = new THREE.Group();
        group.matrixAutoUpdate = false;
        this.ghost.set(name, group);
        this.ghostRoot.add(group);
      }
      const copy = new THREE.Mesh(mesh.geometry, this.ghostMaterial);
      copy.matrixAutoUpdate = false;
      copy.matrix.copy(local);
      copy.renderOrder = 2;
      group.add(copy);
    }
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

  look(view: ViewName) {
    this.aim(viewpoints[view]);
  }

  aim({ position, target }: Pick<CameraPose, 'position' | 'target'>) {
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

  private cast({ clientX, clientY }: { clientX: number; clientY: number }) {
    const bounds = this.canvas.getBoundingClientRect();
    const point = new THREE.Vector2(
      ((clientX - bounds.left) / bounds.width) * 2 - 1, -((clientY - bounds.top) / bounds.height) * 2 + 1);
    this.raycaster.setFromCamera(point, this.camera);
  }

  private hit(event: { clientX: number; clientY: number }) {
    this.cast(event);
    return this.raycaster.intersectObjects(this.geoms.flatMap(({ mesh }) => (mesh.visible ? [mesh] : [])), false)[0];
  }

  pickAt(event: { clientX: number; clientY: number }): Pickable | null {
    const name = this.hit(event)?.object.userData.name;
    return name && isPickable(name) ? name : null;
  }

  screenPosition(position: ArrayLike<number>): { x: number; y: number } {
    const bounds = this.canvas.getBoundingClientRect();
    this.camera.updateMatrixWorld();
    const point = new THREE.Vector3(position[0], position[1], position[2]).project(this.camera);
    return { x: bounds.left + ((point.x + 1) / 2) * bounds.width, y: bounds.top + ((1 - point.y) / 2) * bounds.height };
  }

  outline(bodies: readonly string[]): { left: number; top: number; right: number; bottom: number } | null {
    const bounds = this.canvas.getBoundingClientRect();
    const box = new THREE.Box2();
    const corner = new THREE.Vector3();
    for (const { body, mesh } of this.geoms) {
      if (!bodies.includes(body)) continue;
      if (!mesh.geometry.boundingBox) mesh.geometry.computeBoundingBox();
      const { min, max } = mesh.geometry.boundingBox!;
      for (let index = 0; index < 8; ++index) {
        corner.set(index & 1 ? max.x : min.x, index & 2 ? max.y : min.y, index & 4 ? max.z : min.z);
        corner.applyMatrix4(mesh.matrix).project(this.camera);
        if (corner.z > 1) return null;
        box.expandByPoint(new THREE.Vector2(corner.x, corner.y));
      }
    }
    if (box.isEmpty()) return null;
    const x = (value: number) => bounds.left + ((value + 1) / 2) * bounds.width;
    const y = (value: number) => bounds.top + ((1 - value) / 2) * bounds.height;
    return { left: x(box.min.x), top: y(box.max.y), right: x(box.max.x), bottom: y(box.min.y) };
  }

  private handleGoal(): Goal {
    this.handle.updateMatrix();
    const e = this.handle.matrix.elements;
    return { position: [e[12], e[13], e[14]], rotation: [e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]] };
  }

  showGoal(goal: Goal | null) {
    this.gizmo.enabled = goal !== null;
    if (!goal) {
      this.gizmo.detach();
      return;
    }
    if (!this.gizmo.dragging) {
      const matrix = new THREE.Matrix4();
      setPose(matrix, goal.position, 0, goal.rotation, 0);
      matrix.decompose(this.handle.position, this.handle.quaternion, this.handle.scale);
    }
    if (this.gizmo.object !== this.handle) this.gizmo.attach(this.handle);
  }

  setGizmoMode(mode: 'translate' | 'rotate') {
    this.gizmo.setMode(mode);
    this.gizmo.setSpace(mode === 'rotate' ? 'local' : 'world');
  }

  showGhost(poses: BodyPoses | null, actual: BodyPoses | null, blocked: boolean) {
    this.ghostRoot.visible = poses !== null;
    if (!poses) return;
    this.ghostMaterial.color.copy(blocked ? ghostBlocked : ghostFree);
    for (const [name, group] of this.ghost) {
      const pose = poses.get(name);
      const real = actual?.get(name);
      if (!pose || !real) continue;
      group.visible = pose.position.some((value, axis) => Math.abs(value - real.position[axis]) > 2e-3) ||
        pose.rotation.some((value, index) => Math.abs(value - real.rotation[index]) > 5e-3);
      setPose(group.matrix, pose.position, 0, pose.rotation, 0);
      group.matrixWorldNeedsUpdate = true;
    }
  }

  showTrail(points: Vec3[] | null) {
    this.trail.visible = points !== null;
    if (!points) return;
    this.trail.geometry.dispose();
    this.trail.geometry = new THREE.BufferGeometry().setFromPoints(points.map((point) => new THREE.Vector3(...point)));
  }

  highlight(selected: Pickable | null, suggested: readonly string[]) {
    const pulse = this.calm.matches ? 0.2 : 0.16 + 0.1 * Math.sin(performance.now() / 260);
    for (const { body, mesh } of this.geoms) {
      if (!isPickable(body)) continue;
      mesh.material.emissive.copy(highlight).multiply(mesh.material.color);
      mesh.material.emissiveIntensity =
        body === selected ? 0.75 : body === this.hovered ? 0.5 : suggested.includes(body) ? pulse : 0;
    }
  }

  render(data: MjData) {
    const { xpos, xmat } = data;
    for (const { id, body, local, mesh } of this.geoms) {
      mesh.visible = this.isShown(body);
      setPose(mesh.matrix, xpos, 3 * id, xmat, 9 * id);
      mesh.matrix.multiply(local);
      mesh.matrixWorldNeedsUpdate = true;
    }
    for (const pinch of Object.values(this.pinches)) pinch.update(data);
    this.orbit.update();
    const { position, projectionMatrix } = this.camera;
    const scale = (projectionMatrix.elements[5] * this.canvas.height) / 2;
    for (const fur of this.furs) fur.refine(scale / position.distanceTo(this.place.setFromMatrixPosition(fur.parent!.matrix)));
    this.renderer.render(this.scene, this.camera);
  }
}
