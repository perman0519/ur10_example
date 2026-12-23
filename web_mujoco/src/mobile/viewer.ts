import * as THREE from 'three';
import type { Vec3 } from '../robot/math.ts';
import type { MjData, MjModel, Mujoco } from '../sim/mujoco.ts';
import type { Display } from '../view/display.ts';
import { setPose } from '../view/meshes.ts';
import { Stage } from '../view/stage.ts';
import { DepthCameras } from './cameras.ts';
import { buildFactory, dashedOutline } from './decor.ts';
import { dockPose, startPose, type Pose2 } from './route.ts';
import { kindOf, kinds, plates, radiusOf, type Kind, type Plate } from './plates.ts';
import { buildSolids, type Solid } from './solids.ts';

type BodyPoses = Map<string, { position: Vec3; rotation: number[] }>;

const backdrop = 0xdfe5e8;
const at = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z);
const viewpoints = {
  start: { position: at(2.35, -2.6, 2.0), target: at(0.18, 0, 0.5) },
  top: { position: at(0, 0, 5.6), target: at(0.0005, 0, 0) },
  front: { position: at(3.5, 0, 1.75), target: at(0.1, 0, 0.62) },
  side: { position: at(0.3, -3.5, 1.35), target: at(0.3, 0.05, 0.62) },
};
export type MobileView = keyof typeof viewpoints;

const accent = { route: 0x1b6ca8, dock: 0x137a49, ghost: 0x1fa566, slot: 0x2ee08a, target: 0xf0a020 } as const;
const lamps = { ready: [0x19e07a, 0x0070ff], paused: [0xffb000, 0xffa000], failed: [0xff2418, 0xff1a10] } as const;
const arm = /^(left|right)_(base_link|shoulder|upper|forearm|wrist|rg2)/;
const covering = ['shell', 'lid', 'dark', 'metal', 'guard', 'stop', 'lamp'];
const shadowStep = 0.25;
const overlayLayer = 1;

export class MobileViewer extends Stage<MobileView> {
  following = true;
  readonly cameras: DepthCameras;
  private readonly solids: Solid[];
  private readonly ghost = new Map<string, { group: THREE.Group; id: number }>();
  private readonly ghostRoot = new THREE.Group();
  private readonly route = new THREE.Mesh(new THREE.BufferGeometry(), new THREE.MeshBasicMaterial({ color: accent.route, transparent: true, opacity: 0.85 }));
  private readonly dock = new THREE.Group();
  private readonly seats: Record<Kind, THREE.Mesh[]>;
  private readonly base: number;
  private readonly calm = matchMedia('(prefers-reduced-motion: reduce)');
  private readonly place = at(startPose[0], startPose[1], 0);

  constructor(container: HTMLElement, mujoco: Mujoco, model: MjModel, display: Display) {
    super(container, {
      views: viewpoints, start: 'start', backdrop, fog: [9, 24], far: 60, distance: [0.6, 11],
      sun: { position: [-1.7, -1.9, 4.6], target: [0, 0, 0], reach: 1.9, far: 9 }, fill: [2, 3, 2],
    });
    this.orbit.maxPolarAngle = Math.PI * 0.495;
    this.scene.environmentIntensity = 0.6;
    this.sun.intensity = 1.7;
    buildFactory(this.scene);
    this.solids = buildSolids(mujoco, model, display);
    for (const { mesh } of this.solids) this.scene.add(mesh);
    this.base = this.solids.find(({ body }) => body === 'mir')!.id;
    this.buildGhost();
    const shade = new THREE.MeshStandardMaterial({ color: accent.ghost, transparent: true, opacity: 0.3, depthWrite: false });
    const line = new THREE.MeshBasicMaterial({ color: accent.slot, transparent: true, opacity: 0.85, depthTest: false });
    const seat = (kind: Kind): THREE.Mesh[] => [
      new THREE.Mesh(this.solids.find(({ body, material }) => body === `${kind}_1` && material === kind)!.mesh.geometry, shade),
      new THREE.Mesh(new THREE.TorusGeometry(radiusOf(kind) + 0.003, 0.003, 8, 96), line),
    ];
    this.seats = { disc: seat('disc'), ring: seat('ring') };
    for (const mesh of Object.values(this.seats).flat()) {
      mesh.matrixAutoUpdate = false;
      mesh.renderOrder = 2;
      mesh.visible = false;
      this.scene.add(mesh);
    }
    this.buildDock();
    this.route.position.z = 0.0035;
    this.scene.add(this.route, this.dock, this.ghostRoot);
    for (const overlay of [this.route, this.dock, this.ghostRoot, ...Object.values(this.seats).flat()]) overlay.traverse((part) => part.layers.set(overlayLayer));
    this.camera.layers.enable(overlayLayer);
    this.showGhost(null);
    this.cameras = new DepthCameras(this.renderer, this.scene, mujoco, model, this.solids.filter(({ body }) => plates.some((name) => name === body)).map(({ mesh }) => mesh.material));
  }

  private buildGhost() {
    const look = new THREE.MeshStandardMaterial({ color: accent.ghost, transparent: true, opacity: 0.26, depthWrite: false, roughness: 0.5 });
    for (const { body, id, mesh } of this.solids) {
      if (!arm.test(body)) continue;
      if (!this.ghost.has(body)) this.ghost.set(body, { group: new THREE.Group(), id });
      const { group } = this.ghost.get(body)!;
      group.matrixAutoUpdate = false;
      this.ghostRoot.add(group);
      const copy = new THREE.Mesh(mesh.geometry, look);
      copy.renderOrder = 2;
      group.add(copy);
    }
  }

  private buildDock() {
    const [x, y, heading] = dockPose;
    const paint = new THREE.MeshBasicMaterial({ color: accent.dock, transparent: true, opacity: 0.9 });
    const outline = dashedOutline(0.86, 0.64, 0.1, 0.022);
    const frame = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), paint, outline.length);
    outline.forEach(([centre, size], index) => frame.setMatrixAt(index, new THREE.Matrix4().makeScale(...size).setPosition(...centre)));
    const arrow = new THREE.Mesh(new THREE.ShapeGeometry(new THREE.Shape([[0.56, 0], [0.48, 0.07], [0.48, -0.07]].map(([a, b]) => new THREE.Vector2(a, b)))), paint);
    this.dock.add(frame, arrow);
    this.dock.position.set(x, y, 0.004);
    this.dock.rotation.z = heading;
  }

  showRoute(legs: readonly (readonly Pose2[])[]) {
    const width = 0.045;
    const positions: number[] = [];
    const index: number[] = [];
    const ends = legs.map((_, leg) => legs.slice(0, leg + 1).flat().length - 1);
    legs.flat().forEach(([x, y, heading], at) => {
      const [dx, dy] = [(-Math.sin(heading) * width) / 2, (Math.cos(heading) * width) / 2];
      positions.push(x + dx, y + dy, 0, x - dx, y - dy, 0);
      if (ends.includes(at)) return;
      const drawn = at % 30 < 20;
      index.push(...(drawn ? [2 * at, 2 * at + 1, 2 * at + 2, 2 * at + 1, 2 * at + 3, 2 * at + 2] : [0, 0, 0, 0, 0, 0]));
    });
    const ribbon = new THREE.BufferGeometry();
    ribbon.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    ribbon.setIndex(index);
    this.route.geometry.dispose();
    this.route.geometry = ribbon;
    this.route.visible = true;
  }

  passRoute(fraction: number) {
    const parts = this.route.geometry.index!.count / 6;
    this.route.geometry.setDrawRange(6 * Math.min(parts, Math.round(parts * fraction)), Infinity);
  }

  set planned(visible: boolean) {
    this.route.visible = this.dock.visible = visible;
  }

  showGhost(poses: BodyPoses | null) {
    this.ghostRoot.visible = poses !== null;
    for (const [body, { group }] of this.ghost) {
      const pose = poses?.get(body);
      if (!pose) continue;
      setPose(group.matrix, pose.position, 0, pose.rotation, 0);
      group.matrixWorldNeedsUpdate = true;
    }
  }

  private fadeGhost({ xpos, xmat }: MjData) {
    if (!this.ghostRoot.visible) return;
    for (const { group, id } of this.ghost.values()) {
      const goal = group.matrix.elements;
      const away = Math.hypot(goal[12] - xpos[3 * id], goal[13] - xpos[3 * id + 1], goal[14] - xpos[3 * id + 2]);
      let same = 0;
      for (let row = 0; row < 3; ++row) for (let column = 0; column < 3; ++column) same += goal[4 * column + row] * xmat[9 * id + 3 * row + column];
      group.visible = away > 0.012 || same < 2.997;
    }
  }

  showSeat(seat: { target: Plate; seated: { position: ArrayLike<number>; rotation: ArrayLike<number> } } | null) {
    for (const kind of kinds) for (const mesh of this.seats[kind]) {
      mesh.visible = seat !== null && kindOf(seat.target) === kind;
      if (!seat || !mesh.visible) continue;
      setPose(mesh.matrix, seat.seated.position, 0, seat.seated.rotation, 0);
      mesh.matrixWorldNeedsUpdate = true;
    }
  }

  highlight(plate: Plate | null) {
    const strength = this.calm.matches ? 0.35 : 0.3 + 0.15 * Math.sin(performance.now() / 260);
    for (const { body, mesh } of this.solids) {
      if (!plates.some((name) => name === body)) continue;
      mesh.material.emissive.setHex(accent.target);
      mesh.material.emissiveIntensity = body === plate ? strength : 0;
    }
  }

  setLamp(state: keyof typeof lamps) {
    const [lamp, strip] = lamps[state];
    for (const { material, mesh } of this.solids) {
      const colour = material === 'lamp' ? lamp : material === 'mir_light' ? strip : null;
      if (colour === null) continue;
      mesh.material.emissive.setHex(colour);
      mesh.material.color.setHex(colour);
    }
  }

  showInside(open: boolean) {
    for (const { body, material, mesh } of this.solids) {
      if (body !== 'enclosure' || !covering.includes(material)) continue;
      const clear = open && ['shell', 'lid', 'dark'].includes(material);
      if (mesh.material.transparent !== clear) mesh.material.needsUpdate = true;
      Object.assign(mesh.material, { transparent: clear, opacity: clear ? 0.16 : 1, depthWrite: !clear });
      mesh.castShadow = !clear;
    }
  }

  override look(view: MobileView) {
    const { position, target } = viewpoints[view];
    const place = this.place ?? at(startPose[0], startPose[1], 0);
    this.aim({ position: position.clone().add(place), target: target.clone().add(place) });
  }

  private follow(place: THREE.Vector3) {
    const move = place.clone().sub(this.place);
    this.place.copy(place);
    if (!this.following) return;
    this.orbit.target.add(move);
    this.camera.position.add(move);
  }

  screenBase(data: MjData) {
    return this.screenPosition(data.xpos.subarray(3 * this.base, 3 * this.base + 3));
  }

  private arrange({ xpos, xmat }: MjData) {
    for (const { id, mesh } of this.solids) {
      setPose(mesh.matrix, xpos, 3 * id, xmat, 9 * id);
      mesh.matrixWorldNeedsUpdate = true;
    }
  }

  shoot(data: MjData) {
    this.arrange(data);
    return this.cameras.shoot(data);
  }

  render(data: MjData) {
    const { xpos } = data;
    this.arrange(data);
    this.fadeGhost(data);
    const base = at(xpos[3 * this.base], xpos[3 * this.base + 1], 0);
    this.follow(base);
    const snapped = base.clone().add(at(0.25, 0.15, 0.4));
    for (const axis of ['x', 'y'] as const) snapped[axis] = Math.round(snapped[axis] / shadowStep) * shadowStep;
    this.sun.target.position.copy(snapped);
    this.sun.position.copy(snapped).add(at(-1.7, -1.9, 4.6));
    this.orbit.update();
    this.renderer.render(this.scene, this.camera);
    this.cameras.update(data);
  }
}
