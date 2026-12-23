import * as THREE from 'three';
import sizes from '../../mjcf/parts.json' with { type: 'json' };
import type { Vec3 } from '../robot/math.ts';
import type { MjData, MjModel, Mujoco } from '../sim/mujoco.ts';
import type { Display } from '../view/display.ts';
import { setPose } from '../view/meshes.ts';
import { Stage } from '../view/stage.ts';
import { buildFactory, dashedOutline } from './decor.ts';
import { dockPose, startPose, type Pose2 } from './route.ts';
import type { Plate } from './scene.ts';
import { buildSolids, type Solid } from './solids.ts';

type BodyPoses = Map<string, { position: Vec3; rotation: number[] }>;

const backdrop = 0xdfe5e8;
const at = (x: number, y: number, z: number) => new THREE.Vector3(x, y, z);
const viewpoints = {
  start: { position: at(2.1, -2.5, 1.85), target: at(0.12, 0.08, 0.58) },
  top: { position: at(-1.5, -0.35, 8.4), target: at(-1.499, -0.35, 0) },
  front: { position: at(3.5, 0.1, 1.75), target: at(0.1, 0.1, 0.62) },
  side: { position: at(0.3, -3.5, 1.35), target: at(0.3, 0.05, 0.62) },
};
export type MobileView = keyof typeof viewpoints;

const atRobot = (view: MobileView) => view !== 'top';
const accent = { route: 0x1b6ca8, dock: 0x137a49, ghost: 0x1fa566, target: 0xf0a020 } as const;
const arm = /^(left|right)_(base_link|shoulder|upper|forearm|wrist|rg2)/;
const covering = ['shell', 'lid', 'dark', 'metal', 'guard', 'stop', 'lamp'];
const shadowStep = 0.25;

export class MobileViewer extends Stage<MobileView> {
  following = true;
  private readonly solids: Solid[];
  private readonly ghost = new Map<string, THREE.Group>();
  private readonly ghostRoot = new THREE.Group();
  private readonly route = new THREE.Group();
  private readonly dock = new THREE.Group();
  private readonly slotGhost: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>;
  private readonly slotRing: THREE.Mesh<THREE.BufferGeometry, THREE.MeshBasicMaterial>;
  private readonly base: number;
  private readonly calm = matchMedia('(prefers-reduced-motion: reduce)');
  private readonly place = at(startPose[0], startPose[1], 0);
  private overview = false;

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
    const plate = this.solids.find(({ body, material }) => body === 'plate_1' && material === 'disc')!.mesh.geometry;
    this.slotGhost = new THREE.Mesh(plate, new THREE.MeshStandardMaterial({ color: accent.ghost, transparent: true, opacity: 0.3, depthWrite: false }));
    this.slotRing = new THREE.Mesh(new THREE.TorusGeometry(sizes.disc.outer / 2 + 0.003, 0.003, 8, 96), new THREE.MeshBasicMaterial({ color: accent.ghost, transparent: true, opacity: 0.9 }));
    for (const mesh of [this.slotGhost, this.slotRing]) {
      mesh.matrixAutoUpdate = false;
      mesh.renderOrder = 2;
      mesh.visible = false;
    }
    this.buildDock();
    this.scene.add(this.slotGhost, this.slotRing, this.route, this.dock, this.ghostRoot);
    this.showGhost(null);
  }

  private buildGhost() {
    const look = new THREE.MeshStandardMaterial({ color: accent.ghost, transparent: true, opacity: 0.26, depthWrite: false, roughness: 0.5 });
    for (const { body, mesh } of this.solids) {
      if (!arm.test(body)) continue;
      let group = this.ghost.get(body);
      if (!group) {
        group = new THREE.Group();
        group.matrixAutoUpdate = false;
        this.ghost.set(body, group);
        this.ghostRoot.add(group);
      }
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

  showRoute(points: readonly Pose2[] | null) {
    for (const old of this.route.children.splice(0)) (old as THREE.Mesh).geometry.dispose();
    this.dock.visible = points !== null;
    if (!points) return;
    const width = 0.045;
    const [positions, index]: number[][] = [[], []];
    points.forEach(([x, y, heading], at) => {
      const [dx, dy] = [-Math.sin(heading) * width / 2, Math.cos(heading) * width / 2];
      positions.push(x + dx, y + dy, 0, x - dx, y - dy, 0);
      if (at % 6 < 4 && at < points.length - 1) index.push(2 * at, 2 * at + 1, 2 * at + 2, 2 * at + 1, 2 * at + 3, 2 * at + 2);
    });
    const ribbon = new THREE.BufferGeometry();
    ribbon.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
    ribbon.setIndex(index);
    const mesh = new THREE.Mesh(ribbon, new THREE.MeshBasicMaterial({ color: accent.route, transparent: true, opacity: 0.85 }));
    mesh.position.z = 0.0035;
    this.route.add(mesh);
  }

  showGhost(poses: BodyPoses | null, actual?: BodyPoses) {
    this.ghostRoot.visible = poses !== null;
    if (!poses) return;
    for (const [body, group] of this.ghost) {
      const pose = poses.get(body)!;
      const real = actual?.get(body);
      group.visible = !real || pose.position.some((value, axis) => Math.abs(value - real.position[axis]) > 0.012) ||
        pose.rotation.some((value, index) => Math.abs(value - real.rotation[index]) > 0.04);
      setPose(group.matrix, pose.position, 0, pose.rotation, 0);
      group.matrixWorldNeedsUpdate = true;
    }
  }

  showSlot(pose: { position: ArrayLike<number>; rotation: ArrayLike<number> } | null) {
    this.slotGhost.visible = this.slotRing.visible = pose !== null;
    if (!pose) return;
    for (const mesh of [this.slotGhost, this.slotRing]) {
      setPose(mesh.matrix, pose.position, 0, pose.rotation, 0);
      mesh.matrixWorldNeedsUpdate = true;
    }
  }

  highlight(plate: Plate | null) {
    const strength = this.calm.matches ? 0.35 : 0.3 + 0.15 * Math.sin(performance.now() / 260);
    for (const { body, mesh } of this.solids) {
      if (!body.startsWith('plate_')) continue;
      mesh.material.emissive.setHex(accent.target);
      mesh.material.emissiveIntensity = body === plate ? strength : 0;
    }
  }

  setLamp(colour: number) {
    for (const { material, mesh } of this.solids) if (material === 'lamp') mesh.material.emissive.setHex(colour);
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
    const place = !atRobot(view) ? at(0, 0, 0) : this.place ?? at(startPose[0], startPose[1], 0);
    this.overview = !atRobot(view);
    this.aim({ position: position.clone().add(place), target: target.clone().add(place) });
  }

  private follow(place: THREE.Vector3) {
    const move = place.clone().sub(this.place);
    this.place.copy(place);
    if (!this.following || this.overview) return;
    this.orbit.target.add(move);
    this.camera.position.add(move);
  }

  screenBase(data: MjData) {
    return this.screenPosition(data.xpos.subarray(3 * this.base, 3 * this.base + 3));
  }

  render(data: MjData) {
    const { xpos, xmat } = data;
    for (const { id, mesh } of this.solids) {
      setPose(mesh.matrix, xpos, 3 * id, xmat, 9 * id);
      mesh.matrixWorldNeedsUpdate = true;
    }
    const base = at(xpos[3 * this.base], xpos[3 * this.base + 1], 0);
    this.follow(base);
    const snapped = base.clone().add(at(0.25, 0.15, 0.4));
    for (const axis of ['x', 'y'] as const) snapped[axis] = Math.round(snapped[axis] / shadowStep) * shadowStep;
    this.sun.target.position.copy(snapped);
    this.sun.position.copy(snapped).add(at(-1.7, -1.9, 4.6));
    this.orbit.update();
    this.renderer.render(this.scene, this.camera);
  }
}
