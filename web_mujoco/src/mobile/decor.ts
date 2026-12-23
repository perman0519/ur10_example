import * as THREE from 'three';
import sizes from '../../mjcf/mobile.json' with { type: 'json' };
import { startPose } from './route.ts';

const yellow = 0xe8b41c;
const flat = (color: number, roughness = 0.6, metalness = 0) => new THREE.MeshStandardMaterial({ color, roughness, metalness });

function canvasTexture(width: number, height: number, paint: (context: CanvasRenderingContext2D) => void, colour = true) {
  const canvas = document.createElement('canvas');
  Object.assign(canvas, { width, height });
  paint(canvas.getContext('2d')!);
  const texture = new THREE.CanvasTexture(canvas);
  if (colour) texture.colorSpace = THREE.SRGBColorSpace;
  texture.anisotropy = 8;
  return texture;
}

function concrete(): THREE.MeshStandardMaterial {
  let seed = 7;
  const random = () => (seed = (seed * 16807) % 2147483647) / 2147483647;
  const speckle = (base: number, spread: number, blots: number) => (context: CanvasRenderingContext2D) => {
    const size = context.canvas.width;
    context.fillStyle = `rgb(${base} ${base} ${base})`;
    context.fillRect(0, 0, size, size);
    for (let index = 0; index < blots; ++index) {
      const [x, y, radius] = [random() * size, random() * size, 12 + random() * 90];
      const shade = base + (random() - 0.5) * spread;
      for (const [dx, dy] of [[0, 0], [size, 0], [-size, 0], [0, size], [0, -size]]) {
        const blot = context.createRadialGradient(x + dx, y + dy, 0, x + dx, y + dy, radius);
        blot.addColorStop(0, `rgb(${shade} ${shade} ${shade} / 0.35)`);
        blot.addColorStop(1, `rgb(${shade} ${shade} ${shade} / 0)`);
        context.fillStyle = blot;
        context.fillRect(x + dx - radius, y + dy - radius, 2 * radius, 2 * radius);
      }
    }
    for (let index = 0; index < 5000; ++index) {
      const shade = base + (random() - 0.5) * spread * 1.6;
      context.fillStyle = `rgb(${shade} ${shade} ${shade} / 0.25)`;
      context.fillRect(random() * size, random() * size, 1.5, 1.5);
    }
  };
  const tiled = (texture: THREE.Texture) => {
    texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
    texture.repeat.set(9, 9);
    return texture;
  };
  return new THREE.MeshStandardMaterial({
    map: tiled(canvasTexture(1024, 1024, speckle(126, 40, 260))), roughnessMap: tiled(canvasTexture(512, 512, speckle(96, 90, 160), false)), roughness: 0.9, metalness: 0,
  });
}

function sign(text: string, width: number, height: number, colour: string) {
  const texture = canvasTexture(512, Math.round((512 * height) / width), (context) => {
    context.fillStyle = colour;
    context.font = `700 ${Math.round(context.canvas.height * 0.72)}px system-ui, sans-serif`;
    context.textAlign = 'center';
    context.textBaseline = 'middle';
    context.fillText(text, context.canvas.width / 2, context.canvas.height / 2);
  });
  const mesh = new THREE.Mesh(new THREE.PlaneGeometry(width, height), new THREE.MeshStandardMaterial({ map: texture, transparent: true, roughness: 0.7, depthWrite: false }));
  mesh.renderOrder = 1;
  return mesh;
}

type Box = [centre: [number, number, number], size: [number, number, number]];

function boxes(scene: THREE.Object3D, look: THREE.MeshStandardMaterial, list: Box[], shadow = true) {
  const mesh = new THREE.InstancedMesh(new THREE.BoxGeometry(1, 1, 1), look, list.length);
  list.forEach(([centre, size], index) => mesh.setMatrixAt(index, new THREE.Matrix4().makeScale(...size).setPosition(...centre)));
  mesh.castShadow = mesh.receiveShadow = shadow;
  scene.add(mesh);
  return mesh;
}

export function dashedOutline(length: number, width: number, dash: number, thick: number): Box[] {
  const result: Box[] = [];
  const along = (total: number, place: (at: number, size: number) => Box) => {
    const count = Math.max(1, Math.round((total / dash - 1) / 1.8) + 1);
    const step = count > 1 ? (total - dash) / (count - 1) : 0;
    for (let index = 0; index < count; ++index) result.push(place(-total / 2 + dash / 2 + index * step, dash));
  };
  for (const side of [1, -1]) {
    along(length, (at, size) => [[at, (side * width) / 2, 0], [size, thick, 0.001]]);
    along(width, (at, size) => [[(side * length) / 2, at, 0], [thick, size, 0.001]]);
  }
  return result;
}

function machine(x: number, y: number, length: number, width: number, height: number) {
  const [profile, panels, glass, dark]: Box[][] = [[], [], [], []];
  const post = 0.045;
  for (const i of [1, -1]) for (const j of [1, -1]) {
    profile.push([[x + i * (length - post) / 2, y + j * (width - post) / 2, height / 2 + 0.04], [post, post, height - 0.08]]);
    dark.push([[x + i * (length - post) / 2, y + j * (width - post) / 2, 0.02], [0.08, 0.08, 0.04]]);
  }
  for (const z of [0.1, height * 0.42, height - 0.02]) for (const side of [1, -1]) {
    profile.push([[x, y + (side * (width - post)) / 2, z], [length - 2 * post, post, post]], [[x + (side * (length - post)) / 2, y, z], [post, width - 2 * post, post]]);
  }
  panels.push([[x, y, height * 0.26], [length - post, width - post, height * 0.3]]);
  glass.push([[x, y, height * 0.7], [length - post, width - post, height * 0.52]]);
  dark.push([[x - length * 0.2, y, height * 0.52], [0.3, 0.3, 0.28]], [[x + length * 0.22, y, height * 0.47], [0.22, 0.34, 0.16]], [[x, y, height * 0.44], [length * 0.86, width * 0.8, 0.02]]);
  return { profile, panels, glass, dark };
}

export function buildFactory(scene: THREE.Scene) {
  const floor = new THREE.Mesh(new THREE.PlaneGeometry(44, 44), concrete());
  floor.receiveShadow = true;
  scene.add(floor);

  const paint = flat(yellow, 0.65);
  const lane = 0.62;
  const [startX, startY] = startPose;
  const lines: Box[] = [
    [[-9, startY + lane, 0], [startX * 2 + 24.6, 0.05, 0.001]], [[1.5, startY - lane, 0], [30, 0.05, 0.001]],
    [[4.5, startY + lane + 3.4, 0], [12, 0.05, 0.001]],
  ];
  boxes(scene, paint, lines.map(([centre, size]) => [[centre[0], centre[1], 0.0015], size]), false);
  const station = { x: 0.24, y: 0, length: 2.0, width: 1.68 };
  const warning: Box[] = dashedOutline(station.length, station.width, 0.14, 0.045).map(([[x, y], size]) => [[x + station.x, y + station.y, 0.0015], size]);
  boxes(scene, paint, warning, false);

  const white = flat(0xf3f6f7, 0.7);
  boxes(scene, white, dashedOutline(1.05, 0.82, 0.12, 0.03).map(([[x, y], size]) => [[x + startX, y + startY, 0.0015], size]), false);
  const label = sign('AMR START', 0.72, 0.13, '#f3f6f7');
  label.position.set(startX - 0.68, startY, 0.002);
  label.rotation.z = -Math.PI / 2;
  scene.add(label);

  const parts = [
    machine(3.1, 2.7, 1.9, 1.1, 2.1), machine(4.9, 0.5, 1.4, 1.2, 2.0), machine(4.6, -1.9, 1.8, 1.0, 2.2), machine(0.6, 3.4, 1.7, 1.0, 2.0),
    machine(-1.9, 3.5, 1.6, 1.0, 2.1), machine(-4.4, 3.4, 1.8, 1.1, 2.0), machine(-4.9, -6.3, 1.9, 1.0, 2.1), machine(-1.9, -6.4, 1.8, 1.0, 2.0), machine(1.2, -6.5, 1.9, 1.0, 2.2),
  ];
  const all = (kind: 'profile' | 'panels' | 'glass' | 'dark') => parts.flatMap((part) => part[kind]);
  boxes(scene, flat(0xb9c0c5, 0.4, 0.75), all('profile'));
  boxes(scene, flat(0xe3e7e9, 0.6), all('panels'));
  boxes(scene, flat(0x394149, 0.6), all('dark'));
  const glass = boxes(scene, flat(0xcfe0e8, 0.12), all('glass'), false);
  Object.assign(glass.material, { transparent: true, opacity: 0.2, depthWrite: false });
  boxes(scene, flat(yellow, 0.55), parts.flatMap(({ profile }) => [[[profile[0][0][0], profile[0][0][1], 0.62], [0.052, 0.052, 0.18]] as Box]));

  const wall = new THREE.Mesh(new THREE.CylinderGeometry(13, 13, 9, 64, 1, true).rotateX(Math.PI / 2), new THREE.MeshStandardMaterial({
    side: THREE.BackSide, roughness: 0.9,
    map: canvasTexture(4096, 512, (context) => {
      const { width, height } = context.canvas;
      context.fillStyle = '#d7dde0';
      context.fillRect(0, 0, width, height);
      const bay = width / 40;
      for (let index = 0; index < 40; ++index) {
        const light = context.createLinearGradient(0, height * 0.12, 0, height * 0.62);
        light.addColorStop(0, '#f6fafc');
        light.addColorStop(1, '#e4ecf0');
        context.fillStyle = light;
        context.fillRect(index * bay + 9, height * 0.12, bay - 18, height * 0.5);
        context.fillStyle = '#b8c2c8';
        for (const part of [1 / 3, 2 / 3]) context.fillRect(index * bay + 9 + (bay - 18) * part - 1.5, height * 0.12, 3, height * 0.5);
        context.fillRect(index * bay + 9, height * 0.36, bay - 18, 3);
        context.fillStyle = '#9fabb2';
        context.fillRect(index * bay - 4, 0, 8, height);
      }
      context.fillStyle = '#c3cbd0';
      context.fillRect(0, height * 0.82, width, height * 0.18);
    }),
  }));
  wall.position.z = 4.5;
  scene.add(wall);

  const { boxes: bins, rack } = sizes;
  const place = (text: string, x: number, y: number, width: number) => {
    const board = sign(text, width, width * 0.2, '#2c3b45');
    board.position.set(x, y, 0.002);
    board.rotation.z = -Math.PI / 2;
    scene.add(board);
  };
  place('RACK', rack.position[0] + 0.32, rack.position[1], 0.34);
  for (const { holds, position: [x, y] } of Object.values(bins)) place(`${holds.toUpperCase()} BOX`, x - 0.33, y, 0.38);
}

