import { mkdir, readFile, readdir, rm, writeFile } from 'node:fs/promises';
import { dirname, join, posix } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gzipSync } from 'node:zlib';
import { displayMeshes } from './display.mjs';
import { mobileParts } from './mobile-parts.mjs';
import { parts as generated } from './parts.mjs';

const web = dirname(dirname(fileURLToPath(import.meta.url)));
const models = join(web, '..', 'models');
const output = join(web, 'generated');
const published = join(web, 'public', 'generated');

const xml = (text) => Buffer.from(text.replace(/<!--[\s\S]*?-->/g, '').replace(/\n\s*\n/g, '\n'));
const named = (names) => names.map((name) => [join(models, name), name]);

async function folder(from, to = from, pattern = /\.(obj|stl)$/) {
  const names = (await readdir(from.startsWith('/') ? from : join(models, from))).sort();
  return names.filter((name) => pattern.test(name)).map((name) => [join(from.startsWith('/') ? from : join(models, from), name), posix.join(to, name)]);
}

async function pack(files, hidden, bodies, options) {
  const sources = new Map();
  for (const [source, name] of files) {
    const bytes = typeof source === 'string' ? await readFile(source) : source;
    sources.set(name, name.endsWith('.xml') ? xml(bytes.toString('utf8')) : bytes);
  }
  const packed = [...sources].filter(([name]) => (name.endsWith('.xml') ? !hidden.includes(name) : name.includes('/collision/')));
  packed.push(['display.bin', await displayMeshes(sources, bodies, options)]);
  const header = Buffer.from(JSON.stringify(packed.map(([name, bytes]) => [name, bytes.length])));
  const length = Buffer.alloc(4);
  length.writeUInt32LE(header.length);
  return gzipSync(Buffer.concat([length, header, ...packed.map(([, bytes]) => bytes)]), { level: 9 });
}

const gripper = [...await folder('assets/rg2/visual'), ...await folder('assets/rg2/collision')];
const camera = await folder(join(web, 'mjcf', 'd435'), 'assets/d435', /\.stl$/);
const wristCamera = join(web, 'mjcf', 'd435.xml');

const cell = await pack([
  [join(web, 'mjcf', 'cell.xml'), 'cell.xml'], [wristCamera, 'd435.xml'], ...named(['ur10_cb3.xml', 'rg2.xml', 'profile_table.xml']),
  ...await folder('assets/ur10/visual'), ...await folder('assets/ur10/collision'), ...gripper, ...await folder('assets/table'), ...camera, ...generated,
], ['d435.xml'], {
  'parts.xml': (body) => [body],
  'profile_table.xml': (body) => [`table_${body}`, `shelf_${body}`],
  'ur10_cb3.xml': (body) => [`ur_${body}`],
  'rg2.xml': (body) => [`ur_rg2_${body}`],
  'd435.xml': () => ['ur_rg2_base'],
});

const pair = (name) => ['left_', 'right_'].map((side) => side + name);
const headCamera = (await readFile(wristCamera, 'utf8')).replace(/(<frame name="d435" pos=")[^"]*/, '$10 0 0');
const mobile = await pack([
  [wristCamera, 'd435.xml'], [Buffer.from(headCamera), 'head.xml'], ...named(['mir250.xml', 'ur7e.xml', 'rg2.xml']), ...mobileParts(),
  ...await folder('assets/mir250/visual'), ...await folder('assets/ur7e/visual'), ...await folder('assets/ur7e/collision'), ...gripper, ...await folder('assets/cb5/visual'), ...camera,
], ['d435.xml', 'head.xml', 'wrist.xml'], {
  'mir250.xml': (body) => [body],
  'rig.xml': (body) => [body],
  'factory.xml': (body) => [body],
  'ur7e.xml': pair,
  'rg2.xml': (body) => pair(`rg2_${body}`),
  'd435.xml': () => pair('rg2_base'),
  'wrist.xml': () => pair('rg2_base'),
  'head.xml': () => ['head_camera'],
}, { materials: true });

for (const path of [output, published]) {
  await rm(path, { recursive: true, force: true });
  await mkdir(path, { recursive: true });
}
await writeFile(join(output, 'models.bin'), cell);
await writeFile(join(output, 'mobile.bin'), mobile);
const licenses = [
  ['UR10 meshes: Universal_Robots_ROS2_Description (BSD-3-Clause), converted to OBJ/STL', join(models, 'assets/ur10/LICENSE')],
  ['UR7e meshes and dimensions: Universal_Robots_ROS2_Description (BSD-3-Clause), simplified and converted to OBJ/STL', join(models, 'assets/ur7e/LICENSE')],
  ['MiR250 meshes and dimensions: mir_description in github.com/DFKI-NI/mir_robot (BSD-3-Clause), simplified and converted to OBJ', join(models, 'assets/mir250/LICENSE')],
  ['CB5 OEM control box: 3D STEP file 1005703_A of Universal Robots, simplified and converted to OBJ. © 2023 Universal Robots A/S. Use hereof is subject to Universal Robots A/S’ Terms and Conditions for Use of Graphical Documentation.', join(models, 'assets/cb5/TERMS.txt')],
  ['RG2 meshes: github.com/tonydle/OnRobot_ROS2_Description (MIT)', join(models, 'assets/rg2/LICENSE')],
  ['RealSense D435 mesh: realsense_d435i in github.com/google-deepmind/mujoco_menagerie (Apache-2.0), hidden faces removed and simplified', join(web, 'licenses/realsense.txt')],
  ['MuJoCo WASM: github.com/google-deepmind/mujoco (Apache-2.0)', join(web, 'licenses/mujoco.txt')],
  ['three.js: github.com/mrdoob/three.js (MIT)', join(web, 'node_modules/three/LICENSE')],
  ['Eigen, used in arm_ik.wasm: gitlab.com/libeigen/eigen (MPL-2.0, unmodified)', join(web, 'licenses/eigen.txt')],
];
const texts = await Promise.all(licenses.map(async ([title, path]) => `${title}\n${'='.repeat(title.length)}\n\n${await readFile(path, 'utf8')}`));
await writeFile(join(published, 'licenses.txt'), texts.join('\n\n'));
console.log(`generated/models.bin (${(cell.length / 1e6).toFixed(1)} MB), generated/mobile.bin (${(mobile.length / 1e6).toFixed(1)} MB)`);
