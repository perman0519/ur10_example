import { mkdir, readFile, readdir, rm, writeFile } from 'node:fs/promises';
import { dirname, join, posix } from 'node:path';
import { fileURLToPath } from 'node:url';
import { gzipSync } from 'node:zlib';
import { displayMeshes } from './display.mjs';
import { parts as generated } from './parts.mjs';

const web = dirname(dirname(fileURLToPath(import.meta.url)));
const models = join(web, '..', 'models');
const output = join(web, 'generated');
const published = join(web, 'public', 'generated');

const files = ['cell.xml', 'd435.xml'].map((name) => [join(web, 'mjcf', name), name]);
for (const name of ['ur10_cb3.xml', 'rg2.xml', 'profile_table.xml']) files.push([join(models, name), name]);
for (const folder of ['assets/ur10/visual', 'assets/ur10/collision', 'assets/rg2/visual', 'assets/rg2/collision', 'assets/table'])
  for (const name of (await readdir(join(models, folder))).sort())
    if (/\.(obj|stl)$/.test(name)) files.push([join(models, folder, name), posix.join(folder, name)]);
for (const name of (await readdir(join(web, 'mjcf', 'd435'))).sort())
  if (name.endsWith('.stl')) files.push([join(web, 'mjcf', 'd435', name), posix.join('assets/d435', name)]);

const sources = new Map();
for (const [source, name] of [...files, ...generated]) {
  const bytes = typeof source === 'string' ? await readFile(source) : source;
  sources.set(name, name.endsWith('.xml') ? Buffer.from(bytes.toString('utf8').replace(/<!--[\s\S]*?-->/g, '').replace(/\n\s*\n/g, '\n')) : bytes);
}
const packed = [...sources].filter(([name]) => (name.endsWith('.xml') ? name !== 'd435.xml' : name.includes('/collision/')));
packed.push(['display.bin', await displayMeshes(sources)]);
const parts = packed.map(([, bytes]) => bytes);
const index = packed.map(([name, bytes]) => [name, bytes.length]);
const header = Buffer.from(JSON.stringify(index));
const length = Buffer.alloc(4);
length.writeUInt32LE(header.length);
const pack = gzipSync(Buffer.concat([length, header, ...parts]), { level: 9 });

for (const folder of [output, published]) {
  await rm(folder, { recursive: true, force: true });
  await mkdir(folder, { recursive: true });
}
await writeFile(join(output, 'models.bin'), pack);
const licenses = [
  ['UR10 meshes: Universal_Robots_ROS2_Description (BSD-3-Clause), converted to OBJ/STL', join(models, 'assets/ur10/LICENSE')],
  ['RG2 meshes: github.com/tonydle/OnRobot_ROS2_Description (MIT)', join(models, 'assets/rg2/LICENSE')],
  ['RealSense D435 mesh: realsense_d435i in github.com/google-deepmind/mujoco_menagerie (Apache-2.0), hidden faces removed and simplified', join(web, 'licenses/realsense.txt')],
  ['MuJoCo WASM: github.com/google-deepmind/mujoco (Apache-2.0)', join(web, 'licenses/mujoco.txt')],
  ['three.js: github.com/mrdoob/three.js (MIT)', join(web, 'node_modules/three/LICENSE')],
  ['Eigen, used in arm_ik.wasm: gitlab.com/libeigen/eigen (MPL-2.0, unmodified)', join(web, 'licenses/eigen.txt')],
];
const texts = await Promise.all(licenses.map(async ([title, path]) => `${title}\n${'='.repeat(title.length)}\n\n${await readFile(path, 'utf8')}`));
await writeFile(join(published, 'licenses.txt'), texts.join('\n\n'));
console.log(`${sources.size} files -> generated/models.bin (${(pack.length / 1e6).toFixed(1)} MB)`);
