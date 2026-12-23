import { readFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import loadMujoco from '@mujoco/mujoco';
import { unpackAssets } from '../../src/sim/assets.ts';
import { mountMeshes } from '../../src/sim/spec.ts';

const root = new URL('../../', import.meta.url);

const read = async (path: string) => {
  const bytes = await readFile(fileURLToPath(new URL(path, root)));
  return bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
};

export async function loadMobile() {
  const [mujoco, files] = await Promise.all([loadMujoco(), read('generated/mobile.bin').then(unpackAssets)]);
  mountMeshes(mujoco, files);
  return { mujoco, files };
}

export async function loadForNode() {
  const [mujoco, files, armIk] = await Promise.all([
    loadMujoco(), read('generated/models.bin').then(unpackAssets), read('wasm/arm_ik.wasm'),
  ]);
  return { mujoco, files, armIk };
}
