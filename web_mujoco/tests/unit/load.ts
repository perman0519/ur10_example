import { readFile } from 'node:fs/promises';
import { fileURLToPath } from 'node:url';
import loadMujoco from '@mujoco/mujoco';
import { unpackAssets } from '../../src/sim/assets.ts';

const root = new URL('../../', import.meta.url);

export async function loadForNode() {
  const read = async (path: string) => {
    const bytes = await readFile(fileURLToPath(new URL(path, root)));
    return bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength) as ArrayBuffer;
  };
  const [mujoco, files, armIk] = await Promise.all([
    loadMujoco(), read('public/generated/models.bin').then(unpackAssets), read('wasm/arm_ik.wasm'),
  ]);
  return { mujoco, files, armIk };
}
