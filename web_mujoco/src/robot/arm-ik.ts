import type { Joints } from './ur10.ts';

export type ArmPoses = (position: ArrayLike<number>, rotation: ArrayLike<number>) => Joints[];

export async function loadArmIk(bytes: BufferSource): Promise<ArmPoses> {
  const { instance } = await WebAssembly.instantiate(bytes, {});
  const exports = instance.exports as {
    memory: WebAssembly.Memory;
    _initialize(): void;
    arm_ik_input(): number;
    arm_ik_output(): number;
    arm_ik_solve(): number;
  };
  exports._initialize();
  return (position, rotation) => {
    const input = new Float64Array(exports.memory.buffer, exports.arm_ik_input(), 12);
    for (let index = 0; index < 3; ++index) input[index] = position[index];
    for (let index = 0; index < 9; ++index) input[3 + index] = rotation[index];
    const count = exports.arm_ik_solve();
    const output = new Float64Array(exports.memory.buffer, exports.arm_ik_output(), 6 * count);
    return Array.from({ length: count }, (_, index) => Array.from(output.subarray(6 * index, 6 * index + 6)));
  };
}
