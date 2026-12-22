import * as THREE from 'three';
import { nameToId, type MjData, type MjModel, type Mujoco } from '../sim/mujoco.ts';
import { bearHead, type BearName } from '../sim/scene.ts';
import { setPose } from './meshes.ts';

const reach = 0.06;

export class Pinch {
  readonly uniforms = { padFromBody: { value: [new THREE.Matrix4(), new THREE.Matrix4()] }, pinched: { value: 0 } };
  private readonly pads: number[];
  private readonly body: number;
  private readonly bodyPose = new THREE.Matrix4();
  private readonly grasp = new THREE.Vector3();

  constructor(mujoco: Mujoco, model: MjModel, name: BearName) {
    this.pads = ['pad_left', 'pad_right'].map((name) => nameToId(mujoco, model, 'GEOM', name));
    this.body = nameToId(mujoco, model, 'BODY', name);
  }

  update({ geom_xpos, geom_xmat, xpos, xmat }: MjData) {
    const { padFromBody, pinched } = this.uniforms;
    setPose(this.bodyPose, xpos, 3 * this.body, xmat, 9 * this.body);
    const between = this.pads.every((pad, side) => {
      const matrix = padFromBody.value[side];
      setPose(matrix, geom_xpos, 3 * pad, geom_xmat, 9 * pad);
      matrix.invert().multiply(this.bodyPose);
      const { x, y, z } = this.grasp.set(0, 0, bearHead.cheeks.height).applyMatrix4(matrix);
      return Math.abs(x) < reach && y > 0 && y < reach && Math.abs(z) < reach;
    });
    pinched.value = between ? 1 : 0;
  }
}
