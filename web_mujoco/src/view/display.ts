import * as THREE from 'three';

export interface DisplayGeom {
  body: string;
  mesh: number;
  position: [number, number, number];
  quaternion: [number, number, number, number];
  colour: [number, number, number];
  shine: number;
  material?: string;
}

interface Header {
  normalScale: number;
  meshes: { name: string; vertices: number; corners: number; step: number; low: [number, number, number] }[];
  geoms: DisplayGeom[];
}

export interface Display {
  names: string[];
  geometries: THREE.BufferGeometry[];
  geoms: DisplayGeom[];
}

export function readDisplay(bytes: Uint8Array): Display {
  const length = new DataView(bytes.buffer, bytes.byteOffset).getUint32(0, true);
  const { normalScale, meshes, geoms }: Header = JSON.parse(new TextDecoder().decode(bytes.subarray(4, 4 + length)));
  let offset = 4 + length;
  const plane = (count: number) => {
    const start = offset;
    offset += 2 * count;
    return (index: number) => bytes[start + index] | (bytes[start + count + index] << 8);
  };
  const running = (count: number) => {
    const read = plane(count);
    const values = new Int32Array(count);
    let value = 0;
    for (let index = 0; index < count; ++index) {
      const change = read(index);
      value += (change >>> 1) ^ -(change & 1);
      values[index] = value = (value << 16) >> 16;
    }
    return values;
  };

  const geometries = meshes.map(({ vertices, corners, step, low }) => {
    const position = new Float32Array(3 * vertices);
    for (let axis = 0; axis < 3; ++axis)
      running(vertices).forEach((value, index) => (position[3 * index + axis] = low[axis] + (value & 0xffff) * step));
    const [across, up] = [running(vertices), running(vertices)];
    const normal = new Float32Array(3 * vertices);
    const direction = new THREE.Vector3();
    for (let index = 0; index < vertices; ++index) {
      const [u, v] = [across[index] / normalScale, up[index] / normalScale];
      const z = 1 - Math.abs(u) - Math.abs(v);
      const fold = Math.max(0, -z);
      direction.set(u - Math.sign(u) * fold, v - Math.sign(v) * fold, z).normalize().toArray(normal, 3 * index);
    }
    const behind = plane(corners);
    const order = new Uint16Array(corners);
    let next = 0;
    for (let corner = 0; corner < corners; ++corner) {
      order[corner] = next - behind(corner);
      if (order[corner] === next) ++next;
    }
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(position, 3));
    geometry.setAttribute('normal', new THREE.BufferAttribute(normal, 3));
    geometry.setIndex(new THREE.BufferAttribute(order, 1));
    return geometry;
  });
  return { names: meshes.map(({ name }) => name), geometries, geoms };
}
