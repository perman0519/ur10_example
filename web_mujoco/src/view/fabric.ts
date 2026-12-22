import * as THREE from 'three';
import type { Pinch } from './pinch.ts';

const shellLevels = [{ from: 3600, shells: 18 }, { from: 1200, shells: 12 }, { from: 0, shells: 9 }];
const sparseGain = 6;
const stitch = 32;

const noise = /* glsl */ `
  float hash(vec3 p) {
    p = fract(p * vec3(0.1031, 0.1030, 0.0973));
    p += dot(p, p.yxz + 33.33);
    return fract((p.x + p.y) * p.z);
  }
  float noise(vec3 p) {
    vec3 cell = floor(p);
    vec3 f = fract(p);
    f = f * f * (3.0 - 2.0 * f);
    return mix(
      mix(mix(hash(cell), hash(cell + vec3(1, 0, 0)), f.x), mix(hash(cell + vec3(0, 1, 0)), hash(cell + vec3(1, 1, 0)), f.x), f.y),
      mix(mix(hash(cell + vec3(0, 0, 1)), hash(cell + vec3(1, 0, 1)), f.x), mix(hash(cell + vec3(0, 1, 1)), hash(cell + vec3(1, 1, 1)), f.x), f.y), f.z);
  }`;

type Shader = THREE.WebGLProgramParametersWithUniforms;

function patch(source: string, changes: [string, string][]): string {
  return changes.reduce((text, [chunk, code]) => {
    if (!text.includes(chunk)) throw new Error(`the shader has no ${chunk}`);
    return text.replace(chunk, code);
  }, source);
}

function soften(shader: Shader, pinch: Pinch, declarations = '', shape = '') {
  Object.assign(shader.uniforms, pinch.uniforms);
  shader.vertexShader = patch(shader.vertexShader, [
    ['#include <common>', `#include <common>
      uniform mat4 padFromBody[2];
      uniform float pinched;
      ${declarations}
      vec3 squeeze(vec3 point) {
        for (int side = 0; side < 2; ++side) {
          vec3 seen = (padFromBody[side] * vec4(point, 1.0)).xyz;
          float under = (1.0 - smoothstep(0.009, 0.021, abs(seen.x))) * (1.0 - smoothstep(0.015, 0.030, abs(seen.z)));
          float depth = max(0.0, 0.0023 - seen.y);
          point += transpose(mat3(padFromBody[side])) * vec3(0.0, depth * under * pinched, 0.0);
        }
        return point;
      }`],
    ['#include <begin_vertex>', `#include <begin_vertex>
      ${shape}
      transformed = squeeze(transformed);`],
  ]);
  shader.fragmentShader = patch(shader.fragmentShader, [
    ['#include <emissivemap_fragment>', '#include <emissivemap_fragment>\n  totalEmissiveRadiance *= diffuseColor.rgb;'],
  ]);
}

export function furMaterial(pinch: Pinch): THREE.MeshStandardMaterial {
  const material = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 1, metalness: 0, alphaToCoverage: true });
  material.onBeforeCompile = (shader) => {
    soften(shader, pinch, `
      attribute float layer;
      attribute float pile;
      attribute float cut;
      varying float vLayer;
      varying float vCut;
      varying vec3 vRoot;
      ${noise}`, `
      vLayer = layer;
      vCut = cut;
      vRoot = position * 1000.0;
      vec3 curl = vec3(noise(vRoot * 0.55), noise(vRoot * 0.55 + 17.0), noise(vRoot * 0.55 + 41.0)) - 0.5;
      transformed += pile * (normal * layer + layer * layer * (1.9 * curl - vec3(0.0, 0.0, 0.25)));`);
    shader.fragmentShader = patch(shader.fragmentShader, [
      ['#include <common>', `#include <common>
        varying float vLayer;
        varying float vCut;
        varying vec3 vRoot;
        ${noise}`],
      ['#include <color_fragment>', `#include <color_fragment>
        float texel = length(fwidth(vRoot));
        vec3 twist = vLayer * 2.6 * (vec3(noise(vRoot * 0.7 + 5.0), noise(vRoot * 0.7 + 23.0), noise(vRoot * 0.7 + 61.0)) - 0.5);
        float tuft = mix(noise((vRoot + twist) * 0.6 + 9.0), 0.5, 0.7 * smoothstep(1.0, 3.0, texel));
        float blur = smoothstep(0.25, 0.9, texel);
        float strand = mix(noise((vRoot + twist) * 1.5), 0.5, blur);
        float height = 0.08 + 0.55 * strand + 0.6 * tuft;
        diffuseColor.a = vLayer == 0.0 ? 1.0 : clamp((height - vCut) / max(fwidth(height), 0.06) + 0.5, 0.0, 1.0);
        if (diffuseColor.a < 0.05) discard;
        diffuseColor.rgb *= mix(mix(0.5, 0.72, blur), 1.0, smoothstep(0.0, 0.8, vLayer)) * (0.8 + 0.3 * tuft);`],
      ['#include <opaque_fragment>', `float rim = pow(1.0 - saturate(dot(normal, normalize(vViewPosition))), 2.5);
        outgoingLight += diffuseColor.rgb * rim * 0.12 * vLayer;
        #include <opaque_fragment>`],
    ]);
  };
  material.customProgramCacheKey = () => 'fur';
  return material;
}

export class FurShells extends THREE.Mesh<THREE.InstancedBufferGeometry, THREE.MeshStandardMaterial> {
  private readonly levels: readonly { from: number; geometry: THREE.InstancedBufferGeometry }[];

  constructor({ geometry, material }: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>) {
    const levels = shellLevels.map(({ from, shells }) => {
      const layered = new THREE.InstancedBufferGeometry();
      layered.index = geometry.index;
      for (const [name, attribute] of Object.entries(geometry.attributes)) layered.setAttribute(name, attribute);
      const layers = Float32Array.from({ length: shells }, (_, index) => (index + 1) / shells);
      const sparse = (0.5 / shells - 0.5 / shellLevels[0].shells) * sparseGain;
      layered.setAttribute('layer', new THREE.InstancedBufferAttribute(layers, 1));
      layered.setAttribute('cut', new THREE.InstancedBufferAttribute(layers.map((layer) => layer - sparse), 1));
      layered.instanceCount = shells;
      return { from, geometry: layered };
    });
    super(levels[0].geometry, material);
    this.levels = levels;
    this.matrixAutoUpdate = false;
    this.receiveShadow = true;
  }

  refine(pixelsPerMetre: number) {
    this.geometry = this.levels.find(({ from }) => pixelsPerMetre >= from)!.geometry;
  }
}

export function addShells(base: THREE.Mesh<THREE.BufferGeometry, THREE.MeshStandardMaterial>) {
  const fur = new FurShells(base);
  for (const name of ['layer', 'cut']) base.geometry.setAttribute(name, new THREE.BufferAttribute(new Float32Array(base.geometry.attributes.position.count), 1));
  base.add(fur);
}

function stitches(): THREE.DataTexture {
  const pixels = new Uint8Array(4 * stitch * stitch);
  for (let row = 0; row < stitch; ++row)
    for (let column = 0; column < stitch; ++column) {
      const x = (column + 0.5) / stitch;
      const side = Math.abs(x - 0.5) * 2;
      const y = (((row + 0.5) / stitch - 0.55 * side) % 1 + 1) % 1;
      const yarn = Math.sqrt(Math.max(0, 1 - ((side - 0.5) / 0.52) ** 2)) * Math.sqrt(Math.max(0, 1 - ((y - 0.5) / 0.56) ** 2));
      pixels.set([...Array(3).fill(Math.round(255 * (0.45 + 0.55 * yarn))), 255], 4 * (row * stitch + column));
    }
  const texture = new THREE.DataTexture(pixels, stitch, stitch);
  texture.wrapS = texture.wrapT = THREE.RepeatWrapping;
  texture.magFilter = THREE.LinearFilter;
  texture.minFilter = THREE.LinearMipmapLinearFilter;
  texture.generateMipmaps = true;
  texture.anisotropy = 4;
  texture.needsUpdate = true;
  return texture;
}

export function beadMaterial(pinch: Pinch): THREE.MeshStandardMaterial {
  const material = new THREE.MeshStandardMaterial({ vertexColors: true, roughness: 0.18, metalness: 0 });
  material.onBeforeCompile = (shader) => soften(shader, pinch);
  material.customProgramCacheKey = () => 'bead';
  return material;
}

export function knitMaterial(pinch: Pinch): THREE.MeshStandardMaterial {
  const texture = stitches();
  const material = new THREE.MeshStandardMaterial({
    vertexColors: true, roughness: 0.95, metalness: 0, map: texture, bumpMap: texture, bumpScale: 1.6, side: THREE.DoubleSide,
  });
  material.onBeforeCompile = (shader) => soften(shader, pinch);
  material.customProgramCacheKey = () => 'knit';
  return material;
}
