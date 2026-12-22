export type Vec3 = [number, number, number];
export type Quat = [number, number, number, number];
export type Mat3 = readonly number[];

export const add = (a: ArrayLike<number>, b: ArrayLike<number>): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const subtract = (a: ArrayLike<number>, b: ArrayLike<number>): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: ArrayLike<number>, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: ArrayLike<number>, b: ArrayLike<number>) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const norm = (a: ArrayLike<number>) => Math.hypot(a[0], a[1], a[2]);
export const clamp = (value: number, low: number, high: number) => Math.min(Math.max(value, low), high);

export const column = (m: ArrayLike<number>, index: number): Vec3 => [m[index], m[3 + index], m[6 + index]];

export const rotate = (m: ArrayLike<number>, v: ArrayLike<number>): Vec3 => [
  m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
  m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
  m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
];

export const rotateBack = (m: ArrayLike<number>, v: ArrayLike<number>): Vec3 => [
  m[0] * v[0] + m[3] * v[1] + m[6] * v[2],
  m[1] * v[0] + m[4] * v[1] + m[7] * v[2],
  m[2] * v[0] + m[5] * v[1] + m[8] * v[2],
];

export const transpose = (m: ArrayLike<number>): number[] => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];

export function multiply(a: ArrayLike<number>, b: ArrayLike<number>): number[] {
  const result = new Array<number>(9);
  for (let row = 0; row < 3; ++row)
    for (let col = 0; col < 3; ++col)
      result[3 * row + col] = a[3 * row] * b[col] + a[3 * row + 1] * b[3 + col] + a[3 * row + 2] * b[6 + col];
  return result;
}

export function axes(x: ArrayLike<number>, z: ArrayLike<number>): number[] {
  const y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
  return [x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]];
}

export function matrixFromQuaternion([w, x, y, z]: ArrayLike<number> & Iterable<number>): number[] {
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
}

export function quaternionFromMatrix(m: ArrayLike<number>): Quat {
  const squares = [1 + m[0] + m[4] + m[8], 1 + m[0] - m[4] - m[8], 1 - m[0] + m[4] - m[8], 1 - m[0] - m[4] + m[8]];
  const largest = squares.indexOf(Math.max(...squares));
  const s = 2 * Math.sqrt(squares[largest]);
  const q: Quat = [
    [s / 4, (m[7] - m[5]) / s, (m[2] - m[6]) / s, (m[3] - m[1]) / s],
    [(m[7] - m[5]) / s, s / 4, (m[1] + m[3]) / s, (m[2] + m[6]) / s],
    [(m[2] - m[6]) / s, (m[1] + m[3]) / s, s / 4, (m[5] + m[7]) / s],
    [(m[3] - m[1]) / s, (m[2] + m[6]) / s, (m[5] + m[7]) / s, s / 4],
  ][largest] as Quat;
  return q[0] < 0 ? (q.map((value) => -value) as Quat) : q;
}

export function rotationVector(m: ArrayLike<number>): Vec3 {
  const [w, x, y, z] = quaternionFromMatrix(m);
  const sine = Math.hypot(x, y, z);
  if (sine < 1e-12) return [2 * x, 2 * y, 2 * z];
  const angle = 2 * Math.atan2(sine, w);
  return [(angle * x) / sine, (angle * y) / sine, (angle * z) / sine];
}

export function matrixFromRpy(roll: number, pitch: number, yaw: number): number[] {
  const [cr, sr, cp, sp, cy, sy] = [
    Math.cos(roll), Math.sin(roll), Math.cos(pitch), Math.sin(pitch), Math.cos(yaw), Math.sin(yaw),
  ];
  return [
    cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr,
    sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr,
    -sp, cp * sr, cp * cr,
  ];
}

export function rpyFromMatrix(m: ArrayLike<number>): Vec3 {
  const pitch = Math.asin(clamp(-m[6], -1, 1));
  if (Math.abs(m[6]) > 1 - 1e-9) return [0, pitch, Math.atan2(-m[1], m[4])];
  return [Math.atan2(m[7], m[8]), pitch, Math.atan2(m[3], m[0])];
}

export function solveLinear(matrix: number[][], right: ArrayLike<number>): number[] {
  const n = right.length;
  const rows = matrix.map((row, index) => [...row, right[index]]);
  for (let col = 0; col < n; ++col) {
    let pivot = col;
    for (let row = col + 1; row < n; ++row) if (Math.abs(rows[row][col]) > Math.abs(rows[pivot][col])) pivot = row;
    [rows[col], rows[pivot]] = [rows[pivot], rows[col]];
    for (let row = col + 1; row < n; ++row) {
      const factor = rows[row][col] / rows[col][col];
      for (let k = col; k <= n; ++k) rows[row][k] -= factor * rows[col][k];
    }
  }
  const result = new Array<number>(n).fill(0);
  for (let row = n - 1; row >= 0; --row) {
    let sum = rows[row][n];
    for (let k = row + 1; k < n; ++k) sum -= rows[row][k] * result[k];
    result[row] = sum / rows[row][row];
  }
  return result;
}
