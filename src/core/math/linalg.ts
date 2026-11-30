/**
 * Minimal, allocation-light linear algebra for the simulation core.
 *
 * Conventions
 *  - Vec3: [x, y, z]
 *  - Mat3: row-major 3x3 as flat array of length 9
 *  - Transform: rigid body transform { R, p } mapping child -> parent: x_parent = R x_child + p
 *  - World frame is Z-up, units are SI (m, rad, s, kg, N, Nm).
 */

export type Vec3 = [number, number, number];
export type Mat3 = number[]; // length 9, row-major
export interface Transform {
  R: Mat3;
  p: Vec3;
}
export type Quat = [number, number, number, number]; // [w, x, y, z]

export const DEG = Math.PI / 180;
export const RAD = 180 / Math.PI;

// ---------------------------------------------------------------- Vec3
export const v3 = (x = 0, y = 0, z = 0): Vec3 => [x, y, z];
export const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
export const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
export const scale = (a: Vec3, s: number): Vec3 => [a[0] * s, a[1] * s, a[2] * s];
export const dot = (a: Vec3, b: Vec3): number => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
export const cross = (a: Vec3, b: Vec3): Vec3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
export const norm = (a: Vec3): number => Math.hypot(a[0], a[1], a[2]);
export const normalize = (a: Vec3): Vec3 => {
  const n = norm(a);
  return n > 1e-12 ? scale(a, 1 / n) : [0, 0, 0];
};
export const lerp3 = (a: Vec3, b: Vec3, t: number): Vec3 => [
  a[0] + (b[0] - a[0]) * t,
  a[1] + (b[1] - a[1]) * t,
  a[2] + (b[2] - a[2]) * t,
];
export const dist = (a: Vec3, b: Vec3): number => norm(sub(a, b));

// ---------------------------------------------------------------- Mat3
export const I3 = (): Mat3 => [1, 0, 0, 0, 1, 0, 0, 0, 1];

export const mulMM = (a: Mat3, b: Mat3): Mat3 => {
  const r = new Array(9);
  for (let i = 0; i < 3; i++)
    for (let j = 0; j < 3; j++)
      r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
  return r;
};
export const mulMV = (m: Mat3, v: Vec3): Vec3 => [
  m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
  m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
  m[6] * v[0] + m[7] * v[1] + m[8] * v[2],
];
export const transpose = (m: Mat3): Mat3 => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];
export const col = (m: Mat3, j: number): Vec3 => [m[j], m[3 + j], m[6 + j]];

export const rotX = (a: number): Mat3 => {
  const c = Math.cos(a), s = Math.sin(a);
  return [1, 0, 0, 0, c, -s, 0, s, c];
};
export const rotY = (a: number): Mat3 => {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, 0, s, 0, 1, 0, -s, 0, c];
};
export const rotZ = (a: number): Mat3 => {
  const c = Math.cos(a), s = Math.sin(a);
  return [c, -s, 0, s, c, 0, 0, 0, 1];
};
export const rotAxis = (axis: 'x' | 'y' | 'z', a: number): Mat3 =>
  axis === 'x' ? rotX(a) : axis === 'y' ? rotY(a) : rotZ(a);

/** R = Rz(A) * Ry(B) * Rx(C)  (industrial "ABC" / yaw-pitch-roll convention) */
export const fromABC = (A: number, B: number, C: number): Mat3 => mulMM(rotZ(A), mulMM(rotY(B), rotX(C)));

/** Inverse of fromABC. Returns [A, B, C] in rad. */
export const toABC = (R: Mat3): Vec3 => {
  const sB = -R[6];
  const B = Math.asin(Math.max(-1, Math.min(1, sB)));
  if (Math.abs(Math.cos(B)) > 1e-9) {
    return [Math.atan2(R[3], R[0]), B, Math.atan2(R[7], R[8])];
  }
  // gimbal lock: choose C = 0
  return [Math.atan2(-R[1], R[4]), B, 0];
};

/** Rotation vector (axis * angle) of rotation matrix R (log map). */
export const rotLog = (R: Mat3): Vec3 => {
  const tr = R[0] + R[4] + R[8];
  const c = Math.max(-1, Math.min(1, (tr - 1) / 2));
  const angle = Math.acos(c);
  if (angle < 1e-9) return [(R[7] - R[5]) / 2, (R[2] - R[6]) / 2, (R[3] - R[1]) / 2];
  if (Math.PI - angle < 1e-6) {
    // near pi: axis from diagonal
    const xx = Math.sqrt(Math.max(0, (R[0] + 1) / 2));
    const yy = Math.sqrt(Math.max(0, (R[4] + 1) / 2));
    const zz = Math.sqrt(Math.max(0, (R[8] + 1) / 2));
    let axis: Vec3;
    if (xx >= yy && xx >= zz) axis = [xx, (R[1] + R[3]) / (4 * xx), (R[2] + R[6]) / (4 * xx)];
    else if (yy >= zz) axis = [(R[1] + R[3]) / (4 * yy), yy, (R[5] + R[7]) / (4 * yy)];
    else axis = [(R[2] + R[6]) / (4 * zz), (R[5] + R[7]) / (4 * zz), zz];
    return scale(normalize(axis), angle);
  }
  const k = angle / (2 * Math.sin(angle));
  return [(R[7] - R[5]) * k, (R[2] - R[6]) * k, (R[3] - R[1]) * k];
};

export const rotAngleBetween = (Ra: Mat3, Rb: Mat3): number => norm(rotLog(mulMM(Rb, transpose(Ra))));

// ---------------------------------------------------------------- Transform
export const tIdentity = (): Transform => ({ R: I3(), p: [0, 0, 0] });
export const tCompose = (a: Transform, b: Transform): Transform => ({
  R: mulMM(a.R, b.R),
  p: add(mulMV(a.R, b.p), a.p),
});
export const tApply = (t: Transform, x: Vec3): Vec3 => add(mulMV(t.R, x), t.p);
export const tInverse = (t: Transform): Transform => {
  const Rt = transpose(t.R);
  return { R: Rt, p: scale(mulMV(Rt, t.p), -1) };
};

// ---------------------------------------------------------------- Quaternion
export const quatFromMat = (m: Mat3): Quat => {
  const tr = m[0] + m[4] + m[8];
  let w, x, y, z;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    w = 0.25 * s; x = (m[7] - m[5]) / s; y = (m[2] - m[6]) / s; z = (m[3] - m[1]) / s;
  } else if (m[0] > m[4] && m[0] > m[8]) {
    const s = Math.sqrt(1 + m[0] - m[4] - m[8]) * 2;
    w = (m[7] - m[5]) / s; x = 0.25 * s; y = (m[1] + m[3]) / s; z = (m[2] + m[6]) / s;
  } else if (m[4] > m[8]) {
    const s = Math.sqrt(1 + m[4] - m[0] - m[8]) * 2;
    w = (m[2] - m[6]) / s; x = (m[1] + m[3]) / s; y = 0.25 * s; z = (m[5] + m[7]) / s;
  } else {
    const s = Math.sqrt(1 + m[8] - m[0] - m[4]) * 2;
    w = (m[3] - m[1]) / s; x = (m[2] + m[6]) / s; y = (m[5] + m[7]) / s; z = 0.25 * s;
  }
  return [w, x, y, z];
};
export const matFromQuat = (q: Quat): Mat3 => {
  const [w, x, y, z] = q;
  return [
    1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
    2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
    2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y),
  ];
};
export const slerp = (a: Quat, b: Quat, t: number): Quat => {
  let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
  let bb = b;
  if (d < 0) { d = -d; bb = [-b[0], -b[1], -b[2], -b[3]]; }
  if (d > 0.9995) {
    const r: Quat = [a[0] + t * (bb[0] - a[0]), a[1] + t * (bb[1] - a[1]), a[2] + t * (bb[2] - a[2]), a[3] + t * (bb[3] - a[3])];
    const n = Math.hypot(...r);
    return [r[0] / n, r[1] / n, r[2] / n, r[3] / n];
  }
  const th = Math.acos(d);
  const s = Math.sin(th);
  const wa = Math.sin((1 - t) * th) / s, wb = Math.sin(t * th) / s;
  return [wa * a[0] + wb * bb[0], wa * a[1] + wb * bb[1], wa * a[2] + wb * bb[2], wa * a[3] + wb * bb[3]];
};

// ---------------------------------------------------------------- small dense helpers (n x n)
/** Solve A x = b for small dense systems (Gaussian elimination with partial pivoting). */
export function solveLinear(A: number[][], b: number[]): number[] | null {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let c = 0; c < n; c++) {
    let piv = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[piv][c])) piv = r;
    if (Math.abs(M[piv][c]) < 1e-14) return null;
    [M[c], M[piv]] = [M[piv], M[c]];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
    }
  }
  const x = new Array(n).fill(0);
  for (let r = n - 1; r >= 0; r--) {
    let s = M[r][n];
    for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
    x[r] = s / M[r][r];
  }
  return x;
}

export const clamp = (x: number, lo: number, hi: number) => (x < lo ? lo : x > hi ? hi : x);

/** Deterministic PRNG (mulberry32) so planning results are reproducible. */
export function mulberry32(seed: number) {
  let a = seed >>> 0;
  return () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}
