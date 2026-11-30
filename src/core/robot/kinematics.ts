import {
  Mat3, Transform, Vec3, add, col, cross, mulMM, mulMV, rotAxis, sub, tApply, tCompose, norm, dot, normalize,
} from '../math/linalg';
import { RobotModel, ToolSpec, toolTransform } from './model';

export interface FKResult {
  /** World transform of joint frames 1..6 (index 0..5). */
  frames: Transform[];
  /** World position of joint origins (index 0..5). */
  origins: Vec3[];
  /** World joint axes (unit vectors). */
  axes: Vec3[];
  flange: Transform;
  tcp: Transform;
}

const axisIndex = { x: 0, y: 1, z: 2 } as const;

/** Forward kinematics: q (rad) -> all frames. */
export function forwardKinematics(model: RobotModel, q: number[], tool: ToolSpec): FKResult {
  const frames: Transform[] = [];
  const origins: Vec3[] = [];
  const axes: Vec3[] = [];
  let T: Transform = { R: [1, 0, 0, 0, 1, 0, 0, 0, 1], p: [0, 0, 0] };
  for (let i = 0; i < model.joints.length; i++) {
    const jt = model.joints[i];
    const p = add(mulMV(T.R, jt.offset), T.p);
    const R = mulMM(T.R, rotAxis(jt.axis, q[i]));
    T = { R, p };
    frames.push(T);
    origins.push(p);
    axes.push(col(R, axisIndex[jt.axis]));
  }
  const flange = T;
  const tcp = tCompose(flange, toolTransform(tool));
  return { frames, origins, axes, flange, tcp };
}

export const tcpPose = (model: RobotModel, q: number[], tool: ToolSpec): Transform => forwardKinematics(model, q, tool).tcp;

/**
 * Geometric Jacobian at the TCP (6 x n), rows: [v; omega] in world frame.
 * J_i = [ z_i x (p_tcp - o_i) ; z_i ]   (all joints revolute)
 */
export function jacobian(model: RobotModel, q: number[], tool: ToolSpec, fk?: FKResult): number[][] {
  const f = fk ?? forwardKinematics(model, q, tool);
  const pe = f.tcp.p;
  const J: number[][] = Array.from({ length: 6 }, () => new Array(model.joints.length).fill(0));
  for (let i = 0; i < model.joints.length; i++) {
    const z = f.axes[i];
    const v = cross(z, sub(pe, f.origins[i]));
    J[0][i] = v[0]; J[1][i] = v[1]; J[2][i] = v[2];
    J[3][i] = z[0]; J[4][i] = z[1]; J[5][i] = z[2];
  }
  return J;
}

/** Jacobian of an arbitrary world point attached to link k (linear part only, 3 x n). */
export function pointJacobian(fk: FKResult, k: number, point: Vec3, n: number): number[][] {
  const J: number[][] = [new Array(n).fill(0), new Array(n).fill(0), new Array(n).fill(0)];
  for (let i = 0; i <= k; i++) {
    const v = cross(fk.axes[i], sub(point, fk.origins[i]));
    J[0][i] = v[0]; J[1][i] = v[1]; J[2][i] = v[2];
  }
  return J;
}

export function determinant(A: number[][]): number {
  const n = A.length;
  const M = A.map((r) => [...r]);
  let det = 1;
  for (let c = 0; c < n; c++) {
    let piv = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[piv][c])) piv = r;
    if (Math.abs(M[piv][c]) < 1e-15) return 0;
    if (piv !== c) { [M[c], M[piv]] = [M[piv], M[c]]; det = -det; }
    det *= M[c][c];
    for (let r = c + 1; r < n; r++) {
      const f = M[r][c] / M[c][c];
      for (let k = c; k < n; k++) M[r][k] -= f * M[c][k];
    }
  }
  return det;
}

export interface SingularityInfo {
  wrist: boolean; // J4 and J6 axes aligned (q5 ~ 0)
  shoulder: boolean; // wrist centre close to J1 axis
  elbow: boolean; // arm fully stretched / folded
  wristAngleDeg: number;
  shoulderDist: number; // m
  elbowAngleDeg: number; // angle between upper arm and J3->wrist vector deviation from straight
  detJ: number;
}

/** Interpretable singularity indicators (thresholds are example values). */
export function singularityInfo(model: RobotModel, q: number[], tool: ToolSpec, fk?: FKResult): SingularityInfo {
  const f = fk ?? forwardKinematics(model, q, tool);
  const wc = f.origins[4]; // wrist centre (J5 origin; J4/J5/J6 axes intersect there)
  const shoulderDist = Math.hypot(wc[0], wc[1]);
  const upper = normalize(sub(f.origins[2], f.origins[1]));
  const fore = normalize(sub(wc, f.origins[2]));
  const ang = Math.acos(Math.max(-1, Math.min(1, dot(upper, fore))));
  // stretched if angle ~ 0, folded if ~ pi
  const elbowAngleDeg = (Math.min(ang, Math.PI - ang) * 180) / Math.PI;
  const wristAngleDeg = Math.abs((q[4] * 180) / Math.PI);
  return {
    wrist: wristAngleDeg < 3,
    shoulder: shoulderDist < 0.08,
    elbow: elbowAngleDeg < 3,
    wristAngleDeg,
    shoulderDist,
    elbowAngleDeg,
    detJ: determinant(jacobian(model, q, tool, f)),
  };
}

export const withinLimits = (model: RobotModel, q: number[], tol = 1e-9) =>
  q.every((v, i) => v >= model.joints[i].limits[0] - tol && v <= model.joints[i].limits[1] + tol);

export const clampToLimits = (model: RobotModel, q: number[]) =>
  q.map((v, i) => Math.min(model.joints[i].limits[1], Math.max(model.joints[i].limits[0], v)));

/** World points of all collision capsules for configuration (used by collision + rendering). */
export function linkWorldPoint(fk: FKResult, link: number, local: Vec3): Vec3 {
  return tApply(fk.frames[link], local);
}

export const rotOf = (t: Transform): Mat3 => t.R;
export const tcpSpeed = (v: Vec3) => norm(v);
