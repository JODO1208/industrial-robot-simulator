import { Transform, mulMM, norm, rotLog, sub, transpose, solveLinear, DEG } from '../math/linalg';
import { RobotModel, ToolSpec, HOME_Q } from './model';
import { forwardKinematics, jacobian, clampToLimits } from './kinematics';

export interface IKOptions {
  maxIter?: number;
  posTol?: number; // m
  rotTol?: number; // rad
  /** Weight of orientation error relative to position error [m/rad]. */
  rotWeight?: number;
  /** Additional seeds tried if the primary seed fails. */
  extraSeeds?: number[][];
}

export interface IKResult {
  q: number[];
  ok: boolean;
  posErr: number;
  rotErr: number;
  iterations: number;
}

/**
 * Numerical inverse kinematics: damped least squares (Levenberg–Marquardt style)
 *   dq = J^T (J J^T + lambda^2 W)^-1 e
 * with adaptive damping and joint-limit clamping. Seeding with the previous configuration
 * keeps the solution on the same branch (elbow up/down, wrist flip) which is essential for
 * continuous Cartesian paths.
 *
 * Reference: Buss, S. R. (2004). Introduction to Inverse Kinematics with Jacobian Transpose,
 * Pseudoinverse and Damped Least Squares methods.
 */
export function solveIK(
  model: RobotModel,
  tool: ToolSpec,
  target: Transform,
  seed: number[],
  opts: IKOptions = {},
): IKResult {
  const seeds = [seed, ...(opts.extraSeeds ?? [])];
  let best: IKResult | null = null;
  for (const s of seeds) {
    const r = dlsFromSeed(model, tool, target, s, opts);
    r.q = wrapTowards(model, r.q, seed);
    if (r.ok) return r;
    if (!best || r.posErr + r.rotErr * 0.1 < best.posErr + best.rotErr * 0.1) best = r;
  }
  return best!;
}

/** Default fallback seeds covering common configurations. */
export const fallbackSeeds = (): number[][] => [
  HOME_Q,
  [0, 0, 0, 0, 90 * DEG, 0],
  [0, 40 * DEG, 10 * DEG, 0, 40 * DEG, 0],
  [0, -10 * DEG, 60 * DEG, 0, 40 * DEG, 0],
  [0, 30 * DEG, -30 * DEG, 0, 60 * DEG, 0],
];

function dlsFromSeed(model: RobotModel, tool: ToolSpec, target: Transform, seed: number[], opts: IKOptions): IKResult {
  const maxIter = opts.maxIter ?? 150;
  const posTol = opts.posTol ?? 1e-5;
  const rotTol = opts.rotTol ?? 1e-4;
  const w = opts.rotWeight ?? 0.5;
  let q = clampToLimits(model, seed);
  let lambda = 0.01;
  let posErr = Infinity, rotErr = Infinity;
  let it = 0;
  const errOf = (qq: number[]) => {
    const fk = forwardKinematics(model, qq, tool);
    const ep = sub(target.p, fk.tcp.p);
    const er = rotLog(mulMM(target.R, transpose(fk.tcp.R)));
    return { fk, ep, er, cost: norm(ep) ** 2 + (w * norm(er)) ** 2 };
  };
  let cur = errOf(q);
  for (it = 0; it < maxIter; it++) {
    posErr = norm(cur.ep);
    rotErr = norm(cur.er);
    if (posErr < posTol && rotErr < rotTol) return { q, ok: true, posErr, rotErr, iterations: it };
    const J = jacobian(model, q, tool, cur.fk);
    // weighted error and Jacobian (scale rotational rows)
    const e = [...cur.ep, ...cur.er.map((v) => v * w)];
    const Jw = J.map((row, r) => (r < 3 ? row : row.map((v) => v * w)));
    // A = J J^T + lambda^2 I
    const A = Jw.map((ri) => Jw.map((rj) => ri.reduce((s, v, k) => s + v * rj[k], 0)));
    for (let k = 0; k < 6; k++) A[k][k] += lambda * lambda;
    const y = solveLinear(A, e);
    if (!y) { lambda *= 4; continue; }
    let dq = q.map((_, c) => Jw.reduce((s, row, r) => s + row[c] * y[r], 0));
    const step = Math.hypot(...dq);
    const maxStep = 0.35;
    if (step > maxStep) dq = dq.map((v) => (v * maxStep) / step);
    const qn = clampToLimits(model, q.map((v, k) => v + dq[k]));
    const nxt = errOf(qn);
    if (nxt.cost < cur.cost) {
      q = qn; cur = nxt; lambda = Math.max(1e-4, lambda * 0.5);
    } else {
      lambda = Math.min(1, lambda * 3);
      if (lambda >= 1 && nxt.cost >= cur.cost) {
        // stuck (typically at a joint limit): accept anyway to escape, or stop
        if (it > maxIter / 2) break;
        q = qn; cur = nxt;
      }
    }
  }
  posErr = norm(cur.ep);
  rotErr = norm(cur.er);
  return { q, ok: posErr < posTol * 10 && rotErr < rotTol * 10, posErr, rotErr, iterations: it };
}

/**
 * Joints with a range > 360° have equivalent solutions q ± 2π. Pick the one closest to the
 * reference configuration (keeps J4/J6 from winding up).
 */
export function wrapTowards(model: RobotModel, q: number[], ref: number[]): number[] {
  return q.map((v, k) => {
    const [lo, hi] = model.joints[k].limits;
    let best = v;
    for (const c of [v - 2 * Math.PI, v + 2 * Math.PI, v - 4 * Math.PI, v + 4 * Math.PI]) {
      if (c >= lo && c <= hi && Math.abs(c - ref[k]) < Math.abs(best - ref[k])) best = c;
    }
    return best;
  });
}
