import { Mat3, Vec3, add, cross, mulMM, mulMV, scale, sub, transpose, dot } from '../math/linalg';
import { LinkInertia, PayloadSpec, RobotModel, ToolSpec, combinedLink6 } from '../robot/model';
import { FKResult, forwardKinematics, jacobian } from '../robot/kinematics';

/**
 * Rigid-body inverse dynamics via the Recursive Newton–Euler Algorithm (RNEA),
 * formulated in the world frame (all vectors world-expressed, moments about joint origins).
 *
 *   tau = M(q) qdd + C(q, qd) qd + g(q) + tau_friction + armature * qdd - J^T F_ext
 *
 * Model assumptions (documented in docs/MODEL.md):
 *  - rigid links, ideal revolute joints, no elasticity in gears
 *  - tool + payload are rigidly lumped into link 6
 *  - friction: viscous + smoothed Coulomb (tanh), per joint, example coefficients
 *  - reflected rotor inertia ("armature") is added on the diagonal
 *
 * Reference: Craig, J. J. Introduction to Robotics, Ch. 6; Siciliano et al., Robotics, Ch. 7.
 */

export interface DynamicsParams {
  model: RobotModel;
  tool: ToolSpec;
  payload: PayloadSpec;
  gravity: number; // m/s^2, positive magnitude, acting in -Z
  frictionScale: number; // multiplier on viscous + coulomb coefficients
  /** External force acting ON the robot at the TCP (world frame) [N]. */
  externalForce: Vec3;
}

export interface DynamicsOptions {
  gravity?: boolean;
  friction?: boolean;
  external?: boolean;
  armature?: boolean;
}

export interface Precomputed {
  links: LinkInertia[];
}

export function precompute(p: DynamicsParams): Precomputed {
  const links = p.model.joints.map((j) => j.link);
  links[5] = combinedLink6(p.model, p.tool, p.payload);
  return { links };
}

const worldInertia = (R: Mat3, I: Mat3) => mulMM(mulMM(R, I), transpose(R));

export function frictionTorque(p: DynamicsParams, i: number, qd: number): number {
  const j = p.model.joints[i];
  return p.frictionScale * (j.viscous * qd + j.coulomb * Math.tanh(qd / 0.02));
}

export function inverseDynamics(
  p: DynamicsParams,
  pre: Precomputed,
  q: number[],
  qd: number[],
  qdd: number[],
  opts: DynamicsOptions = {},
  fkIn?: FKResult,
): number[] {
  const useG = opts.gravity ?? true;
  const useF = opts.friction ?? true;
  const useExt = opts.external ?? true;
  const useArm = opts.armature ?? true;
  const n = p.model.joints.length;
  const fk = fkIn ?? forwardKinematics(p.model, q, p.tool);

  const F: Vec3[] = [], N: Vec3[] = [], rc: Vec3[] = [];
  let w: Vec3 = [0, 0, 0], al: Vec3 = [0, 0, 0];
  let a: Vec3 = [0, 0, useG ? p.gravity : 0]; // base acceleration trick
  let pPrev: Vec3 = [0, 0, 0];

  for (let i = 0; i < n; i++) {
    const z = fk.axes[i];
    const pi = fk.origins[i];
    const d = sub(pi, pPrev);
    a = add(add(a, cross(al, d)), cross(w, cross(w, d)));
    const wNew = add(w, scale(z, qd[i]));
    al = add(add(al, scale(z, qdd[i])), cross(w, scale(z, qd[i])));
    w = wNew;
    const L = pre.links[i];
    const r = mulMV(fk.frames[i].R, L.com);
    const ac = add(add(a, cross(al, r)), cross(w, cross(w, r)));
    const Iw = worldInertia(fk.frames[i].R, L.inertia);
    F.push(scale(ac, L.mass));
    N.push(add(mulMV(Iw, al), cross(w, mulMV(Iw, w))));
    rc.push(r);
    pPrev = pi;
  }

  const tau = new Array(n).fill(0);
  let f: Vec3 = [0, 0, 0], nn: Vec3 = [0, 0, 0];
  for (let i = n - 1; i >= 0; i--) {
    const dNext: Vec3 = i < n - 1 ? sub(fk.origins[i + 1], fk.origins[i]) : [0, 0, 0];
    const nNew = add(add(add(N[i], nn), cross(rc[i], F[i])), cross(dNext, f));
    f = add(F[i], f);
    nn = nNew;
    tau[i] = dot(nn, fk.axes[i]);
    if (useArm) tau[i] += p.model.joints[i].armature * qdd[i];
    if (useF) tau[i] += frictionTorque(p, i, qd[i]);
  }

  if (useExt && (p.externalForce[0] || p.externalForce[1] || p.externalForce[2])) {
    const J = jacobian(p.model, q, p.tool, fk);
    for (let i = 0; i < n; i++)
      tau[i] -= J[0][i] * p.externalForce[0] + J[1][i] * p.externalForce[1] + J[2][i] * p.externalForce[2];
  }
  return tau;
}

/** Static gravity torques g(q). */
export const gravityTorque = (p: DynamicsParams, pre: Precomputed, q: number[]) =>
  inverseDynamics(p, pre, q, q.map(() => 0), q.map(() => 0), { friction: false, external: false, armature: false });

/** Joint-space mass matrix M(q) (incl. armature), built column-wise with RNEA. */
export function massMatrix(p: DynamicsParams, pre: Precomputed, q: number[]): number[][] {
  const n = q.length;
  const fk = forwardKinematics(p.model, q, p.tool);
  const zero = new Array(n).fill(0);
  const M: number[][] = Array.from({ length: n }, () => new Array(n).fill(0));
  for (let k = 0; k < n; k++) {
    const e = zero.map((_, i) => (i === k ? 1 : 0));
    const c = inverseDynamics(p, pre, q, zero, e, { gravity: false, friction: false, external: false }, fk);
    for (let i = 0; i < n; i++) M[i][k] = c[i];
  }
  return M;
}

/** Potential energy (for verification tests): U = sum m_i g z_ci. */
export function potentialEnergy(p: DynamicsParams, pre: Precomputed, q: number[]): number {
  const fk = forwardKinematics(p.model, q, p.tool);
  let U = 0;
  for (let i = 0; i < q.length; i++) {
    const c = add(mulMV(fk.frames[i].R, pre.links[i].com), fk.frames[i].p);
    U += pre.links[i].mass * p.gravity * c[2];
  }
  return U;
}
