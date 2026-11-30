import { describe, expect, it } from 'vitest';
import { createDefaultRobot, defaultTool, defaultPayload, combineBodies, diagInertia } from '../src/core/robot/model';
import { DynamicsParams, gravityTorque, inverseDynamics, massMatrix, potentialEnergy, precompute } from '../src/core/dynamics/rnea';
import { forwardKinematics, jacobian } from '../src/core/robot/kinematics';
import { mulberry32, DEG } from '../src/core/math/linalg';

const params = (payloadMass = 5, ext: [number, number, number] = [0, 0, 0]): DynamicsParams => ({
  model: createDefaultRobot(),
  tool: defaultTool(),
  payload: { ...defaultPayload(), mass: payloadMass },
  gravity: 9.81,
  frictionScale: 1,
  externalForce: ext,
});

const randomQ = (rnd: () => number) => createDefaultRobot().joints.map((j) => j.limits[0] * 0.8 + rnd() * (j.limits[1] - j.limits[0]) * 0.8);

describe('RNEA inverse dynamics', () => {
  it('gravity torque equals the gradient of potential energy (g = dU/dq)', () => {
    const p = params();
    const pre = precompute(p);
    const rnd = mulberry32(3);
    for (let t = 0; t < 8; t++) {
      const q = randomQ(rnd);
      const g = gravityTorque(p, pre, q);
      for (let k = 0; k < 6; k++) {
        const h = 1e-6;
        const qp = [...q]; qp[k] += h;
        const qm = [...q]; qm[k] -= h;
        const dU = (potentialEnergy(p, pre, qp) - potentialEnergy(p, pre, qm)) / (2 * h);
        expect(g[k]).toBeCloseTo(dU, 4);
      }
    }
  });

  it('mass matrix is symmetric and positive definite', () => {
    const p = params();
    const pre = precompute(p);
    const rnd = mulberry32(5);
    for (let t = 0; t < 5; t++) {
      const M = massMatrix(p, pre, randomQ(rnd));
      for (let i = 0; i < 6; i++) for (let j = 0; j < 6; j++) expect(M[i][j]).toBeCloseTo(M[j][i], 8);
      // Cholesky succeeds <=> SPD
      const L = M.map((r) => r.map(() => 0));
      for (let i = 0; i < 6; i++)
        for (let j = 0; j <= i; j++) {
          let s = M[i][j];
          for (let k = 0; k < j; k++) s -= L[i][k] * L[j][k];
          if (i === j) { expect(s).toBeGreaterThan(0); L[i][j] = Math.sqrt(s); }
          else L[i][j] = s / L[j][j];
        }
    }
  });

  it('kinetic energy rate equals mechanical power: qd·(M qdd + C qd) = d/dt(½ qd^T M qd)', () => {
    // Passivity property: qd^T (tau - g) = d/dt (½ qd^T M qd) for friction-free motion
    const p = { ...params(), frictionScale: 0 };
    const pre = precompute(p);
    const rnd = mulberry32(9);
    const q = randomQ(rnd);
    const qd = q.map(() => (rnd() - 0.5) * 2);
    const qdd = q.map(() => (rnd() - 0.5) * 4);
    const tau = inverseDynamics(p, pre, q, qd, qdd, { gravity: false, friction: false, external: false });
    const power = tau.reduce((s, v, k) => s + v * qd[k], 0);
    const KE = (qq: number[], vv: number[]) => {
      const M = massMatrix(p, pre, qq);
      return 0.5 * vv.reduce((s, vi, i) => s + vi * M[i].reduce((a, mij, j) => a + mij * vv[j], 0), 0);
    };
    const h = 1e-5;
    const qp = q.map((v, k) => v + qd[k] * h), qm = q.map((v, k) => v - qd[k] * h);
    const vp = qd.map((v, k) => v + qdd[k] * h), vm = qd.map((v, k) => v - qdd[k] * h);
    const dKE = (KE(qp, vp) - KE(qm, vm)) / (2 * h);
    expect(power).toBeCloseTo(dKE, 3);
  });

  it('a payload increase changes static J2 torque by exactly Δm·g·(horizontal lever arm)', () => {
    const q = [0, 30 * DEG, 10 * DEG, 0, 50 * DEG, 0];
    const p0 = params(0), p1 = params(10);
    const g0 = gravityTorque(p0, precompute(p0), q);
    const g1 = gravityTorque(p1, precompute(p1), q);
    // payload COM in world:
    const fk = forwardKinematics(p1.model, q, p1.tool);
    const c = fk.tcp.R;
    const com = [0, 1, 2].map((r) => fk.tcp.p[r] + c[r * 3] * p1.payload.com[0] + c[r * 3 + 1] * p1.payload.com[1] + c[r * 3 + 2] * p1.payload.com[2]);
    const lever = com[0] - fk.origins[1][0]; // J2 axis is world y here (q1 = 0)
    // positive J2 rotation tilts the arm forward (down); the motor must hold against gravity,
    // hence the holding torque is negative for a load in front of the axis
    expect(g1[1] - g0[1]).toBeCloseTo(-10 * 9.81 * lever, 6);
  });

  it('external TCP force maps through J^T', () => {
    const q = [10 * DEG, 20 * DEG, 30 * DEG, 5 * DEG, 40 * DEG, 0];
    const F: [number, number, number] = [0, 0, -200];
    const pA = params(5), pB = params(5, F);
    const a = gravityTorque(pA, precompute(pA), q);
    const tB = inverseDynamics(pB, precompute(pB), q, q.map(() => 0), q.map(() => 0), { friction: false, armature: false });
    const J = jacobian(pA.model, q, pA.tool);
    for (let k = 0; k < 6; k++) expect(tB[k] - a[k]).toBeCloseTo(-(J[2][k] * F[2]), 8);
  });

  it('combineBodies applies the parallel axis theorem', () => {
    const b = combineBodies([
      { mass: 1, com: [1, 0, 0], inertia: diagInertia(0, 0, 0) },
      { mass: 1, com: [-1, 0, 0], inertia: diagInertia(0, 0, 0) },
    ]);
    expect(b.mass).toBe(2);
    expect(b.com[0]).toBeCloseTo(0, 12);
    expect(b.inertia[4]).toBeCloseTo(2, 12); // Iyy = 2 * 1 * 1^2
    expect(b.inertia[0]).toBeCloseTo(0, 12);
  });
});
