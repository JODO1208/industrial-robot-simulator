import { describe, expect, it } from 'vitest';
import { createDefaultRobot, defaultTool, HOME_Q } from '../src/core/robot/model';
import { forwardKinematics, jacobian, withinLimits, clampToLimits, singularityInfo } from '../src/core/robot/kinematics';
import { solveIK, fallbackSeeds } from '../src/core/robot/ik';
import { DEG, fromABC, toABC, mulberry32, rotAngleBetween, norm, sub } from '../src/core/math/linalg';

const model = createDefaultRobot();
const tool = defaultTool();

describe('forward kinematics', () => {
  it('zero pose matches hand-computed TCP position', () => {
    // q = 0: upper arm vertical, forearm horizontal, tool along +x
    // x = a1 + d4 + d6 + tool = 0.15 + 0.72 + 0.09 + 0.2 ; z = d1 + a2 + a3 = 0.45 + 0.7 + 0.115
    const fk = forwardKinematics(model, [0, 0, 0, 0, 0, 0], tool);
    expect(fk.tcp.p[0]).toBeCloseTo(1.16, 9);
    expect(fk.tcp.p[1]).toBeCloseTo(0, 9);
    expect(fk.tcp.p[2]).toBeCloseTo(1.265, 9);
    // TCP z-axis = flange x-axis = world +x
    expect(fk.tcp.R[2]).toBeCloseTo(1, 9);
  });

  it('J1 rotates the TCP about the world z-axis', () => {
    const fk = forwardKinematics(model, [90 * DEG, 0, 0, 0, 0, 0], tool);
    expect(fk.tcp.p[0]).toBeCloseTo(0, 9);
    expect(fk.tcp.p[1]).toBeCloseTo(1.16, 9);
  });

  it('home pose points the tool down (J2 + J3 + J5 = 90°)', () => {
    const fk = forwardKinematics(model, HOME_Q, tool);
    const zAxis = [fk.tcp.R[2], fk.tcp.R[5], fk.tcp.R[8]];
    expect(zAxis[2]).toBeCloseTo(-1, 9);
  });

  it('geometric Jacobian equals numerical derivative of FK', () => {
    const rnd = mulberry32(1);
    for (let trial = 0; trial < 10; trial++) {
      const q = model.joints.map((j) => j.limits[0] + rnd() * (j.limits[1] - j.limits[0]));
      const J = jacobian(model, q, tool);
      const h = 1e-6;
      for (let k = 0; k < 6; k++) {
        const qp = [...q]; qp[k] += h;
        const qm = [...q]; qm[k] -= h;
        const pp = forwardKinematics(model, qp, tool).tcp.p;
        const pm = forwardKinematics(model, qm, tool).tcp.p;
        for (let r = 0; r < 3; r++) expect(J[r][k]).toBeCloseTo((pp[r] - pm[r]) / (2 * h), 5);
      }
    }
  });
});

describe('ABC orientation convention', () => {
  it('toABC inverts fromABC', () => {
    const R = fromABC(30 * DEG, -20 * DEG, 150 * DEG);
    const [a, b, c] = toABC(R);
    expect(rotAngleBetween(R, fromABC(a, b, c))).toBeLessThan(1e-9);
  });
});

describe('inverse kinematics', () => {
  it('round trip FK(IK(x)) = x for random reachable poses', () => {
    const rnd = mulberry32(42);
    let solved = 0;
    for (let trial = 0; trial < 40; trial++) {
      const qTrue = model.joints.map((j) => j.limits[0] * 0.7 + rnd() * (j.limits[1] - j.limits[0]) * 0.7);
      const target = forwardKinematics(model, qTrue, tool).tcp;
      // seed: perturbed true solution (as in path following) -> must converge
      const seed = qTrue.map((v) => v + (rnd() - 0.5) * 0.4);
      const r = solveIK(model, tool, target, seed, { extraSeeds: fallbackSeeds() });
      if (!r.ok) continue;
      solved++;
      const fk = forwardKinematics(model, r.q, tool).tcp;
      expect(norm(sub(fk.p, target.p))).toBeLessThan(1e-4);
      expect(rotAngleBetween(fk.R, target.R)).toBeLessThan(1e-3);
      expect(withinLimits(model, r.q)).toBe(true);
    }
    expect(solved).toBeGreaterThanOrEqual(36);
  });

  it('reports failure for an unreachable target', () => {
    const r = solveIK(model, tool, { p: [3, 0, 1], R: fromABC(0, 0, Math.PI) }, HOME_Q);
    expect(r.ok).toBe(false);
    expect(r.posErr).toBeGreaterThan(0.5);
  });
});

describe('joint limits', () => {
  it('detects and clamps limit violations', () => {
    const q = [200 * DEG, 0, 0, 0, 0, 0];
    expect(withinLimits(model, q)).toBe(false);
    const c = clampToLimits(model, q);
    expect(c[0]).toBeCloseTo(170 * DEG, 12);
    expect(withinLimits(model, c)).toBe(true);
  });

  it('flags wrist singularity at q5 = 0', () => {
    const s = singularityInfo(model, [0, 10 * DEG, 20 * DEG, 0, 0, 0], tool);
    expect(s.wrist).toBe(true);
    expect(Math.abs(s.detJ)).toBeLessThan(1e-9);
  });
});
