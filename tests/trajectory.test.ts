import { describe, expect, it } from 'vitest';
import { makeProfile, ProfileType, stretchProfile } from '../src/core/trajectory/profiles';
import { UniformCubicSpline, smoothCurveC2, resampleByArcLength } from '../src/core/trajectory/spline';
import { defaultScenario } from '../src/core/sim/defaults';
import { simulate } from '../src/core/sim/simulate';
import { norm, sub, cross } from '../src/core/math/linalg';

const lim = { v: 0.8, a: 2.0, j: 15 };

function scan(type: ProfileType, l = lim) {
  const p = makeProfile(type, l);
  let maxV = 0, maxA = 0, maxJ = 0, mono = true, prev = -1;
  const N = 4000;
  for (let i = 0; i <= N; i++) {
    const s = p.evaluate((p.duration * i) / N);
    maxV = Math.max(maxV, Math.abs(s.sd));
    maxA = Math.max(maxA, Math.abs(s.sdd));
    if (type !== 'trapezoid') maxJ = Math.max(maxJ, Math.abs(s.sddd));
    if (s.s < prev - 1e-12) mono = false;
    prev = s.s;
  }
  return { p, maxV, maxA, maxJ, mono };
}

describe('time-scaling profiles', () => {
  for (const type of ['scurve', 'trapezoid', 'quintic'] as ProfileType[]) {
    it(`${type}: rest-to-rest boundary conditions, monotone, within limits`, () => {
      const r = scan(type);
      const s0 = r.p.evaluate(0), s1 = r.p.evaluate(r.p.duration);
      expect(s0.s).toBe(0);
      expect(s1.s).toBe(1);
      expect(r.p.evaluate(r.p.duration * 0.999999).s).toBeCloseTo(1, 5);
      expect(r.mono).toBe(true);
      expect(r.maxV).toBeLessThanOrEqual(lim.v * 1.0001);
      expect(r.maxA).toBeLessThanOrEqual(lim.a * 1.0001);
      if (type !== 'trapezoid') expect(r.maxJ).toBeLessThanOrEqual(lim.j * 1.0001);
    });
  }

  it('scurve reaches vmax on long moves and matches analytic duration', () => {
    // h = 1, vmax*jmax >= amax^2  ->  Tj = a/j, Ta = Tj + v/a, Tv = h/v - Ta, T = 2Ta + Tv
    const l = { v: 0.5, a: 1, j: 10 };
    const p = makeProfile('scurve', l);
    const Tj = l.a / l.j, Ta = Tj + l.v / l.a, Tv = 1 / l.v - Ta;
    expect(p.duration).toBeCloseTo(2 * Ta + Tv, 10);
    expect(scan('scurve', l).maxV).toBeCloseTo(0.5, 6);
  });

  it('scurve short move does not reach amax (pure jerk phases)', () => {
    const l = { v: 100, a: 100, j: 1 };
    const p = makeProfile('scurve', l);
    // Tj = (h / (2 j))^(1/3), T = 4 Tj
    expect(p.duration).toBeCloseTo(4 * Math.cbrt(0.5), 10);
  });

  it('stretching by k scales velocity by 1/k and duration by k', () => {
    const p = makeProfile('quintic', lim);
    const q = stretchProfile(p, 2);
    expect(q.duration).toBeCloseTo(2 * p.duration, 12);
    expect(q.evaluate(q.duration / 2).sd).toBeCloseTo(p.evaluate(p.duration / 2).sd / 2, 12);
  });
});

describe('splines', () => {
  it('uniform cubic spline interpolates knots and reproduces linear data exactly', () => {
    const data = Array.from({ length: 11 }, (_, i) => [2 * (i / 10) + 1, -i / 10]);
    const sp = new UniformCubicSpline(data);
    const [v, d1, d2] = sp.eval(0.37);
    expect(v[0]).toBeCloseTo(1.74, 12);
    expect(d1[0]).toBeCloseTo(2, 10);
    expect(d2[0]).toBeCloseTo(0, 10);
  });

  it('C2 curve passes through all control points', () => {
    const pts = [[0, 0, 0], [1, 0, 0], [1, 1, 0], [2, 1, 1]];
    const c = smoothCurveC2(pts, 50);
    for (let i = 0; i < pts.length; i++) expect(norm(sub(c[i * 50] as never, pts[i] as never))).toBeLessThan(1e-12);
  });

  it('arc-length resampling yields equidistant points', () => {
    const poly = smoothCurveC2([[0, 0, 0], [1, 1, 0], [2, 0, 0]], 400);
    const { pts } = resampleByArcLength(poly, 21);
    const d = pts.slice(1).map((p, i) => norm(sub(p as never, pts[i] as never)));
    const mean = d.reduce((a, b) => a + b) / d.length;
    for (const x of d) expect(Math.abs(x - mean) / mean).toBeLessThan(0.01);
  });
});

describe('planned trajectories (full pipeline)', () => {
  it('LIN: TCP stays on the straight segment start -> goal', () => {
    const scn = { ...defaultScenario(), planner: 'lin' as const, obstacles: [] };
    const r = simulate(scn);
    expect(r.path.ok).toBe(true);
    const a = r.startPose.p, b = r.goalPose.p;
    const dir = sub(b, a);
    for (const s of r.samples) expect(norm(cross(sub(s.tcp, a), dir)) / norm(dir)).toBeLessThan(2e-4);
    const last = r.samples[r.samples.length - 1];
    expect(norm(sub(last.tcp, b))).toBeLessThan(1e-4);
  });

  it('joint velocities, accelerations and jerk respect the scaled limits', () => {
    for (const planner of ['ptp', 'lin'] as const) {
      const scn = { ...defaultScenario(), planner, obstacles: [], dynamicScaling: false };
      const r = simulate(scn);
      for (const s of r.samples)
        scn.model.joints.forEach((j, k) => {
          expect(Math.abs(s.qd[k])).toBeLessThanOrEqual(j.vmax * scn.limits.velScale * 1.01);
          expect(Math.abs(s.qdd[k])).toBeLessThanOrEqual(j.amax * scn.limits.accScale * 1.02);
        });
      expect(r.metrics!.maxJerkNorm).toBeLessThanOrEqual(scn.limits.jerkScale * 1.1);
    }
  });

  it('PTP synchronises all joints (common start and end time)', () => {
    const scn = { ...defaultScenario(), planner: 'ptp' as const, obstacles: [] };
    const r = simulate(scn);
    const last = r.samples[r.samples.length - 1];
    last.qd.forEach((v) => expect(Math.abs(v)).toBeLessThan(1e-6));
    last.q.forEach((v, k) => expect(v).toBeCloseTo(r.goalQ[k], 6));
    // joint-space straight line: (q - q0) parallel to (qg - q0)
    const mid = r.samples[Math.floor(r.samples.length / 2)].q;
    const ratio = mid.map((v, k) => (v - r.startQ[k]) / (r.goalQ[k] - r.startQ[k] || 1));
    const nz = ratio.filter((_, k) => Math.abs(r.goalQ[k] - r.startQ[k]) > 1e-3);
    for (const x of nz) expect(x).toBeCloseTo(nz[0], 6);
  });

  it('requested motion time is honoured when it is longer than the minimum', () => {
    const scn = defaultScenario();
    scn.planner = 'ptp'; scn.obstacles = []; scn.dynamicScaling = false;
    scn.limits = { ...scn.limits, desiredDuration: 4 };
    const r = simulate(scn);
    expect(r.metrics!.duration).toBeCloseTo(4, 6);
  });
});
