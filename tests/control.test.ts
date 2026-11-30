import { describe, expect, it } from 'vitest';
import { PIDGains, JointPlant, simulateLoop, stepMetrics, pdCharacteristics, tuneForInertia, PIDController } from '../src/core/control/pid';

const plant: JointPlant = { inertia: 2, damping: 0, coulomb: 0, torqueMax: 1e6, actuatorTc: 0 };
const gains = (g: Partial<PIDGains>): PIDGains => ({ kp: 0, ki: 0, kd: 0, tf: 0, derivativeOnMeasurement: true, antiWindup: true, ...g });

const step = (g: PIDGains, p: JointPlant, opts: { load?: number; dist?: { t: number; v: number }; duration?: number } = {}) =>
  simulateLoop({
    plant: p, gains: g, Ts: 0.0005, duration: opts.duration ?? 3,
    ref: (t) => ({ q: t >= 0 ? 1 : 0, qd: 0, qdd: 0 }),
    load: () => opts.load ?? 0,
    disturbance: (t) => (opts.dist && t >= opts.dist.t ? opts.dist.v : 0),
    q0: 0,
  });

describe('PID controller', () => {
  it('P-only output is Kp * e and saturates at uMax', () => {
    const c = new PIDController(gains({ kp: 10 }), 0.001, 5);
    expect(c.step(0.3, 0).u).toBeCloseTo(3, 12);
    expect(c.step(1, 0).u).toBe(5);
  });

  it('anti-windup limits the integrator during saturation', () => {
    const run = (aw: boolean) => {
      const c = new PIDController(gains({ kp: 1, ki: 50, antiWindup: aw }), 0.001, 1);
      for (let i = 0; i < 2000; i++) c.step(10, 0);
      return c.step(10, 10).I; // integral contribution when error vanishes
    };
    expect(run(true)).toBeLessThan(run(false) / 10);
  });
});

describe('closed loop step response', () => {
  it('PD on a pure inertia matches 2nd-order overshoot formula', () => {
    // J s^2 + Kd s + Kp: wn = sqrt(Kp/J), zeta = Kd / (2 sqrt(Kp J)); with derivative on
    // measurement there is no zero -> overshoot = exp(-zeta*pi/sqrt(1-zeta^2))
    const J = 2, kp = 800, zeta = 0.3;
    const kd = 2 * zeta * Math.sqrt(kp * J);
    const res = step(gains({ kp, kd }), { ...plant, inertia: J });
    const m = stepMetrics(res, 0, 1, null);
    const expected = 100 * Math.exp((-zeta * Math.PI) / Math.sqrt(1 - zeta * zeta));
    expect(m.overshootPct).toBeCloseTo(expected, 0);
    const ch = pdCharacteristics(J, 0, kp, kd);
    expect(ch.zeta).toBeCloseTo(zeta, 10);
    expect(ch.wn).toBeCloseTo(20, 10);
  });

  it('constant load: PD leaves steady-state error tau/Kp, PID removes it', () => {
    const load = 50, kp = 1000, kd = 80;
    const pd = stepMetrics(step(gains({ kp, kd }), plant, { load }), 0, 1, null);
    expect(pd.steadyStateError).toBeCloseTo(load / kp, 3);
    const pid = stepMetrics(step(gains({ kp, kd, ki: 2000 }), plant, { load, duration: 6 }), 0, 1, null);
    expect(pid.steadyStateError).toBeLessThan(1e-3);
  });

  it('higher inertia with fixed gains slows the response (larger rise time)', () => {
    const g = gains({ kp: 800, kd: 30 }); // both cases underdamped
    const a = stepMetrics(step(g, { ...plant, inertia: 1 }), 0, 1, null);
    const b = stepMetrics(step(g, { ...plant, inertia: 6 }), 0, 1, null);
    expect(b.riseTime!).toBeGreaterThan(a.riseTime!);
    expect(b.overshootPct).toBeGreaterThan(a.overshootPct); // lower damping ratio
  });

  it('disturbance rejection metrics are reported', () => {
    const res = step(gains({ kp: 1000, kd: 80, ki: 3000 }), plant, { dist: { t: 2, v: 100 }, duration: 5 });
    const m = stepMetrics(res, 0, 1, 2);
    expect(m.disturbancePeak!).toBeGreaterThan(0.01);
    expect(m.disturbanceRecovery).not.toBeNull();
  });

  it('pole-placement tuning yields the requested damping and bandwidth', () => {
    const J = 3, b = 2, wc = 30;
    const t = tuneForInertia(J, b, wc, 0.9);
    const ch = pdCharacteristics(J, b, t.kp, t.kd);
    expect(ch.wn).toBeCloseTo(wc, 10);
    expect(ch.zeta).toBeCloseTo(0.9, 10);
  });
});
