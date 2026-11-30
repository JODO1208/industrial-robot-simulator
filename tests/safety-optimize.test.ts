import { describe, expect, it } from 'vitest';
import { defaultScenario } from '../src/core/sim/defaults';
import { simulate, torqueScalingFactor, Sample } from '../src/core/sim/simulate';
import { scoreCandidates, Weights, Criterion, CRITERIA } from '../src/core/optimize/optimize';
import { evaluateSafety, defaultSafety } from '../src/core/safety/safety';
import { createDefaultRobot, defaultPayload, defaultTool, HOME_Q } from '../src/core/robot/model';
import { DEG } from '../src/core/math/linalg';

describe('payload influence (full pipeline)', () => {
  it('heavier payload increases peak torque of J2/J3 and energy', () => {
    const base = { ...defaultScenario(), planner: 'ptp' as const, obstacles: [], dynamicScaling: false };
    const light = simulate({ ...base, payload: { ...base.payload, mass: 0 } });
    const heavy = simulate({ ...base, payload: { ...base.payload, mass: 20 } });
    expect(heavy.metrics!.joints[1].peak).toBeGreaterThan(light.metrics!.joints[1].peak);
    expect(heavy.metrics!.joints[2].peak).toBeGreaterThan(light.metrics!.joints[2].peak);
    expect(heavy.metrics!.energy).toBeGreaterThan(light.metrics!.energy);
    // kinematics unchanged without dynamic scaling
    expect(heavy.metrics!.duration).toBeCloseTo(light.metrics!.duration, 9);
  });

  it('dynamic time scaling removes torque overload by slowing down', () => {
    const base = defaultScenario();
    const scn = { ...base, planner: 'ptp' as const, obstacles: [], payload: { ...base.payload, mass: 20 }, limits: { ...base.limits, velScale: 1, accScale: 1, jerkScale: 1 } };
    // make the move aggressive: amplify joint acceleration limits
    scn.model = { ...scn.model, joints: scn.model.joints.map((j) => ({ ...j, amax: j.amax * 6, jmax: j.jmax * 20 })) };
    const off = simulate({ ...scn, dynamicScaling: false });
    const on = simulate({ ...scn, dynamicScaling: true });
    expect(off.metrics!.peakUtil).toBeGreaterThan(1);
    expect(on.metrics!.peakUtil).toBeLessThanOrEqual(1.02);
    expect(on.metrics!.duration).toBeGreaterThan(off.metrics!.duration);
  });

  it('torque scaling factor formula: tau_k = g + (tau - g)/k^2', () => {
    const model = createDefaultRobot();
    const s = { tau: [0, 2 * model.joints[1].torqueMax, 0, 0, 0, 0], tauGravity: [0, 0.5 * model.joints[1].torqueMax, 0, 0, 0, 0] } as unknown as Sample;
    const k = torqueScalingFactor(model, [s]);
    // g + (tau-g)/k^2 = tmax -> 0.5 + 1.5/k^2 = 1 -> k = sqrt(3)
    expect(k).toBeCloseTo(Math.sqrt(3), 10);
  });
});

describe('safety evaluation', () => {
  const model = createDefaultRobot();
  const base = { t: 0, q: HOME_Q, qd: [0, 0, 0, 0, 0, 0], util: [0, 0, 0, 0, 0, 0], utilStatic: [0, 0, 0, 0, 0, 0], tcp: [0.5, 0, 0.5] as [number, number, number], tcpSpeed: 0, clearance: 1, contact: null, singular: { wrist: false, shoulder: false, elbow: false } };

  it('classifies normal, warning, critical, collision', () => {
    const cfg = defaultSafety();
    const samples = [
      { ...base, t: 0 },
      { ...base, t: 0.1, util: [0, 0.9, 0, 0, 0, 0] },
      { ...base, t: 0.2, util: [0, 1.2, 0, 0, 0, 0] },
      { ...base, t: 0.3, contact: { part: 'Glied 4', target: 'Box', kind: 'obstacle' as const, distance: -0.01, pRobot: [0, 0, 0] as [number, number, number], pOther: [0, 0, 0] as [number, number, number] } },
    ];
    const { levels, events } = evaluateSafety(model, cfg, samples, defaultPayload(), defaultTool());
    expect(levels).toEqual(['ok', 'warning', 'critical', 'collision']);
    expect(events.map((e) => e.code)).toEqual(expect.arrayContaining(['TORQUE_HIGH', 'TORQUE_OVERLOAD', 'COLLISION']));
  });

  it('joint limit violation makes the trajectory invalid; reduced speed is checked', () => {
    const cfg = { ...defaultSafety(), reducedSpeed: true };
    const samples = [{ ...base, q: [175 * DEG, 0, 0, 0, 40 * DEG, 0] }, { ...base, t: 0.1, tcpSpeed: 0.4 }];
    const { levels, events } = evaluateSafety(model, cfg, samples, defaultPayload(), defaultTool());
    expect(levels[0]).toBe('invalid');
    expect(levels[1]).toBe('critical');
    expect(events.some((e) => e.code === 'TCP_SPEED')).toBe(true);
  });

  it('payload above rated load is flagged', () => {
    const { events } = evaluateSafety(model, defaultSafety(), [base], { ...defaultPayload(), mass: 30 }, defaultTool());
    expect(events[0].code).toBe('PAYLOAD_OVER');
  });

  it('reduced speed mode caps TCP speed in the planned trajectory', () => {
    const scn = defaultScenario();
    const r = simulate({ ...scn, planner: 'lin', obstacles: [], safety: { ...scn.safety, reducedSpeed: true } });
    expect(Math.max(...r.samples.map((s) => s.tcpSpeed))).toBeLessThanOrEqual(0.25 * 1.01);
  });
});

describe('multi-criteria scoring', () => {
  const mk = (id: string, v: Partial<Record<Criterion, number>>, feasible = true) => ({
    id, label: id, planner: 'ptp' as const, profile: 'scurve' as const, speed: 1, margin: 0, result: {} as never, feasible, penalised: false,
    values: { time: 1, energy: 1, load: 1, accel: 1, jerk: 1, safety: 0, ...v } as Record<Criterion, number>,
  });
  const w = (o: Partial<Weights>): Weights => ({ time: 0, energy: 0, load: 0, accel: 0, jerk: 0, safety: 0, ...o });

  it('weights select the expected candidate', () => {
    const cands = [mk('fast', { time: 1, energy: 10 }), mk('eco', { time: 3, energy: 2 }), mk('mid', { time: 2, energy: 6 })];
    expect(scoreCandidates(cands, w({ time: 1 }), false)[0].id).toBe('fast');
    expect(scoreCandidates(cands, w({ energy: 1 }), false)[0].id).toBe('eco');
  });

  it('infeasible candidates are never selected and min-max normalisation is applied', () => {
    const cands = [mk('crash', { time: 0.1 }, false), mk('a', { time: 2 }), mk('b', { time: 4 })];
    const r = scoreCandidates(cands, w({ time: 1 }), false);
    expect(r[0].id).toBe('a');
    expect(r.find((c) => c.id === 'b')!.normalized.time).toBeCloseTo(1, 12);
    expect(r.find((c) => c.id === 'crash')!.score).toBe(Infinity);
  });

  it('flags Pareto-optimal candidates', () => {
    const cands = [mk('a', { time: 1, energy: 3 }), mk('b', { time: 3, energy: 1 }), mk('dominated', { time: 3, energy: 3 })];
    const r = scoreCandidates(cands, w({ time: 0.5, energy: 0.5 }), false);
    expect(r.find((c) => c.id === 'a')!.pareto).toBe(true);
    expect(r.find((c) => c.id === 'b')!.pareto).toBe(true);
    expect(r.find((c) => c.id === 'dominated')!.pareto).toBe(false);
    expect(CRITERIA).toHaveLength(6);
  });
});
