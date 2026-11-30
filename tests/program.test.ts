import { describe, expect, it } from 'vitest';
import { defaultScenario } from '../src/core/sim/defaults';
import { defaultProgram, makeStep, simulateProgram, StepCache } from '../src/core/program/program';
import { norm, sub } from '../src/core/math/linalg';

describe('robot program (Ablauf)', () => {
  const scn = defaultScenario();
  const prog = defaultProgram();
  const res = simulateProgram(scn, prog);

  it('default machine-tending cycle is executable and collision-free', () => {
    expect(res.ok).toBe(true);
    expect(res.segments!.length).toBe(prog.steps.length);
    for (const s of res.samples) expect(s.clearance).toBeGreaterThan(0);
  });

  it('time is continuous and monotone across steps; segments tile the cycle', () => {
    for (let i = 1; i < res.samples.length; i++) expect(res.samples[i].t).toBeGreaterThan(res.samples[i - 1].t);
    const seg = res.segments!;
    expect(seg[0].t0).toBe(0);
    for (let i = 1; i < seg.length; i++) expect(seg[i].t0).toBeCloseTo(seg[i - 1].t1, 9);
    expect(seg[seg.length - 1].t1).toBeCloseTo(res.samples[res.samples.length - 1].t, 9);
  });

  it('joint configuration is continuous between steps (no IK jumps)', () => {
    for (let i = 1; i < res.samples.length; i++) {
      const d = Math.max(...res.samples[i].q.map((v, k) => Math.abs(v - res.samples[i - 1].q[k])));
      expect(d).toBeLessThan(0.1);
    }
  });

  it('each move reaches its target pose', () => {
    for (const seg of res.segments!.filter((s) => s.kind === 'move')) {
      const step = prog.steps.find((s) => s.id === seg.stepId)!;
      const last = res.samples.filter((s) => s.t <= seg.t1 + 1e-9).pop()!;
      expect(norm(sub(last.tcp, step.target.p))).toBeLessThan(1e-3);
    }
  });

  it('payload is carried only between grip and release and raises the holding torque', () => {
    const seg = res.segments!;
    const grip = seg.find((s) => s.kind === 'grip')!;
    const release = seg.find((s) => s.kind === 'release')!;
    for (const s of res.samples) {
      const inside = s.t > grip.t0 + 1e-9 && s.t <= release.t0 + 1e-9;
      expect(s.carried).toBe(inside);
    }
    // same configuration before/after release: |static J2 torque| drops when the payload is released
    const beforeRelease = res.samples.filter((s) => s.t <= release.t0 + 1e-9).pop()!;
    const afterRelease = res.samples.filter((s) => s.t > release.t0 + 1e-9)[0];
    expect(Math.abs(afterRelease.tauGravity[1])).toBeLessThan(Math.abs(beforeRelease.tauGravity[1]));
  });

  it('unchanged steps are served from the cache', () => {
    const cache: StepCache = new Map();
    simulateProgram(scn, prog, cache);
    const n = cache.size;
    const p2 = { ...prog, steps: prog.steps.map((s, i) => (i === prog.steps.length - 1 ? { ...s, duration: 2 } : s)) };
    simulateProgram(scn, p2, cache);
    expect(cache.size).toBe(n); // only a wait step changed -> no new move planning
  });

  it('an unreachable step stops the program with an invalid status', () => {
    const bad = { ...prog, steps: [...prog.steps.slice(0, 2), makeStep('move', { name: 'zu weit', planner: 'ptp', target: { p: [3, 0, 1], abc: [0, 0, 180] } })] };
    const r = simulateProgram(scn, bad);
    expect(r.ok).toBe(false);
    expect(r.status).toBe('invalid');
    expect(r.segments!.length).toBe(3);
    expect(r.samples.length).toBeGreaterThan(0); // completed steps remain playable
  });

  it('loop closure is checked', () => {
    const open = { ...prog, loop: true, steps: prog.steps.slice(0, 4) };
    expect(simulateProgram(scn, open).events.some((e) => e.title === 'Zyklus nicht geschlossen')).toBe(true);
    expect(simulateProgram(scn, { ...prog, loop: true }).events.some((e) => e.title === 'Zyklus nicht geschlossen')).toBe(false);
  });
});
