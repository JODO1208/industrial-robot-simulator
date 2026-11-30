import { Vec3, norm, sub, rotAngleBetween } from '../math/linalg';
import { HOME_Q } from '../robot/model';
import { fallbackSeeds, solveIK } from '../robot/ik';
import { forwardKinematics } from '../robot/kinematics';
import { PlannerType } from '../planning/planners';
import { ProfileType } from '../trajectory/profiles';
import { inverseDynamics, precompute } from '../dynamics/rnea';
import { checkConfiguration, expandObstacles } from '../collision/world';
import { evaluateSafety, overallLevel, SafetyEvent, SafetyLevel, worst } from '../safety/safety';
import { singularityInfo } from '../robot/kinematics';
import {
  ProgramSegment, Sample, Scenario, SimulationResult, computeMetrics, dynParams, poseOf, simulate,
} from '../sim/simulate';

/**
 * Robot program ("Ablauf"): a sequence of motion and gripper steps, similar to the
 * structure of industrial robot programs (PTP/LIN moves, gripper I/O, waits).
 *
 * Each move step starts exactly in the joint configuration in which the previous step
 * ended (no re-solving of the start IK → no configuration jumps between steps).
 * The payload is only part of the dynamic model between a "grip" and a "release" step.
 */

export type StepKind = 'move' | 'grip' | 'release' | 'wait';

export interface ProgramStep {
  id: string;
  name: string;
  kind: StepKind;
  enabled: boolean;
  // move
  planner: PlannerType;
  target: { p: Vec3; abc: Vec3 };
  viaPoints: Vec3[];
  /** Speed override of this step (scales v, a, j limits), 0..1 */
  speed: number;
  profile: ProfileType | null; // null = global profile
  /** Approach / joining move: safety-distance warnings suppressed (collisions still checked). */
  approach: boolean;
  // grip / release / wait
  duration: number; // s
}

export interface Program {
  home: { p: Vec3; abc: Vec3 };
  steps: ProgramStep[];
  /** Payload already in the gripper at program start */
  startCarrying: boolean;
  loop: boolean;
}

let idCounter = 1;
export const newStepId = () => `s${Date.now().toString(36)}${(idCounter++).toString(36)}`;

export function makeStep(kind: StepKind, patch: Partial<ProgramStep> = {}): ProgramStep {
  const base: ProgramStep = {
    id: newStepId(),
    name: kind === 'move' ? 'Bewegung' : kind === 'grip' ? 'Greifen' : kind === 'release' ? 'Ablegen' : 'Warten',
    kind,
    enabled: true,
    planner: 'ptp',
    target: { p: [0.6, -0.4, 1.1], abc: [0, 0, 180] },
    viaPoints: [],
    speed: 1,
    profile: null,
    approach: false,
    duration: kind === 'wait' ? 1 : 0.4,
  };
  return { ...base, ...patch };
}

const mv = (name: string, planner: PlannerType, p: Vec3, extra: Partial<ProgramStep> = {}) =>
  makeStep('move', { name, planner, target: { p, abc: [0, 0, 180] }, ...extra });

/** Machine-tending cycle for the default cell (pick from table, load machine, return). */
export function defaultProgram(): Program {
  return {
    home: { p: [0.55, -0.45, 1.2], abc: [0, 0, 180] },
    startCarrying: false,
    loop: false,
    steps: [
      mv('Vorposition Tisch', 'ptp', [0.15, -0.95, 0.97]),
      mv('Zum Werkstück', 'lin', [0.15, -0.95, 0.83], { speed: 0.3, approach: true }),
      makeStep('grip', { name: 'Greifer schließen', duration: 0.4 }),
      mv('Anheben', 'lin', [0.15, -0.95, 0.97], { speed: 0.5, approach: true }),
      mv('Zur Maschine', 'rrt', [1.05, 0, 1.15]),
      mv('Einlegen', 'lin', [1.05, 0, 1.095], { speed: 0.25, approach: true }),
      makeStep('release', { name: 'Greifer öffnen', duration: 0.4 }),
      mv('Rückzug', 'lin', [1.05, 0, 1.18], { speed: 0.5, approach: true }),
      mv('Ausfahren → Grundstellung', 'rrt', [0.55, -0.45, 1.2]),
      makeStep('wait', { name: 'Bearbeitung abwarten', duration: 1.0 }),
    ],
  };
}

export const STEP_ICON: Record<StepKind, string> = { move: '➜', grip: '✊', release: '✋', wait: '⏱' };

/** Cache of simulated move steps (keyed by all inputs) – unchanged steps are not re-planned. */
export type StepCache = Map<string, SimulationResult>;

const cacheKey = (scn: Scenario) => {
  const { model: _m, ...rest } = scn; // model is constant during a session
  void _m;
  return JSON.stringify(rest);
};

function holdSamples(scn: Scenario, q: number[], t0: number, duration: number, carried: boolean, step: number): Sample[] {
  const dp = dynParams(scn);
  const pre = precompute(dp);
  const n = q.length;
  const zeros = new Array(n).fill(0);
  const fk = forwardKinematics(scn.model, q, scn.tool);
  const tau = inverseDynamics(dp, pre, q, zeros, zeros, { friction: false, armature: false }, fk);
  const world = expandObstacles(scn.obstacles);
  const rep = checkConfiguration(scn.model, scn.tool, scn.payload, q, world, { floor: scn.safety.floor, selfCollision: scn.safety.selfCollision, reportMargin: scn.safety.safetyDistance }, fk);
  const N = Math.max(1, Math.ceil(duration / scn.sampleDt));
  const out: Sample[] = [];
  for (let i = 1; i <= N; i++) {
    out.push({
      t: t0 + (duration * i) / N, s: 1, q: [...q], qd: [...zeros], qdd: [...zeros], qddd: [...zeros], tau: [...tau], tauGravity: [...tau],
      util: tau.map((v, k) => Math.abs(v) / scn.model.joints[k].torqueMax), power: [...zeros],
      tcp: fk.tcp.p, tcpR: fk.tcp.R, tcpVel: [0, 0, 0], tcpSpeed: 0, tcpAcc: 0,
      clearance: rep.minClearance, contact: rep.closest, level: 'ok', step, carried,
    });
  }
  return out;
}

const shiftEvent = (e: SafetyEvent, dt: number, stepLabel: string): SafetyEvent => ({
  ...e,
  id: `${stepLabel}:${e.id}`,
  tStart: e.tStart === null ? null : e.tStart + dt,
  tEnd: e.tEnd === null ? null : e.tEnd + dt,
  detail: `${e.detail} · Schritt ${stepLabel}`,
});

/** Simulate a complete program; returns one concatenated SimulationResult. */
export function simulateProgram(base: Scenario, prog: Program, cache?: StepCache): SimulationResult {
  const t0wall = typeof performance !== 'undefined' ? performance.now() : Date.now();
  const homePose = poseOf(prog.home.p, prog.home.abc);
  const ikHome = solveIK(base.model, base.tool, homePose, HOME_Q, { extraSeeds: fallbackSeeds() });
  const emptyPath = { planner: 'ptp' as PlannerType, ok: false, message: '', pieces: [], qGrid: [], tcpPolyline: [], cartesian: false, cartLength: 0, rotAngle: 0, viaPoints: [] as Vec3[], tree: [] as SimulationResult['path']['tree'], ikFailures: [] as Vec3[], stats: { planningMs: 0 } };
  const result: SimulationResult = {
    ok: true, status: 'ok', message: '', startQ: ikHome.q, goalQ: ikHome.q, startPose: homePose, goalPose: homePose,
    path: { ...emptyPath, ok: true, message: 'Ablauf' }, param: null, timed: null, torqueScaling: { factor: 1, iterations: 0 },
    samples: [], events: [], metrics: null, computeMs: 0, segments: [],
  };
  if (!ikHome.ok) {
    result.ok = false; result.status = 'invalid'; result.message = 'Grundstellung nicht erreichbar';
    result.events.push({ id: 'HOME', level: 'invalid', code: 'IK_START', title: 'Grundstellung nicht erreichbar', detail: 'Inverse Kinematik ohne Lösung für die Startpose des Ablaufs.', tStart: null, tEnd: null, position: homePose.p });
    result.computeMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0wall;
    return result;
  }

  let q = ikHome.q;
  let carried = prog.startCarrying;
  let t = 0;
  const samples: Sample[] = [];
  const events: SafetyEvent[] = [];
  const segments: ProgramSegment[] = [];
  let payloadEventSeen = false;
  let kMax = 1;
  const emptyPayload = { ...base.payload, mass: 0 };
  const steps = prog.steps.filter((s) => s.enabled);

  for (let i = 0; i < steps.length; i++) {
    const st = steps[i];
    const label = `${i + 1} „${st.name}“`;
    if (st.kind === 'move') {
      const scn: Scenario = {
        ...base,
        startQ: q,
        goal: { p: [...st.target.p] as Vec3, abc: [...st.target.abc] as Vec3 },
        planner: st.planner,
        viaPoints: st.planner === 'spline' ? st.viaPoints : [],
        payload: carried ? base.payload : emptyPayload,
        limits: {
          ...base.limits,
          profile: st.profile ?? base.limits.profile,
          velScale: base.limits.velScale * st.speed,
          accScale: base.limits.accScale * st.speed,
          jerkScale: base.limits.jerkScale * st.speed,
          tcpVmax: base.limits.tcpVmax * st.speed,
          tcpAmax: base.limits.tcpAmax * st.speed,
          desiredDuration: null,
        },
        safety: st.approach ? { ...base.safety, safetyDistance: 0 } : base.safety,
      };
      const key = cacheKey(scn);
      let r = cache?.get(key);
      if (!r) { r = simulate(scn); cache?.set(key, r); }
      // collect geometry for visualisation
      result.path.tree.push(...r.path.tree);
      result.path.viaPoints.push(...r.path.viaPoints);
      result.path.ikFailures.push(...r.path.ikFailures);
      for (const e of r.events) {
        if (e.code === 'PAYLOAD_OVER' || e.code === 'PAYLOAD_HIGH') { if (payloadEventSeen) continue; payloadEventSeen = true; events.push(e); continue; }
        events.push(shiftEvent(e, t, label));
      }
      const segStart = t;
      if (!r.samples.length || !r.path.ok) {
        segments.push({ stepId: st.id, index: i, name: st.name, kind: 'move', planner: st.planner, t0: t, t1: t, carried, status: 'invalid', message: r.message });
        result.ok = false;
        result.message = `Schritt ${label}: ${r.message}`;
        break;
      }
      const skipFirst = samples.length > 0 ? 1 : 0;
      for (let k = skipFirst; k < r.samples.length; k++) {
        const s = r.samples[k];
        samples.push({ ...s, t: s.t + t, step: i, carried });
      }
      t = samples[samples.length - 1].t;
      q = r.samples[r.samples.length - 1].q;
      kMax = Math.max(kMax, r.torqueScaling.factor);
      segments.push({ stepId: st.id, index: i, name: st.name, kind: 'move', planner: st.planner, t0: segStart, t1: t, carried, status: r.status, message: r.message });
    } else {
      if (st.kind === 'grip') carried = true;
      if (st.kind === 'release') carried = false;
      const scn = { ...base, payload: carried ? base.payload : emptyPayload, safety: { ...base.safety, safetyDistance: 0 } };
      if (!samples.length) {
        // program starts with a hold: provide the initial sample at t = 0
        samples.push(...holdSamples(scn, q, -scn.sampleDt, scn.sampleDt, carried, i).map((s) => ({ ...s, t: 0 })));
      }
      const hs = holdSamples(scn, q, t, Math.max(0.01, st.duration), carried, i);
      const safetyIn = hs.map((s) => ({
        t: s.t, q: s.q, qd: s.qd, util: s.util, utilStatic: s.util, tcp: s.tcp, tcpSpeed: 0, clearance: s.clearance, contact: s.contact,
        singular: singularityInfo(scn.model, s.q, scn.tool),
      }));
      const ev = evaluateSafety(scn.model, scn.safety, safetyIn, scn.payload, scn.tool);
      hs.forEach((s, k) => (s.level = ev.levels[k]));
      for (const e of ev.events) {
        if (e.code === 'PAYLOAD_OVER' || e.code === 'PAYLOAD_HIGH') continue;
        events.push({ ...e, id: `${label}:${e.id}`, detail: `${e.detail} · Schritt ${label}` });
      }
      const segStart = t;
      samples.push(...hs);
      t = samples[samples.length - 1].t;
      segments.push({ stepId: st.id, index: i, name: st.name, kind: st.kind, t0: segStart, t1: t, carried, status: ev.levels.reduce<SafetyLevel>((a, b) => worst(a, b), 'ok'), message: '' });
    }
  }

  // loop closure: a cyclic program should end where it starts
  if (prog.loop && samples.length) {
    const end = samples[samples.length - 1];
    const fkEnd = forwardKinematics(base.model, end.q, base.tool).tcp;
    const dp = norm(sub(fkEnd.p, homePose.p));
    const dr = rotAngleBetween(fkEnd.R, homePose.R);
    if (dp > 0.002 || dr > 0.01 || carried !== prog.startCarrying)
      events.push({ id: 'LOOP', level: 'warning', code: 'PLAN_FAILED', title: 'Zyklus nicht geschlossen', detail: `Endpose weicht von der Grundstellung ab (${(dp * 1000).toFixed(0)} mm)${carried !== prog.startCarrying ? ' bzw. Greiferzustand am Ende ≠ Anfang' : ''} – die Wiederholung springt.`, tStart: t, tEnd: t, position: fkEnd.p });
  }

  result.samples = samples;
  result.events = events;
  result.segments = segments;
  result.goalQ = q;
  result.torqueScaling = { factor: kMax, iterations: 0 };
  result.status = worst(overallLevel(events), result.ok ? 'ok' : 'invalid');
  result.ok = result.ok && result.status !== 'collision' && result.status !== 'invalid';
  result.metrics = samples.length > 1 ? computeMetrics(base, samples) : null;
  if (!result.message) result.message = `Ablauf mit ${steps.length} Schritten, Zykluszeit ${t.toFixed(2)} s`;
  result.computeMs = (typeof performance !== 'undefined' ? performance.now() : Date.now()) - t0wall;
  return result;
}
