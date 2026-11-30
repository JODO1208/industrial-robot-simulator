import { DEG, Mat3, Transform, Vec3, fromABC, norm, sub } from '../math/linalg';
import { HOME_Q, PayloadSpec, RobotModel, ToolSpec } from '../robot/model';
import { forwardKinematics, jacobian, singularityInfo } from '../robot/kinematics';
import { fallbackSeeds, solveIK } from '../robot/ik';
import { DynamicsParams, Precomputed, inverseDynamics, precompute } from '../dynamics/rnea';
import { GeometricPath, PlannerType, RRTOptions, planPath } from '../planning/planners';
import { MotionLimits, ParametrizeResult, TimedTrajectory, parametrize } from '../trajectory/parametrize';
import { ContactInfo, Obstacle, checkConfiguration, expandObstacles } from '../collision/world';
import { SafetyConfig, SafetyEvent, SafetyLevel, evaluateSafety, overallLevel, worst } from '../safety/safety';

/** Everything needed to plan + simulate one motion. Pure data (serialisable). */
export interface Scenario {
  model: RobotModel;
  tool: ToolSpec;
  payload: PayloadSpec;
  gravity: number;
  frictionScale: number;
  externalForce: Vec3;
  start: { p: Vec3; abc: Vec3 }; // m, deg
  goal: { p: Vec3; abc: Vec3 };
  viaPoints: Vec3[];
  obstacles: Obstacle[];
  planner: PlannerType;
  limits: MotionLimits;
  safety: SafetyConfig;
  /** Uniform dynamic time scaling so that |tau| <= tau_max (Hollerbach 1984). */
  dynamicScaling: boolean;
  rrt: RRTOptions;
  sampleDt: number;
  /** Optional exact start configuration (program steps continue from the previous end
   *  configuration instead of solving IK for the start pose). */
  startQ?: number[];
}

export interface Sample {
  t: number;
  s: number;
  q: number[];
  qd: number[];
  qdd: number[];
  qddd: number[];
  tau: number[];
  tauGravity: number[];
  util: number[]; // |tau| / tauMax
  power: number[]; // tau * qd [W]
  tcp: Vec3;
  tcpR: Mat3;
  tcpVel: Vec3;
  tcpSpeed: number;
  tcpAcc: number;
  clearance: number;
  contact: ContactInfo | null;
  level: SafetyLevel;
  /** Program mode: index of the program step this sample belongs to. */
  step?: number;
  /** Program mode: payload carried by the gripper at this sample. */
  carried?: boolean;
}

export interface JointStats {
  peak: number; // Nm (abs)
  mean: number; // Nm (mean of abs)
  rms: number; // Nm
  peakUtil: number;
  rmsUtil: number;
  peakVel: number; // rad/s
  peakAcc: number; // rad/s^2
}

export interface Metrics {
  duration: number;
  pathLength: number; // TCP [m]
  jointTravel: number; // sum |dq| [rad]
  maxTcpSpeed: number;
  maxTcpAcc: number;
  energy: number; // J (simplified electrical estimate)
  mechEnergy: number; // J positive mechanical work
  peakUtil: number;
  rmsUtil: number; // mean over joints of RMS utilisation
  maxJerkNorm: number; // max_j max |qddd| / jmax
  maxAccNorm: number;
  minClearance: number;
  joints: JointStats[];
}

export interface SimulationResult {
  ok: boolean; // executable (no invalid / collision)
  status: SafetyLevel;
  message: string;
  startQ: number[];
  goalQ: number[];
  startPose: Transform;
  goalPose: Transform;
  path: GeometricPath;
  param: ParametrizeResult | null;
  timed: TimedTrajectory | null;
  torqueScaling: { factor: number; iterations: number };
  samples: Sample[];
  events: SafetyEvent[];
  metrics: Metrics | null;
  computeMs: number;
  /** Program mode: time segments of the individual steps. */
  segments?: ProgramSegment[];
}

export interface ProgramSegment {
  stepId: string;
  index: number;
  name: string;
  kind: 'move' | 'grip' | 'release' | 'wait';
  planner?: PlannerType;
  t0: number;
  t1: number;
  carried: boolean;
  status: SafetyLevel;
  message: string;
}

export const poseOf = (p: Vec3, abcDeg: Vec3): Transform => ({ p: [...p] as Vec3, R: fromABC(abcDeg[0] * DEG, abcDeg[1] * DEG, abcDeg[2] * DEG) });

export const dynParams = (s: Scenario): DynamicsParams => ({
  model: s.model, tool: s.tool, payload: s.payload, gravity: s.gravity, frictionScale: s.frictionScale, externalForce: s.externalForce,
});

/** Electrical loss model (example): P_loss = c_j (tau/tau_max)^2 with c_j = 0.3 W/Nm * tau_max. */
export const lossCoefficient = (tauMax: number) => 0.3 * tauMax;

const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

export function solveStartGoal(scn: Scenario) {
  const goalPose = poseOf(scn.goal.p, scn.goal.abc);
  if (scn.startQ) {
    const startPose = forwardKinematics(scn.model, scn.startQ, scn.tool).tcp;
    const ikS = { q: [...scn.startQ], ok: true, posErr: 0, rotErr: 0, iterations: 0 };
    const ikG = solveIK(scn.model, scn.tool, goalPose, ikS.q, { extraSeeds: fallbackSeeds() });
    return { startPose, goalPose, ikS, ikG };
  }
  const startPose = poseOf(scn.start.p, scn.start.abc);
  const ikS = solveIK(scn.model, scn.tool, startPose, HOME_Q, { extraSeeds: fallbackSeeds() });
  const ikG = solveIK(scn.model, scn.tool, goalPose, ikS.q, { extraSeeds: fallbackSeeds() });
  return { startPose, goalPose, ikS, ikG };
}

/** Full pipeline: IK -> path planning -> time parametrisation -> dynamics -> safety. */
export function simulate(scn: Scenario, opts: { path?: GeometricPath } = {}): SimulationResult {
  const t0 = now();
  const { startPose, goalPose, ikS, ikG } = solveStartGoal(scn);
  const world = expandObstacles(scn.obstacles);
  const collisionOpts = { floor: scn.safety.floor, selfCollision: scn.safety.selfCollision, reportMargin: scn.safety.safetyDistance };

  const fail = (msg: string, ev: SafetyEvent, path?: GeometricPath): SimulationResult => ({
    ok: false, status: 'invalid', message: msg, startQ: ikS.q, goalQ: ikG.q, startPose, goalPose,
    path: path ?? { planner: scn.planner, ok: false, message: msg, pieces: [], qGrid: [], tcpPolyline: [], cartesian: false, cartLength: 0, rotAngle: 0, viaPoints: [], tree: [], ikFailures: [], stats: { planningMs: 0 } },
    param: null, timed: null, torqueScaling: { factor: 1, iterations: 0 }, samples: [], events: [ev], metrics: null, computeMs: now() - t0,
  });
  if (!ikS.ok) return fail('Startpose nicht erreichbar', { id: 'IK_START', level: 'invalid', code: 'IK_START', title: 'Startpose nicht erreichbar', detail: `Inverse Kinematik ohne Lösung (Restfehler ${(ikS.posErr * 1000).toFixed(1)} mm). Außerhalb Reichweite oder Gelenkgrenzen.`, tStart: null, tEnd: null, position: startPose.p });
  if (!ikG.ok) return fail('Zielpose nicht erreichbar', { id: 'IK_GOAL', level: 'invalid', code: 'IK_GOAL', title: 'Zielpose nicht erreichbar', detail: `Inverse Kinematik ohne Lösung (Restfehler ${(ikG.posErr * 1000).toFixed(1)} mm). Außerhalb Reichweite oder Gelenkgrenzen.`, tStart: null, tEnd: null, position: goalPose.p });

  const path = opts.path ?? planPath(scn.planner, {
    model: scn.model, tool: scn.tool, payload: scn.payload, startQ: ikS.q, goalQ: ikG.q, startPose, goalPose,
    viaPoints: scn.viaPoints, world, collision: collisionOpts, planningMargin: scn.safety.planningMargin, rrt: scn.rrt,
  });
  if (!path.ok || !path.pieces.length) {
    // keep partial geometry (e.g. RRT tree, IK failures) for visualisation
    const pos = path.ikFailures[0] ?? goalPose.p;
    return fail(path.message, { id: 'PLAN', level: 'invalid', code: 'PLAN_FAILED', title: 'Planung fehlgeschlagen', detail: path.message, tStart: null, tEnd: null, position: pos }, path);
  }

  const limits: MotionLimits = scn.safety.reducedSpeed ? { ...scn.limits, tcpVmax: Math.min(scn.limits.tcpVmax, scn.safety.reducedSpeedLimit) } : scn.limits;
  const capTcp = scn.safety.reducedSpeed || !path.cartesian;
  const tcpSpeedOf = capTcp
    ? (piece: number, s: number, sd: number) => {
        const [q, d1] = path.pieces[piece].eval(s);
        const J = jacobian(scn.model, q, scn.tool);
        const v: Vec3 = [0, 1, 2].map((r) => J[r].reduce((acc, x, k) => acc + x * d1[k] * sd, 0)) as Vec3;
        return norm(v);
      }
    : undefined;
  // For PTP/RRT the TCP speed cap only applies when reduced speed is active
  const param = parametrize(scn.model, path, limits, scn.safety.reducedSpeed ? tcpSpeedOf : undefined);
  let timed = param.timed;

  const dp = dynParams(scn);
  const pre = precompute(dp);
  let samples = sampleTrajectory(scn, timed, dp, pre);

  // ---- dynamic (torque) scaling
  let kTot = 1, iters = 0;
  if (scn.dynamicScaling) {
    for (; iters < 5; iters++) {
      const k = torqueScalingFactor(scn.model, samples);
      if (!isFinite(k) || k <= 1.002) break;
      kTot *= k;
      timed = timed.stretched(k);
      samples = sampleTrajectory(scn, timed, dp, pre);
    }
  }

  // ---- collision + safety per sample
  for (const s of samples) {
    const rep = checkConfiguration(scn.model, scn.tool, scn.payload, s.q, world, collisionOpts);
    s.clearance = rep.minClearance;
    s.contact = rep.closest;
  }
  const safetyIn = samples.map((s) => {
    const sg = singularityInfo(scn.model, s.q, scn.tool);
    return {
      t: s.t, q: s.q, qd: s.qd, util: s.util,
      utilStatic: s.tauGravity.map((g, k) => Math.abs(g) / scn.model.joints[k].torqueMax),
      tcp: s.tcp, tcpSpeed: s.tcpSpeed, clearance: s.clearance, contact: s.contact, singular: sg,
    };
  });
  const { levels, events } = evaluateSafety(scn.model, scn.safety, safetyIn, scn.payload, scn.tool);
  samples.forEach((s, i) => (s.level = levels[i]));
  if (param.requestedUnreachable)
    events.unshift({ id: 'DUR', level: 'warning', code: 'DURATION_UNREACHABLE', title: 'Vorgegebene Bewegungszeit nicht erreichbar', detail: `Minimal ${param.minDuration.toFixed(2)} s bei den aktuellen Grenzwerten – es wird die minimale Zeit verwendet.`, tStart: null, tEnd: null });
  const status = worst(overallLevel(events), 'ok');
  const metrics = computeMetrics(scn, samples);
  return {
    ok: status !== 'invalid' && status !== 'collision',
    status,
    message: path.message,
    startQ: ikS.q, goalQ: ikG.q, startPose, goalPose, path, param, timed,
    torqueScaling: { factor: kTot, iterations: iters },
    samples, events, metrics, computeMs: now() - t0,
  };
}

/** Sample the timed trajectory and evaluate kinematics + inverse dynamics. */
export function sampleTrajectory(scn: Scenario, timed: TimedTrajectory, dp: DynamicsParams, pre: Precomputed): Sample[] {
  const T = timed.duration;
  const N = Math.max(2, Math.ceil(T / scn.sampleDt));
  const dt = T / N;
  const out: Sample[] = [];
  const n = scn.model.joints.length;
  for (let i = 0; i <= N; i++) {
    const t = i * dt;
    const { q, qd, qdd, s: sGlobal } = timed.evaluate(t);
    const fk = forwardKinematics(scn.model, q, scn.tool);
    const J = jacobian(scn.model, q, scn.tool, fk);
    const tcpVel: Vec3 = [0, 1, 2].map((r) => J[r].reduce((s, x, k) => s + x * qd[k], 0)) as Vec3;
    const tau = inverseDynamics(dp, pre, q, qd, qdd, {}, fk);
    // static holding torque: gravity + external process force (no velocity/inertia terms)
    const zeros = new Array(n).fill(0);
    const tauGravity = inverseDynamics(dp, pre, q, zeros, zeros, { friction: false, armature: false }, fk);
    out.push({
      t, s: sGlobal, q, qd, qdd, qddd: new Array(n).fill(0), tau, tauGravity,
      util: tau.map((v, k) => Math.abs(v) / scn.model.joints[k].torqueMax),
      power: tau.map((v, k) => v * qd[k]),
      tcp: fk.tcp.p, tcpR: fk.tcp.R, tcpVel, tcpSpeed: norm(tcpVel), tcpAcc: 0,
      clearance: Infinity, contact: null, level: 'ok',
    });
  }
  // finite differences for jerk and TCP acceleration (central)
  for (let i = 0; i < out.length; i++) {
    const a = out[Math.max(0, i - 1)], b = out[Math.min(out.length - 1, i + 1)];
    const h = b.t - a.t || dt;
    out[i].qddd = out[i].qdd.map((_, k) => (b.qdd[k] - a.qdd[k]) / h);
    out[i].tcpAcc = norm(sub(b.tcpVel, a.tcpVel)) / h;
  }
  return out;
}

/**
 * Uniform dynamic time scaling (Hollerbach, 1984): for t' = k t
 *   tau_k = g + (tau - g) / k^2      (Coriolis/centrifugal and inertial terms scale with 1/k^2)
 * Find the smallest k >= 1 with |tau_k| <= tau_max for all joints and samples.
 * Friction (viscous ~1/k) is treated approximately; the caller iterates to converge.
 * Returns Infinity if gravity alone exceeds the limit (static overload).
 */
export function torqueScalingFactor(model: RobotModel, samples: Sample[]): number {
  let xmin = 1; // x = 1/k^2
  for (const s of samples) {
    for (let k = 0; k < s.tau.length; k++) {
      const tm = model.joints[k].torqueMax;
      const g = s.tauGravity[k];
      if (Math.abs(g) > tm) return Infinity;
      const d = s.tau[k] - g;
      if (Math.abs(s.tau[k]) <= tm) continue;
      const x = d > 0 ? (tm - g) / d : (tm + g) / -d;
      xmin = Math.min(xmin, Math.max(x, 1e-4));
    }
  }
  return 1 / Math.sqrt(xmin);
}

export function computeMetrics(scn: Scenario, samples: Sample[]): Metrics {
  const n = scn.model.joints.length;
  const T = samples[samples.length - 1].t;
  let pathLength = 0, jointTravel = 0, energyMech = 0, energyLoss = 0;
  let maxV = 0, maxA = 0, maxJn = 0, maxAn = 0, minC = Infinity;
  const sumAbs = new Array(n).fill(0), sumSq = new Array(n).fill(0), peak = new Array(n).fill(0), pv = new Array(n).fill(0), pa = new Array(n).fill(0);
  for (let i = 0; i < samples.length; i++) {
    const s = samples[i];
    const dt = i > 0 ? s.t - samples[i - 1].t : 0;
    if (i > 0) {
      pathLength += norm(sub(s.tcp, samples[i - 1].tcp));
      jointTravel += s.q.reduce((acc, v, k) => acc + Math.abs(v - samples[i - 1].q[k]), 0);
    }
    maxV = Math.max(maxV, s.tcpSpeed);
    maxA = Math.max(maxA, s.tcpAcc);
    minC = Math.min(minC, s.clearance);
    for (let k = 0; k < n; k++) {
      const jn = scn.model.joints[k];
      const a = Math.abs(s.tau[k]);
      sumAbs[k] += a * dt;
      sumSq[k] += a * a * dt;
      peak[k] = Math.max(peak[k], a);
      pv[k] = Math.max(pv[k], Math.abs(s.qd[k]));
      pa[k] = Math.max(pa[k], Math.abs(s.qdd[k]));
      maxJn = Math.max(maxJn, Math.abs(s.qddd[k]) / jn.jmax);
      maxAn = Math.max(maxAn, Math.abs(s.qdd[k]) / jn.amax);
      energyMech += Math.max(0, s.power[k]) * dt;
      energyLoss += lossCoefficient(jn.torqueMax) * (a / jn.torqueMax) ** 2 * dt;
    }
  }
  const joints: JointStats[] = scn.model.joints.map((jn, k) => {
    const rms = T > 0 ? Math.sqrt(sumSq[k] / T) : 0;
    return { peak: peak[k], mean: T > 0 ? sumAbs[k] / T : 0, rms, peakUtil: peak[k] / jn.torqueMax, rmsUtil: rms / jn.torqueMax, peakVel: pv[k], peakAcc: pa[k] };
  });
  return {
    duration: T, pathLength, jointTravel, maxTcpSpeed: maxV, maxTcpAcc: maxA,
    energy: energyMech + energyLoss, mechEnergy: energyMech,
    peakUtil: Math.max(...joints.map((j) => j.peakUtil)),
    rmsUtil: joints.reduce((s, j) => s + j.rmsUtil, 0) / n,
    maxJerkNorm: maxJn, maxAccNorm: maxAn, minClearance: minC, joints,
  };
}

/** Linear interpolation of a sample at arbitrary time (for playback between samples). */
export function sampleAt(samples: Sample[], t: number): { i: number; f: number } {
  if (!samples.length) return { i: 0, f: 0 };
  if (samples.length === 1) return { i: 0, f: 0 };
  const tt = Math.min(samples[samples.length - 1].t, Math.max(samples[0].t, t));
  // binary search (sample spacing is not uniform when program segments are concatenated)
  let lo = 0, hi = samples.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (samples[m].t <= tt) lo = m; else hi = m; }
  const span = samples[hi].t - samples[lo].t;
  return { i: lo, f: span > 1e-12 ? (tt - samples[lo].t) / span : 0 };
}

export const lerpArr = (a: number[], b: number[], f: number) => a.map((v, k) => v + (b[k] - v) * f);
export const tcpOfQ = (scn: Scenario, q: number[]) => forwardKinematics(scn.model, q, scn.tool).tcp;
