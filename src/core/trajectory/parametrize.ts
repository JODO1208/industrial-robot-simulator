import { RobotModel } from '../robot/model';
import { GeometricPath } from '../planning/planners';
import { ProfileType, TimeScaling, makeProfile, stretchProfile } from './profiles';
import { UniformCubicSpline } from './spline';

export interface MotionLimits {
  profile: ProfileType;
  velScale: number; // 0..1 of joint vmax ("override")
  accScale: number; // 0..1 of joint amax
  jerkScale: number; // 0..1 of joint jmax
  tcpVmax: number; // m/s (Cartesian paths, and global TCP speed cap)
  tcpAmax: number; // m/s^2
  tcpJmax: number; // m/s^3
  rotVmax: number; // rad/s TCP orientation speed (Cartesian paths)
  /** Requested motion time [s]; null = as fast as limits allow. */
  desiredDuration: number | null;
}

export interface TimedPiece {
  path: UniformCubicSpline;
  scaling: TimeScaling;
  t0: number;
}

export interface TimedState {
  q: number[];
  qd: number[];
  qdd: number[];
  /** Global path progress 0..1 (piece index + local s, normalised). */
  s: number;
  piece: number;
}

/**
 * A trajectory made of one or more path pieces, each with its own rest-to-rest time scaling.
 * Pieces meet with zero velocity ("exact stop" at intermediate waypoints).
 */
export class TimedTrajectory {
  readonly duration: number;
  constructor(readonly pieces: TimedPiece[]) {
    let t = 0;
    for (const p of pieces) { p.t0 = t; t += p.scaling.duration; }
    this.duration = t;
  }
  evaluate(t: number): TimedState {
    let k = this.pieces.length - 1;
    for (let i = 0; i < this.pieces.length; i++) if (t < this.pieces[i].t0 + this.pieces[i].scaling.duration) { k = i; break; }
    const pc = this.pieces[k];
    const ps = pc.scaling.evaluate(t - pc.t0);
    const [q, d1, d2] = pc.path.eval(ps.s);
    return {
      q,
      qd: d1.map((v) => v * ps.sd),
      qdd: d1.map((v, j) => v * ps.sdd + d2[j] * ps.sd * ps.sd),
      s: (k + ps.s) / this.pieces.length,
      piece: k,
    };
  }
  /** Uniform time stretch t' = k t of all pieces. */
  stretched(k: number): TimedTrajectory {
    return new TimedTrajectory(this.pieces.map((p) => ({ path: p.path, scaling: stretchProfile(p.scaling, k), t0: 0 })));
  }
  /** Phase boundaries of all pieces in absolute time. */
  phases(): number[] {
    return this.pieces.flatMap((p) => p.scaling.phases.map((x) => x + p.t0));
  }
}

export interface ParametrizeResult {
  timed: TimedTrajectory;
  /** Largest stretch applied to a piece for joint limits / TCP speed; requested-time factor. */
  stretch: { jointLimits: number; tcpSpeed: number; requested: number };
  minDuration: number;
  limitingFactor: string;
  requestedUnreachable: boolean;
}

/**
 * Time-parametrise a geometric path (each piece separately):
 *  1. limits on the path parameter s from joint (and Cartesian) limits:
 *        sdot_max = min_j vmax_j / max_s |q_j'(s)|   (analogously for acceleration and jerk)
 *  2. rest-to-rest profile (quintic / trapezoid / S-curve)
 *  3. sample the timed piece and compute the uniform stretch k >= 1 such that
 *        max |qd|/vmax <= 1, max |qdd|/amax <= 1, max |qddd|/jmax <= 1
 *     using qd ~ 1/k, qdd ~ 1/k^2, qddd ~ 1/k^3 (exact for uniform time scaling). This
 *     accounts for the curvature terms q'' sdot^2 that step 1 ignores.
 *  4. optionally stretch the whole trajectory to the requested motion time.
 */
export function parametrize(
  model: RobotModel,
  path: GeometricPath,
  lim: MotionLimits,
  tcpSpeedOf?: (piece: number, s: number, sd: number) => number,
): ParametrizeResult {
  const pieces: TimedPiece[] = [];
  let kJointMax = 1, kTcpMax = 1;
  let limiting = '';
  let limitingDuration = -1;
  path.pieces.forEach((sp, pi) => {
    const r = parametrizePiece(model, path, sp, lim, tcpSpeedOf ? (s, sd) => tcpSpeedOf(pi, s, sd) : undefined, pi === 0 && path.pieces.length === 1);
    pieces.push({ path: sp, scaling: r.scaling, t0: 0 });
    kJointMax = Math.max(kJointMax, r.kJoint);
    kTcpMax = Math.max(kTcpMax, r.kTcp);
    if (r.scaling.duration > limitingDuration) { limitingDuration = r.scaling.duration; limiting = r.limiting; }
  });
  let timed = new TimedTrajectory(pieces);
  const minDuration = timed.duration;
  let kReq = 1;
  let unreachable = false;
  if (lim.desiredDuration && lim.desiredDuration > 0) {
    if (lim.desiredDuration > minDuration) {
      kReq = lim.desiredDuration / minDuration;
      timed = timed.stretched(kReq);
      limiting = 'vorgegebene Bewegungszeit';
    } else if (lim.desiredDuration < minDuration - 1e-6) unreachable = true;
  }
  if (path.pieces.length > 1) limiting += ` · Genauhalt an ${path.pieces.length - 1} Zwischenpunkt(en)`;
  return { timed, stretch: { jointLimits: kJointMax, tcpSpeed: kTcpMax, requested: kReq }, minDuration, limitingFactor: limiting || 'Profilgrenzen', requestedUnreachable: unreachable };
}

function parametrizePiece(
  model: RobotModel,
  path: GeometricPath,
  sp: UniformCubicSpline,
  lim: MotionLimits,
  tcpSpeedOf: ((s: number, sd: number) => number) | undefined,
  applyCartesian: boolean,
) {
  const n = model.joints.length;
  const d1max = new Array(n).fill(1e-9);
  const N = 200;
  for (let i = 0; i <= N; i++) {
    const [, d1] = sp.eval(i / N);
    for (let k = 0; k < n; k++) d1max[k] = Math.max(d1max[k], Math.abs(d1[k]));
  }
  let vs = Infinity, as = Infinity, js = Infinity;
  let limiting = '';
  model.joints.forEach((j, k) => {
    const v = (j.vmax * lim.velScale) / d1max[k];
    if (v < vs) { vs = v; limiting = `Geschwindigkeit ${j.name}`; }
    as = Math.min(as, (j.amax * lim.accScale) / d1max[k]);
    js = Math.min(js, (j.jmax * lim.jerkScale) / d1max[k]);
  });
  if (applyCartesian && path.cartesian && path.cartLength > 1e-6) {
    const v = lim.tcpVmax / path.cartLength;
    if (v < vs) { vs = v; limiting = 'TCP-Bahngeschwindigkeit'; }
    as = Math.min(as, lim.tcpAmax / path.cartLength);
    js = Math.min(js, lim.tcpJmax / path.cartLength);
  }
  if (applyCartesian && path.cartesian && path.rotAngle > 1e-6) {
    const v = lim.rotVmax / path.rotAngle;
    if (v < vs) { vs = v; limiting = 'TCP-Orientierungsgeschwindigkeit'; }
  }
  if (!isFinite(vs)) vs = 1;
  if (!isFinite(as)) as = 1;
  if (!isFinite(js)) js = 1;
  let scaling = makeProfile(lim.profile, { v: vs, a: as, j: js });

  const M = 300;
  let rv = 0, ra = 0, rj = 0, rt = 0;
  let prevQdd: number[] | null = null;
  const dt = scaling.duration / M;
  for (let i = 0; i <= M; i++) {
    const ps = scaling.evaluate(i * dt);
    const [, d1, d2] = sp.eval(ps.s);
    const qdd = d1.map((v, k) => v * ps.sdd + d2[k] * ps.sd * ps.sd);
    for (let k = 0; k < n; k++) {
      const jn = model.joints[k];
      rv = Math.max(rv, Math.abs(d1[k] * ps.sd) / (jn.vmax * lim.velScale));
      ra = Math.max(ra, Math.abs(qdd[k]) / (jn.amax * lim.accScale));
      if (prevQdd && lim.profile !== 'trapezoid') rj = Math.max(rj, Math.abs((qdd[k] - prevQdd[k]) / dt) / (jn.jmax * lim.jerkScale));
    }
    prevQdd = qdd;
    if (tcpSpeedOf) rt = Math.max(rt, tcpSpeedOf(ps.s, ps.sd) / lim.tcpVmax);
  }
  const kJoint = Math.max(1, rv, Math.sqrt(ra), Math.cbrt(rj));
  const kTcp = Math.max(1, rt / kJoint);
  if (kJoint > 1.0001)
    limiting = rv >= Math.sqrt(ra) && rv >= Math.cbrt(rj) ? 'Gelenkgeschwindigkeit (Bahnkrümmung)' : Math.sqrt(ra) >= Math.cbrt(rj) ? 'Gelenkbeschleunigung (Bahnkrümmung)' : 'Gelenkruck (Bahnkrümmung)';
  if (kTcp > 1.0001) limiting = 'TCP-Geschwindigkeitsgrenze';
  const k1 = kJoint * kTcp;
  if (k1 > 1.0001) scaling = stretchProfile(scaling, k1);
  return { scaling, kJoint, kTcp, limiting };
}
