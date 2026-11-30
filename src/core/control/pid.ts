/**
 * Single-axis joint control loop (simplified, decoupled).
 *
 *   plant:     J(t) * qdd = tau_act - b*qd - tau_c * tanh(qd / 0.02) - tau_load(t) - tau_dist(t)
 *   actuator:  T_e * d(tau_act)/dt = sat(u) - tau_act        (first-order current/torque loop)
 *   control:   u = Kp e + Ki ∫e dt + Kd * d/dt(filtered) + u_ff
 *
 * The controller runs with sample time Ts (zero-order hold); the plant is integrated with
 * RK4 sub-steps. Anti-windup: conditional integration (integrator frozen while the actuator
 * saturates in the direction of the error). Derivative acts on the measurement by default to
 * avoid a "derivative kick" on setpoint steps, filtered with time constant Tf.
 *
 * This is a teaching model – no flexible gearbox, no encoder quantisation, no cascaded
 * position/velocity/current loops as used in real drives.
 */

export interface PIDGains {
  kp: number; // Nm/rad
  ki: number; // Nm/(rad s)
  kd: number; // Nm s/rad
  tf: number; // derivative filter time constant [s]
  derivativeOnMeasurement: boolean;
  antiWindup: boolean;
}

export interface JointPlant {
  inertia: number; // kg m^2 (joint side, incl. reflected rotor inertia)
  damping: number; // viscous Nm s/rad
  coulomb: number; // Nm
  torqueMax: number; // actuator saturation Nm
  actuatorTc: number; // s
}

export class PIDController {
  private integ = 0;
  private dState = 0; // filtered derivative signal
  private prevMeas: number | null = null;
  private prevErr: number | null = null;
  constructor(public g: PIDGains, public Ts: number, public uMax: number) {}

  reset() { this.integ = 0; this.dState = 0; this.prevMeas = null; this.prevErr = null; }

  /** Returns commanded torque and the P/I/D contributions. */
  step(ref: number, meas: number, ff = 0) {
    const { kp, ki, kd, tf, derivativeOnMeasurement, antiWindup } = this.g;
    const e = ref - meas;
    // derivative (backward difference + first-order filter, Tustin-free discrete form)
    const raw = derivativeOnMeasurement
      ? this.prevMeas === null ? 0 : -(meas - this.prevMeas) / this.Ts
      : this.prevErr === null ? 0 : (e - this.prevErr) / this.Ts;
    const alpha = tf > 0 ? this.Ts / (tf + this.Ts) : 1;
    this.dState += alpha * (raw - this.dState);
    this.prevMeas = meas;
    this.prevErr = e;
    const P = kp * e;
    const D = kd * this.dState;
    const uUnsat = P + ki * this.integ + D + ff;
    const sat = Math.abs(uUnsat) > this.uMax;
    if (!antiWindup || !sat || Math.sign(uUnsat) !== Math.sign(e)) this.integ += e * this.Ts;
    const I = ki * this.integ;
    const u = Math.max(-this.uMax, Math.min(this.uMax, P + I + D + ff));
    return { u, P, I, D, e, saturated: sat };
  }
}

export interface LoopSimInput {
  plant: JointPlant;
  gains: PIDGains;
  Ts: number; // controller sample time
  duration: number;
  /** Reference trajectory (position, velocity, acceleration) as function of time. */
  ref: (t: number) => { q: number; qd: number; qdd: number };
  /** Load torque acting on the joint (gravity, coupling) */
  load: (t: number) => number;
  /** External disturbance torque */
  disturbance: (t: number) => number;
  /** Time-varying inertia (optional) */
  inertia?: (t: number) => number;
  /** Feedforward torque (optional) */
  feedforward?: (t: number) => number;
  q0?: number;
  qd0?: number;
}

export interface LoopSimResult {
  t: number[];
  ref: number[];
  y: number[];
  e: number[];
  u: number[];
  tauAct: number[];
  P: number[];
  I: number[];
  D: number[];
  saturated: boolean[];
}

export function simulateLoop(inp: LoopSimInput): LoopSimResult {
  const { plant, Ts, duration } = inp;
  const pid = new PIDController(inp.gains, Ts, plant.torqueMax);
  let q = inp.q0 ?? inp.ref(0).q;
  let qd = inp.qd0 ?? 0;
  let tau = 0;
  const out: LoopSimResult = { t: [], ref: [], y: [], e: [], u: [], tauAct: [], P: [], I: [], D: [], saturated: [] };
  const N = Math.round(duration / Ts);
  const sub = 4;
  const h = Ts / sub;
  const Jof = (t: number) => (inp.inertia ? inp.inertia(t) : plant.inertia);
  const fric = (v: number) => plant.damping * v + plant.coulomb * Math.tanh(v / 0.02);
  for (let i = 0; i <= N; i++) {
    const t = i * Ts;
    const r = inp.ref(t);
    const c = pid.step(r.q, q, inp.feedforward ? inp.feedforward(t) : 0);
    out.t.push(t); out.ref.push(r.q); out.y.push(q); out.e.push(c.e); out.u.push(c.u); out.tauAct.push(tau);
    out.P.push(c.P); out.I.push(c.I); out.D.push(c.D); out.saturated.push(c.saturated);
    // integrate plant over one controller period (ZOH on u), RK4 on state [q, qd, tau]
    for (let k = 0; k < sub; k++) {
      const tt = t + k * h;
      const f = (tq: number, x: [number, number, number]): [number, number, number] => {
        const acc = (x[2] - fric(x[1]) - inp.load(tq) - inp.disturbance(tq)) / Jof(tq);
        const dtau = plant.actuatorTc > 0 ? (c.u - x[2]) / plant.actuatorTc : 0;
        return [x[1], acc, dtau];
      };
      const x0: [number, number, number] = [q, qd, plant.actuatorTc > 0 ? tau : c.u];
      const k1 = f(tt, x0);
      const k2 = f(tt + h / 2, [x0[0] + (h / 2) * k1[0], x0[1] + (h / 2) * k1[1], x0[2] + (h / 2) * k1[2]]);
      const k3 = f(tt + h / 2, [x0[0] + (h / 2) * k2[0], x0[1] + (h / 2) * k2[1], x0[2] + (h / 2) * k2[2]]);
      const k4 = f(tt + h, [x0[0] + h * k3[0], x0[1] + h * k3[1], x0[2] + h * k3[2]]);
      q = x0[0] + (h / 6) * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
      qd = x0[1] + (h / 6) * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);
      tau = plant.actuatorTc > 0 ? x0[2] + (h / 6) * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]) : c.u;
    }
  }
  return out;
}

export interface StepMetrics {
  overshootPct: number;
  riseTime: number | null; // 10 % -> 90 %
  settlingTime: number | null; // 2 % band
  steadyStateError: number; // final value error (abs)
  peakTime: number | null;
  disturbancePeak: number | null; // max deviation after disturbance
  disturbanceRecovery: number | null; // time until back in 2 % band
}

/**
 * Step-response characteristics for a step of size `amp` at t=0 from y0.
 * Analysis window is [0, tEnd); disturbance window is [tDist, end].
 */
export function stepMetrics(res: LoopSimResult, y0: number, amp: number, tDist: number | null): StepMetrics {
  const target = y0 + amp;
  const A = Math.abs(amp) || 1;
  const end = tDist ?? res.t[res.t.length - 1] + 1;
  const idx = res.t.map((t, i) => (t < end ? i : -1)).filter((i) => i >= 0);
  const norm = (y: number) => (y - y0) / amp; // 0 -> 1
  let peak = -Infinity, peakT: number | null = null, t10: number | null = null, t90: number | null = null;
  for (const i of idx) {
    const n = norm(res.y[i]);
    if (n > peak) { peak = n; peakT = res.t[i]; }
    if (t10 === null && n >= 0.1) t10 = res.t[i];
    if (t90 === null && n >= 0.9) t90 = res.t[i];
  }
  let settle: number | null = null;
  const band = 0.02;
  for (let k = idx.length - 1; k >= 0; k--) {
    if (Math.abs(res.y[idx[k]] - target) > band * A) { settle = k === idx.length - 1 ? null : res.t[idx[k + 1]]; break; }
    if (k === 0) settle = 0;
  }
  const tail = idx.slice(Math.floor(idx.length * 0.9));
  const ss = tail.length ? Math.abs(tail.reduce((s, i) => s + (target - res.y[i]), 0) / tail.length) : NaN;

  let dPeak: number | null = null, dRec: number | null = null;
  if (tDist !== null) {
    const di = res.t.map((t, i) => (t >= tDist ? i : -1)).filter((i) => i >= 0);
    let m = 0;
    for (const i of di) m = Math.max(m, Math.abs(res.y[i] - target));
    dPeak = m;
    for (let k = di.length - 1; k >= 0; k--) {
      if (Math.abs(res.y[di[k]] - target) > band * A) { dRec = k === di.length - 1 ? null : res.t[di[k + 1]] - tDist; break; }
      if (k === 0) dRec = 0;
    }
  }
  return {
    overshootPct: Math.max(0, (peak - 1) * 100),
    riseTime: t10 !== null && t90 !== null ? t90 - t10 : null,
    settlingTime: settle,
    steadyStateError: ss,
    peakTime: peakT,
    disturbancePeak: dPeak,
    disturbanceRecovery: dRec,
  };
}

/** Closed-loop characteristics of the PD part with the rigid plant J s^2 + b s (linear analysis). */
export function pdCharacteristics(J: number, b: number, kp: number, kd: number) {
  const wn = Math.sqrt(Math.max(kp, 0) / J);
  const zeta = (b + kd) / (2 * Math.sqrt(Math.max(kp * J, 1e-12)));
  return { wn, zeta, fn: wn / (2 * Math.PI) };
}

/**
 * Pole-placement style tuning for a rigid joint: desired bandwidth wc [rad/s], damping zeta.
 *   Kp = J wc^2,  Kd = 2 zeta J wc - b,  Ki = Kp * wc / 10
 */
export function tuneForInertia(J: number, b: number, wc: number, zeta = 0.9): { kp: number; kd: number; ki: number } {
  const kp = J * wc * wc;
  return { kp, kd: Math.max(0, 2 * zeta * J * wc - b), ki: (kp * wc) / 10 };
}
