/**
 * 1-D rest-to-rest time-scaling laws s(t), s in [0, 1].
 *
 * Every planner in this project is "path + time scaling": a geometric path q(s) or X(s)
 * and a scalar profile s(t). Limits on the path parameter are derived from joint/TCP limits.
 *
 * Implemented profiles
 *  - 'quintic'  : 5th-order polynomial, zero vel/acc at both ends (smooth, not time-optimal)
 *  - 'trapezoid': trapezoidal velocity (bang-coast-bang acceleration, infinite jerk)
 *  - 'scurve'   : 7-segment jerk-limited "double S" profile
 *
 * Reference: Biagiotti, L., Melchiorri, C. (2008). Trajectory Planning for Automatic Machines
 * and Robots. Springer. Ch. 3.2–3.4.
 */

export type ProfileType = 'quintic' | 'trapezoid' | 'scurve';

export interface ProfileLimits {
  v: number; // max ds/dt
  a: number; // max d2s/dt2
  j: number; // max d3s/dt3 (used by scurve; quintic uses all three to pick duration)
}

export interface ProfileSample {
  s: number;
  sd: number;
  sdd: number;
  sddd: number;
}

export interface TimeScaling {
  type: ProfileType;
  duration: number;
  /** Phase boundaries (for documentation / plotting). */
  phases: number[];
  evaluate(t: number): ProfileSample;
}

interface Segment {
  T: number;
  j: number;
}

/** Piecewise constant-jerk profile integrated analytically. */
function segmentProfile(type: ProfileType, segs: Segment[], aJumps?: number[]): TimeScaling {
  // precompute state at segment starts
  const starts: { t: number; p: number; v: number; a: number }[] = [];
  let t = 0, p = 0, v = 0, a = 0;
  segs.forEach((sg, k) => {
    if (aJumps) a = aJumps[k];
    starts.push({ t, p, v, a });
    const T = sg.T;
    p = p + v * T + (a * T * T) / 2 + (sg.j * T * T * T) / 6;
    v = v + a * T + (sg.j * T * T) / 2;
    a = a + sg.j * T;
    t += T;
  });
  const duration = t;
  const pEnd = p;
  const phases = starts.map((s) => s.t).concat(duration);
  return {
    type,
    duration,
    phases,
    evaluate(tq: number): ProfileSample {
      if (tq <= 0) return { s: 0, sd: 0, sdd: 0, sddd: 0 };
      if (tq >= duration) return { s: 1, sd: 0, sdd: 0, sddd: 0 };
      let k = segs.length - 1;
      for (let i = 0; i < segs.length; i++) {
        if (tq < starts[i].t + segs[i].T) { k = i; break; }
      }
      const s0 = starts[k];
      const tau = tq - s0.t;
      const jj = segs[k].j;
      const pp = s0.p + s0.v * tau + (s0.a * tau * tau) / 2 + (jj * tau ** 3) / 6;
      const vv = s0.v + s0.a * tau + (jj * tau * tau) / 2;
      const aa = s0.a + jj * tau;
      // normalise tiny numeric drift so that s(T) == 1 exactly
      return { s: pp / pEnd, sd: vv / pEnd, sdd: aa / pEnd, sddd: jj / pEnd };
    },
  };
}

/** Jerk-limited double-S, rest to rest, displacement h = 1. */
export function scurveProfile(lim: ProfileLimits): TimeScaling {
  const h = 1;
  const { v: vmax, a: amax, j: jmax } = lim;
  let Tj: number, Ta: number, Tv: number;
  // acceleration phase assuming vmax reached
  if (vmax * jmax < amax * amax) {
    Tj = Math.sqrt(vmax / jmax);
    Ta = 2 * Tj;
  } else {
    Tj = amax / jmax;
    Ta = Tj + vmax / amax;
  }
  Tv = h / vmax - Ta;
  if (Tv < 0) {
    // vmax not reached
    Tv = 0;
    Tj = amax / jmax;
    Ta = (Tj + Math.sqrt(Tj * Tj + (4 * h) / amax)) / 2;
    if (Ta < 2 * Tj) {
      // amax not reached either
      Tj = Math.cbrt(h / (2 * jmax));
      Ta = 2 * Tj;
    }
  }
  const Tc = Ta - 2 * Tj; // constant-acceleration time inside accel phase
  const segs: Segment[] = [
    { T: Tj, j: jmax },
    { T: Tc, j: 0 },
    { T: Tj, j: -jmax },
    { T: Tv, j: 0 },
    { T: Tj, j: -jmax },
    { T: Tc, j: 0 },
    { T: Tj, j: jmax },
  ];
  return segmentProfile('scurve', segs);
}

/** Trapezoidal velocity, rest to rest, h = 1. */
export function trapezoidProfile(lim: ProfileLimits): TimeScaling {
  const h = 1;
  let Ta = lim.v / lim.a;
  let Tv = h / lim.v - Ta;
  let a = lim.a;
  if (Tv < 0) {
    Ta = Math.sqrt(h / lim.a);
    Tv = 0;
  }
  return segmentProfile('trapezoid', [{ T: Ta, j: 0 }, { T: Tv, j: 0 }, { T: Ta, j: 0 }], [a, 0, -a]);
}

/**
 * Quintic polynomial s = 10 r^3 - 15 r^4 + 6 r^5, r = t / T.
 * Peak values: v = 1.875/T, a = 5.7735/T^2, j = 60/T^3 -> choose smallest T meeting all limits.
 */
export function quinticProfile(lim: ProfileLimits): TimeScaling {
  const T = Math.max(1.875 / lim.v, Math.sqrt(5.7735 / lim.a), Math.cbrt(60 / lim.j), 1e-3);
  return {
    type: 'quintic',
    duration: T,
    phases: [0, T],
    evaluate(t: number) {
      if (t <= 0) return { s: 0, sd: 0, sdd: 0, sddd: 0 };
      if (t >= T) return { s: 1, sd: 0, sdd: 0, sddd: 0 };
      const r = t / T;
      return {
        s: 10 * r ** 3 - 15 * r ** 4 + 6 * r ** 5,
        sd: (30 * r ** 2 - 60 * r ** 3 + 30 * r ** 4) / T,
        sdd: (60 * r - 180 * r ** 2 + 120 * r ** 3) / T ** 2,
        sddd: (60 - 360 * r + 360 * r ** 2) / T ** 3,
      };
    },
  };
}

export function makeProfile(type: ProfileType, lim: ProfileLimits): TimeScaling {
  const safe = { v: Math.max(lim.v, 1e-6), a: Math.max(lim.a, 1e-6), j: Math.max(lim.j, 1e-6) };
  return type === 'scurve' ? scurveProfile(safe) : type === 'trapezoid' ? trapezoidProfile(safe) : quinticProfile(safe);
}

/** Time-stretch an existing profile by factor k >= 1 (uniform time scaling t' = k t). */
export function stretchProfile(p: TimeScaling, k: number): TimeScaling {
  return {
    type: p.type,
    duration: p.duration * k,
    phases: p.phases.map((x) => x * k),
    evaluate(t: number) {
      const r = p.evaluate(t / k);
      return { s: r.s, sd: r.sd / k, sdd: r.sdd / (k * k), sddd: r.sddd / (k * k * k) };
    },
  };
}
