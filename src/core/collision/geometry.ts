import { Vec3, add, clamp, dot, scale, sub, norm } from '../math/linalg';

/**
 * Exact signed-distance helpers for convex primitives.
 *
 * Key idea: the signed distance function (SDF) of a convex set is a convex function.
 * Restricted to a line segment P(t) = a + t (b - a), f(t) = sdf(P(t)) is convex in t,
 * so a golden-section search finds the global minimum along the segment (to tolerance).
 * Capsule clearance = min_t sdf(P(t)) - radius.
 */

export interface OBB {
  type: 'box';
  center: Vec3;
  half: Vec3; // half extents
  yaw: number; // rotation about world Z [rad]
}
export interface VCylinder {
  type: 'cylinder';
  center: Vec3; // centre of cylinder (mid-height)
  radius: number;
  halfHeight: number;
}
export type Primitive = OBB | VCylinder;

const toLocal = (o: OBB, p: Vec3): Vec3 => {
  const d = sub(p, o.center);
  const c = Math.cos(-o.yaw), s = Math.sin(-o.yaw);
  return [c * d[0] - s * d[1], s * d[0] + c * d[1], d[2]];
};
const toWorld = (o: OBB, l: Vec3): Vec3 => {
  const c = Math.cos(o.yaw), s = Math.sin(o.yaw);
  return [o.center[0] + c * l[0] - s * l[1], o.center[1] + s * l[0] + c * l[1], o.center[2] + l[2]];
};

export function sdfBox(o: OBB, p: Vec3): number {
  const l = toLocal(o, p);
  const dx = Math.abs(l[0]) - o.half[0];
  const dy = Math.abs(l[1]) - o.half[1];
  const dz = Math.abs(l[2]) - o.half[2];
  const outside = Math.hypot(Math.max(dx, 0), Math.max(dy, 0), Math.max(dz, 0));
  return outside + Math.min(Math.max(dx, dy, dz), 0);
}

export function closestOnBox(o: OBB, p: Vec3): Vec3 {
  const l = toLocal(o, p);
  const inside = Math.abs(l[0]) <= o.half[0] && Math.abs(l[1]) <= o.half[1] && Math.abs(l[2]) <= o.half[2];
  if (!inside) return toWorld(o, [clamp(l[0], -o.half[0], o.half[0]), clamp(l[1], -o.half[1], o.half[1]), clamp(l[2], -o.half[2], o.half[2])]);
  // inside: project to nearest face
  const gaps = [o.half[0] - Math.abs(l[0]), o.half[1] - Math.abs(l[1]), o.half[2] - Math.abs(l[2])];
  const k = gaps.indexOf(Math.min(...gaps));
  const r: Vec3 = [...l] as Vec3;
  r[k] = Math.sign(l[k] || 1) * o.half[k];
  return toWorld(o, r);
}

export function sdfCylinder(c: VCylinder, p: Vec3): number {
  const dr = Math.hypot(p[0] - c.center[0], p[1] - c.center[1]) - c.radius;
  const dz = Math.abs(p[2] - c.center[2]) - c.halfHeight;
  return Math.hypot(Math.max(dr, 0), Math.max(dz, 0)) + Math.min(Math.max(dr, dz), 0);
}

export function closestOnCylinder(c: VCylinder, p: Vec3): Vec3 {
  const rx = p[0] - c.center[0], ry = p[1] - c.center[1];
  const rr = Math.hypot(rx, ry);
  const z = clamp(p[2], c.center[2] - c.halfHeight, c.center[2] + c.halfHeight);
  const k = rr > c.radius ? c.radius / rr : 1;
  if (rr <= c.radius && Math.abs(p[2] - c.center[2]) <= c.halfHeight) {
    // inside: nearest surface
    const toSide = c.radius - rr;
    const toCap = c.halfHeight - Math.abs(p[2] - c.center[2]);
    if (toSide < toCap) {
      const kk = rr > 1e-9 ? c.radius / rr : 0;
      return [c.center[0] + rx * kk + (rr > 1e-9 ? 0 : c.radius), c.center[1] + ry * kk, p[2]];
    }
    return [p[0], p[1], c.center[2] + Math.sign(p[2] - c.center[2] || 1) * c.halfHeight];
  }
  return [c.center[0] + rx * k, c.center[1] + ry * k, z];
}

export const sdf = (pr: Primitive, p: Vec3) => (pr.type === 'box' ? sdfBox(pr, p) : sdfCylinder(pr, p));
export const closestOn = (pr: Primitive, p: Vec3) => (pr.type === 'box' ? closestOnBox(pr, p) : closestOnCylinder(pr, p));

const GR = (Math.sqrt(5) - 1) / 2;

/** Minimum of a convex function on [0, 1] via golden-section search. */
export function goldenMin(f: (t: number) => number, iters = 34): { t: number; v: number } {
  let lo = 0, hi = 1;
  let x1 = hi - GR * (hi - lo), x2 = lo + GR * (hi - lo);
  let f1 = f(x1), f2 = f(x2);
  for (let i = 0; i < iters; i++) {
    if (f1 > f2) { lo = x1; x1 = x2; f1 = f2; x2 = lo + GR * (hi - lo); f2 = f(x2); }
    else { hi = x2; x2 = x1; f2 = f1; x1 = hi - GR * (hi - lo); f1 = f(x1); }
  }
  // also consider endpoints (convex: min may lie exactly at the boundary)
  const cands = [
    { t: 0, v: f(0) },
    { t: 1, v: f(1) },
    { t: (lo + hi) / 2, v: f((lo + hi) / 2) },
  ];
  return cands.reduce((a, b) => (b.v < a.v ? b : a));
}

export interface SegmentDistance {
  distance: number; // signed: < 0 = penetration (depth)
  pSeg: Vec3;
  pObj: Vec3;
}

/** Signed distance between a capsule (segment a-b, radius r) and a convex primitive. */
export function capsulePrimitiveDistance(a: Vec3, b: Vec3, r: number, pr: Primitive): SegmentDistance {
  const ab = sub(b, a);
  const P = (t: number): Vec3 => add(a, scale(ab, t));
  const { t, v } = goldenMin((tt) => sdf(pr, P(tt)));
  const pSeg = P(t);
  return { distance: v - r, pSeg, pObj: closestOn(pr, pSeg) };
}

/** Closest points between two segments (Ericson, Real-Time Collision Detection, 5.1.9). */
export function segmentSegment(p1: Vec3, q1: Vec3, p2: Vec3, q2: Vec3): { d: number; c1: Vec3; c2: Vec3 } {
  const d1 = sub(q1, p1), d2 = sub(q2, p2), r = sub(p1, p2);
  const a = dot(d1, d1), e = dot(d2, d2), f = dot(d2, r);
  let s: number, t: number;
  const EPS = 1e-12;
  if (a <= EPS && e <= EPS) { s = 0; t = 0; }
  else if (a <= EPS) { s = 0; t = clamp(f / e, 0, 1); }
  else {
    const c = dot(d1, r);
    if (e <= EPS) { t = 0; s = clamp(-c / a, 0, 1); }
    else {
      const b = dot(d1, d2);
      const denom = a * e - b * b;
      s = denom !== 0 ? clamp((b * f - c * e) / denom, 0, 1) : 0;
      t = (b * s + f) / e;
      if (t < 0) { t = 0; s = clamp(-c / a, 0, 1); }
      else if (t > 1) { t = 1; s = clamp((b - c) / a, 0, 1); }
    }
  }
  const c1 = add(p1, scale(d1, s)), c2 = add(p2, scale(d2, t));
  return { d: norm(sub(c1, c2)), c1, c2 };
}
