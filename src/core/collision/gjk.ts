import { Mat3, Vec3, add, dot, scale, sub, norm } from '../math/linalg';

/**
 * GJK distance algorithm (Gilbert, Johnson & Keerthi, 1988) for convex shapes given by
 * support mappings. Used for exact distances of box-shaped robot parts (workpiece, gripper)
 * to obstacles – capsules cannot enclose a box tightly, which previously let box corners
 * pass through walls undetected.
 *
 * Returns the Euclidean distance and witness points; for intersecting shapes distance = 0
 * and `intersect = true` (penetration depth is estimated separately by the caller).
 */

export type Support = (d: Vec3) => Vec3;

export interface GJKResult {
  distance: number;
  pa: Vec3;
  pb: Vec3;
  intersect: boolean;
}

interface SVert { w: Vec3; a: Vec3; b: Vec3 }

// ------------------------------------------------------------------ supports
/** Oriented box: centre c, rotation R (columns = box axes), half extents h. */
export const supportOBB = (c: Vec3, R: Mat3, h: Vec3): Support => (d) => {
  let p: Vec3 = [c[0], c[1], c[2]];
  for (let k = 0; k < 3; k++) {
    const ax: Vec3 = [R[k], R[3 + k], R[6 + k]];
    const s = dot(ax, d) >= 0 ? h[k] : -h[k];
    p = add(p, scale(ax, s));
  }
  return p;
};
export const supportYawBox = (c: Vec3, yaw: number, h: Vec3): Support => {
  const cs = Math.cos(yaw), sn = Math.sin(yaw);
  return supportOBB(c, [cs, -sn, 0, sn, cs, 0, 0, 0, 1], h);
};
export const supportVCylinder = (c: Vec3, r: number, hh: number): Support => (d) => {
  const l = Math.hypot(d[0], d[1]);
  const k = l > 1e-12 ? r / l : 0;
  return [c[0] + d[0] * k, c[1] + d[1] * k, c[2] + (d[2] >= 0 ? hh : -hh)];
};
export const supportCapsule = (a: Vec3, b: Vec3, r: number): Support => (d) => {
  const p = dot(a, d) >= dot(b, d) ? a : b;
  const n = norm(d);
  return n > 1e-12 ? add(p, scale(d, r / n)) : p;
};

// ------------------------------------------------------------------ closest point on simplex
/** Closest point of a simplex (1–4 vertices) to the origin; returns reduced simplex + weights. */
function closestOnSimplex(S: SVert[]): { v: Vec3; S: SVert[]; l: number[]; inside: boolean } {
  if (S.length === 1) return { v: S[0].w, S, l: [1], inside: false };
  if (S.length === 2) return seg(S[0], S[1]);
  if (S.length === 3) return tri(S[0], S[1], S[2]);
  return tet(S);
}

function seg(A: SVert, B: SVert) {
  const ab = sub(B.w, A.w);
  const t = -dot(A.w, ab) / Math.max(dot(ab, ab), 1e-30);
  if (t <= 0) return { v: A.w, S: [A], l: [1], inside: false };
  if (t >= 1) return { v: B.w, S: [B], l: [1], inside: false };
  return { v: add(A.w, scale(ab, t)), S: [A, B], l: [1 - t, t], inside: false };
}

/** Ericson, Real-Time Collision Detection, 5.1.5 (point = origin). */
function tri(A: SVert, B: SVert, C: SVert) {
  const a = A.w, b = B.w, c = C.w;
  const ab = sub(b, a), ac = sub(c, a), ap = scale(a, -1);
  const d1 = dot(ab, ap), d2 = dot(ac, ap);
  if (d1 <= 0 && d2 <= 0) return { v: a, S: [A], l: [1], inside: false };
  const bp = scale(b, -1);
  const d3 = dot(ab, bp), d4 = dot(ac, bp);
  if (d3 >= 0 && d4 <= d3) return { v: b, S: [B], l: [1], inside: false };
  const vc = d1 * d4 - d3 * d2;
  if (vc <= 0 && d1 >= 0 && d3 <= 0) { const t = d1 / (d1 - d3); return { v: add(a, scale(ab, t)), S: [A, B], l: [1 - t, t], inside: false }; }
  const cp = scale(c, -1);
  const d5 = dot(ab, cp), d6 = dot(ac, cp);
  if (d6 >= 0 && d5 <= d6) return { v: c, S: [C], l: [1], inside: false };
  const vb = d5 * d2 - d1 * d6;
  if (vb <= 0 && d2 >= 0 && d6 <= 0) { const t = d2 / (d2 - d6); return { v: add(a, scale(ac, t)), S: [A, C], l: [1 - t, t], inside: false }; }
  const va = d3 * d6 - d5 * d4;
  if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) {
    const t = (d4 - d3) / ((d4 - d3) + (d5 - d6));
    return { v: add(b, scale(sub(c, b), t)), S: [B, C], l: [1 - t, t], inside: false };
  }
  const den = 1 / (va + vb + vc);
  const v = vb * den, w = vc * den;
  return { v: add(a, add(scale(ab, v), scale(ac, w))), S: [A, B, C], l: [1 - v - w, v, w], inside: false };
}

function tet(S: SVert[]) {
  const [A, B, C, D] = S;
  const faces: [SVert, SVert, SVert, SVert][] = [[A, B, C, D], [A, C, D, B], [A, D, B, C], [B, D, C, A]];
  let best: ReturnType<typeof tri> | null = null;
  let bestD = Infinity;
  let anyOutside = false;
  // degenerate (flat) tetrahedron: the inside test is meaningless -> closest of all faces
  const vol = Math.abs(dot(sub(B.w, A.w), cross3(sub(C.w, A.w), sub(D.w, A.w))));
  const sc = Math.max(norm(sub(B.w, A.w)), norm(sub(C.w, A.w)), norm(sub(D.w, A.w)), 1e-12);
  const flat = vol < 1e-9 * sc * sc * sc;
  for (const [p, q, r, o] of faces) {
    const n = cross3(sub(q.w, p.w), sub(r.w, p.w));
    const sO = dot(scale(p.w, -1), n), sD = dot(sub(o.w, p.w), n);
    // origin on opposite side of the face than the 4th vertex -> outside through this face
    if (flat || sO * sD < 0) {
      anyOutside = true;
      const res = tri(p, q, r);
      const d = dot(res.v, res.v);
      if (d < bestD) { bestD = d; best = res; }
    }
  }
  if (!anyOutside || !best) return { v: [0, 0, 0] as Vec3, S, l: [0.25, 0.25, 0.25, 0.25], inside: true };
  return best;
}

const cross3 = (a: Vec3, b: Vec3): Vec3 => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];

/**
 * @param stopAbove early exit: as soon as the GJK lower bound (v·w/|v|) exceeds this value the
 * shapes are known to be farther apart; the returned distance is then that lower bound.
 */
export function gjkDistance(sa: Support, sb: Support, initDir: Vec3 = [1, 0, 0], stopAbove = Infinity): GJKResult {
  const mk = (d: Vec3): SVert => { const a = sa(scale(d, -1)), b = sb(d); return { w: sub(a, b), a, b }; };
  let d: Vec3 = norm(initDir) > 1e-12 ? initDir : [1, 0, 0];
  let S: SVert[] = [mk(scale(d, -1))];
  let v = S[0].w;
  let l = [1];
  for (let it = 0; it < 64; it++) {
    const vv = dot(v, v);
    if (vv < 1e-18) return finish(true);
    const P = mk(v);
    if (stopAbove < Infinity) {
      const lower = dot(v, P.w) / Math.sqrt(vv);
      if (lower > stopAbove) return { distance: lower, pa: P.a, pb: P.b, intersect: false };
    }
    // convergence: no further progress towards the origin
    if (vv - dot(v, P.w) <= 1e-12 * Math.max(vv, 1e-9) + 1e-14) break;
    if (S.some((s) => Math.abs(s.w[0] - P.w[0]) + Math.abs(s.w[1] - P.w[1]) + Math.abs(s.w[2] - P.w[2]) < 1e-14)) break;
    const res = closestOnSimplex([...S, P]);
    if (res.inside) { S = res.S; l = res.l; return finish(true); }
    if (dot(res.v, res.v) >= vv - 1e-18) break;
    S = res.S; v = res.v; l = res.l;
  }
  return finish(false);

  function finish(intersect: boolean): GJKResult {
    let pa: Vec3 = [0, 0, 0], pb: Vec3 = [0, 0, 0];
    S.forEach((s, i) => { pa = add(pa, scale(s.a, l[i] ?? 0)); pb = add(pb, scale(s.b, l[i] ?? 0)); });
    return { distance: intersect ? 0 : norm(v), pa, pb, intersect };
  }
}
