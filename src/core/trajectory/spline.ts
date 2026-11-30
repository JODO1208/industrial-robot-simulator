
/**
 * Natural cubic spline over a uniform grid on [0, 1] (vector-valued).
 * Provides value, first and second derivative (C2-continuous).
 */
export class UniformCubicSpline {
  readonly n: number; // number of knots
  readonly dim: number;
  private y: number[][]; // [knot][dim]
  private m: number[][]; // second derivatives at knots
  private h: number;

  constructor(values: number[][]) {
    this.n = values.length;
    this.dim = values[0].length;
    this.y = values;
    this.h = 1 / (this.n - 1);
    this.m = this.solveSecondDerivatives();
  }

  private solveSecondDerivatives(): number[][] {
    const n = this.n, h = this.h;
    const M = Array.from({ length: n }, () => new Array(this.dim).fill(0));
    if (n < 3) return M;
    // tridiagonal system for interior knots: M[i-1] + 4 M[i] + M[i+1] = 6/h^2 (y[i+1] - 2y[i] + y[i-1])
    for (let d = 0; d < this.dim; d++) {
      const N = n - 2;
      const cp = new Array(N).fill(0), dp = new Array(N).fill(0);
      for (let i = 0; i < N; i++) {
        const rhs = (6 / (h * h)) * (this.y[i + 2][d] - 2 * this.y[i + 1][d] + this.y[i][d]);
        const a = i > 0 ? 1 : 0;
        const denom = 4 - a * (i > 0 ? cp[i - 1] : 0);
        cp[i] = 1 / denom;
        dp[i] = (rhs - a * (i > 0 ? dp[i - 1] : 0)) / denom;
      }
      for (let i = N - 1; i >= 0; i--) M[i + 1][d] = dp[i] - (i < N - 1 ? cp[i] * M[i + 2][d] : 0);
    }
    return M;
  }

  /** Evaluate at u in [0,1]: returns [value, d/du, d2/du2]. */
  eval(u: number): [number[], number[], number[]] {
    const h = this.h;
    const uu = Math.min(1, Math.max(0, u));
    let k = Math.min(this.n - 2, Math.floor(uu / h));
    if (k < 0) k = 0;
    const t0 = k * h;
    const A = (t0 + h - uu) / h, B = (uu - t0) / h;
    const v: number[] = [], d1: number[] = [], d2: number[] = [];
    for (let d = 0; d < this.dim; d++) {
      const y0 = this.y[k][d], y1 = this.y[k + 1][d];
      const m0 = this.m[k][d], m1 = this.m[k + 1][d];
      v.push(A * y0 + B * y1 + ((A ** 3 - A) * m0 + (B ** 3 - B) * m1) * (h * h) / 6);
      d1.push((y1 - y0) / h - ((3 * A * A - 1) * m0 - (3 * B * B - 1) * m1) * h / 6);
      d2.push(A * m0 + B * m1);
    }
    return [v, d1, d2];
  }
}

/**
 * C2-continuous interpolating curve through control points: natural cubic spline with
 * centripetal knot spacing (Δu = sqrt(chord)), which limits overshoot similar to centripetal
 * Catmull–Rom but – unlike Catmull–Rom (only C1) – has continuous curvature. Continuous
 * second derivatives are required for bounded joint jerk after time parametrisation.
 * Returns a dense polyline (n-dimensional).
 */
export function smoothCurveC2(pts: number[][], samplesPerSeg = 30): number[][] {
  const n = pts.length;
  const dim = pts[0].length;
  if (n < 3) {
    const a = pts[0], b = pts[n - 1];
    return Array.from({ length: samplesPerSeg + 1 }, (_, i) => a.map((v, d) => v + ((b[d] - v) * i) / samplesPerSeg));
  }
  const u = [0];
  for (let i = 1; i < n; i++) {
    const c = Math.sqrt(pts[i].reduce((s, v, d) => s + (v - pts[i - 1][d]) ** 2, 0));
    u.push(u[i - 1] + Math.max(Math.sqrt(c), 1e-6));
  }
  const h = u.slice(1).map((v, i) => v - u[i]);
  // second derivatives M (natural: M0 = Mn-1 = 0), tridiagonal solve per dimension
  const M = Array.from({ length: n }, () => new Array(dim).fill(0));
  for (let d = 0; d < dim; d++) {
    const N = n - 2;
    const cp = new Array(N).fill(0), dp = new Array(N).fill(0);
    for (let i = 0; i < N; i++) {
      const a = h[i], b = 2 * (h[i] + h[i + 1]), c = h[i + 1];
      const r = 6 * ((pts[i + 2][d] - pts[i + 1][d]) / h[i + 1] - (pts[i + 1][d] - pts[i][d]) / h[i]);
      const den = b - (i > 0 ? a * cp[i - 1] : 0);
      cp[i] = c / den;
      dp[i] = (r - (i > 0 ? a * dp[i - 1] : 0)) / den;
    }
    for (let i = N - 1; i >= 0; i--) M[i + 1][d] = dp[i] - (i < N - 1 ? cp[i] * M[i + 2][d] : 0);
  }
  const out: number[][] = [];
  for (let i = 0; i < n - 1; i++) {
    for (let k = 0; k < samplesPerSeg; k++) {
      const x = (k / samplesPerSeg) * h[i];
      const A = (h[i] - x) / h[i], B = x / h[i];
      out.push(pts[i].map((y0, d) => A * y0 + B * pts[i + 1][d] + ((A ** 3 - A) * M[i][d] + (B ** 3 - B) * M[i + 1][d]) * (h[i] * h[i]) / 6));
    }
  }
  out.push([...pts[n - 1]]);
  return out;
}

/** Re-sample a polyline uniformly in arc length (returns `count` points and total length). */
export function resampleByArcLength<T extends number[]>(poly: T[], count: number): { pts: T[]; length: number } {
  const cum = [0];
  for (let i = 1; i < poly.length; i++) {
    let d = 0;
    for (let k = 0; k < poly[i].length; k++) d += (poly[i][k] - poly[i - 1][k]) ** 2;
    cum.push(cum[i - 1] + Math.sqrt(d));
  }
  const L = cum[cum.length - 1];
  const pts: T[] = [];
  let seg = 0;
  for (let i = 0; i < count; i++) {
    const target = (L * i) / (count - 1);
    while (seg < poly.length - 2 && cum[seg + 1] < target) seg++;
    const span = cum[seg + 1] - cum[seg];
    const f = span > 1e-12 ? (target - cum[seg]) / span : 0;
    pts.push(poly[seg].map((v, k) => v + (poly[seg + 1][k] - v) * f) as T);
  }
  return { pts, length: L };
}
