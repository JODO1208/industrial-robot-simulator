import { Mat3, Transform, Vec3, dist, matFromQuat, mulberry32, quatFromMat, rotAngleBetween, slerp, sub, norm, add, scale } from '../math/linalg';
import { PayloadSpec, RobotModel, ToolSpec } from '../robot/model';
import { forwardKinematics } from '../robot/kinematics';
import { fallbackSeeds, solveIK } from '../robot/ik';
import { UniformCubicSpline, smoothCurveC2, resampleByArcLength } from '../trajectory/spline';
import { CollisionOptions, WorldPrimitive, isConfigFree } from '../collision/world';

/**
 * Geometric path planners. Each returns a path q(s), s in [0, 1] (time-free).
 * Time parametrisation is done separately (see trajectory/parametrize.ts).
 */

export type PlannerType = 'ptp' | 'lin' | 'spline' | 'rrt';

export const PLANNER_LABEL: Record<PlannerType, string> = {
  ptp: 'PTP – Gelenkraum (synchron)',
  lin: 'LIN – linearer TCP-Pfad',
  spline: 'SPLINE – kartesisch über Zwischenpunkte',
  rrt: 'RRT-Connect – hindernisvermeidend',
};

export interface TreeEdge {
  a: Vec3; // TCP position of parent
  b: Vec3; // TCP position of child
  tree: 0 | 1;
  order: number;
}

export interface GeometricPath {
  planner: PlannerType;
  ok: boolean;
  message: string;
  /** Path pieces q(s), s in [0,1]; consecutive pieces meet with zero velocity (exact stop). */
  pieces: UniformCubicSpline[];
  /** Dense joint samples of the path (for checks / visualisation). */
  qGrid: number[][];
  /** TCP polyline of the path (for visualisation). */
  tcpPolyline: Vec3[];
  cartesian: boolean;
  cartLength: number; // m
  rotAngle: number; // rad, total orientation change (Cartesian paths)
  viaPoints: Vec3[];
  tree: TreeEdge[];
  ikFailures: Vec3[]; // TCP positions where IK failed (Cartesian paths)
  stats: { planningMs: number; iterations?: number; nodes?: number; shortcutRemoved?: number; direct?: boolean };
}

export interface PlanRequest {
  model: RobotModel;
  tool: ToolSpec;
  payload: PayloadSpec;
  startQ: number[];
  goalQ: number[];
  startPose: Transform;
  goalPose: Transform;
  viaPoints: Vec3[];
  world: WorldPrimitive[];
  collision: CollisionOptions;
  /** Clearance the sampling planner must keep [m]. */
  planningMargin: number;
  rrt: RRTOptions;
}

export interface RRTOptions {
  maxIterations: number;
  stepSize: number; // rad
  seed: number;
  timeBudgetMs: number;
  /** true: one C2-smoothed piece (continuous motion, uniform time scaling);
   *  false: straight joint-space segments with exact stop at each waypoint. */
  smooth: boolean;
}

const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

function emptyPath(planner: PlannerType, msg: string, t0: number): GeometricPath {
  return {
    planner, ok: false, message: msg, pieces: [], qGrid: [], tcpPolyline: [], cartesian: false, cartLength: 0,
    rotAngle: 0, viaPoints: [], tree: [], ikFailures: [], stats: { planningMs: now() - t0 },
  };
}

function finalizeJointPath(
  req: PlanRequest, planner: PlannerType, grid: number[][], extra: Partial<GeometricPath>, t0: number,
  pieces: UniformCubicSpline[] = [new UniformCubicSpline(grid)],
): GeometricPath {
  const tcpPolyline = grid.map((q) => forwardKinematics(req.model, q, req.tool).tcp.p);
  return {
    planner,
    ok: true,
    message: 'OK',
    pieces,
    qGrid: grid,
    tcpPolyline,
    cartesian: false,
    cartLength: polyLength(tcpPolyline),
    rotAngle: 0,
    viaPoints: [],
    tree: [],
    ikFailures: [],
    ...extra,
    stats: { planningMs: now() - t0, ...(extra.stats ?? {}) },
  };
}

const polyLength = (p: Vec3[]) => p.reduce((s, v, i) => (i ? s + dist(v, p[i - 1]) : 0), 0);

// ------------------------------------------------------------------ PTP
/** Synchronous point-to-point: straight line in joint space. */
export function planPTP(req: PlanRequest): GeometricPath {
  const t0 = now();
  const N = 101;
  const grid = Array.from({ length: N }, (_, i) => req.startQ.map((a, k) => a + ((req.goalQ[k] - a) * i) / (N - 1)));
  return finalizeJointPath(req, 'ptp', grid, {}, t0);
}

// ------------------------------------------------------------------ Cartesian (LIN / SPLINE)
function cartesianPath(req: PlanRequest, planner: 'lin' | 'spline', positions: Vec3[], length: number): GeometricPath {
  const t0 = now();
  const qa = quatFromMat(req.startPose.R), qb = quatFromMat(req.goalPose.R);
  const rotAngle = rotAngleBetween(req.startPose.R, req.goalPose.R);
  const grid: number[][] = [];
  const failures: Vec3[] = [];
  let seed = req.startQ;
  let maxJump = 0;
  for (let i = 0; i < positions.length; i++) {
    const s = i / (positions.length - 1);
    const R: Mat3 = matFromQuat(slerp(qa, qb, s));
    const target: Transform = { R, p: positions[i] };
    const r = i === 0 ? { q: req.startQ, ok: true } : solveIK(req.model, req.tool, target, seed, { maxIter: 100 });
    if (!r.ok) failures.push(positions[i]);
    if (i > 0) maxJump = Math.max(maxJump, ...r.q.map((v, k) => Math.abs(v - seed[k])));
    grid.push(r.q);
    seed = r.q;
  }
  const flip = maxJump > 0.35; // > 20 deg between neighbouring path samples: configuration flip / singularity
  const ok = failures.length === 0 && !flip;
  const pieces = [new UniformCubicSpline(grid)];
  let message = 'OK';
  if (failures.length) message = `IK nicht lösbar an ${failures.length} Pfadpunkten (außerhalb Arbeitsraum / Gelenkgrenze)`;
  else if (flip) message = `Konfigurationssprung (${((maxJump * 180) / Math.PI).toFixed(0)}° zwischen Pfadpunkten) – Pfad führt nahe an eine Singularität`;
  return {
    planner, ok, message, pieces, qGrid: grid, tcpPolyline: positions, cartesian: true, cartLength: length, rotAngle,
    viaPoints: req.viaPoints, tree: [], ikFailures: failures, stats: { planningMs: now() - t0 },
  };
}

export function planLIN(req: PlanRequest): GeometricPath {
  const a = req.startPose.p, b = req.goalPose.p;
  const L = dist(a, b);
  const N = Math.min(301, Math.max(61, Math.ceil(L / 0.008)));
  const pos = Array.from({ length: N }, (_, i) => add(a, scale(sub(b, a), i / (N - 1))));
  return cartesianPath(req, 'lin', pos, L);
}

export function planSpline(req: PlanRequest): GeometricPath {
  const ctrl = [req.startPose.p, ...req.viaPoints, req.goalPose.p];
  const poly = smoothCurveC2(ctrl, 400) as Vec3[];
  const L0 = polyLength(poly);
  const N = Math.min(351, Math.max(81, Math.ceil(L0 / 0.008)));
  const { pts, length } = resampleByArcLength(poly, N);
  return cartesianPath(req, 'spline', pts as Vec3[], length);
}

// ------------------------------------------------------------------ RRT-Connect
interface Node { q: number[]; parent: number; tcp: Vec3 }

const jdist = (a: number[], b: number[]) => Math.sqrt(a.reduce((s, v, k) => s + (v - b[k]) ** 2, 0));

/**
 * RRT-Connect (Kuffner & LaValle, 2000) in joint space with
 *  - edge validation by dense interpolation (max 0.03 rad per check)
 *  - random shortcutting (Geraerts & Overmars, 2007)
 *  - smoothing with a C2 cubic spline (centripetal knots), re-validated and locally refined
 * The seeded PRNG makes the result reproducible for identical inputs.
 */
export function planRRT(req: PlanRequest): GeometricPath {
  const t0 = now();
  const { model, tool, payload, world, collision, planningMargin } = req;
  const free = (q: number[]) => isConfigFree(model, tool, payload, q, world, planningMargin, collision);
  const edgeFree = (a: number[], b: number[]) => {
    const d = Math.max(...a.map((v, k) => Math.abs(v - b[k])));
    const n = Math.max(1, Math.ceil(d / 0.03));
    for (let i = 1; i <= n; i++) if (!free(a.map((v, k) => v + ((b[k] - v) * i) / n))) return false;
    return true;
  };
  if (!free(req.startQ)) return emptyPath('rrt', 'Startkonfiguration kollidiert bzw. unterschreitet den Sicherheitsabstand', t0);
  if (!free(req.goalQ)) return emptyPath('rrt', 'Zielkonfiguration kollidiert bzw. unterschreitet den Sicherheitsabstand', t0);

  const tcpOf = (q: number[]) => forwardKinematics(model, q, tool).tcp.p;
  // direct connection?
  if (edgeFree(req.startQ, req.goalQ)) {
    const N = 101;
    const grid = Array.from({ length: N }, (_, i) => req.startQ.map((a, k) => a + ((req.goalQ[k] - a) * i) / (N - 1)));
    return finalizeJointPath(req, 'rrt', grid, { message: 'Direkte Gelenkraumverbindung ist kollisionsfrei', stats: { planningMs: 0, direct: true, iterations: 0, nodes: 2 } }, t0);
  }

  const rnd = mulberry32(req.rrt.seed);
  // Sampling region: bounding box of start/goal widened by 70° per joint ("local" box), which
  // strongly reduces detours of the wrist axes. After half the iterations the full joint range is used.
  const widen = 70 * Math.PI / 180;
  const localLim = model.joints.map((j, k) => [
    Math.max(j.limits[0], Math.min(req.startQ[k], req.goalQ[k]) - widen),
    Math.min(j.limits[1], Math.max(req.startQ[k], req.goalQ[k]) + widen),
  ]);
  const fullLim = model.joints.map((j) => j.limits);
  let lim = localLim;
  const sample = () => lim.map(([lo, hi]) => lo + rnd() * (hi - lo));
  const eps = req.rrt.stepSize;
  const trees: Node[][] = [[{ q: req.startQ, parent: -1, tcp: tcpOf(req.startQ) }], [{ q: req.goalQ, parent: -1, tcp: tcpOf(req.goalQ) }]];
  const edges: TreeEdge[] = [];
  const nearest = (T: Node[], q: number[]) => {
    let bi = 0, bd = Infinity;
    for (let i = 0; i < T.length; i++) { const d = jdist(T[i].q, q); if (d < bd) { bd = d; bi = i; } }
    return bi;
  };
  const steer = (from: number[], to: number[]) => {
    const d = jdist(from, to);
    return d <= eps ? to : from.map((v, k) => v + ((to[k] - v) * eps) / d);
  };
  const extend = (ti: 0 | 1, q: number[]): { status: 'reached' | 'advanced' | 'trapped'; idx: number } => {
    const T = trees[ti];
    const ni = nearest(T, q);
    const qn = steer(T[ni].q, q);
    if (!edgeFree(T[ni].q, qn)) return { status: 'trapped', idx: -1 };
    const node: Node = { q: qn, parent: ni, tcp: tcpOf(qn) };
    T.push(node);
    edges.push({ a: T[ni].tcp, b: node.tcp, tree: ti, order: edges.length });
    return { status: jdist(qn, q) < 1e-9 ? 'reached' : 'advanced', idx: T.length - 1 };
  };
  const connect = (ti: 0 | 1, q: number[]) => {
    let r = extend(ti, q);
    while (r.status === 'advanced') r = extend(ti, q);
    return r;
  };

  let a: 0 | 1 = 0;
  let found: { ia: number; ib: number; a: 0 | 1 } | null = null;
  let it = 0;
  for (; it < req.rrt.maxIterations; it++) {
    if (now() - t0 > req.rrt.timeBudgetMs) break;
    if (it === Math.floor(req.rrt.maxIterations / 2)) lim = fullLim;
    const qr = sample();
    const r = extend(a, qr);
    if (r.status !== 'trapped') {
      const b = (1 - a) as 0 | 1;
      const c = connect(b, trees[a][r.idx].q);
      if (c.status === 'reached') { found = { ia: r.idx, ib: c.idx, a }; break; }
    }
    a = (1 - a) as 0 | 1;
  }
  if (!found) {
    const p = emptyPath('rrt', `Kein kollisionsfreier Pfad gefunden (${it} Iterationen, ${trees[0].length + trees[1].length} Knoten)`, t0);
    p.tree = edges;
    p.stats.iterations = it;
    p.stats.nodes = trees[0].length + trees[1].length;
    return p;
  }
  // extract path
  const chain = (T: Node[], i: number) => { const out: number[][] = []; while (i >= 0) { out.push(T[i].q); i = T[i].parent; } return out; };
  const pa = chain(trees[found.a], found.ia).reverse();
  const pb = chain(trees[1 - found.a], found.ib);
  let path = found.a === 0 ? [...pa, ...pb.slice(1)] : [...pb.reverse(), ...pa.reverse().slice(1)];
  // ensure orientation start -> goal
  if (jdist(path[0], req.startQ) > 1e-6) path = path.reverse();

  // shortcutting: (1) vertex shortcuts, (2) partial shortcuts between random points on the
  // path (not only vertices), which removes most of the zig-zag typical of RRT solutions
  const before = path.length;
  for (let k = 0; k < 200 && path.length > 2; k++) {
    const i = Math.floor(rnd() * (path.length - 2));
    const j = i + 2 + Math.floor(rnd() * (path.length - i - 2));
    if (j >= path.length) continue;
    if (edgeFree(path[i], path[j])) path = [...path.slice(0, i + 1), ...path.slice(j)];
  }
  path = path.filter((q, i) => i === 0 || jdist(q, path[i - 1]) > 1e-4);

  const msg = `Pfad gefunden: ${it + 1} Iterationen, ${trees[0].length + trees[1].length} Knoten, ${before} → ${path.length} Wegpunkte nach Shortcutting`;
  const stats = { planningMs: 0, iterations: it + 1, nodes: trees[0].length + trees[1].length, shortcutRemoved: before - path.length };
  const viaPoints = path.slice(1, -1).map(tcpOf);

  if (!req.rrt.smooth) {
    // exact-stop execution: one linear joint-space piece per segment (the validated polyline itself)
    const pieces = path.slice(0, -1).map((q, i) => new UniformCubicSpline([q, path[i + 1]]));
    return finalizeJointPath(req, 'rrt', densify(path, 0.02), { message: msg + ' · Genauhalt an Zwischenpunkten', tree: edges, viaPoints, stats }, t0, pieces);
  }

  // smoothing with local refinement until the smoothed curve is collision-free
  let wps = path;
  let smooth: number[][] = [];
  for (let attempt = 0; attempt < 6; attempt++) {
    const sps = 24;
    smooth = smoothCurveC2(wps, sps);
    let bad = -1;
    for (let i = 0; i < smooth.length; i++) if (!free(smooth[i])) { bad = i; break; }
    if (bad < 0) break;
    const seg = Math.min(wps.length - 2, Math.floor(bad / sps));
    const mid = wps[seg].map((v, k) => (v + wps[seg + 1][k]) / 2);
    wps = [...wps.slice(0, seg + 1), mid, ...wps.slice(seg + 1)];
    if (attempt === 5) smooth = densify(wps, 0.02);
  }
  // final dense evaluation (fine sampling keeps chord errors -> curvature noise negligible)
  const fine = smoothCurveC2(wps, 300);
  const finalCurve = fine.every(free) ? fine : smooth;
  const { pts } = resampleByArcLength(finalCurve, 151);
  return finalizeJointPath(req, 'rrt', pts, { message: msg + ' · geglättet (C2-Spline)', tree: edges, viaPoints, stats }, t0);
}

function densify(wps: number[][], step: number): number[][] {
  const out: number[][] = [];
  for (let i = 0; i < wps.length - 1; i++) {
    const n = Math.max(1, Math.ceil(jdist(wps[i], wps[i + 1]) / step));
    for (let k = 0; k < n; k++) out.push(wps[i].map((v, d) => v + ((wps[i + 1][d] - v) * k) / n));
  }
  out.push(wps[wps.length - 1]);
  return out;
}

export function planPath(type: PlannerType, req: PlanRequest): GeometricPath {
  switch (type) {
    case 'ptp': return planPTP(req);
    case 'lin': return planLIN(req);
    case 'spline': return planSpline(req);
    case 'rrt': return planRRT(req);
  }
}

/** Solve IK for a goal pose, seeded from the start configuration (nearest branch first). */
export function solveGoal(model: RobotModel, tool: ToolSpec, pose: Transform, seed: number[]) {
  return solveIK(model, tool, pose, seed, { extraSeeds: fallbackSeeds() });
}

export const _internal = { jdist, norm };
