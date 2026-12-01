import { Mat3, Vec3, add, mulMV, tApply, sub } from '../math/linalg';
import { PayloadSpec, RobotModel, ToolSpec, gripperGeometry } from '../robot/model';
import { FKResult, forwardKinematics } from '../robot/kinematics';
import { Primitive, capsulePrimitiveDistance, closestOn, sdf, segmentSegment } from './geometry';
import { Support, gjkDistance, supportCapsule, supportOBB, supportVCylinder, supportYawBox } from './gjk';

export type ObstacleKind = 'box' | 'pillar' | 'machine' | 'workpiece' | 'zone' | 'table';

/** User-editable obstacle (domain object). Rotation is restricted to yaw about Z. */
export interface Obstacle {
  id: string;
  name: string;
  kind: ObstacleKind;
  position: Vec3; // box/zone/table/workpiece: centre; pillar: base centre; machine: front-left-floor reference = centre of footprint
  size: Vec3; // box: [lx, ly, lz]; pillar: [diameter, diameter, height]; machine: [lx, ly, lz]
  yaw: number; // rad
  enabled: boolean;
}

export interface WorldPrimitive {
  obstacleId: string;
  label: string;
  prim: Primitive;
  isZone: boolean;
}

/** Expand domain obstacles into convex collision primitives. */
export function expandObstacles(obs: Obstacle[]): WorldPrimitive[] {
  const out: WorldPrimitive[] = [];
  for (const o of obs) {
    if (!o.enabled) continue;
    const half: Vec3 = [o.size[0] / 2, o.size[1] / 2, o.size[2] / 2];
    switch (o.kind) {
      case 'pillar':
        out.push({
          obstacleId: o.id, label: o.name, isZone: false,
          prim: { type: 'cylinder', center: [o.position[0], o.position[1], o.position[2] + half[2]], radius: half[0], halfHeight: half[2] },
        });
        break;
      case 'machine':
        for (const p of machinePrimitives(o)) out.push({ obstacleId: o.id, label: `${o.name} (${p.label})`, isZone: false, prim: p.prim });
        break;
      default:
        out.push({
          obstacleId: o.id, label: o.name, isZone: o.kind === 'zone',
          prim: { type: 'box', center: [...o.position] as Vec3, half, yaw: o.yaw },
        });
    }
  }
  return out;
}

/**
 * Machine tool enclosure (local frame: x towards the back, opening at local -x face).
 * Geometry constants are exported so the renderer draws exactly the collision model.
 */
export const MACHINE = { bedHeight: 0.85, openingHeight: 0.75, wall: 0.08 };

export function machineParts(size: Vec3): { label: string; c: Vec3; s: Vec3 }[] {
  const [lx, ly, lz] = size;
  const w = MACHINE.wall;
  const top = Math.min(lz - w, MACHINE.bedHeight + MACHINE.openingHeight);
  return [
    { label: 'Maschinenbett', c: [0, 0, MACHINE.bedHeight / 2], s: [lx, ly, MACHINE.bedHeight] },
    { label: 'Rückwand', c: [lx / 2 - w / 2, 0, lz / 2], s: [w, ly, lz] },
    { label: 'Seitenwand L', c: [0, ly / 2 - w / 2, lz / 2], s: [lx, w, lz] },
    { label: 'Seitenwand R', c: [0, -ly / 2 + w / 2, lz / 2], s: [lx, w, lz] },
    { label: 'Dach', c: [0, 0, lz - w / 2], s: [lx, ly, w] },
    { label: 'Frontblende', c: [-lx / 2 + w / 2, 0, (top + lz) / 2], s: [w, ly, lz - top] },
  ];
}

function machinePrimitives(o: Obstacle): { label: string; prim: Primitive }[] {
  const c = Math.cos(o.yaw), s = Math.sin(o.yaw);
  return machineParts(o.size).map((p) => ({
    label: p.label,
    prim: {
      type: 'box',
      center: [o.position[0] + c * p.c[0] - s * p.c[1], o.position[1] + s * p.c[0] + c * p.c[1], o.position[2] + p.c[2]],
      half: [p.s[0] / 2, p.s[1] / 2, p.s[2] / 2],
      yaw: o.yaw,
    },
  }));
}

// ------------------------------------------------------------------ robot capsules

export interface RobotCapsule {
  part: string;
  link: number; // -1 base, 0..5 joints, 6 tool, 7 payload
  a: Vec3;
  b: Vec3;
  r: number;
}

export function robotCapsules(model: RobotModel, tool: ToolSpec, _payload: PayloadSpec, fk: FKResult): RobotCapsule[] {
  const caps: RobotCapsule[] = [];
  for (const c of model.baseCapsules) caps.push({ part: 'Sockel', link: -1, a: c.a, b: c.b, r: c.r });
  model.joints.forEach((j, i) => {
    for (const c of j.capsules)
      caps.push({ part: `Glied ${i + 1}`, link: i, a: tApply(fk.frames[i], c.a), b: tApply(fk.frames[i], c.b), r: c.r });
  });
  // tool adapter (cylinder) as capsule; gripper body/jaws and workpiece are boxes (robotBoxes)
  if (tool.length > 0.01) {
    const g = gripperGeometry(tool);
    caps.push({ part: 'Werkzeug (Adapter)', link: 6, a: tApply(fk.frames[5], [0, 0, 0]), b: tApply(fk.frames[5], [g.adapterLen, 0, 0]), r: tool.radius });
  }
  return caps;
}

/** Box-shaped robot parts, modelled exactly (oriented boxes, distances via GJK). */
export interface RobotBox {
  part: string;
  link: number; // 6 gripper, 7 workpiece
  c: Vec3; // centre (world)
  R: Mat3; // orientation (columns = box axes)
  h: Vec3; // half extents
}

export function robotBoxes(tool: ToolSpec, payload: PayloadSpec, fk: FKResult): RobotBox[] {
  const out: RobotBox[] = [];
  const F = fk.frames[5];
  if (tool.length > 0.01) {
    const g = gripperGeometry(tool);
    for (const [part, b] of [['Greifer', g.body], ['Greiferbacken', g.fingerEnvelope]] as const)
      out.push({ part, link: 6, c: tApply(F, b.c), R: F.R, h: [b.s[0] / 2, b.s[1] / 2, b.s[2] / 2] });
  }
  if (payload.mass > 0) {
    out.push({ part: 'Werkstück (Nutzlast)', link: 7, c: add(mulMV(fk.tcp.R, payload.com), fk.tcp.p), R: fk.tcp.R, h: [payload.size[0] / 2, payload.size[1] / 2, payload.size[2] / 2] });
  }
  return out;
}

const boxCorners = (b: RobotBox): Vec3[] => {
  const out: Vec3[] = [];
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1])
    out.push(add(b.c, mulMV(b.R, [sx * b.h[0], sy * b.h[1], sz * b.h[2]])));
  return out;
};

/** Surface sample points of a box (corners, edge midpoints, face grid) – for penetration depth. */
const boxSurfacePoints = (b: RobotBox, n = 3): Vec3[] => {
  const out: Vec3[] = [];
  for (let i = 0; i <= n; i++) for (let j = 0; j <= n; j++) for (let k = 0; k <= n; k++) {
    if (!(i === 0 || i === n || j === 0 || j === n || k === 0 || k === n)) continue;
    out.push(add(b.c, mulMV(b.R, [(-1 + (2 * i) / n) * b.h[0], (-1 + (2 * j) / n) * b.h[1], (-1 + (2 * k) / n) * b.h[2]])));
  }
  return out;
};

const primSupport = (pr: Primitive): Support =>
  pr.type === 'box' ? supportYawBox(pr.center, pr.yaw, pr.half) : supportVCylinder(pr.center, pr.radius, pr.halfHeight);

/** Signed distance box ↔ convex primitive: GJK when separated, sampled penetration depth otherwise. */
export function boxPrimitiveDistance(b: RobotBox, pr: Primitive, stopAbove = Infinity): { distance: number; pRobot: Vec3; pOther: Vec3 } {
  const g = gjkDistance(supportOBB(b.c, b.R, b.h), primSupport(pr), sub(pr.center, b.c), stopAbove);
  if (!g.intersect && g.distance > 1e-9) return { distance: g.distance, pRobot: g.pa, pOther: g.pb };
  let best = Infinity, bp: Vec3 = b.c;
  for (const p of boxSurfacePoints(b)) { const d = sdf(pr, p); if (d < best) { best = d; bp = p; } }
  return { distance: Math.min(best, -1e-3), pRobot: bp, pOther: closestOn(pr, bp) };
}

export interface ContactInfo {
  part: string;
  target: string; // obstacle label, 'Boden', or other robot part
  kind: 'obstacle' | 'zone' | 'floor' | 'self';
  obstacleId?: string;
  distance: number; // signed clearance [m]
  pRobot: Vec3;
  pOther: Vec3;
}

export interface CollisionReport {
  minClearance: number;
  closest: ContactInfo | null;
  contacts: ContactInfo[]; // all pairs with distance < margin
}

/** Pairs for the simplified self-collision check (non-adjacent bodies only). */
const SELF_PAIRS: [number, number][] = [
  [6, -1], [7, -1], [6, 0], [7, 0], [6, 1], [7, 1], [3, -1], [3, 0], [4, 0], [4, -1],
];
const capSupport = (c: { a: Vec3; b: Vec3; r: number }) => supportCapsule(c.a, c.b, c.r);

export interface CollisionOptions {
  floor: boolean;
  selfCollision: boolean;
  /** Report every pair with clearance below this margin. */
  reportMargin: number;
  /** Early exit as soon as any clearance below this value is found (boolean queries). */
  stopBelow?: number;
}

export function checkConfiguration(
  model: RobotModel,
  tool: ToolSpec,
  payload: PayloadSpec,
  q: number[],
  world: WorldPrimitive[],
  opts: CollisionOptions,
  fkIn?: FKResult,
): CollisionReport {
  const fk = fkIn ?? forwardKinematics(model, q, tool);
  const caps = robotCapsules(model, tool, payload, fk);
  let closest: ContactInfo | null = null;
  const contacts: ContactInfo[] = [];
  const consider = (c: ContactInfo) => {
    if (!closest || c.distance < closest.distance) closest = c;
    if (c.distance < opts.reportMargin) contacts.push(c);
  };
  // broad phase: bounding-sphere lower bound; exact distance only when it can matter
  const needExact = (lb: number) => lb < opts.reportMargin || !closest || lb < (closest as ContactInfo).distance;
  for (const cap of caps) {
    if (cap.link < 0) continue; // fixed base cannot move into obstacles; placement is user responsibility
    const cc: Vec3 = [(cap.a[0] + cap.b[0]) / 2, (cap.a[1] + cap.b[1]) / 2, (cap.a[2] + cap.b[2]) / 2];
    const cr = Math.hypot(cap.a[0] - cap.b[0], cap.a[1] - cap.b[1], cap.a[2] - cap.b[2]) / 2 + cap.r;
    for (const w of world) {
      const pc = w.prim.center;
      const pr = w.prim.type === 'box' ? Math.hypot(...w.prim.half) : Math.hypot(w.prim.radius, w.prim.halfHeight);
      const lb = Math.hypot(cc[0] - pc[0], cc[1] - pc[1], cc[2] - pc[2]) - cr - pr;
      if (!needExact(lb)) continue;
      if (opts.stopBelow !== undefined && lb >= opts.stopBelow && closest) continue;
      const d = capsulePrimitiveDistance(cap.a, cap.b, cap.r, w.prim);
      consider({ part: cap.part, target: w.label, kind: w.isZone ? 'zone' : 'obstacle', obstacleId: w.obstacleId, distance: d.distance, pRobot: d.pSeg, pOther: d.pObj });
      if (opts.stopBelow !== undefined && d.distance < opts.stopBelow) return finish();
    }
    if (opts.floor && cap.link >= 1) {
      const lowA = cap.a[2] <= cap.b[2];
      const p = lowA ? cap.a : cap.b;
      consider({ part: cap.part, target: 'Boden', kind: 'floor', distance: p[2] - cap.r, pRobot: p, pOther: [p[0], p[1], 0] });
      if (opts.stopBelow !== undefined && p[2] - cap.r < opts.stopBelow) return finish();
    }
  }
  // box-shaped parts (gripper, workpiece) – exact oriented boxes
  const boxes = robotBoxes(tool, payload, fk);
  for (const b of boxes) {
    const br = Math.hypot(...b.h);
    for (const w of world) {
      const pc = w.prim.center;
      const pr = w.prim.type === 'box' ? Math.hypot(...w.prim.half) : Math.hypot(w.prim.radius, w.prim.halfHeight);
      const lb = Math.hypot(b.c[0] - pc[0], b.c[1] - pc[1], b.c[2] - pc[2]) - br - pr;
      if (!needExact(lb)) continue;
      if (opts.stopBelow !== undefined && lb >= opts.stopBelow && closest) continue;
      // only the exact value below this threshold matters (closest pair / report margin / boolean query)
      const thr = opts.stopBelow !== undefined ? opts.stopBelow : closest ? Math.max((closest as ContactInfo).distance, opts.reportMargin) : Infinity;
      const d = boxPrimitiveDistance(b, w.prim, thr);
      consider({ part: b.part, target: w.label, kind: w.isZone ? 'zone' : 'obstacle', obstacleId: w.obstacleId, distance: d.distance, pRobot: d.pRobot, pOther: d.pOther });
      if (opts.stopBelow !== undefined && d.distance < opts.stopBelow) return finish();
    }
    if (opts.floor) {
      const low = boxCorners(b).reduce((m, p) => (p[2] < m[2] ? p : m));
      consider({ part: b.part, target: 'Boden', kind: 'floor', distance: low[2], pRobot: low, pOther: [low[0], low[1], 0] });
      if (opts.stopBelow !== undefined && low[2] < opts.stopBelow) return finish();
    }
  }
  if (opts.selfCollision) {
    type Part = { part: string; cap?: RobotCapsule; s: Support; c: Vec3; r: number };
    const partsOf = (l: number): Part[] => [
      ...caps.filter((c) => c.link === l).map((c) => ({ part: c.part, cap: c, s: capSupport(c), c: c.a, r: c.r + Math.hypot(c.b[0] - c.a[0], c.b[1] - c.a[1], c.b[2] - c.a[2]) })),
      ...boxes.filter((b) => b.link === l).map((b) => ({ part: b.part, s: supportOBB(b.c, b.R, b.h), c: b.c, r: Math.hypot(...b.h) })),
    ];
    for (const [la, lb] of SELF_PAIRS) {
      for (const ca of partsOf(la))
        for (const cb of partsOf(lb)) {
          if (ca.cap && cb.cap) {
            // capsule–capsule: exact closed form (fast)
            const sg = segmentSegment(ca.cap.a, ca.cap.b, cb.cap.a, cb.cap.b);
            consider({ part: ca.part, target: cb.part, kind: 'self', distance: sg.d - ca.cap.r - cb.cap.r, pRobot: sg.c1, pOther: sg.c2 });
            continue;
          }
          const lbd = Math.hypot(ca.c[0] - cb.c[0], ca.c[1] - cb.c[1], ca.c[2] - cb.c[2]) - ca.r - cb.r;
          if (!needExact(lbd)) continue;
          const thr = opts.stopBelow !== undefined ? opts.stopBelow : closest ? Math.max((closest as ContactInfo).distance, opts.reportMargin) : Infinity;
          const g = gjkDistance(ca.s, cb.s, sub(cb.c, ca.c), thr);
          consider({ part: ca.part, target: cb.part, kind: 'self', distance: g.intersect ? -1e-3 : g.distance, pRobot: g.pa, pOther: g.pb });
        }
    }
  }
  return finish();
  function finish(): CollisionReport {
    const c = closest as ContactInfo | null;
    return { minClearance: c ? c.distance : Infinity, closest: c, contacts };
  }
}

/** Fast boolean validity test used by the sampling-based planner. */
export function isConfigFree(
  model: RobotModel, tool: ToolSpec, payload: PayloadSpec, q: number[], world: WorldPrimitive[], margin: number, opts: CollisionOptions,
): boolean {
  return checkConfiguration(model, tool, payload, q, world, { ...opts, reportMargin: -Infinity, stopBelow: margin }).minClearance >= margin;
}
