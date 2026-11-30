import { Vec3, add, mulMV, tApply, sub } from '../math/linalg';
import { PayloadSpec, RobotModel, ToolSpec } from '../robot/model';
import { FKResult, forwardKinematics } from '../robot/kinematics';
import { Primitive, capsulePrimitiveDistance, segmentSegment } from './geometry';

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

export function robotCapsules(model: RobotModel, tool: ToolSpec, payload: PayloadSpec, fk: FKResult): RobotCapsule[] {
  const caps: RobotCapsule[] = [];
  for (const c of model.baseCapsules) caps.push({ part: 'Sockel', link: -1, a: c.a, b: c.b, r: c.r });
  model.joints.forEach((j, i) => {
    for (const c of j.capsules)
      caps.push({ part: `Glied ${i + 1}`, link: i, a: tApply(fk.frames[i], c.a), b: tApply(fk.frames[i], c.b), r: c.r });
  });
  // tool: from flange to TCP (slightly shortened so the tip does not count as touching its own target)
  const f = fk.frames[5];
  if (tool.length > 0.01)
    caps.push({ part: 'Werkzeug', link: 6, a: tApply(f, [0.0, 0, 0]), b: tApply(f, [tool.length - 0.01, 0, 0]), r: tool.radius });
  if (payload.mass > 0) {
    const tcp = fk.tcp;
    const hz = payload.size[2] / 2;
    const r = Math.max(payload.size[0], payload.size[1]) / 2;
    const segHalf = Math.max(hz - r, 0);
    const c = add(mulMV(tcp.R, payload.com), tcp.p);
    const ax = mulMV(tcp.R, [0, 0, 1]);
    caps.push({ part: 'Werkstück (Nutzlast)', link: 7, a: sub(c, [ax[0] * segHalf, ax[1] * segHalf, ax[2] * segHalf]), b: add(c, [ax[0] * segHalf, ax[1] * segHalf, ax[2] * segHalf]), r: Math.min(r, hz + r) });
  }
  return caps;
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
  if (opts.selfCollision) {
    const byLink = (l: number) => caps.filter((c) => c.link === l);
    for (const [la, lb] of SELF_PAIRS) {
      for (const ca of byLink(la))
        for (const cb of byLink(lb)) {
          const s = segmentSegment(ca.a, ca.b, cb.a, cb.b);
          consider({ part: ca.part, target: cb.part, kind: 'self', distance: s.d - ca.r - cb.r, pRobot: s.c1, pOther: s.c2 });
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
