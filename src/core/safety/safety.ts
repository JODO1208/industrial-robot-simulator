import { Vec3, RAD } from '../math/linalg';
import type { RobotModel, PayloadSpec, ToolSpec } from '../robot/model';
import type { ContactInfo } from '../collision/world';

/**
 * Conceptual safety model of the SIMULATION.
 *
 * IMPORTANT: This is NOT certified safety software. It does not implement ISO 10218-1/-2,
 * ISO/TS 15066 or IEC 60204-1. It only borrows their vocabulary and typical *concepts*
 * (reduced speed, protective separation, safeguarded spaces, stop categories) to illustrate
 * how planning, dynamics and safety constraints interact. Thresholds are example values.
 */

export type SafetyLevel = 'ok' | 'warning' | 'critical' | 'collision' | 'invalid' | 'stopped';

export const LEVEL_RANK: Record<SafetyLevel, number> = { ok: 0, warning: 1, critical: 2, collision: 3, invalid: 4, stopped: 5 };
export const LEVEL_LABEL: Record<SafetyLevel, string> = {
  ok: 'Normalbetrieb',
  warning: 'Warnung',
  critical: 'Kritischer Zustand',
  collision: 'Kollision',
  invalid: 'Ungültige Trajektorie',
  stopped: 'Simulationsstopp',
};
export const worst = (a: SafetyLevel, b: SafetyLevel): SafetyLevel => (LEVEL_RANK[a] >= LEVEL_RANK[b] ? a : b);

export interface SafetyConfig {
  /** Minimum separation robot <-> obstacles; below = warning [m]. */
  safetyDistance: number;
  /** Clearance the obstacle-avoiding planner keeps [m]. */
  planningMargin: number;
  /** Reduced speed mode (concept of manual/T1 operation, TCP <= 250 mm/s). */
  reducedSpeed: boolean;
  reducedSpeedLimit: number; // m/s
  /** Cartesian workspace limits for the TCP [m]. */
  workspaceMin: Vec3;
  workspaceMax: Vec3;
  /** Utilisation above this ratio raises a warning. */
  torqueWarnRatio: number;
  jointLimitWarnDeg: number;
  floor: boolean;
  selfCollision: boolean;
}

export const defaultSafety = (): SafetyConfig => ({
  safetyDistance: 0.05,
  planningMargin: 0.03,
  reducedSpeed: false,
  reducedSpeedLimit: 0.25,
  workspaceMin: [-1.8, -1.8, 0.0],
  workspaceMax: [1.8, 1.8, 2.2],
  torqueWarnRatio: 0.85,
  jointLimitWarnDeg: 3,
  floor: true,
  selfCollision: true,
});

export type SafetyCode =
  | 'PLAN_FAILED' | 'IK_START' | 'IK_GOAL' | 'WORKSPACE' | 'JOINT_LIMIT' | 'JOINT_LIMIT_NEAR'
  | 'VEL_LIMIT' | 'TORQUE_OVERLOAD' | 'TORQUE_HIGH' | 'STATIC_OVERLOAD' | 'COLLISION' | 'ZONE_VIOLATION'
  | 'SELF_COLLISION' | 'FLOOR' | 'CLEARANCE' | 'TCP_SPEED' | 'PAYLOAD_OVER' | 'PAYLOAD_HIGH' | 'SINGULARITY'
  | 'DURATION_UNREACHABLE' | 'ESTOP';

export interface SafetyEvent {
  id: string;
  level: SafetyLevel;
  code: SafetyCode;
  title: string;
  detail: string;
  tStart: number | null;
  tEnd: number | null;
  joint?: number;
  position?: Vec3; // location in the 3D scene
  otherPosition?: Vec3;
  value?: number;
}

export interface SampleSafetyInput {
  t: number;
  q: number[];
  qd: number[];
  util: number[];
  utilStatic: number[];
  tcp: Vec3;
  tcpSpeed: number;
  clearance: number;
  contact: ContactInfo | null;
  singular: { wrist: boolean; shoulder: boolean; elbow: boolean };
}

/** Per-sample level + aggregated events (consecutive samples merged). */
export function evaluateSafety(
  model: RobotModel, cfg: SafetyConfig, samples: SampleSafetyInput[], payload: PayloadSpec, tool: ToolSpec,
): { levels: SafetyLevel[]; events: SafetyEvent[] } {
  const levels: SafetyLevel[] = samples.map(() => 'ok');
  const open = new Map<string, SafetyEvent>();
  const events: SafetyEvent[] = [];
  const close = (key: string) => { const e = open.get(key); if (e) { events.push(e); open.delete(key); } };

  const raise = (i: number, key: string, ev: Omit<SafetyEvent, 'id' | 'tStart' | 'tEnd'>, better?: (prev: SafetyEvent) => boolean) => {
    levels[i] = worst(levels[i], ev.level);
    const t = samples[i].t;
    const e = open.get(key);
    if (e) {
      e.tEnd = t;
      if (better && better(e)) Object.assign(e, ev, { id: e.id, tStart: e.tStart, tEnd: t });
    } else open.set(key, { ...ev, id: `${key}@${t.toFixed(3)}`, tStart: t, tEnd: t });
  };

  samples.forEach((s, i) => {
    const active = new Set<string>();
    const mark = (key: string, ev: Omit<SafetyEvent, 'id' | 'tStart' | 'tEnd'>, better?: (p: SafetyEvent) => boolean) => { active.add(key); raise(i, key, ev, better); };

    // --- joint limits
    s.q.forEach((q, k) => {
      const [lo, hi] = model.joints[k].limits;
      const margin = Math.min(q - lo, hi - q);
      if (margin < -1e-6) mark(`JL${k}`, { level: 'invalid', code: 'JOINT_LIMIT', title: `${model.joints[k].name}: Gelenkgrenze überschritten`, detail: `${(q * RAD).toFixed(1)}° außerhalb [${(lo * RAD).toFixed(0)}°, ${(hi * RAD).toFixed(0)}°]`, joint: k, position: s.tcp, value: q * RAD });
      else if (margin * RAD < cfg.jointLimitWarnDeg) mark(`JLN${k}`, { level: 'warning', code: 'JOINT_LIMIT_NEAR', title: `${model.joints[k].name}: nahe Gelenkgrenze`, detail: `Abstand zur Grenze ${(margin * RAD).toFixed(1)}°`, joint: k, position: s.tcp, value: margin * RAD });
      if (Math.abs(s.qd[k]) > model.joints[k].vmax * 1.001)
        mark(`VL${k}`, { level: 'critical', code: 'VEL_LIMIT', title: `${model.joints[k].name}: Geschwindigkeitsgrenze überschritten`, detail: `${(Math.abs(s.qd[k]) * RAD).toFixed(0)}°/s > ${(model.joints[k].vmax * RAD).toFixed(0)}°/s`, joint: k, position: s.tcp });
    });

    // --- torque
    s.util.forEach((u, k) => {
      if (s.utilStatic[k] > 1)
        mark(`SO${k}`, { level: 'critical', code: 'STATIC_OVERLOAD', title: `${model.joints[k].name}: statische Überlast`, detail: `Haltemoment allein ${(s.utilStatic[k] * 100).toFixed(0)} % des zulässigen Moments – Nutzlast/Pose nicht haltbar`, joint: k, position: s.tcp, value: s.utilStatic[k] }, (p) => (p.value ?? 0) < s.utilStatic[k]);
      else if (u > 1)
        mark(`TO${k}`, { level: 'critical', code: 'TORQUE_OVERLOAD', title: `${model.joints[k].name}: Momentenüberlast`, detail: `Spitzenauslastung ${(u * 100).toFixed(0)} % des zulässigen Gelenkmoments`, joint: k, position: s.tcp, value: u }, (p) => (p.value ?? 0) < u);
      else if (u > cfg.torqueWarnRatio)
        mark(`TH${k}`, { level: 'warning', code: 'TORQUE_HIGH', title: `${model.joints[k].name}: hohe Momentenauslastung`, detail: `${(u * 100).toFixed(0)} % (Warnschwelle ${(cfg.torqueWarnRatio * 100).toFixed(0)} %)`, joint: k, position: s.tcp, value: u }, (p) => (p.value ?? 0) < u);
    });

    // --- collisions & clearance
    const c = s.contact;
    if (c) {
      if (c.distance < 0) {
        const code: SafetyCode = c.kind === 'zone' ? 'ZONE_VIOLATION' : c.kind === 'self' ? 'SELF_COLLISION' : c.kind === 'floor' ? 'FLOOR' : 'COLLISION';
        const title = c.kind === 'zone' ? `Schutzbereich verletzt: ${c.target}` : c.kind === 'self' ? `Selbstkollision: ${c.part} ↔ ${c.target}` : `Kollision: ${c.part} ↔ ${c.target}`;
        mark(`C:${c.part}:${c.target}`, { level: 'collision', code, title, detail: `Eindringtiefe ${(-c.distance * 1000).toFixed(0)} mm`, position: c.pRobot, otherPosition: c.pOther, value: c.distance }, (p) => (p.value ?? 0) > c.distance);
      } else if (c.distance < cfg.safetyDistance && c.kind !== 'self') {
        mark(`D:${c.target}`, { level: 'warning', code: 'CLEARANCE', title: `Sicherheitsabstand unterschritten: ${c.target}`, detail: `${c.part}: ${(c.distance * 1000).toFixed(0)} mm < ${(cfg.safetyDistance * 1000).toFixed(0)} mm`, position: c.pRobot, otherPosition: c.pOther, value: c.distance }, (p) => (p.value ?? 0) > c.distance);
      }
    }

    // --- workspace
    const out = s.tcp.some((v, k) => v < cfg.workspaceMin[k] - 1e-9 || v > cfg.workspaceMax[k] + 1e-9);
    if (out) mark('WS', { level: 'critical', code: 'WORKSPACE', title: 'TCP außerhalb der Arbeitsraumgrenze', detail: `TCP (${s.tcp.map((v) => (v * 1000).toFixed(0)).join(', ')}) mm`, position: s.tcp });

    // --- TCP speed in reduced-speed mode
    if (cfg.reducedSpeed && s.tcpSpeed > cfg.reducedSpeedLimit * 1.01)
      mark('TS', { level: 'critical', code: 'TCP_SPEED', title: 'Reduzierte Geschwindigkeit überschritten', detail: `${(s.tcpSpeed * 1000).toFixed(0)} mm/s > ${(cfg.reducedSpeedLimit * 1000).toFixed(0)} mm/s`, position: s.tcp, value: s.tcpSpeed }, (p) => (p.value ?? 0) < s.tcpSpeed);

    // --- singularities
    const sg = s.singular;
    if (sg.wrist || sg.shoulder || sg.elbow) {
      const which = [sg.wrist && 'Hand', sg.shoulder && 'Schulter', sg.elbow && 'Ellbogen'].filter(Boolean).join(', ');
      mark('SG', { level: 'warning', code: 'SINGULARITY', title: `Nähe Singularität (${which})`, detail: 'Hohe Gelenkgeschwindigkeiten bei kleinen TCP-Bewegungen möglich', position: s.tcp });
    }

    for (const key of [...open.keys()]) if (!active.has(key)) close(key);
  });
  for (const key of [...open.keys()]) close(key);

  // --- global checks
  const total = payload.mass + tool.mass;
  if (total > model.ratedPayload)
    events.unshift({ id: 'PAYLOAD_OVER', level: 'critical', code: 'PAYLOAD_OVER', title: 'Nennlast überschritten', detail: `Werkzeug + Werkstück = ${total.toFixed(1)} kg > Nennlast ${model.ratedPayload} kg (Beispielwert)`, tStart: null, tEnd: null, value: total });
  else if (total > 0.9 * model.ratedPayload)
    events.unshift({ id: 'PAYLOAD_HIGH', level: 'warning', code: 'PAYLOAD_HIGH', title: 'Last nahe Nennlast', detail: `${total.toFixed(1)} kg von ${model.ratedPayload} kg`, tStart: null, tEnd: null, value: total });

  return { levels, events };
}

export const overallLevel = (events: SafetyEvent[]): SafetyLevel => events.reduce<SafetyLevel>((a, e) => worst(a, e.level), 'ok');
