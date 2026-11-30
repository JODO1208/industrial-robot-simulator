import { create } from 'zustand';
import { Scenario, SimulationResult, simulate, sampleAt, lerpArr } from '../core/sim/simulate';
import { defaultScenario } from '../core/sim/defaults';
import { Obstacle, ObstacleKind } from '../core/collision/world';
import { Vec3 } from '../core/math/linalg';
import { explainChange } from '../core/sim/explain';
import { Candidate, Weights, OptimizeOptions, defaultOptimizeOptions, optimize } from '../core/optimize/optimize';

/**
 * Application state (UI layer). The simulation core is pure; this store only orchestrates:
 * scenario editing -> (debounced) re-simulation -> playback.
 */

export type RunState = 'idle' | 'playing' | 'paused' | 'finished' | 'stopping' | 'stopped';
export type BottomTab = 'joints' | 'torques' | 'tcp' | 'control' | 'compare' | 'safety' | 'model';
export type PickMode = null | 'start' | 'goal' | 'via';
export type Selection = { type: 'obstacle'; id: string } | { type: 'start' } | { type: 'goal' } | { type: 'via'; index: number } | null;

export interface ViewOptions {
  frames: boolean;
  axes: boolean;
  tcp: boolean;
  path: boolean;
  tree: boolean;
  capsules: boolean;
  clearance: boolean;
  ghost: boolean;
  workspace: boolean;
  follow: boolean;
  planAnimation: boolean;
  torqueColors: boolean;
}

interface StopState {
  kind: 0 | 1;
  /** Trajectory time when the stop was triggered */
  t0: number;
  /** Wall-clock ramp duration for category-1-like stop [s] */
  rampDuration: number;
  /** elapsed ramp time */
  elapsed: number;
}

export interface AppState {
  scenario: Scenario;
  /** Scenario that produced `result` (for before/after comparison). */
  lastScenario?: Scenario;
  result: SimulationResult | null;
  previous: { scenario: Scenario; result: SimulationResult } | null;
  pinned: boolean;
  explanation: string[];
  computing: boolean;
  planVersion: number;
  planAnimStart: number; // performance.now() when last plan arrived

  // playback
  t: number;
  rate: number;
  run: RunState;
  stop: StopState | null;
  /** time-dilation factor during a controlled stop (1 = nominal) */
  dilation: number;

  // UI
  view: ViewOptions;
  selection: Selection;
  gizmoMode: 'translate' | 'rotate' | 'scale';
  pickMode: PickMode;
  hoverT: number | null;
  hoverClient: [number, number] | null;
  focusPoint: Vec3 | null;
  bottomTab: BottomTab;
  panels: { left: boolean; right: boolean; bottom: boolean };
  selectedJoints: boolean[];
  highlightEvent: string | null;

  // optimisation
  weights: Weights;
  optOptions: OptimizeOptions;
  candidates: Candidate[];
  optimizing: boolean;
  previewCandidate: string | null;

  // actions
  update: (fn: (s: Scenario) => Scenario, opts?: { immediate?: boolean }) => void;
  replan: () => void;
  setT: (t: number) => void;
  play: () => void;
  pause: () => void;
  stopPlayback: () => void;
  reset: () => void;
  step: (dir: 1 | -1) => void;
  setRate: (r: number) => void;
  tick: (dtWall: number) => void;
  emergencyStop: (kind: 0 | 1) => void;
  acknowledge: () => void;
  setView: (v: Partial<ViewOptions>) => void;
  select: (s: Selection) => void;
  setGizmoMode: (m: AppState['gizmoMode']) => void;
  setPickMode: (m: PickMode) => void;
  setHoverT: (t: number | null, client?: [number, number] | null) => void;
  focus: (p: Vec3 | null) => void;
  setBottomTab: (t: BottomTab) => void;
  togglePanel: (p: keyof AppState['panels']) => void;
  toggleJoint: (k: number) => void;
  addObstacle: (kind: ObstacleKind) => void;
  updateObstacle: (id: string, patch: Partial<Obstacle>) => void;
  removeObstacle: (id: string) => void;
  setPinned: (p: boolean) => void;
  setWeights: (w: Partial<Weights>) => void;
  setOptOptions: (o: Partial<OptimizeOptions>) => void;
  runOptimization: () => void;
  applyCandidate: (id: string) => void;
  setPreviewCandidate: (id: string | null) => void;
  setHighlightEvent: (id: string | null) => void;
  loadScenario: (s: Scenario) => void;
}

let debounce: ReturnType<typeof setTimeout> | null = null;
let obstacleCounter = 1;

const OBSTACLE_DEFAULTS: Record<ObstacleKind, Omit<Obstacle, 'id'>> = {
  box: { name: 'Box', kind: 'box', position: [0.6, 0.6, 0.25], size: [0.4, 0.4, 0.5], yaw: 0, enabled: true },
  pillar: { name: 'Säule', kind: 'pillar', position: [0.7, 0.7, 0], size: [0.25, 0.25, 2.0], yaw: 0, enabled: true },
  machine: { name: 'Werkzeugmaschine', kind: 'machine', position: [0, 1.4, 0], size: [1.1, 1.3, 2.1], yaw: -Math.PI / 2, enabled: true },
  workpiece: { name: 'Werkstück', kind: 'workpiece', position: [0.7, 0.3, 0.1], size: [0.25, 0.2, 0.2], yaw: 0, enabled: true },
  zone: { name: 'Schutzbereich', kind: 'zone', position: [-0.9, 0.6, 1.0], size: [0.6, 0.8, 2.0], yaw: 0, enabled: true },
  table: { name: 'Tisch', kind: 'table', position: [0.6, 0.9, 0.35], size: [0.8, 0.5, 0.7], yaw: 0, enabled: true },
};

export const useStore = create<AppState>((set, get) => ({
  scenario: defaultScenario(),
  result: null,
  previous: null,
  pinned: false,
  explanation: [],
  computing: false,
  planVersion: 0,
  planAnimStart: 0,

  t: 0,
  rate: 1,
  run: 'idle',
  stop: null,
  dilation: 1,

  view: { frames: false, axes: true, tcp: true, path: true, tree: true, capsules: false, clearance: true, ghost: true, workspace: false, follow: false, planAnimation: true, torqueColors: true },
  selection: null,
  gizmoMode: 'translate',
  pickMode: null,
  hoverT: null,
  hoverClient: null,
  focusPoint: null,
  bottomTab: 'torques',
  panels: { left: true, right: true, bottom: true },
  selectedJoints: [true, true, true, true, true, true],
  highlightEvent: null,

  weights: { time: 40, energy: 20, load: 25, accel: 0, jerk: 0, safety: 15 },
  optOptions: defaultOptimizeOptions(),
  candidates: [],
  optimizing: false,
  previewCandidate: null,

  update: (fn, opts) => {
    set((s) => ({ scenario: fn(s.scenario) }));
    if (debounce) clearTimeout(debounce);
    if (opts?.immediate) get().replan();
    else debounce = setTimeout(() => get().replan(), 140);
  },

  replan: () => {
    const { scenario, result, previous, pinned, t, run } = get();
    set({ computing: true });
    // let the UI paint the "computing" state before the synchronous computation
    setTimeout(() => {
      const res = simulate(scenario);
      const prev = pinned && previous ? previous : result ? { scenario: get().lastScenario ?? scenario, result } : null;
      const explanation = prev ? explainChange(prev.scenario, prev.result, scenario, res) : [];
      const T = res.samples.length ? res.samples[res.samples.length - 1].t : 0;
      const keepRunning = run === 'playing';
      set({
        result: res,
        previous: prev,
        explanation,
        computing: false,
        planVersion: get().planVersion + 1,
        planAnimStart: performance.now(),
        t: Math.min(t, T),
        run: keepRunning ? 'playing' : run === 'stopped' || run === 'stopping' ? 'paused' : run === 'finished' ? 'paused' : run,
        stop: null,
        dilation: 1,
        lastScenario: scenario,
      });
    }, 10);
  },

  setT: (t) => {
    const r = get().result;
    const T = r?.samples.length ? r.samples[r.samples.length - 1].t : 0;
    set({ t: Math.max(0, Math.min(T, t)) });
  },
  play: () => {
    const { run, result, t } = get();
    if (run === 'stopped' || run === 'stopping') return;
    const T = result?.samples.length ? result.samples[result.samples.length - 1].t : 0;
    set({ run: 'playing', t: run === 'finished' || t >= T ? 0 : t });
  },
  pause: () => { if (get().run === 'playing') set({ run: 'paused' }); },
  stopPlayback: () => set({ run: 'idle', t: 0, stop: null, dilation: 1 }),
  reset: () => set({ run: 'idle', t: 0, stop: null, dilation: 1, hoverT: null }),
  step: (dir) => {
    const r = get().result;
    if (!r?.samples.length) return;
    const { i } = sampleAt(r.samples, get().t + 1e-9);
    const target = dir > 0 ? r.samples[Math.min(r.samples.length - 1, i + 1)].t : r.samples[Math.max(0, i - (get().t - r.samples[i].t > 1e-9 ? 0 : 1))].t;
    set({ t: Math.max(0, target), run: get().run === 'playing' ? 'paused' : get().run });
  },
  setRate: (rate) => set({ rate }),

  tick: (dtWall) => {
    const s = get();
    const r = s.result;
    if (!r?.samples.length) return;
    const T = r.samples[r.samples.length - 1].t;
    if (s.run === 'playing') {
      const t = s.t + dtWall * s.rate;
      if (t >= T) set({ t: T, run: 'finished' });
      else set({ t });
    } else if (s.run === 'stopping' && s.stop) {
      // category-1-like stop: path-preserving deceleration, time dilation ramps 1 -> 0
      const el = s.stop.elapsed + dtWall * s.rate;
      const d = Math.max(0, 1 - el / s.stop.rampDuration);
      const t = Math.min(T, s.t + dtWall * s.rate * d);
      if (d <= 0) set({ t, dilation: 0, run: 'stopped', stop: { ...s.stop, elapsed: el } });
      else set({ t, dilation: d, stop: { ...s.stop, elapsed: el } });
    }
  },

  emergencyStop: (kind) => {
    const s = get();
    const r = s.result;
    if (kind === 0 || s.run !== 'playing' || !r?.samples.length) {
      set({ run: 'stopped', stop: { kind: 0, t0: s.t, rampDuration: 0, elapsed: 0 }, dilation: 0 });
      return;
    }
    // braking time so that joint decelerations stay within amax: T_b = max_j |qd_j| / amax_j
    const { i, f } = sampleAt(r.samples, s.t);
    const a = r.samples[i], b = r.samples[i + 1] ?? a;
    const qd = lerpArr(a.qd, b.qd, f);
    const tb = Math.max(0.08, ...qd.map((v, k) => (2 * Math.abs(v)) / s.scenario.model.joints[k].amax));
    set({ run: 'stopping', stop: { kind: 1, t0: s.t, rampDuration: tb, elapsed: 0 } });
  },
  acknowledge: () => set({ run: 'paused', stop: null, dilation: 1 }),

  setView: (v) => set((s) => ({ view: { ...s.view, ...v } })),
  select: (selection) => set({ selection }),
  setGizmoMode: (gizmoMode) => set({ gizmoMode }),
  setPickMode: (pickMode) => set({ pickMode }),
  setHoverT: (hoverT, client) => set({ hoverT, hoverClient: hoverT === null ? null : client ?? null }),
  focus: (focusPoint) => set({ focusPoint }),
  setBottomTab: (bottomTab) => set((s) => ({ bottomTab, panels: { ...s.panels, bottom: true }, hoverT: null, hoverClient: null })),
  togglePanel: (p) => set((s) => ({ panels: { ...s.panels, [p]: !s.panels[p] } })),
  toggleJoint: (k) => set((s) => ({ selectedJoints: s.selectedJoints.map((v, i) => (i === k ? !v : v)) })),

  addObstacle: (kind) => {
    const d = OBSTACLE_DEFAULTS[kind];
    const id = `${kind}-${Date.now().toString(36)}-${obstacleCounter++}`;
    get().update((s) => ({ ...s, obstacles: [...s.obstacles, { ...d, id, name: `${d.name} ${obstacleCounter}`, position: [...d.position] as Vec3, size: [...d.size] as Vec3 }] }));
    set({ selection: { type: 'obstacle', id } });
  },
  updateObstacle: (id, patch) => get().update((s) => ({ ...s, obstacles: s.obstacles.map((o) => (o.id === id ? { ...o, ...patch } : o)) })),
  removeObstacle: (id) => {
    get().update((s) => ({ ...s, obstacles: s.obstacles.filter((o) => o.id !== id) }));
    if (get().selection?.type === 'obstacle') set({ selection: null });
  },
  setPinned: (pinned) => set({ pinned }),
  setWeights: (w) => set((s) => ({ weights: { ...s.weights, ...w } })),
  setOptOptions: (o) => set((s) => ({ optOptions: { ...s.optOptions, ...o } })),
  runOptimization: () => {
    set({ optimizing: true });
    setTimeout(() => {
      const { scenario, weights, optOptions } = get();
      const candidates = optimize(scenario, weights, optOptions);
      set({ candidates, optimizing: false, previewCandidate: null });
    }, 20);
  },
  applyCandidate: (id) => {
    const c = get().candidates.find((x) => x.id === id);
    if (!c) return;
    get().update((s) => ({
      ...s,
      planner: c.planner,
      limits: { ...s.limits, profile: c.profile, velScale: s.limits.velScale * c.speed, accScale: s.limits.accScale * c.speed, jerkScale: s.limits.jerkScale * c.speed, tcpVmax: s.limits.tcpVmax * c.speed, tcpAmax: s.limits.tcpAmax * c.speed },
      safety: { ...s.safety, planningMargin: c.margin },
    }), { immediate: true });
    set({ previewCandidate: null, candidates: [] });
  },
  setPreviewCandidate: (previewCandidate) => set({ previewCandidate }),
  setHighlightEvent: (highlightEvent) => set({ highlightEvent }),
  loadScenario: (s) => { set({ scenario: s, previous: null, pinned: false }); get().replan(); },
}));

/** Interpolated state at time t (for the 3D view / readouts). */
export function stateAt(result: SimulationResult | null, t: number) {
  if (!result?.samples.length) return null;
  const { i, f } = sampleAt(result.samples, t);
  const a = result.samples[i], b = result.samples[Math.min(i + 1, result.samples.length - 1)];
  return {
    i, f, a, b,
    q: lerpArr(a.q, b.q, f),
    qd: lerpArr(a.qd, b.qd, f),
    qdd: lerpArr(a.qdd, b.qdd, f),
    tau: lerpArr(a.tau, b.tau, f),
    util: lerpArr(a.util, b.util, f),
    tcp: lerpArr(a.tcp, b.tcp, f) as Vec3,
    tcpSpeed: a.tcpSpeed + (b.tcpSpeed - a.tcpSpeed) * f,
    tcpAcc: a.tcpAcc + (b.tcpAcc - a.tcpAcc) * f,
    sample: f < 0.5 ? a : b,
  };
}

