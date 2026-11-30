import { Metrics, Scenario, SimulationResult, simulate, solveStartGoal } from '../sim/simulate';
import { GeometricPath, PlannerType, planPath } from '../planning/planners';
import { ProfileType } from '../trajectory/profiles';
import { expandObstacles } from '../collision/world';

/**
 * Multi-criteria comparison / selection of motion strategies.
 *
 * Method (transparent, deliberately simple):
 *  1. Generate a discrete candidate set: path geometries (PTP, LIN, SPLINE, RRT with two
 *     clearance margins) x time-scaling profiles x speed overrides.
 *  2. Simulate each candidate with the full model (kinematics, dynamics, collision, safety).
 *  3. Hard constraints: candidates with collisions or invalid states are infeasible.
 *     Candidates with "critical" states (e.g. torque overload) are penalised or excluded.
 *  4. Each criterion c is min-max normalised over the feasible set: c_n = (c - min)/(max - min).
 *  5. Weighted sum  J = sum_k w_k c_n,k  with user weights (normalised to sum 1).
 *  6. Pareto-optimal (non-dominated) candidates are flagged.
 *
 * This is a discrete multi-criteria decision (weighted-sum scalarisation), not a continuous
 * optimal-control solution. The weighted sum only finds solutions on the convex hull of the
 * Pareto front; the result depends on the candidate set.
 */

export type Criterion = 'time' | 'energy' | 'load' | 'accel' | 'jerk' | 'safety';

export const CRITERIA: { key: Criterion; label: string; unit: string; describe: string }[] = [
  { key: 'time', label: 'Bewegungszeit', unit: 's', describe: 'Dauer der Bewegung' },
  { key: 'energy', label: 'Energie', unit: 'J', describe: 'vereinfachter Energiebedarf (mech. Arbeit + Kupferverluste, Beispielmodell)' },
  { key: 'load', label: 'Gelenkbelastung', unit: '%', describe: 'max. Momentenauslastung über alle Gelenke' },
  { key: 'accel', label: 'Beschleunigung', unit: '%', describe: 'max. Gelenkbeschleunigung relativ zur Grenze' },
  { key: 'jerk', label: 'Ruck', unit: '%', describe: 'max. Gelenkruck relativ zur Grenze' },
  { key: 'safety', label: 'Sicherheit', unit: 'mm', describe: 'minimaler Abstand zu Hindernissen (größer = besser)' },
];

export type Weights = Record<Criterion, number>;

export const criterionValue = (m: Metrics, c: Criterion): number => {
  switch (c) {
    case 'time': return m.duration;
    case 'energy': return m.energy;
    case 'load': return m.peakUtil;
    case 'accel': return m.maxAccNorm;
    case 'jerk': return m.maxJerkNorm;
    // lower is better -> use negative clearance (capped, clearance beyond 0.5 m adds nothing)
    case 'safety': return -Math.min(m.minClearance, 0.5);
  }
};

export interface Candidate {
  id: string;
  label: string;
  planner: PlannerType;
  profile: ProfileType;
  speed: number;
  margin: number;
  result: SimulationResult;
  feasible: boolean;
  penalised: boolean;
  values: Record<Criterion, number>;
  normalized: Record<Criterion, number>;
  score: number;
  pareto: boolean;
}

export interface OptimizeOptions {
  planners: PlannerType[];
  profiles: ProfileType[];
  speeds: number[];
  extraMargin: number; // additional RRT variant with larger clearance [m]
  excludeCritical: boolean;
}

export const defaultOptimizeOptions = (): OptimizeOptions => ({
  planners: ['ptp', 'lin', 'spline', 'rrt'],
  profiles: ['scurve', 'quintic', 'trapezoid'],
  speeds: [0.5, 0.75, 1.0],
  extraMargin: 0.12,
  excludeCritical: false,
});

/** Score an already simulated candidate set (pure function – unit tested). */
export function scoreCandidates(cands: Omit<Candidate, 'normalized' | 'score' | 'pareto'>[], weights: Weights, excludeCritical: boolean): Candidate[] {
  const wsum = CRITERIA.reduce((s, c) => s + Math.max(0, weights[c.key]), 0) || 1;
  const feas = cands.filter((c) => c.feasible && !(excludeCritical && c.penalised));
  const min: Record<string, number> = {}, max: Record<string, number> = {};
  for (const c of CRITERIA) {
    const vals = feas.map((x) => x.values[c.key]);
    min[c.key] = Math.min(...vals);
    max[c.key] = Math.max(...vals);
  }
  const out: Candidate[] = cands.map((x) => {
    const normalized = {} as Record<Criterion, number>;
    let score = 0;
    for (const c of CRITERIA) {
      const span = max[c.key] - min[c.key];
      const n = span > 1e-12 ? (x.values[c.key] - min[c.key]) / span : 0;
      normalized[c.key] = n;
      score += (Math.max(0, weights[c.key]) / wsum) * n;
    }
    const usable = x.feasible && !(excludeCritical && x.penalised);
    if (!usable) score = Infinity;
    else if (x.penalised) score += 0.5; // soft penalty for critical states (e.g. overload)
    return { ...x, normalized, score, pareto: false };
  });
  // Pareto front among usable candidates (minimisation in all criteria)
  const usable = out.filter((c) => isFinite(c.score));
  for (const a of usable) {
    a.pareto = !usable.some((b) => b !== a && CRITERIA.every((c) => b.values[c.key] <= a.values[c.key] + 1e-12) && CRITERIA.some((c) => b.values[c.key] < a.values[c.key] - 1e-12));
  }
  return out.sort((a, b) => a.score - b.score);
}

/** Run the full candidate generation + simulation + scoring. */
export function optimize(base: Scenario, weights: Weights, opts: OptimizeOptions): Candidate[] {
  const { startPose, goalPose, ikS, ikG } = solveStartGoal(base);
  if (!ikS.ok || !ikG.ok) return [];
  const world = expandObstacles(base.obstacles);
  const collision = { floor: base.safety.floor, selfCollision: base.safety.selfCollision, reportMargin: base.safety.safetyDistance };
  const geoms: { planner: PlannerType; margin: number; path: GeometricPath; label: string }[] = [];
  for (const planner of opts.planners) {
    if (planner === 'spline' && base.viaPoints.length === 0) continue;
    const margins = planner === 'rrt' ? [base.safety.planningMargin, base.safety.planningMargin + opts.extraMargin] : [base.safety.planningMargin];
    for (const margin of margins) {
      const path = planPath(planner, {
        model: base.model, tool: base.tool, payload: base.payload, startQ: ikS.q, goalQ: ikG.q, startPose, goalPose,
        viaPoints: base.viaPoints, world, collision, planningMargin: margin, rrt: base.rrt,
      });
      const label = planner.toUpperCase() + (planner === 'rrt' ? ` (Abstand ${(margin * 1000).toFixed(0)} mm)` : '');
      geoms.push({ planner, margin, path, label });
    }
  }
  const raw: Omit<Candidate, 'normalized' | 'score' | 'pareto'>[] = [];
  for (const g of geoms) {
    for (const profile of opts.profiles) {
      for (const speed of opts.speeds) {
        const scn: Scenario = {
          ...base,
          planner: g.planner,
          sampleDt: Math.max(base.sampleDt, 0.02),
          limits: { ...base.limits, profile, velScale: base.limits.velScale * speed, accScale: base.limits.accScale * speed, jerkScale: base.limits.jerkScale * speed, tcpVmax: base.limits.tcpVmax * speed, tcpAmax: base.limits.tcpAmax * speed, desiredDuration: null },
          safety: { ...base.safety, planningMargin: g.margin },
        };
        const result = simulate(scn, { path: g.path });
        const feasible = result.ok && !!result.metrics;
        const values = {} as Record<Criterion, number>;
        for (const c of CRITERIA) values[c.key] = result.metrics ? criterionValue(result.metrics, c.key) : Infinity;
        raw.push({
          id: `${g.planner}-${g.margin}-${profile}-${speed}`,
          label: `${g.label} · ${profile} · ${(speed * 100).toFixed(0)} %`,
          planner: g.planner, profile, speed, margin: g.margin, result, feasible,
          penalised: result.status === 'critical',
          values,
        });
      }
    }
  }
  return scoreCandidates(raw, weights, opts.excludeCritical);
}
