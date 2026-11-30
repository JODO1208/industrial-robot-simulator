import { createDefaultRobot, defaultPayload, defaultTool } from '../robot/model';
import { Obstacle } from '../collision/world';
import { defaultSafety } from '../safety/safety';
import { Scenario } from './simulate';

/** Default machine-tending cell: pick from a table, load into a machine tool. */
export function defaultObstacles(): Obstacle[] {
  return [
    { id: 'machine', name: 'Werkzeugmaschine', kind: 'machine', position: [1.3, 0, 0], size: [1.1, 1.3, 2.1], yaw: 0, enabled: true },
    { id: 'fixture', name: 'Spannvorrichtung', kind: 'workpiece', position: [1.05, 0, 0.91], size: [0.22, 0.22, 0.12], yaw: 0, enabled: true },
    { id: 'table', name: 'Bereitstelltisch', kind: 'table', position: [0.15, -1.0, 0.35], size: [0.7, 0.5, 0.7], yaw: 0, enabled: true },
    { id: 'pillar', name: 'Hallensäule', kind: 'pillar', position: [-0.7, 1.0, 0], size: [0.3, 0.3, 2.4], yaw: 0, enabled: true },
    { id: 'zone', name: 'Bedienerbereich', kind: 'zone', position: [-1.0, -0.7, 1.0], size: [0.6, 0.9, 2.0], yaw: 0, enabled: true },
  ];
}

export function defaultScenario(): Scenario {
  return {
    model: createDefaultRobot(),
    tool: defaultTool(),
    payload: defaultPayload(),
    gravity: 9.81,
    frictionScale: 1,
    externalForce: [0, 0, 0],
    start: { p: [0.15, -0.95, 0.95], abc: [0, 0, 180] },
    goal: { p: [1.05, 0, 1.15], abc: [0, 0, 180] },
    viaPoints: [],
    obstacles: defaultObstacles(),
    planner: 'rrt',
    limits: {
      profile: 'scurve',
      velScale: 0.8,
      accScale: 0.8,
      jerkScale: 0.8,
      tcpVmax: 1.5,
      tcpAmax: 5,
      tcpJmax: 40,
      rotVmax: 2.5,
      desiredDuration: null,
    },
    safety: defaultSafety(),
    dynamicScaling: true,
    rrt: { maxIterations: 4000, stepSize: 0.2, seed: 7, timeBudgetMs: 2500, smooth: false },
    sampleDt: 0.01,
  };
}
