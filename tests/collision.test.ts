import { describe, expect, it } from 'vitest';
import { capsulePrimitiveDistance, sdfBox, sdfCylinder, segmentSegment, OBB } from '../src/core/collision/geometry';
import { checkConfiguration, expandObstacles, Obstacle } from '../src/core/collision/world';
import { createDefaultRobot, defaultPayload, defaultTool, HOME_Q } from '../src/core/robot/model';
import { forwardKinematics } from '../src/core/robot/kinematics';
import { defaultScenario } from '../src/core/sim/defaults';
import { simulate } from '../src/core/sim/simulate';

const box: OBB = { type: 'box', center: [0, 0, 0], half: [1, 1, 1], yaw: 0 };

describe('signed distance primitives', () => {
  it('box SDF outside, on surface and inside', () => {
    expect(sdfBox(box, [2, 0, 0])).toBeCloseTo(1, 12);
    expect(sdfBox(box, [2, 2, 0])).toBeCloseTo(Math.SQRT2, 12);
    expect(sdfBox(box, [1, 0, 0])).toBeCloseTo(0, 12);
    expect(sdfBox(box, [0.5, 0, 0])).toBeCloseTo(-0.5, 12);
  });

  it('rotated box (yaw 45°) uses the rotated extents', () => {
    const b: OBB = { ...box, yaw: Math.PI / 4 };
    // corner of rotated unit box lies on the x-axis at sqrt(2)
    expect(sdfBox(b, [Math.SQRT2 + 0.5, 0, 0])).toBeCloseTo(0.5, 9);
  });

  it('vertical cylinder SDF', () => {
    const c = { type: 'cylinder' as const, center: [0, 0, 1] as [number, number, number], radius: 0.5, halfHeight: 1 };
    expect(sdfCylinder(c, [1.5, 0, 1])).toBeCloseTo(1, 12);
    expect(sdfCylinder(c, [0, 0, 3])).toBeCloseTo(1, 12);
    expect(sdfCylinder(c, [0, 0, 1])).toBeCloseTo(-0.5, 12);
  });

  it('capsule–box distance finds the exact minimum along the segment', () => {
    // segment parallel to the top face, 0.5 above, radius 0.1 -> clearance 0.4
    const d = capsulePrimitiveDistance([-3, 0, 1.5], [3, 0, 1.5], 0.1, box);
    expect(d.distance).toBeCloseTo(0.4, 6);
    // segment passing diagonally near a corner: closest point is interior to the segment
    const d2 = capsulePrimitiveDistance([3, 1.5, 0], [1.5, 3, 0], 0, box);
    // closest segment point (2.25, 2.25) to box corner (1, 1)
    expect(d2.distance).toBeCloseTo(Math.hypot(1.25, 1.25), 6);
    // penetrating segment -> negative clearance
    const d3 = capsulePrimitiveDistance([-3, 0, 0.8], [3, 0, 0.8], 0.1, box);
    expect(d3.distance).toBeLessThan(0);
  });

  it('segment–segment closest points', () => {
    const r = segmentSegment([0, 0, 0], [1, 0, 0], [0.5, -1, 1], [0.5, 1, 1]);
    expect(r.d).toBeCloseTo(1, 12);
    expect(r.c1[0]).toBeCloseTo(0.5, 12);
  });
});

describe('robot vs world', () => {
  const model = createDefaultRobot(), tool = defaultTool(), payload = defaultPayload();
  const opts = { floor: true, selfCollision: true, reportMargin: 0.05 };

  it('free space -> positive clearance; box around TCP -> collision', () => {
    const fk = forwardKinematics(model, HOME_Q, tool);
    const far: Obstacle[] = [{ id: 'a', name: 'A', kind: 'box', position: [-1.5, -1.5, 0.5], size: [0.2, 0.2, 0.2], yaw: 0, enabled: true }];
    const free = checkConfiguration(model, tool, payload, HOME_Q, expandObstacles(far), opts);
    expect(free.minClearance).toBeGreaterThan(0);
    expect(free.contacts.length).toBe(0);
    const hit: Obstacle[] = [{ id: 'b', name: 'B', kind: 'box', position: fk.tcp.p, size: [0.2, 0.2, 0.2], yaw: 0, enabled: true }];
    const rep = checkConfiguration(model, tool, payload, HOME_Q, expandObstacles(hit), opts);
    expect(rep.minClearance).toBeLessThan(0);
    expect(rep.closest?.target).toBe('B');
  });

  it('disabled obstacles are ignored; machine expands into 6 primitives', () => {
    const obs: Obstacle[] = [
      { id: 'm', name: 'M', kind: 'machine', position: [2, 0, 0], size: [1, 1, 2], yaw: 0, enabled: true },
      { id: 'x', name: 'X', kind: 'box', position: [0, 0, 0], size: [1, 1, 1], yaw: 0, enabled: false },
    ];
    expect(expandObstacles(obs)).toHaveLength(6);
  });
});

describe('obstacle-aware planning', () => {
  it('PTP collides with the machine in the default cell, RRT finds a collision-free path', () => {
    const base = defaultScenario();
    const ptp = simulate({ ...base, planner: 'ptp' });
    expect(ptp.status).toBe('collision');
    expect(ptp.events.some((e) => e.code === 'COLLISION' && e.position)).toBe(true);

    const rrt = simulate({ ...base, planner: 'rrt' });
    expect(rrt.path.ok).toBe(true);
    expect(rrt.ok).toBe(true);
    for (const s of rrt.samples) expect(s.clearance).toBeGreaterThan(0);
    // RRT keeps at least (approximately) the planning margin on the executed polyline
    expect(rrt.metrics!.minClearance).toBeGreaterThan(base.safety.planningMargin - 0.005);
  });

  it('RRT is deterministic for a fixed seed', () => {
    const base = defaultScenario();
    const a = simulate({ ...base, planner: 'rrt' });
    const b = simulate({ ...base, planner: 'rrt' });
    expect(a.metrics!.duration).toBe(b.metrics!.duration);
  });
});
