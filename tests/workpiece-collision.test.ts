import { describe, expect, it } from 'vitest';
import { gjkDistance, supportOBB, supportYawBox, supportVCylinder } from '../src/core/collision/gjk';
import { sdf, Primitive } from '../src/core/collision/geometry';
import { checkConfiguration, expandObstacles, robotBoxes, boxPrimitiveDistance, Obstacle, RobotBox } from '../src/core/collision/world';
import { createDefaultRobot, defaultPayload, defaultTool, HOME_Q } from '../src/core/robot/model';
import { forwardKinematics } from '../src/core/robot/kinematics';
import { defaultScenario } from '../src/core/sim/defaults';
import { defaultProgram, simulateProgram } from '../src/core/program/program';
import { fromABC, mulberry32, add, mulMV, Vec3 } from '../src/core/math/linalg';

/** Brute force: minimum SDF over a dense grid on the box surface (upper bound of true distance). */
function bruteBox(b: RobotBox, prim: Primitive, n = 16) {
  let m = Infinity;
  for (let i = 0; i <= n; i++) for (let j = 0; j <= n; j++) for (let k = 0; k <= n; k++) {
    if (!(i === 0 || i === n || j === 0 || j === n || k === 0 || k === n)) continue;
    m = Math.min(m, sdf(prim, add(b.c, mulMV(b.R, [(-1 + (2 * i) / n) * b.h[0], (-1 + (2 * j) / n) * b.h[1], (-1 + (2 * k) / n) * b.h[2]]))));
  }
  return m;
}

describe('GJK distance', () => {
  it('matches brute force for random and axis-aligned box/box and box/cylinder pairs', () => {
    const rnd = mulberry32(11);
    for (let t = 0; t < 600; t++) {
      const aligned = t % 2 === 1;
      const c: Vec3 = [rnd() * 2 - 1, rnd() * 2 - 1, rnd() * 2 - 1];
      const R = aligned ? fromABC((Math.floor(rnd() * 4) * Math.PI) / 2, 0, Math.PI) : fromABC(rnd() * 6, rnd() * 3 - 1.5, rnd() * 6);
      const h: Vec3 = [0.05 + rnd() * 0.2, 0.05 + rnd() * 0.2, 0.05 + rnd() * 0.2];
      const pc: Vec3 = [rnd() * 0.6 - 0.3, rnd() * 0.6 - 0.3, rnd() * 0.6 - 0.3];
      const ph: Vec3 = [0.05 + rnd() * 0.4, 0.05 + rnd() * 0.4, 0.05 + rnd() * 0.4];
      const cyl = t % 3 === 0;
      const yaw = aligned ? 0 : rnd() * 6;
      const prim: Primitive = cyl ? { type: 'cylinder', center: pc, radius: ph[0], halfHeight: ph[2] } : { type: 'box', center: pc, half: ph, yaw };
      const g = gjkDistance(supportOBB(c, R, h), cyl ? supportVCylinder(pc, ph[0], ph[2]) : supportYawBox(pc, yaw, ph), [pc[0] - c[0], pc[1] - c[1], pc[2] - c[2]]);
      const brute = bruteBox({ part: '', link: 7, c, R, h }, prim, 10);
      if (brute > 0.005) {
        expect(g.intersect).toBe(false);
        expect(g.distance).toBeLessThanOrEqual(brute + 1e-9);
        expect(g.distance).toBeGreaterThan(brute - 0.02); // grid resolution of the brute force
      }
    }
  });

  it('regression: flat simplex near an aligned wall is not reported as intersection', () => {
    const b: RobotBox = { part: 'W', link: 7, c: [0.602, -0.596, 1.189], R: fromABC(0.3, 0, Math.PI), h: [0.06, 0.06, 0.05] };
    const wall: Primitive = { type: 'box', center: [1.3, -0.61, 1.05], half: [0.55, 0.04, 1.05], yaw: 0 };
    const d = boxPrimitiveDistance(b, wall).distance;
    expect(d).toBeGreaterThan(0);
    expect(d).toBeCloseTo(bruteBox(b, wall, 40), 3);
  });
});

describe('workpiece and gripper in the collision model', () => {
  const model = createDefaultRobot(), tool = defaultTool();
  const opts = { floor: false, selfCollision: false, reportMargin: 0.05 };

  it('detects an obstacle touching only a corner of a wide workpiece (missed by the old sphere model)', () => {
    const payload = { ...defaultPayload(), size: [0.4, 0.4, 0.05] as Vec3 };
    const fk = forwardKinematics(model, HOME_Q, tool);
    const box = robotBoxes(tool, payload, fk).find((b) => b.link === 7)!;
    // corner of the workpiece in world coordinates; place a small cube 1 cm inside that corner
    const corner = add(box.c, mulMV(box.R, [box.h[0], box.h[1], 0]));
    const dir = add(corner, [-box.c[0], -box.c[1], -box.c[2]]);
    const len = Math.hypot(dir[0], dir[1]);
    const u: Vec3 = [dir[0] / len, dir[1] / len, 0];
    // 10 cm cube centred 4 cm outside the corner -> overlaps the corner by 1 cm.
    // The former sphere model (r = 0.2 m) would have reported ~7 cm clearance here.
    const obs: Obstacle[] = [{ id: 'o', name: 'Ecke', kind: 'box', position: add(corner, [u[0] * 0.04, u[1] * 0.04, 0]), size: [0.1, 0.1, 0.1], yaw: Math.atan2(u[1], u[0]), enabled: true }];
    const rep = checkConfiguration(model, tool, payload, HOME_Q, expandObstacles(obs), opts);
    expect(rep.minClearance).toBeLessThan(0);
    expect(rep.closest?.part).toBe('Werkstück (Nutzlast)');
  });

  it('reported clearance equals the true box distance; no workpiece without mass', () => {
    const payload = defaultPayload();
    const fk = forwardKinematics(model, HOME_Q, tool);
    const box = robotBoxes(tool, payload, fk).find((b) => b.link === 7)!;
    const obs: Obstacle[] = [{ id: 'o', name: 'Box', kind: 'box', position: add(box.c, [0.25, 0.05, 0]), size: [0.2, 0.2, 0.2], yaw: 0.4, enabled: true }];
    const world = expandObstacles(obs);
    const rep = checkConfiguration(model, tool, payload, HOME_Q, world, opts);
    expect(rep.minClearance).toBeCloseTo(bruteBox(box, world[0].prim, 40), 3);
    expect(robotBoxes(tool, { ...payload, mass: 0 }, fk).some((b) => b.link === 7)).toBe(false);
  });

  it('gripper body is modelled as a box (wider than the adapter capsule)', () => {
    const fk = forwardKinematics(model, HOME_Q, tool);
    const body = robotBoxes(tool, { ...defaultPayload(), mass: 0 }, fk).find((b) => b.part === 'Greifer')!;
    expect(body.h[1]).toBeCloseTo(0.065, 9);
    expect(body.h[1]).toBeGreaterThan(tool.radius);
  });

  it('default program: workpiece never penetrates and clearance matches the true box geometry', () => {
    const scn = defaultScenario();
    const r = simulateProgram(scn, defaultProgram());
    expect(r.ok).toBe(true);
    const world = expandObstacles(scn.obstacles);
    for (const s of r.samples.filter((x) => x.carried).filter((_, i) => i % 5 === 0)) {
      const fk = forwardKinematics(scn.model, s.q, scn.tool);
      const box = robotBoxes(scn.tool, scn.payload, fk).find((b) => b.link === 7)!;
      const trueMin = Math.min(...world.map((w) => bruteBox(box, w.prim, 8)));
      expect(trueMin).toBeGreaterThan(0);
      expect(s.clearance).toBeLessThanOrEqual(trueMin + 1e-6);
    }
  });
});
