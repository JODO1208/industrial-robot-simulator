import { DEG, Mat3, Vec3, add, mulMM, mulMV, rotY, scale, transpose, I3 } from '../math/linalg';

/**
 * Robot model description.
 *
 * The kinematic chain is described "URDF-style": each joint frame i is reached from the
 * previous frame by a constant translation `offset` (expressed in the previous frame at q = 0)
 * followed by a rotation q_i about the local `axis`. Link i is the rigid body moved by joint i
 * and is described in joint frame i.
 *
 * ALL NUMERIC VALUES BELOW ARE EXAMPLE PARAMETERS for a generic ~25 kg / ~1.6 m class
 * 6-axis industrial robot. They are plausible orders of magnitude chosen by the authors of
 * this project – they are NOT manufacturer data of any real robot.
 */

export type Axis = 'x' | 'y' | 'z';

export interface Capsule {
  a: Vec3; // segment start in link frame
  b: Vec3; // segment end in link frame
  r: number; // radius [m]
}

export interface LinkInertia {
  mass: number; // kg
  com: Vec3; // centre of mass in link frame [m]
  inertia: Mat3; // inertia tensor about the COM, expressed in link frame [kg m^2]
}

export interface JointSpec {
  name: string;
  axis: Axis;
  offset: Vec3;
  limits: [number, number]; // rad
  vmax: number; // rad/s
  amax: number; // rad/s^2  (planning limit)
  jmax: number; // rad/s^3  (planning limit)
  torqueMax: number; // Nm, joint (output) side, example value
  armature: number; // reflected rotor inertia on joint side [kg m^2]
  viscous: number; // Nm s/rad
  coulomb: number; // Nm
  link: LinkInertia;
  capsules: Capsule[];
}

export interface ToolSpec {
  mass: number; // kg
  length: number; // flange -> TCP along flange x-axis [m]
  com: Vec3; // tool COM in TCP frame [m]
  inertiaDiag: Vec3; // principal inertia about tool COM, TCP frame axes [kg m^2]
  radius: number; // collision radius [m]
}

export interface PayloadSpec {
  mass: number; // kg
  com: Vec3; // payload COM in TCP frame [m]
  size: Vec3; // box dimensions (for inertia + visualisation) [m]
}

export interface RobotModel {
  name: string;
  joints: JointSpec[];
  baseCapsules: Capsule[];
  ratedPayload: number; // kg, example rated payload incl. tool
  reach: number; // m, approx.
}

export const diagInertia = (ixx: number, iyy: number, izz: number): Mat3 => [ixx, 0, 0, 0, iyy, 0, 0, 0, izz];

/** Solid box inertia about its centre (dimensions lx, ly, lz). */
export const boxInertia = (m: number, s: Vec3): Mat3 =>
  diagInertia(
    (m * (s[1] ** 2 + s[2] ** 2)) / 12,
    (m * (s[0] ** 2 + s[2] ** 2)) / 12,
    (m * (s[0] ** 2 + s[1] ** 2)) / 12,
  );

/** Solid cylinder inertia with its symmetry axis along `axis`. */
export const cylinderInertia = (m: number, r: number, h: number, axis: Axis): Mat3 => {
  const ia = 0.5 * m * r * r;
  const it = (m * (3 * r * r + h * h)) / 12;
  return axis === 'x' ? diagInertia(ia, it, it) : axis === 'y' ? diagInertia(it, ia, it) : diagInertia(it, it, ia);
};

/** Example robot "RX-25" (fictional). */
export function createDefaultRobot(): RobotModel {
  const j = (
    name: string,
    axis: Axis,
    offset: Vec3,
    lim: [number, number],
    vmaxDeg: number,
    amaxDeg: number,
    jmaxDeg: number,
    torqueMax: number,
    armature: number,
    viscous: number,
    coulomb: number,
    link: LinkInertia,
    capsules: Capsule[],
  ): JointSpec => ({
    name,
    axis,
    offset,
    limits: [lim[0] * DEG, lim[1] * DEG],
    vmax: vmaxDeg * DEG,
    amax: amaxDeg * DEG,
    jmax: jmaxDeg * DEG,
    torqueMax,
    armature,
    viscous,
    coulomb,
    link,
    capsules,
  });

  return {
    name: 'RX-25 (fiktives Beispielmodell)',
    ratedPayload: 25,
    reach: 1.6,
    baseCapsules: [{ a: [0, 0, 0.0], b: [0, 0, 0.12], r: 0.24 }],
    joints: [
      j('J1', 'z', [0, 0, 0], [-170, 170], 156, 300, 2000, 900, 2.0, 8, 12,
        { mass: 40, com: [0.05, 0, 0.3], inertia: cylinderInertia(40, 0.2, 0.5, 'z') },
        [{ a: [0, 0, 0.15], b: [0.1, 0, 0.42], r: 0.24 }]),
      j('J2', 'y', [0.15, 0, 0.45], [-80, 140], 156, 300, 2000, 1100, 2.0, 8, 12,
        { mass: 25, com: [0, 0, 0.35], inertia: cylinderInertia(25, 0.08, 0.7, 'z') },
        [{ a: [0, 0, 0], b: [0, 0, 0.7], r: 0.11 }]),
      j('J3', 'y', [0, 0, 0.7], [-160, 75], 156, 300, 2000, 500, 0.9, 4, 8,
        { mass: 18, com: [0.05, 0, 0.09], inertia: boxInertia(18, [0.35, 0.22, 0.25]) },
        [{ a: [-0.14, 0, 0.115], b: [0.2, 0, 0.115], r: 0.155 }]),
      j('J4', 'x', [0, 0, 0.115], [-185, 185], 330, 600, 4000, 120, 0.12, 0.8, 2,
        { mass: 10, com: [0.38, 0, 0], inertia: cylinderInertia(10, 0.06, 0.6, 'x') },
        [{ a: [0.2, 0, 0], b: [0.66, 0, 0], r: 0.075 }]),
      j('J5', 'y', [0.72, 0, 0], [-125, 125], 330, 600, 4000, 120, 0.12, 0.8, 2,
        { mass: 3, com: [0.03, 0, 0], inertia: diagInertia(0.008, 0.01, 0.01) },
        [{ a: [-0.03, 0, 0], b: [0.07, 0, 0], r: 0.08 }]),
      j('J6', 'x', [0.09, 0, 0], [-350, 350], 615, 900, 6000, 60, 0.04, 0.3, 1,
        { mass: 0.5, com: [-0.01, 0, 0], inertia: diagInertia(0.0006, 0.0004, 0.0004) },
        []),
    ],
  };
}

export const defaultTool = (): ToolSpec => ({
  mass: 3,
  length: 0.2,
  com: [0, 0, -0.1],
  inertiaDiag: [0.012, 0.012, 0.004],
  radius: 0.045,
});

export const defaultPayload = (): PayloadSpec => ({
  mass: 5,
  com: [0, 0, 0.05],
  size: [0.12, 0.12, 0.1],
});

/** Flange (J6 frame) -> TCP transform: TCP sits `length` along flange x, TCP z-axis = flange x-axis. */
export const toolTransform = (tool: ToolSpec) => ({ R: rotY(Math.PI / 2), p: [tool.length, 0, 0] as Vec3 });

/**
 * Lump link 6 + tool + payload into one rigid body (expressed in J6 frame).
 * Uses parallel axis theorem: I = sum( R I_i R^T + m_i (|d|^2 E - d d^T) ).
 */
export function combinedLink6(model: RobotModel, tool: ToolSpec, payload: PayloadSpec): LinkInertia {
  const tt = toolTransform(tool);
  const bodies: LinkInertia[] = [model.joints[5].link];
  if (tool.mass > 0)
    bodies.push({
      mass: tool.mass,
      com: add(mulMV(tt.R, tool.com), tt.p),
      inertia: mulMM(mulMM(tt.R, diagInertia(...tool.inertiaDiag)), transpose(tt.R)),
    });
  if (payload.mass > 0)
    bodies.push({
      mass: payload.mass,
      com: add(mulMV(tt.R, payload.com), tt.p),
      inertia: mulMM(mulMM(tt.R, boxInertia(payload.mass, payload.size)), transpose(tt.R)),
    });
  return combineBodies(bodies);
}

export function combineBodies(bodies: LinkInertia[]): LinkInertia {
  const m = bodies.reduce((s, b) => s + b.mass, 0);
  if (m <= 0) return { mass: 0, com: [0, 0, 0], inertia: diagInertia(0, 0, 0) };
  let c: Vec3 = [0, 0, 0];
  for (const b of bodies) c = add(c, scale(b.com, b.mass / m));
  const I = new Array(9).fill(0);
  for (const b of bodies) {
    const d = [b.com[0] - c[0], b.com[1] - c[1], b.com[2] - c[2]];
    const d2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    const E = I3();
    for (let r = 0; r < 3; r++)
      for (let k = 0; k < 3; k++) I[r * 3 + k] += b.inertia[r * 3 + k] + b.mass * (d2 * E[r * 3 + k] - d[r] * d[k]);
  }
  return { mass: m, com: c, inertia: I };
}

export const HOME_Q = [0, 20 * DEG, 30 * DEG, 0, 40 * DEG, 0];

/** Axis-aligned box in a link frame (centre, full size). */
export interface LocalBox { c: Vec3; s: Vec3 }

/**
 * Gripper geometry in the flange (J6) frame. Used by BOTH the renderer and the collision
 * model so that what is drawn is exactly what is checked.
 *  - adapter: cylinder along x (collision: capsule with tool.radius)
 *  - body: gripper housing (collision: oriented box)
 *  - fingers: two jaws (collision: one box enclosing both jaws, tip shortened by 5 mm)
 */
export function gripperGeometry(tool: ToolSpec) {
  const L = tool.length;
  const adapterLen = L * 0.45;
  const body: LocalBox = { c: [L * 0.55, 0, 0], s: [L * 0.2, 0.13, 0.07] };
  const fingers: LocalBox[] = [
    { c: [L * 0.825, 0.04, 0], s: [L * 0.35, 0.016, 0.035] },
    { c: [L * 0.825, -0.04, 0], s: [L * 0.35, 0.016, 0.035] },
  ];
  const tipShort = Math.min(0.005, L * 0.05);
  const fingerEnvelope: LocalBox = { c: [L * 0.825 - tipShort / 2, 0, 0], s: [L * 0.35 - tipShort, 0.096, 0.035] };
  return { adapterLen, adapterRadius: 0.04, body, fingers, fingerEnvelope };
}
