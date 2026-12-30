<div align="center">

# RoboSim

**An industrial robot in your browser. It plans its own paths and shows what happens in every joint.**

[![CI](https://github.com/JODO1208/industrial-robot-simulator/actions/workflows/ci.yml/badge.svg)](https://github.com/JODO1208/industrial-robot-simulator/actions/workflows/ci.yml)
[![Pages](https://github.com/JODO1208/industrial-robot-simulator/actions/workflows/pages.yml/badge.svg)](https://jodo1208.github.io/industrial-robot-simulator/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

### [▶ Launch in your browser](https://jodo1208.github.io/industrial-robot-simulator/)

<sub>The user interface is in German.</sub>

[Features](#features) · [Quick start](#quick-start) · [Architecture](#technology-and-architecture) · [Scientific background](#scientific-background) · [Limitations](#model-limitations-summary)

</div>

<a href="https://jodo1208.github.io/industrial-robot-simulator/"><img src="docs/images/robo-zyklus.webp" width="100%" alt="Recording from RoboSim: the robot picks up a workpiece from the table, moves to the opening of the machine tool and places it inside"></a>

At university, I adapted a dynamics model to an ABB robot. RoboSim is my own simulator: a six-axis robot loads a machine tool, and you decide how. Place a pillar in its way, add weight to the gripper or press the emergency stop. The robot replans, and you can see immediately what has changed.

<table>
  <tr>
    <td width="56%"><img src="docs/images/robo-momente.webp" width="100%" alt="Recording from RoboSim: joint torques and motor load are plotted in charts while the robot moves"></td>
    <td valign="top">
      <h3>Motion and load at a glance</h3>
      While the arm is moving, the torques of all six joints are plotted alongside. Limits and warnings appear in the 3D view and in the charts.
      <h3>Everything is calculated</h3>
      Inverse kinematics, path search with RRT-Connect, Newton-Euler dynamics and PID control run in the browser as separate, tested modules. No server is required.
    </td>
  </tr>
</table>

| What you can try | What happens |
|---|---|
| Move an obstacle into the path | The robot searches for a new path, and the previous one remains visible for comparison |
| Increase the payload | Torques rise, and the robot can slow down on request if a joint is overloaded |
| Adjust the controller gains | The step response shows overshoot and settling time |
| Hover over the path | A transparent preview robot shows the state at that point |

> **Important:** RoboSim is a **simulation and teaching demonstrator**. It is not a robot
> controller, not certified safety software and not a substitute for a risk assessment, a safety
> controller or validated protective measures. All robot parameters are **example values** of a
> fictional robot, not manufacturer data. Results are model calculations, not measurements.
> See [docs/SAFETY.md](docs/SAFETY.md) (in German).

## Features

Click a section to see the details.

<details>
<summary><b>Robot &amp; scene</b></summary>

- Six-axis articulated robot with a spherical wrist, modeled procedurally; the visualization follows the kinematic model exactly
- Camera with free rotation and zoom, preset views and tracking of the TCP
- Can be shown or hidden: joint axes, coordinate frames, TCP, collision model (capsules), workspace
- Interactive environment: boxes, pillars, workpieces, tables, machine tool and safety zones can be added, moved, rotated, scaled, disabled and removed (3D gizmo or numeric input)

</details>

<details>
<summary><b>Program editor (robot program)</b></summary>

- Multi-step programs as in a real loading cell: motion steps (PTP, LIN, SPLINE, RRT), **pick**, **place**, **wait**
- Per step: target pose (numeric input, gizmo, click in the scene or **Teach** to adopt the current TCP pose), speed, profile, via points, approach motion
- Insert, reorder, disable and delete steps; repeat the cycle; start with a workpiece in the gripper
- Each step starts in exactly the joint configuration in which the previous one ends; the workpiece is part of the dynamics model only between pick and place, and is shown at its pick or place position before and after
- Cycle time, duration and status per step, step boundaries in the timeline; unchanged steps are reused from a cache
- Example program: pick up the workpiece from the table, move around the machine to its opening, insert the workpiece, return to the home position, wait for machining to finish

</details>

<details>
<summary><b>Planning (single motion)</b></summary>

- Start and target pose via XYZ+ABC input, 3D gizmo (move/rotate) or click in the scene
- **PTP** (synchronized in joint space), **LIN** (linear TCP path), **SPLINE** (C2 spline through via points), **RRT-Connect** (obstacle avoidance with shortcutting)
- Time profiles: jerk-limited **S-curve** (7 phases), **trapezoidal**, **fifth-order polynomial**
- Limits: override for velocity/acceleration/jerk, TCP path velocity, user-defined motion time
- Optional **torque-based time scaling** (Hollerbach 1984): slows the motion down until all joint torques are within their limits
- Animation of the planning process (the RRT search tree grows, the path builds up)

</details>

<details>
<summary><b>Dynamics &amp; load</b></summary>

- Inverse dynamics using the recursive Newton-Euler algorithm, including tool and payload (mass, center of gravity, inertia), rotor inertia, friction and external TCP force
- Torque curves for J1–J6, peak/mean/RMS values, motor load with limit and warning lines, overload ranges, load heatmap
- Joint rings in the 3D model colored by motor load

</details>

<details>
<summary><b>Analysis &amp; interaction</b></summary>

- Timeline: start, pause, resume, stop, reset, speed, single step forward/backward, scrubbing
- **Prediction tooltip**: hover over the path, timeline or chart to see the complete state (TCP, J1–J6, q̇, q̈, torques, motor load, critical axes) and a transparent preview robot
- Changes trigger replanning, even during playback; the previous trajectory remains visible for comparison; **"Why did the motion change?"** explains cause and effect
- **Control engineering**: PID joint control loop with anti-windup, D filter, actuator dynamics and saturation; step response (overshoot, rise/settling time, steady-state error, disturbance response) and trajectory tracking with or without torque feedforward. The plant parameters (inertia, holding torque) come from the robot model in its current pose.
- **Comparison and optimization**: candidates from planners × profiles × override, weighted multi-objective evaluation (time, energy, load, acceleration, jerk, safety), Pareto marking, one-click adoption

</details>

<details>
<summary><b>Safety concept (simulation)</b></summary>

- States: normal operation · warning · critical · collision · invalid trajectory · simulation stop
- Collision and clearance (obstacles, safety zones, floor, simplified self-collision), workspace, joint, velocity, torque and load limits, proximity to singularities, reduced speed (250 mm/s)
- Critical spots are marked directly in 3D (contact points, connecting line, colored obstacles); clicking an event jumps to that moment and focuses the camera
- Emergency stop (simulated, immediate) and Stop 1 (deceleration along the path), both with acknowledgment

</details>

## Quick start

Requirement: [Node.js](https://nodejs.org/) ≥ 22.12 (due to Vite 8 / Vitest 5).

```bash
git clone https://github.com/JODO1208/industrial-robot-simulator.git
cd industrial-robot-simulator
npm install
npm run dev
```

Then open <http://localhost:5173>.

| Command | Purpose |
|---|---|
| `npm test` | Unit tests for the calculation modules |
| `npm run build` | Production build in `dist/` |

The build (`dist/`) is a static bundle with relative paths and can be served by any web server or by GitHub Pages (workflow: [.github/workflows/pages.yml](.github/workflows/pages.yml)).

### Controls (summary)

| Action | Control |
|---|---|
| Start or pause playback | Space bar or ▶ |
| Single step | ← / → |
| Reset | Home |
| Emergency stop (simulation) | Esc or button |
| Edit an object | Click it → gizmo (G move, R rotate, S scale), Del deletes it |
| Place a point in the scene | ⌖ for start/target, or "+ in Szene" for via points |
| Predict the state | Hover over the path, timeline or chart |

## Technology and architecture

| Area | Choice | Rationale |
|---|---|---|
| Language | TypeScript (strict) | Type-safe mathematical and data models, one language for core and UI |
| 3D | three.js via React Three Fiber + drei | Mature WebGL ecosystem, declarative scene graph, TransformControls/OrbitControls |
| UI state | zustand | Minimal store, accessible from the render loop without re-rendering |
| Charts | Custom canvas components | Synchronized cursor at 60 fps, limit lines and bands, no heavy dependency |
| Build/test | Vite 8, Vitest 5 | Fast dev server, pure calculation modules tested in Node |

<details>
<summary><b>Project structure</b></summary>

```
src/
  core/                 pure calculation logic, no UI dependencies, fully testable in Node
    math/               vectors, rotations (ABC, quaternion, log map), systems of linear equations
    robot/              robot model, forward kinematics, Jacobian, inverse kinematics
    trajectory/         time profiles, splines, time parameterization (piecewise)
    planning/           PTP, LIN, SPLINE, RRT-Connect
    dynamics/           RNEA, mass matrix, friction
    collision/          SDF primitives, capsule distances, robot vs. world
    control/            PID, control loop simulation, step response metrics, controller design
    safety/             safety evaluation and events
    optimize/           candidate generation, multi-objective evaluation, Pareto
    sim/                pipeline (IK → planning → timing → dynamics → safety), explanations
    program/            robot program (steps, pick/place), program simulation
  state/                application state, playback, stop logic
  scene/                3D view (robot, environment, paths, markers)
  charts/               canvas time series and heatmap
  ui/                   panels, timeline, dock tabs, tooltip
tests/                  unit tests for the core modules
docs/                   model, architecture and safety documentation
```

</details>

Details: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) (in German).

## Scientific background

Kinematics, IK, planning, time parameterization, dynamics, collision, control, optimization and
all model limitations are described in **[docs/MODEL.md](docs/MODEL.md)** (in German), including references.
Key methods:

- Damped least squares IK (Buss 2004), geometric Jacobian
- Double-S profile (Biagiotti & Melchiorri 2008), quintic polynomials
- RRT-Connect (Kuffner & LaValle 2000), shortcutting (Geraerts & Overmars 2007)
- Recursive Newton-Euler (Craig; Siciliano et al.), dynamic time scaling (Hollerbach 1984)
- Convex SDF + golden-section search for exact capsule distances; segment-segment according to Ericson (2005); GJK for gripper and workpiece as exact boxes

## Tests

68 unit tests (`npm test`) check the calculation modules against manual calculations, energy balances and established formulas.

<details>
<summary><b>What exactly is tested</b></summary>

- Forward kinematics against manual calculation, Jacobian against numerical differentiation
- IK round trip FK(IK(x)) = x, failure outside the reachable range, joint limits
- Time profiles: boundary conditions, monotonicity, compliance with v/a/jerk limits, analytical duration
- LIN stays on the straight line; PTP is synchronized; the specified motion time is met
- Dynamics: g(q) = ∂U/∂q, mass matrix symmetric positive definite, power balance q̇ᵀτ = dT/dt, exact payload lever arm, external force via Jᵀ, parallel axis theorem
- Collision: SDFs, capsule-box distance, segment-segment, robot vs. world; PTP collides in the standard cell, RRT does not; RRT is deterministic
- PID: saturation, anti-windup, overshoot according to the second-order formula, steady-state error τ/Kp (PD) or 0 (PID), influence of inertia, controller design
- Safety: state classification, joint limits, reduced speed, rated load
- Optimization: weighting, exclusion of infeasible candidates, normalization, Pareto front
- Torque-based time scaling eliminates overload
- Program: standard cycle free of collisions, continuous time and joint configuration across step boundaries, targets reached, payload only between pick and place, cache, abort if a step is unreachable, cycle closure

</details>

## Model limitations (summary)

- Rigid links and gears, no elasticity, no gear backlash; simplified friction
- Example parameters of a fictional robot; torque limits are constant (no speed-torque curve)
- Collision model made of capsules, boxes and cylinders; checked at sampling points (10 ms)
- RRT paths are executed with exact stops at waypoints (optionally smoothed), not time-optimal
- Control loop modeled as a decoupled single axis; no cascaded control as in real drives
- Energy is a rough estimate
- The safety model is conceptual and has not been verified for compliance with standards

## Contributing

Contributions are welcome. See [CONTRIBUTING.md](CONTRIBUTING.md) (in German).

## License

[MIT](LICENSE)
