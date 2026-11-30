# Architektur

## Grundprinzip

Die gesamte Rechenlogik liegt in `src/core` und ist **frei von UI-, React- und
three.js-Abhängigkeiten**. Sie arbeitet auf serialisierbaren Datenstrukturen (`Scenario`)
und liefert ein `SimulationResult`. Dadurch ist sie in Node mit Vitest testbar und könnte
ohne Änderungen in einem Web Worker oder einem Kommandozeilenwerkzeug laufen.

```
Scenario ──► solveStartGoal (IK) ──► planPath ──► parametrize ──► sampleTrajectory
                                        │              │                │
                                   GeometricPath   TimedTrajectory   Samples (q, q̇, q̈, τ, TCP)
                                                                         │
                         dynamische Zeitskalierung (optional, iterativ) ◄┘
                                                                         │
                              checkConfiguration (Kollision) ──► evaluateSafety ──► Metrics
                                                                                       │
                                                                              SimulationResult
```

## Module

| Modul | Aufgabe | Wichtigste Schnittstellen |
|---|---|---|
| `core/math` | Vektoren, Matrizen, Rotationen, PRNG | `Vec3`, `Mat3`, `Transform`, `fromABC`, `rotLog`, `slerp` |
| `core/robot` | Modell, FK, Jacobi, IK | `RobotModel`, `forwardKinematics`, `jacobian`, `solveIK` |
| `core/trajectory` | Profile, Splines, Zeitparametrierung | `makeProfile`, `UniformCubicSpline`, `parametrize`, `TimedTrajectory` |
| `core/planning` | PTP, LIN, SPLINE, RRT-Connect | `planPath(type, PlanRequest): GeometricPath` |
| `core/dynamics` | RNEA, Massenmatrix | `inverseDynamics`, `gravityTorque`, `massMatrix` |
| `core/collision` | SDF, Abstände, Weltmodell | `expandObstacles`, `checkConfiguration`, `isConfigFree` |
| `core/control` | PID, Regelkreis, Kennwerte | `PIDController`, `simulateLoop`, `stepMetrics`, `tuneForInertia` |
| `core/safety` | Bewertung, Ereignisse | `evaluateSafety`, `SafetyLevel`, `SafetyEvent` |
| `core/optimize` | Kandidaten, Bewertung, Pareto | `optimize`, `scoreCandidates` |
| `core/sim` | Pipeline, Standardszenario, Erklärungen | `simulate`, `defaultScenario`, `explainChange` |
| `state` | UI-Zustand, Wiedergabe, Stopp | `useStore`, `stateAt` |
| `scene` | 3D-Rendering | `Scene`, `Robot3D`, `TrajectoryView`, `Obstacles` |
| `charts` | Canvas-Diagramme | `TimeChart`, `Heatmap` |
| `ui` | Panels, Tabs, Timeline, Tooltip | `LeftPanel`, `RightPanel`, `Dock`, `Timeline` |

## Datenfluss in der Oberfläche

1. Eingaben ändern das `Scenario` im Store (`update`).
2. Nach 140 ms Entprellung wird `simulate` synchron ausgeführt (typisch 20–400 ms, RRT bis ~1,5 s).
3. Das alte Ergebnis wird als `previous` behalten (oder eine fixierte Referenz) → Vergleich und Erklärung.
4. Der Render-Loop (`useFrame`) treibt die Wiedergabezeit `t`; Roboterpose, TCP-Marker und
   Diagramm-Cursor lesen den interpolierten Zustand bei `t`. Die 3D-Szene liest direkt aus
   dem Store (`getState`) ohne React-Re-Render.

## Erweiterungspunkte

- **Anderer Roboter**: neues `RobotModel` (Offsets, Achsen, Massen, Grenzen, Kapseln). Die
  3D-Darstellung `Robot3D` ist auf die Proportionen des Beispielroboters zugeschnitten,
  folgt aber den Offsets aus dem Modell.
- **Neuer Planer**: Funktion `(PlanRequest) => GeometricPath` in `planners.ts` registrieren.
- **Neues Zeitprofil**: `TimeScaling` implementieren und in `makeProfile` eintragen.
- **Web Worker**: `simulate` ist rein; für die Übergabe müssten nur die Spline-Objekte
  (Klassen) in Arrays serialisiert werden.
