# RoboSim – Interaktiver Trajektorien- & Dynamiksimulator für Industrieroboter

[![CI](https://github.com/JODO1208/industrial-robot-simulator/actions/workflows/ci.yml/badge.svg)](https://github.com/JODO1208/industrial-robot-simulator/actions/workflows/ci.yml)
[![Pages](https://github.com/JODO1208/industrial-robot-simulator/actions/workflows/pages.yml/badge.svg)](https://jodo1208.github.io/industrial-robot-simulator/)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

**▶ Live-Demo: <https://jodo1208.github.io/industrial-robot-simulator/>** – läuft direkt im Browser, keine Installation nötig.

Interaktive, browserbasierte Simulationsumgebung für einen 6-Achs-Industrieroboter in einer
Maschinenbeschickungszelle. Bewegungsplanung, Zeitparametrierung, Starrkörperdynamik,
Kollisionsprüfung, Gelenkregelung und ein konzeptionelles Sicherheitsmodell laufen
vollständig im Browser und sind als unabhängig testbare TypeScript-Module implementiert.

> **⚠️ Wichtiger Hinweis:** RoboSim ist ein **Simulations- und Lehrdemonstrator**. Es ist
> keine Robotersteuerung, keine zertifizierte Sicherheitssoftware und kein Ersatz für eine
> Risikobeurteilung, eine Sicherheitssteuerung oder validierte Schutzmaßnahmen. Alle
> Roboterparameter sind **Beispielwerte** eines fiktiven Roboters, keine Herstellerdaten.
> Ergebnisse sind Modellrechnungen, keine Messwerte. Siehe [docs/SAFETY.md](docs/SAFETY.md).

![3D-Ansicht: RRT-geplante Bahn in eine Werkzeugmaschine](docs/images/scene.png)

![Momentenverläufe, Motorauslastung und Belastungs-Heatmap](docs/images/charts.png)

## Funktionen

**Roboter & Szene**
- 6-Achs-Knickarmroboter mit Zentralhand, prozedural modelliert; Darstellung folgt exakt dem kinematischen Modell
- Frei drehbare/zoombare Kamera, Ansichtsvorgaben, Kamera-Nachführung am TCP
- Ein-/ausblendbar: Gelenkachsen, Koordinatensysteme, TCP, Kollisionsmodell (Kapseln), Arbeitsraum
- Interaktive Umgebung: Boxen, Säulen, Werkstücke, Tische, Werkzeugmaschine, Schutzbereiche – hinzufügen, verschieben, drehen, skalieren, deaktivieren, entfernen (3D-Gizmo oder Zahleneingabe)

**Ablauf-Editor (Roboterprogramm)**
- Mehrschrittige Programme wie an einer echten Beladezelle: Bewegungsschritte (PTP, LIN, SPLINE, RRT), **Greifen**, **Ablegen**, **Warten**
- Pro Schritt: Zielpose (Eingabe, Gizmo, Klick in die Szene oder **Teach** = aktuelle TCP-Pose übernehmen), Geschwindigkeit, Profil, Zwischenpunkte, Annäherungsbewegung
- Schritte einfügen, umsortieren, deaktivieren, löschen; Zyklus wiederholen; Start mit Werkstück
- Jeder Schritt startet exakt in der Gelenkstellung, in der der vorige endet; das Werkstück ist nur zwischen Greifen und Ablegen Teil des Dynamikmodells und wird davor/danach an Greif- bzw. Ablageposition dargestellt
- Zykluszeit, Dauer und Status je Schritt, Schrittgrenzen in der Timeline; unveränderte Schritte werden aus einem Cache übernommen
- Beispielablauf: Werkstück vom Tisch greifen, um die Maschine herum zur Öffnung fahren, einlegen, zurück in die Grundstellung, Bearbeitung abwarten

**Planung (Einzelbewegung)**
- Start-/Zielpose per XYZ+ABC-Eingabe, 3D-Gizmo (verschieben/drehen) oder Klick in die Szene
- **PTP** (synchron im Gelenkraum), **LIN** (lineare TCP-Bahn), **SPLINE** (C2-Spline durch Zwischenpunkte), **RRT-Connect** (hindernisvermeidend, mit Shortcutting)
- Zeitprofile: ruckbegrenzte **S-Kurve** (7 Phasen), **Trapez**, **Polynom 5. Ordnung**
- Grenzen: Override für Geschwindigkeit/Beschleunigung/Ruck, TCP-Bahngeschwindigkeit, vorgebbare Bewegungszeit
- Optional **momentenbasierte Zeitskalierung** (Hollerbach 1984): langsamer fahren, bis alle Gelenkmomente zulässig sind
- Animation des Planungsvorgangs (RRT-Suchbaum wächst, Bahn baut sich auf)

**Dynamik & Belastung**
- Inverse Dynamik mit rekursivem Newton-Euler-Verfahren inkl. Werkzeug + Nutzlast (Masse, Schwerpunkt, Trägheit), Rotorträgheit, Reibung, externer TCP-Kraft
- Momentenverläufe J1–J6, Spitzen-/Mittel-/RMS-Werte, Motorauslastung mit Grenz- und Warnlinien, Überlastbereiche, Belastungs-Heatmap
- Gelenkringe im 3D-Modell nach Auslastung eingefärbt

**Analyse & Interaktion**
- Timeline: Start, Pause, Weiter, Stopp, Reset, Geschwindigkeit, Einzelschritt vor/zurück, Scrubbing
- **Prognose-Tooltip**: Mauszeiger über Bahn, Timeline oder Diagramm → vollständiger Zustand (TCP, J1–J6, q̇, q̈, Momente, Auslastung, kritische Achsen) plus transparenter Vorschau-Roboter
- Änderungen (auch während der Wiedergabe) lösen Neuplanung aus; die vorherige Trajektorie bleibt als Vergleich sichtbar; **„Warum hat sich die Bewegung geändert?“** erklärt Ursache und Wirkung
- **Regelungstechnik**: PID-Gelenkregelkreis mit Anti-Windup, D-Filter, Aktordynamik, Sättigung; Sprungantwort (Überschwingen, Anstiegs-/Einschwingzeit, stationäre Abweichung, Störantwort) und Trajektorienfolge mit/ohne Momentenvorsteuerung. Streckenparameter (Trägheit, Haltemoment) kommen aus dem Robotermodell in der aktuellen Pose.
- **Vergleich & Optimierung**: Kandidaten aus Planern × Profilen × Override, gewichtete Mehrzielbewertung (Zeit, Energie, Belastung, Beschleunigung, Ruck, Sicherheit), Pareto-Markierung, Übernahme per Klick

**Sicherheitskonzept (Simulation)**
- Zustände: Normalbetrieb · Warnung · Kritisch · Kollision · Ungültige Trajektorie · Simulationsstopp
- Kollision/Abstand (Hindernisse, Schutzbereiche, Boden, vereinfachte Selbstkollision), Arbeitsraum-, Gelenk-, Geschwindigkeits-, Momenten- und Lastgrenzen, Singularitätsnähe, reduzierte Geschwindigkeit (250 mm/s)
- Problemstellen werden direkt in 3D markiert (Kontaktpunkte, Verbindungslinie, eingefärbte Hindernisse); Klick auf ein Ereignis springt zum Zeitpunkt und fokussiert die Kamera
- NOT-HALT (Sim, sofort) und Stopp 1 (bahntreue Verzögerung) mit Quittierung

## Schnellstart

Voraussetzung: [Node.js](https://nodejs.org/) ≥ 22.12 (wegen Vite 8 / Vitest 5).

```bash
npm install
```

```bash
npm run dev
```

Dann <http://localhost:5173> öffnen.

Weitere Befehle:

```bash
npm test
```

```bash
npm run build
```

Der Build (`dist/`) ist ein statisches Bundle mit relativen Pfaden und kann von jedem Webserver bzw. GitHub Pages ausgeliefert werden (Workflow: [.github/workflows/pages.yml](.github/workflows/pages.yml)).

### Bedienung (Kurzfassung)

| Aktion | Bedienung |
|---|---|
| Wiedergabe starten/pausieren | Leertaste oder ▶ |
| Einzelschritt | ← / → |
| Zurücksetzen | Home |
| NOT-HALT (Simulation) | Esc oder Schaltfläche |
| Objekt bearbeiten | anklicken → Gizmo (G verschieben, R drehen, S skalieren), Entf löscht |
| Punkt in Szene setzen | ⌖ bei Start/Ziel bzw. „+ in Szene“ bei Zwischenpunkten |
| Zustand vorhersagen | Maus über Bahn, Timeline oder Diagramm |

## Technologie & Architektur

| Bereich | Wahl | Begründung |
|---|---|---|
| Sprache | TypeScript (strict) | typsichere Mathematik- und Datenmodelle, gleiche Sprache für Kern und UI |
| 3D | three.js über React Three Fiber + drei | ausgereiftes WebGL-Ökosystem, deklarativer Szenengraph, TransformControls/OrbitControls |
| UI-Zustand | zustand | minimaler Store, Zugriff aus dem Render-Loop ohne Re-Render |
| Diagramme | eigene Canvas-Komponenten | synchroner Cursor bei 60 fps, Grenzlinien/Bänder, keine schwere Abhängigkeit |
| Build/Test | Vite 8, Vitest 5 | schneller Dev-Server, Tests der reinen Rechenmodule in Node |

```
src/
  core/                 reine Rechenlogik – keine UI-Abhängigkeiten, vollständig in Node testbar
    math/               Vektoren, Rotationen (ABC, Quaternion, Log-Map), lineare Gleichungssysteme
    robot/              Robotermodell, Vorwärtskinematik, Jacobi-Matrix, inverse Kinematik
    trajectory/         Zeitprofile, Splines, Zeitparametrierung (stückweise)
    planning/           PTP, LIN, SPLINE, RRT-Connect
    dynamics/           RNEA, Massenmatrix, Reibung
    collision/          SDF-Primitiven, Kapsel-Abstände, Roboter-vs.-Welt
    control/            PID, Regelkreissimulation, Sprungantwort-Kennwerte, Auslegung
    safety/             Sicherheitsbewertung und Ereignisse
    optimize/           Kandidatenerzeugung, Mehrzielbewertung, Pareto
    sim/                Pipeline (IK → Planung → Zeit → Dynamik → Sicherheit), Erklärungen
    program/            Roboterprogramm (Schritte, Greifen/Ablegen), Programmsimulation
  state/                Anwendungszustand, Wiedergabe, Stopp-Logik
  scene/                3D-Darstellung (Roboter, Umgebung, Bahnen, Marker)
  charts/               Canvas-Zeitreihen und Heatmap
  ui/                   Panels, Timeline, Dock-Tabs, Tooltip
tests/                  Unit-Tests der Kernmodule
docs/                   Modell-, Architektur- und Sicherheitsdokumentation
```

Details: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Wissenschaftliche Grundlagen

Kinematik, IK, Planung, Zeitparametrierung, Dynamik, Kollision, Regelung, Optimierung und
alle Modellgrenzen sind in **[docs/MODEL.md](docs/MODEL.md)** beschrieben, inklusive Literatur.
Wesentliche Verfahren:

- Damped-Least-Squares-IK (Buss 2004), geometrische Jacobi-Matrix
- Doppel-S-Profil (Biagiotti & Melchiorri 2008), quintische Polynome
- RRT-Connect (Kuffner & LaValle 2000), Shortcutting (Geraerts & Overmars 2007)
- Rekursiver Newton-Euler (Craig; Siciliano et al.), dynamische Zeitskalierung (Hollerbach 1984)
- Konvexe SDF + Golden-Section-Suche für exakte Kapsel-Abstände; Segment-Segment nach Ericson (2005); GJK für Greifer und Werkstück als exakte Quader

## Tests

68 Unit-Tests (`npm test`) prüfen u. a.:

- Vorwärtskinematik gegen Handrechnung, Jacobi-Matrix gegen numerische Ableitung
- IK-Rundlauf FK(IK(x)) = x, Fehlschlag außerhalb der Reichweite, Gelenkgrenzen
- Zeitprofile: Randbedingungen, Monotonie, Einhaltung von v/a/Ruck, analytische Dauer
- LIN bleibt auf der Geraden; PTP ist synchron; Bewegungszeit-Vorgabe wird eingehalten
- Dynamik: g(q) = ∂U/∂q, Massenmatrix symmetrisch positiv definit, Leistungsbilanz q̇ᵀτ = dT/dt, Nutzlast-Hebelarm exakt, externe Kraft über Jᵀ, Steiner-Satz
- Kollision: SDFs, Kapsel-Box-Abstand, Segment-Segment, Roboter vs. Welt; PTP kollidiert in der Standardzelle, RRT nicht; RRT deterministisch
- PID: Sättigung, Anti-Windup, Überschwingen nach 2.-Ordnung-Formel, stationäre Abweichung τ/Kp (PD) bzw. 0 (PID), Trägheitseinfluss, Auslegung
- Sicherheit: Zustandsklassifikation, Gelenkgrenzen, reduzierte Geschwindigkeit, Nennlast
- Optimierung: Gewichtung, Ausschluss unzulässiger Kandidaten, Normierung, Pareto-Front
- Momentenbasierte Zeitskalierung beseitigt Überlast
- Ablauf: Standardzyklus kollisionsfrei, stetige Zeit und Gelenkstellung über Schrittgrenzen, Ziele erreicht, Nutzlast nur zwischen Greifen und Ablegen, Cache, Abbruch bei unerreichbarem Schritt, Zyklusschluss

## Grenzen des Modells (Auszug)

- Starre Glieder und Getriebe, keine Elastizitäten, kein Getriebespiel; Reibung vereinfacht
- Beispielparameter eines fiktiven Roboters; Momentengrenzen sind konstant (keine Drehzahl-Moment-Kennlinie)
- Kollisionsmodell aus Kapseln/Quadern/Zylindern; Prüfung an Abtastpunkten (10 ms)
- RRT-Pfade werden mit Genauhalt an Wegpunkten ausgeführt (optional geglättet), nicht zeitoptimal
- Regelkreis als entkoppelte Einzelachse; keine Kaskadenregelung realer Antriebe
- Energie ist eine grobe Abschätzung
- Das Sicherheitsmodell ist konzeptionell und nicht normkonform nachgewiesen

## Mitwirken

Beiträge sind willkommen – siehe [CONTRIBUTING.md](CONTRIBUTING.md).

## Lizenz

[MIT](LICENSE)
