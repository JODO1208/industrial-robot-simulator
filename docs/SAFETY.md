# Sicherheitskonzept der Simulation

## Abgrenzung

RoboSim ist ein **Simulations- und Lehrdemonstrator** für Planung, Visualisierung und
technische Analyse.

- Es ist **keine** Robotersteuerung und darf nicht zur Ansteuerung realer Roboter verwendet werden.
- Es ist **keine** zertifizierte oder validierte Sicherheitssoftware.
- Es ersetzt **keine** Risikobeurteilung, keine Sicherheitssteuerung und keine validierten Schutzmaßnahmen.
- Alle sicherheitsrelevanten Berechnungen sind **vereinfachte Modelle**; Grenzwerte sind **Beispielwerte**.
- Aus Ergebnissen dieser Simulation lässt sich keine reale Maschinensicherheit ableiten.

## Bezug zu Normen

Die Begriffe sind an folgende Normen angelehnt, um typische Konzepte zu illustrieren.
Es werden **keine** Anforderungen dieser Normen umgesetzt oder nachgewiesen. Maßgeblich
sind stets die jeweils aktuell gültigen Ausgaben (ISO 10218-1 und -2 wurden 2025 überarbeitet).

| Norm | Konzepte, die die Simulation aufgreift |
|---|---|
| ISO 10218-1 (Industrieroboter – Roboter) | reduzierte Geschwindigkeit, Achs- und Arbeitsraumbegrenzung, Stoppfunktionen |
| ISO 10218-2 (Robotersysteme, Integration) | Schutzbereiche, Sicherheitsabstände, Zellenlayout |
| ISO/TS 15066 (kollaborierende Roboter) | nicht modelliert – keine Kraft-/Druckgrenzen, keine biomechanischen Grenzwerte |
| IEC 60204-1 (Elektrische Ausrüstung) | Stoppkategorien 0/1 als Vorbild für „NOT-HALT (Sim)“ und „Stopp 1“ |

## Geprüfte Aspekte

| Prüfung | Modell | Stufe |
|---|---|---|
| Kollision Hindernis / Boden | Kapsel vs. Quader/Zylinder, Abstand < 0 | Kollision |
| Schutzbereich | Kapsel vs. Schutzbereich-Quader, Abstand < 0 | Kollision |
| Selbstkollision (vereinfacht) | ausgewählte Kapselpaare | Kollision |
| Sicherheitsabstand | Abstand < einstellbarer Wert (Standard 50 mm) | Warnung |
| Arbeitsraum | TCP außerhalb des Quaders | Kritisch |
| Gelenkgrenzen | q außerhalb → ungültig; < 3° Abstand → Warnung | Ungültig / Warnung |
| Gelenkgeschwindigkeit | |q̇| > v_max | Kritisch |
| Reduzierte Geschwindigkeit | TCP > 250 mm/s bei aktivem Modus (Planung begrenzt aktiv) | Kritisch |
| Momente | |τ| > τ_max → Überlast; > Warnschwelle (85 %) → Warnung; Haltemoment > τ_max → statische Überlast | Kritisch / Warnung |
| Last | Werkzeug + Werkstück > Nennlast; > 90 % | Kritisch / Warnung |
| Singularitäten | Hand, Schulter, Ellbogen (geometrische Indikatoren) | Warnung |
| IK / Planung | keine Lösung, Konfigurationssprung, kein Pfad | Ungültig |

## Zustände

| Zustand | Bedeutung |
|---|---|
| Normalbetrieb | alle Prüfungen im Rahmen des Modells erfüllt |
| Warnung | Grenzbereich erreicht, Bewegung im Modell ausführbar |
| Kritischer Zustand | Modellgrenzen überschritten (z. B. Überlast) |
| Kollision | Durchdringung festgestellt |
| Ungültige Trajektorie | nicht ausführbar (IK, Planung, Gelenkgrenze) |
| Simulationsstopp | durch Benutzer ausgelöster Stopp; Quittierung erforderlich |

Jedes Ereignis enthält Zeitraum, betroffene Achse bzw. Objektpaar und – wo möglich – die
Position in der 3D-Szene (Kontaktpunkte werden direkt markiert).

## Stoppkonzept (Simulation)

- **NOT-HALT (Sim)** / Esc: Wiedergabe hält sofort an (Anlehnung an Stoppkategorie 0). Reale Bremswege werden nicht modelliert.
- **Stopp 1**: bahntreue Verzögerung – die Zeitdehnung fällt linear von 1 auf 0 über
  T_b = max_j 2|q̇_j|/a_max,j, der Roboter bleibt auf der geplanten Bahn; danach Halt (Anlehnung an Kategorie 1).
- Fortsetzen erst nach **Quittieren**.
