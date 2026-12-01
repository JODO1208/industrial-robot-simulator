# Modelle, Verfahren und Annahmen

Dieses Dokument beschreibt alle in RoboSim implementierten Modelle so, dass die Ergebnisse
nachvollziehbar sind. Alle Zahlenwerte des Robotermodells sind **Beispielparameter** eines
fiktiven Roboters („RX-25“) in plausibler Größenordnung für die 25-kg-Klasse – keine
Herstellerdaten. Ergebnisse sind Modellrechnungen, keine Messungen.

Einheiten intern: SI (m, rad, s, kg, N, Nm). Weltkoordinatensystem: Z nach oben, Roboterbasis im Ursprung.

---

## 1. Kinematisches Modell

Quelltext: `src/core/robot/model.ts`, `src/core/robot/kinematics.ts`

Die Kette wird „URDF-artig“ beschrieben: Gelenkrahmen *i* entsteht aus Rahmen *i−1* durch eine
konstante Verschiebung **d**ᵢ (im Elternrahmen) und eine Drehung qᵢ um die lokale Achse aᵢ:

  ⁰Tᵢ = ⁰Tᵢ₋₁ · Trans(**d**ᵢ) · Rot(aᵢ, qᵢ)

| Gelenk | Achse | Offset (mm) | Grenzen (°) |
|---|---|---|---|
| J1 | z | (0, 0, 0) | ±170 |
| J2 | y | (150, 0, 450) | −80 … 140 |
| J3 | y | (0, 0, 700) | −160 … 75 |
| J4 | x | (0, 0, 115) | ±185 |
| J5 | y | (720, 0, 0) | ±125 |
| J6 | x | (90, 0, 0) | ±350 |

In der Nullstellung steht der Oberarm senkrecht, der Unterarm waagrecht. J4, J5 und J6
schneiden sich im Handwurzelpunkt (Zentralhand). Der Werkzeugrahmen (TCP) liegt im Abstand
*L* (Werkzeuglänge) entlang der Flansch-x-Achse; die TCP-z-Achse zeigt in Werkzeugrichtung
(T_tool = Trans(L,0,0)·Rot_y(90°)).

**Orientierung** wird als ABC angegeben: R = R_z(A)·R_y(B)·R_x(C). C = 180° bedeutet
„Werkzeug zeigt senkrecht nach unten“. Interpoliert wird nie in ABC, sondern per
Quaternion-Slerp.

**Jacobi-Matrix** (geometrisch, alle Gelenke rotatorisch):
  Jᵢ = [ zᵢ × (p_TCP − oᵢ) ; zᵢ ]
Ein Test vergleicht sie mit der numerischen Ableitung der Vorwärtskinematik.

**Singularitäten** werden interpretierbar angezeigt (Beispielschwellen):
Hand (|q5| < 3°), Schulter (Handwurzel < 80 mm von der J1-Achse), Ellbogen (Arm gestreckt/gefaltet, < 3°).

## 2. Inverse Kinematik

Quelltext: `src/core/robot/ik.ts`

Numerisch mit gedämpften kleinsten Quadraten (Levenberg-Marquardt):

  Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e,  e = [p_soll − p ; w · log(R_soll Rᵀ)]

- Orientierungsfehler als Rotationsvektor (Log-Map), Gewicht w = 0,5 m/rad
- adaptive Dämpfung λ (verkleinern bei Erfolg, vergrößern bei Misserfolg), Schrittbegrenzung 0,35 rad
- Gelenkgrenzen durch Clamping; Achsen mit > 360° Bereich werden auf die Lösung nahe dem Startwert gewickelt
- Startwert = vorherige Lösung (Konfigurationstreue entlang kartesischer Bahnen); bei Misserfolg mehrere Standard-Startwerte
- Toleranzen 0,01 mm / 0,0057°

Grenzen: Liefert *eine* Lösung (die zum Startwert nächstgelegene), keine vollständige
Aufzählung der bis zu 8 Konfigurationen. Bei LIN/SPLINE wird ein Sprung > 20° zwischen
benachbarten Bahnpunkten als Konfigurationswechsel/Singularität gewertet → ungültig.

## 3. Bahnplanung

Quelltext: `src/core/planning/planners.ts`

Jede Bewegung = **geometrischer Pfad** q(s), s ∈ [0,1] + **Zeitgesetz** s(t).

| Verfahren | Pfad |
|---|---|
| PTP | Gerade im Gelenkraum q(s) = q₀ + s(q₁ − q₀); alle Achsen starten/enden gleichzeitig |
| LIN | Gerade des TCP p(s), Orientierung Slerp, IK an ~1 Punkt / 8 mm, kubischer Spline durch die IK-Lösungen |
| SPLINE | natürlicher kubischer C2-Spline (zentripetale Knoten) durch Start, Zwischenpunkte, Ziel; nach Bogenlänge neu abgetastet |
| RRT-Connect | Zwei Bäume im Gelenkraum (Start/Ziel), Schrittweite ε, Kantenprüfung alle 0,03 rad, Abstandsforderung = Planungsabstand; danach Vertex-Shortcutting |

RRT-Details: Stichprobenbereich zunächst die um 70° erweiterte Hülle von Start- und
Zielkonfiguration, nach der Hälfte der Iterationen der volle Gelenkbereich. Der
Zufallsgenerator ist deterministisch (Seed). Ausgeführt wird der validierte Polygonzug
mit **Genauhalt** an den Wegpunkten (jedes Segment eigenes Zeitprofil). Optional wird ein
C2-Spline durch die Wegpunkte gelegt, geprüft und lokal verfeinert, bis er kollisionsfrei ist.
Ist die direkte PTP-Verbindung bereits kollisionsfrei, wird sie verwendet.

Grenzen: RRT ist wahrscheinlichkeitsvollständig, aber nicht optimal; Lösungen hängen vom
Seed ab. Enge Durchgänge benötigen viele Iterationen (Zeitbudget 2,5 s).

## 4. Zeitparametrierung

Quelltext: `src/core/trajectory/profiles.ts`, `src/core/trajectory/parametrize.ts`

**Profile** (Ruhe-zu-Ruhe, Hub 1):
- *S-Kurve*: 7 Phasen mit konstantem Ruck ±j; Fallunterscheidung, ob v_max bzw. a_max erreicht wird (Biagiotti & Melchiorri 2008, Kap. 3.4)
- *Trapez*: konstante Beschleunigung, Ruck unbegrenzt (impulsartig)
- *Polynom 5*: s = 10r³ − 15r⁴ + 6r⁵; T = max(1,875/v, √(5,7735/a), ∛(60/j))

**Grenzen des Bahnparameters** pro Segment:
  ṡ_max = min_j v_j / max_s|q_j′(s)|  (analog s̈, s⃛), bei LIN/SPLINE zusätzlich TCP-Bahn- und Orientierungsgeschwindigkeit.

**Krümmungsterme**: q̈ = q′ s̈ + q″ ṡ² wird in Schritt 1 nicht vollständig erfasst. Daher
wird die getaktete Trajektorie abgetastet und gleichmäßig um

  k = max(1, max|q̇|/v, √(max|q̈|/a), ∛(max|q⃛|/j))

gestreckt (exakt, da bei t′ = k·t gilt q̇ ∝ 1/k, q̈ ∝ 1/k², q⃛ ∝ 1/k³). Bei reduzierter
Geschwindigkeit wird ebenso die TCP-Geschwindigkeit ≤ 250 mm/s erzwungen. Eine vorgegebene
Bewegungszeit wird durch zusätzliche Streckung erreicht (sofern ≥ Minimalzeit).

**Momentenbasierte Zeitskalierung** (Hollerbach 1984): Für t′ = k·t gilt für Starrkörper

  τ_k = g(q) + (τ − g(q)) / k²

Der kleinste k ≥ 1 mit |τ_k| ≤ τ_max für alle Abtastpunkte wird geschlossen berechnet und
iterativ (Reibung skaliert nicht exakt mit 1/k²) angewandt. Ist bereits das Haltemoment
|g| > τ_max, ist die Bewegung statisch nicht ausführbar (kritischer Zustand).

Grenzen: Gleichmäßige Zeitstreckung ist konservativ – eine einzelne kritische Stelle
verlangsamt das ganze Segment. Zeitoptimale Verfahren (TOPP) sind nicht implementiert.

## 5. Dynamikmodell

Quelltext: `src/core/dynamics/rnea.ts`

  τ = M(q) q̈ + C(q, q̇) q̇ + g(q) + τ_R(q̇) + I_a q̈ − Jᵀ F_ext

Berechnet mit dem **rekursiven Newton-Euler-Verfahren** in Weltkoordinaten:
- Vorwärts: ωᵢ, αᵢ, lineare Beschleunigung der Gelenkursprünge und Schwerpunkte; Gravitation über Basisbeschleunigung +g
- Rückwärts: Kräfte fᵢ und Momente nᵢ um den Gelenkursprung; τᵢ = nᵢ · zᵢ

Annahmen:
- starre Glieder, ideale Drehgelenke, keine Getriebeelastizität
- Werkzeug und Nutzlast sind starr mit Glied 6 verbunden und werden mit dem Satz von Steiner zu einem Körper zusammengefasst (Werkstückträgheit als Quader)
- Reibung τ_R = s·(b q̇ + τ_c tanh(q̇/0,02)) mit Skalierung s (UI)
- reflektierte Rotorträgheit I_a („Armature“) auf der Diagonale
- externe Kraft am TCP wirkt über −Jᵀ F
- Momentengrenzen τ_max konstant (keine Drehzahl-Moment-Kennlinie, keine thermische Modellierung)

**Energie** (grobe Abschätzung): E = ∫ Σ max(τᵢq̇ᵢ, 0) dt + ∫ Σ cᵢ (τᵢ/τ_max,i)² dt mit
cᵢ = 0,3 W/Nm · τ_max,i (Kupferverluste, Beispielwert). Keine Rückspeisung.

**Verifikation** (Tests): g(q) = ∂U/∂q, M symmetrisch positiv definit, Leistungsbilanz
q̇ᵀ(τ − g) = d/dt(½ q̇ᵀ M q̇), exakter Hebelarm einer Zusatzmasse, externe Kraft über Jᵀ.

## 6. Kollisionsmodell

Quelltext: `src/core/collision/geometry.ts`, `src/core/collision/world.ts`

- Roboterglieder und Werkzeugadapter als **Kapseln** (Strecke + Radius), so bemessen, dass sie die dargestellte Geometrie umschließen
- **Greiferkörper, Greiferbacken und Werkstück als exakte orientierte Quader** – Abstand zu Hindernissen und (Selbst-)Kollisionspartnern mit dem **GJK-Algorithmus** (Gilbert, Johnson & Keerthi 1988); bei Durchdringung wird die Tiefe über Oberflächen-Stichproben geschätzt. Die Geometrie stammt aus derselben Funktion wie die 3D-Darstellung (`gripperGeometry`), d. h. es wird genau das geprüft, was gezeichnet wird. Frühere Versionen nährten das Werkstück durch eine Kugel, deren Radius die Ecken nicht abdeckte – Ecken konnten dadurch unerkannt in Wände ragen.
- Hindernisse als **orientierte Quader** (Drehung um Z) und **senkrechte Zylinder**; die Werkzeugmaschine besteht aus sechs Quadern (Bett, Rückwand, Seitenwände, Dach, Frontblende) mit Beladeöffnung
- **Exakter Abstand** Kapsel–Primitive: Die vorzeichenbehaftete Distanzfunktion (SDF) einer konvexen Menge ist konvex; entlang der Kapselachse wird ihr Minimum per Golden-Section-Suche bestimmt. Abstand = min SDF − Radius (negativ = Eindringtiefe)
- Broad-Phase über Hüllkugeln; frühe Beendigung bei Ja/Nein-Abfragen (Planer)
- Boden (z = 0) für Glieder ab J2; vereinfachte Selbstkollision (Werkzeug/Nutzlast/Unterarm/Hand gegen Sockel, Karussell, Oberarm) mit Segment-Segment-Abständen (Ericson 2005)
- Schutzbereiche werden wie Hindernisse behandelt, aber als „Schutzbereichsverletzung“ gemeldet

Grenzen: Geometrie stark vereinfacht; Prüfung an diskreten Zeitpunkten (Standard 10 ms) –
sehr kurze Durchdringungen zwischen Abtastpunkten können unentdeckt bleiben; der RRT prüft
Kanten in 0,02-rad-Schritten mit Sicherheitsabstand.

## 7. Regelungsmodell

Quelltext: `src/core/control/pid.ts`

Entkoppelte Einzelachse:

  J(t) q̈ = τ_A − b q̇ − τ_c tanh(q̇/0,02) − τ_Last(t) − τ_Stör(t)
  T_e τ̇_A = sat(u) − τ_A
  u = K_p e + K_i ∫e dt + K_d · D_f + u_ff

- Regler mit Abtastzeit 1 ms (Halteglied 0. Ordnung), Strecke RK4 mit 4 Teilschritten
- D-Anteil wahlweise auf den Istwert (kein Sollwertsprung-Kick), Filter 1. Ordnung
- Anti-Windup durch bedingte Integration, Stellgrößensättigung bei τ_max
- **Kopplung an den Roboter**: J = M_ii(q) (inkl. Nutzlast und Rotorträgheit) und Haltemoment g_i(q) in der aktuellen Pose; im Modus Trajektorienfolge zeitvariable J(t) und Last h(t) = τ_i(t) − τ_R − J(t) q̈_d (Gravitation, Kopplung, Coriolis); optional Vorsteuerung mit inverser Dynamik und einstellbarem Modellfehler
- Kennwerte: Überschwingen, Anstiegszeit 10–90 %, Einschwingzeit (2-%-Band), stationäre Abweichung (Mittel der letzten 10 % vor der Störung), maximale Störabweichung, Ausregelzeit
- Linearanalyse des PD-Anteils: ω_n = √(K_p/J), ζ = (b + K_d) / (2√(K_p J)); Auslegung nach Polvorgabe K_p = J ω_c², K_d = 2ζJω_c − b, K_i = K_p ω_c/10

Grenzen: keine Kaskade (Lage/Drehzahl/Strom), keine Getriebeelastizität, keine
Encoderquantisierung, keine Mehrachsenkopplung im Regler.

## 8. Optimierung / Vergleich

Quelltext: `src/core/optimize/optimize.ts`

1. Kandidaten: Geometrien (PTP, LIN, SPLINE falls Zwischenpunkte, RRT mit Planungsabstand und +120 mm) × Profile × Override (50/75/100 %)
2. Vollständige Simulation jedes Kandidaten
3. Harte Nebenbedingung: keine Kollision, gültige Trajektorie. Kritische Zustände werden bestraft (+0,5) oder optional ausgeschlossen
4. Kriterien: Zeit, Energie, max. Momentenauslastung, max. q̈/a_max, max. Ruck/j_max, Sicherheit (−min. Abstand, gedeckelt bei 0,5 m)
5. Min-Max-Normierung über die zulässigen Kandidaten, gewichtete Summe J = Σ w_k c̃_k
6. Pareto-Markierung (nicht dominiert in allen sechs Kriterien)

Grenzen: diskrete Auswahl statt kontinuierlicher Optimalsteuerung; die gewichtete Summe
findet nur Punkte auf der konvexen Hülle der Pareto-Front; Ergebnis hängt von der
Kandidatenmenge und von der Normierung ab.

## 9. Roboterprogramm (Ablauf)

Quelltext: `src/core/program/program.ts`

Ein Programm besteht aus einer Grundstellung und einer Folge von Schritten:
Bewegung (PTP/LIN/SPLINE/RRT mit eigener Zielpose, Geschwindigkeit, Profil), Greifen,
Ablegen und Warten.

- Die Grundstellung wird per IK gelöst; **jeder Bewegungsschritt startet exakt in der
  Endkonfiguration des vorigen Schritts** (`Scenario.startQ`), es gibt also keine
  Konfigurationssprünge zwischen Schritten. Nur die Zielpose wird per IK (Startwert = aktuelle
  Konfiguration) gelöst.
- Die Nutzlast ist nur zwischen „Greifen“ und „Ablegen“ Teil des Dynamik- und
  Kollisionsmodells; Greif-/Warteschritte sind Stillstandsphasen mit statischem Haltemoment.
- Annäherungsschritte unterdrücken die Abstandswarnung (Sicherheitsabstand = 0),
  Kollisionen werden weiterhin geprüft – vergleichbar mit bewusst nahen Greif-/Fügebewegungen.
- Die Teilergebnisse werden zu einer durchgehenden Zeitachse zusammengesetzt; Ereignisse
  erhalten den Schrittnamen. Schlägt ein Schritt fehl, endet der Ablauf dort (ungültig), die
  bis dahin geplanten Schritte bleiben abspielbar.
- Bei „Zyklus wiederholen“ wird geprüft, ob Endpose und Greiferzustand dem Anfang entsprechen.
- Unveränderte Schritte (gleiche Eingaben inkl. Startkonfiguration) werden aus einem Cache übernommen.

Grenzen: Zwischen den Schritten wird angehalten (kein Überschleifen); der Greifvorgang ist
eine feste Zeitspanne ohne Greiferkinematik; das Werkstück wird als Quader mit
Kapsel-Kollisionsmodell genähert.

## 10. Sicherheitsannahmen

Siehe [SAFETY.md](SAFETY.md).

## Literatur

- Biagiotti, L.; Melchiorri, C. (2008): *Trajectory Planning for Automatic Machines and Robots.* Springer.
- Buss, S. R. (2004): *Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares Methods.* UC San Diego.
- Craig, J. J.: *Introduction to Robotics: Mechanics and Control.* Pearson.
- Ericson, C. (2005): *Real-Time Collision Detection.* Morgan Kaufmann.
- Gilbert, E. G.; Johnson, D. W.; Keerthi, S. S. (1988): A fast procedure for computing the distance between complex objects in three-dimensional space. *IEEE J. Robotics and Automation* 4(2).
- Geraerts, R.; Overmars, M. H. (2007): Creating high-quality paths for motion planning. *IJRR* 26(8).
- Hollerbach, J. M. (1984): Dynamic scaling of manipulator trajectories. *J. Dyn. Sys., Meas., Control* 106(1).
- Kuffner, J. J.; LaValle, S. M. (2000): RRT-Connect: An efficient approach to single-query path planning. *ICRA*.
- Siciliano, B.; Sciavicco, L.; Villani, L.; Oriolo, G. (2009): *Robotics: Modelling, Planning and Control.* Springer.
- Åström, K. J.; Hägglund, T. (2006): *Advanced PID Control.* ISA.
