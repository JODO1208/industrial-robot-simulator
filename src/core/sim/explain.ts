import { Scenario, SimulationResult } from './simulate';
import { PLANNER_LABEL } from '../planning/planners';
import { LEVEL_LABEL } from '../safety/safety';

/**
 * Rule-based explanation of why a re-planned trajectory differs from the previous one.
 * Purely descriptive: it relates parameter changes to the model mechanisms that react to them.
 */
export function explainChange(prevScn: Scenario, prev: SimulationResult, scn: Scenario, cur: SimulationResult): string[] {
  const out: string[] = [];
  const pct = (a: number, b: number) => (Math.abs(a) > 1e-9 ? ((b - a) / Math.abs(a)) * 100 : 0);
  const fmt = (x: number) => `${x >= 0 ? '+' : ''}${x.toFixed(0)} %`;

  if (prevScn.planner !== scn.planner) out.push(`Planer gewechselt: ${PLANNER_LABEL[prevScn.planner]} → ${PLANNER_LABEL[scn.planner]}. Andere Pfadgeometrie ⇒ andere Gelenkwege, Zeiten und Momente.`);
  if (prevScn.limits.profile !== scn.limits.profile) out.push(`Bewegungsprofil ${prevScn.limits.profile} → ${scn.limits.profile}: verändert Verlauf von Beschleunigung und Ruck bei gleicher Geometrie.`);

  const dm = scn.payload.mass - prevScn.payload.mass;
  if (Math.abs(dm) > 1e-9) {
    out.push(`Nutzlast ${dm > 0 ? '+' : ''}${dm.toFixed(1)} kg: geht als Masse und Trägheit in Glied 6 ein (RNEA). Gravitationsmomente der Hauptachsen (J2, J3) und Trägheitsmomente steigen${dm > 0 ? '' : ' bzw. sinken'}.`);
  }
  if (Math.abs(scn.tool.mass - prevScn.tool.mass) > 1e-9 || Math.abs(scn.tool.length - prevScn.tool.length) > 1e-9)
    out.push('Werkzeugparameter geändert: TCP-Lage (Kinematik) und/oder Masse am Flansch (Dynamik) ändern sich.');
  const ext = (s: Scenario) => Math.hypot(...s.externalForce);
  if (Math.abs(ext(scn) - ext(prevScn)) > 1e-9) out.push(`Externe Kraft am TCP: ${ext(scn).toFixed(0)} N – wirkt über τ = −Jᵀ·F auf alle Gelenkmomente.`);
  if (prevScn.frictionScale !== scn.frictionScale) out.push(`Reibung ×${scn.frictionScale.toFixed(2)}: viskose und Coulomb-Anteile ändern Antriebsmomente und Energiebedarf.`);
  const lim = (k: 'velScale' | 'accScale' | 'jerkScale', name: string) => {
    if (prevScn.limits[k] !== scn.limits[k]) out.push(`${name} ${(prevScn.limits[k] * 100).toFixed(0)} % → ${(scn.limits[k] * 100).toFixed(0)} %: Grenzen des Bahnparameters ṡ, s̈, s⃛ skalieren mit.`);
  };
  lim('velScale', 'Geschwindigkeits-Override');
  lim('accScale', 'Beschleunigungsgrenze');
  lim('jerkScale', 'Ruckgrenze');
  if (prevScn.safety.reducedSpeed !== scn.safety.reducedSpeed) out.push(scn.safety.reducedSpeed ? 'Reduzierte Geschwindigkeit aktiv: TCP-Geschwindigkeit wird auf 250 mm/s begrenzt (Zeitstreckung).' : 'Reduzierte Geschwindigkeit deaktiviert.');
  if (prevScn.safety.planningMargin !== scn.safety.planningMargin) out.push(`Planungsabstand ${(prevScn.safety.planningMargin * 1000).toFixed(0)} → ${(scn.safety.planningMargin * 1000).toFixed(0)} mm: der RRT-Planer muss weiter ausweichen.`);
  const moved = (a: number[], b: number[]) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) > 1e-6;
  if (moved(prevScn.goal.p, scn.goal.p) || prevScn.goal.abc.some((v, i) => v !== scn.goal.abc[i])) out.push('Zielpose geändert: neue inverse Kinematik und neuer Pfad.');
  if (moved(prevScn.start.p, scn.start.p) || prevScn.start.abc.some((v, i) => v !== scn.start.abc[i])) out.push('Startpose geändert: neue inverse Kinematik und neuer Pfad.');
  if (JSON.stringify(prevScn.obstacles) !== JSON.stringify(scn.obstacles)) out.push('Hindernisse geändert: Kollisionsprüfung und ggf. Ausweichpfad werden neu berechnet.');
  if (JSON.stringify(prevScn.viaPoints) !== JSON.stringify(scn.viaPoints)) out.push('Zwischenpunkte geändert: Spline-Geometrie neu.');
  if (prevScn.dynamicScaling !== scn.dynamicScaling) out.push(scn.dynamicScaling ? 'Momentenbasierte Zeitskalierung aktiv: Bewegung wird gestreckt, bis alle |τ| ≤ τmax.' : 'Momentenbasierte Zeitskalierung deaktiviert: Überlasten werden nur gemeldet.');

  // consequences
  const pm = prev.metrics, cm = cur.metrics;
  if (pm && cm) {
    const dT = cm.duration - pm.duration;
    if (Math.abs(dT) > 0.005) {
      let why = '';
      if (cur.torqueScaling.factor > 1.001 && cur.torqueScaling.factor - prev.torqueScaling.factor > 0.001)
        why = ` – Momentengrenze erreicht, Zeitstreckung k = ${cur.torqueScaling.factor.toFixed(2)} (τ − g skaliert mit 1/k²)`;
      else if (cur.param && prev.param && cur.param.limitingFactor !== prev.param.limitingFactor) why = ` – begrenzender Faktor jetzt: ${cur.param.limitingFactor}`;
      out.push(`⇒ Bewegungszeit ${pm.duration.toFixed(2)} s → ${cm.duration.toFixed(2)} s (${fmt(pct(pm.duration, cm.duration))})${why}.`);
    }
    const jPrev = pm.joints.map((j) => j.peakUtil), jCur = cm.joints.map((j) => j.peakUtil);
    const k = jCur.reduce((bi, v, i, a) => (Math.abs(v - jPrev[i]) > Math.abs(a[bi] - jPrev[bi]) ? i : bi), 0);
    if (Math.abs(jCur[k] - jPrev[k]) > 0.01)
      out.push(`⇒ Größte Änderung der Momentenauslastung: J${k + 1} ${(jPrev[k] * 100).toFixed(0)} % → ${(jCur[k] * 100).toFixed(0)} %.`);
    if (Math.abs(cm.energy - pm.energy) > 1) out.push(`⇒ Energie ${pm.energy.toFixed(0)} J → ${cm.energy.toFixed(0)} J (${fmt(pct(pm.energy, cm.energy))}).`);
    if (Math.abs(cm.minClearance - pm.minClearance) > 0.005 && isFinite(cm.minClearance))
      out.push(`⇒ Minimaler Hindernisabstand ${(pm.minClearance * 1000).toFixed(0)} → ${(cm.minClearance * 1000).toFixed(0)} mm.`);
  }
  if (prev.status !== cur.status) out.push(`⇒ Zustand: ${LEVEL_LABEL[prev.status]} → ${LEVEL_LABEL[cur.status]}.`);
  if (!out.length) out.push('Keine relevanten Unterschiede.');
  return out;
}
