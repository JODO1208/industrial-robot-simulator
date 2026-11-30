import { useStore } from '../state/store';
import { LEVEL_LABEL, SafetyLevel } from '../core/safety/safety';

export function TopBar() {
  const result = useStore((s) => s.result);
  const run = useStore((s) => s.run);
  const estop = useStore((s) => s.emergencyStop);
  const ack = useStore((s) => s.acknowledge);
  const togglePanel = useStore((s) => s.togglePanel);
  const panels = useStore((s) => s.panels);
  const m = result?.metrics;
  const level: SafetyLevel = run === 'stopped' || run === 'stopping' ? 'stopped' : result?.status ?? 'ok';
  const runLabel: Record<string, string> = { idle: 'Bereit', playing: 'Läuft', paused: 'Pausiert', finished: 'Beendet', stopping: 'Stopp Kat. 1 (simuliert) …', stopped: 'Gestoppt' };

  return (
    <header className="topbar">
      <div className="brand">
        <svg width="22" height="22" viewBox="0 0 32 32" aria-hidden><rect width="32" height="32" rx="6" fill="#0f172a" /><path d="M8 26h10M12 26l3-9 7-6" stroke="#38bdf8" strokeWidth="3" fill="none" strokeLinecap="round" strokeLinejoin="round" /><circle cx="15" cy="17" r="2.5" fill="#f59e0b" /><circle cx="22" cy="11" r="2.5" fill="#f59e0b" /></svg>
        RoboSim <small>Trajektorien- &amp; Dynamiksimulator</small>
      </div>
      <button className="btn ghost icon" title="Einstellungen ein-/ausblenden" onClick={() => togglePanel('left')}>{panels.left ? '⟨' : '⟩'} Panel</button>
      <span className={`status-pill lvl-${level}`} title="Gesamtzustand der geplanten Bewegung">{LEVEL_LABEL[level]}</span>
      <span className="hint">{runLabel[run]}</span>
      <div className="spacer" />
      {m && (
        <>
          <div className="kpi"><span>{result?.segments ? 'Zykluszeit' : 'Bewegungszeit'}</span><span>{m.duration.toFixed(2)} s</span></div>
          <div className="kpi"><span>max. Auslastung</span><span style={{ color: m.peakUtil > 1 ? 'var(--coll)' : m.peakUtil > 0.85 ? 'var(--warn)' : undefined }}>{(m.peakUtil * 100).toFixed(0)} %</span></div>
          <div className="kpi opt"><span>Energie (Modell)</span><span>{m.energy.toFixed(0)} J</span></div>
          <div className="kpi"><span>min. Abstand</span><span style={{ color: m.minClearance < 0 ? 'var(--coll)' : undefined }}>{isFinite(m.minClearance) ? `${(m.minClearance * 1000).toFixed(0)} mm` : '–'}</span></div>
          <div className="kpi opt"><span>Rechenzeit</span><span>{result!.computeMs.toFixed(0)} ms</span></div>
        </>
      )}
      {run === 'stopped' ? (
        <button className="estop secondary" onClick={ack} title="Stopp quittieren (Simulation)">Quittieren</button>
      ) : (
        <>
          <button className="estop secondary" onClick={() => estop(1)} title="Gesteuerter Stopp entlang der Bahn (angelehnt an Stopp-Kategorie 1)">Stopp 1</button>
          <button className="estop" onClick={() => estop(0)} title="Sofortiger Simulationsstopp (angelehnt an Stopp-Kategorie 0) – Taste Esc">■ NOT-HALT (Sim)</button>
        </>
      )}
      <button className="btn ghost icon" title="Zustandspanel ein-/ausblenden" onClick={() => togglePanel('right')}>Zustand {panels.right ? '⟩' : '⟨'}</button>
    </header>
  );
}
