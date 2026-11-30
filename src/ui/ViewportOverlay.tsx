import { useStore, ViewOptions } from '../state/store';
import { setCameraPreset, CameraPreset } from '../scene/Scene';

const CHIPS: { k: keyof ViewOptions; label: string; title: string }[] = [
  { k: 'path', label: 'Bahn', title: 'Geplante TCP-Bahn (Farbe = Sicherheitszustand), gefahrener Anteil weiß' },
  { k: 'tree', label: 'Suchbaum', title: 'RRT-Suchbaum (TCP-Positionen der Knoten)' },
  { k: 'ghost', label: 'Vergleich', title: 'Vorherige/fixierte Trajektorie grau gestrichelt' },
  { k: 'axes', label: 'Gelenkachsen', title: 'Drehachsen J1–J6' },
  { k: 'frames', label: 'KOS', title: 'Koordinatensysteme der Gelenke und des TCP' },
  { k: 'tcp', label: 'TCP', title: 'Aktuelle TCP-Position' },
  { k: 'capsules', label: 'Kollisionsmodell', title: 'Kapseln der Kollisionsprüfung' },
  { k: 'clearance', label: 'Abstand', title: 'Kürzester Abstand Roboter–Hindernis (live)' },
  { k: 'torqueColors', label: 'Last-Farben', title: 'Gelenkringe nach Momentenauslastung einfärben' },
  { k: 'workspace', label: 'Arbeitsraum', title: 'Arbeitsraumgrenze des TCP' },
  { k: 'follow', label: 'Kamera folgt', title: 'Kamera folgt dem TCP' },
  { k: 'planAnimation', label: 'Planungsanimation', title: 'Suchbaum und Bahn nach jeder Planung animiert aufbauen' },
];

export function ViewportOverlay() {
  const view = useStore((s) => s.view);
  const setView = useStore((s) => s.setView);
  const pickMode = useStore((s) => s.pickMode);
  const setPickMode = useStore((s) => s.setPickMode);
  const computing = useStore((s) => s.computing);
  const run = useStore((s) => s.run);
  const ack = useStore((s) => s.acknowledge);
  const selection = useStore((s) => s.selection);
  const gizmoMode = useStore((s) => s.gizmoMode);
  const setGizmoMode = useStore((s) => s.setGizmoMode);
  const result = useStore((s) => s.result);

  return (
    <>
      <div className="overlay toolbar">
        <div className="tb-row">
          {CHIPS.map((c) => (
            <span key={c.k} className={`chip ${view[c.k] ? 'on' : ''}`} title={c.title} onClick={() => setView({ [c.k]: !view[c.k] })}>{c.label}</span>
          ))}
        </div>
        <div className="tb-row">
          {(['iso', 'front', 'side', 'top', 'cell'] as CameraPreset[]).map((p) => (
            <span key={p} className="chip" onClick={() => setCameraPreset(p)}>{{ iso: 'Iso', front: 'Vorne', side: 'Seite', top: 'Oben', cell: 'Zelle' }[p]}</span>
          ))}
          {selection && (
            <>
              <span className="chip" style={{ marginLeft: 8, cursor: 'default' }}>Gizmo:</span>
              {(['translate', 'rotate', 'scale'] as const).map((m) => (
                <span key={m} className={`chip ${gizmoMode === m ? 'on' : ''}`} onClick={() => setGizmoMode(m)}>{{ translate: 'Verschieben (G)', rotate: 'Drehen (R)', scale: 'Skalieren (S)' }[m]}</span>
              ))}
            </>
          )}
        </div>
      </div>

      {pickMode && (
        <div className="overlay pickhint">
          Klicken Sie in der Szene auf Boden oder Objekt, um {pickMode === 'goal' ? 'den Zielpunkt' : pickMode === 'start' ? 'den Startpunkt' : 'Zwischenpunkte'} zu setzen (12 cm über der Oberfläche).
          <button className="btn" style={{ marginLeft: 10 }} onClick={() => setPickMode(null)}>Abbrechen</button>
        </div>
      )}

      <div className="overlay legend">
        <span><i style={{ background: '#38bdf8' }} />Bahn (Normal)</span>
        <span><i style={{ background: '#f59e0b' }} />Warnung</span>
        <span><i style={{ background: '#ef4444' }} />Kollision</span>
        <span><i style={{ background: '#e2e8f0' }} />gefahren</span>
        <span><i style={{ background: '#94a3b8' }} />Vergleich</span>
        <span><i style={{ background: '#22c55e', height: 8, width: 8, borderRadius: 4 }} />Start</span>
        <span><i style={{ background: '#38bdf8', height: 8, width: 8, borderRadius: 4 }} />Ziel</span>
        {result?.path.tree.length ? <span><i style={{ background: '#22d3ee' }} />RRT Start-/<i style={{ background: '#fb923c', marginLeft: 2 }} />Zielbaum</span> : null}
      </div>

      {computing && <div className="overlay computing">⟳ Planung & Dynamik werden berechnet …</div>}

      {(run === 'stopped' || run === 'stopping') && (
        <div className="overlay stop-banner">
          <h3>{run === 'stopping' ? 'Gesteuerter Stopp läuft (Simulation)' : 'SIMULATIONSSTOPP'}</h3>
          <div className="hint" style={{ color: '#fecdd3', maxWidth: 360 }}>
            {run === 'stopping' ? 'Bahntreue Verzögerung mit Gelenkbeschleunigungsgrenzen (angelehnt an Stopp-Kategorie 1).' : 'Bewegung angehalten. Dies ist ein Simulationszustand – kein realer Not-Halt.'}
          </div>
          {run === 'stopped' && <button className="btn primary" style={{ marginTop: 10 }} onClick={ack}>Quittieren</button>}
        </div>
      )}
    </>
  );
}
