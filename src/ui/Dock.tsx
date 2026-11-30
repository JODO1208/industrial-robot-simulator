import { useMemo, useRef, useState, useEffect } from 'react';
import { useStore, BottomTab } from '../state/store';
import { TimeChart, Series } from '../charts/TimeChart';
import { Heatmap } from '../charts/Heatmap';
import { JOINT_COLORS, UtilBar, Seg } from './controls';
import { RAD } from '../core/math/linalg';
import { ControlTab } from './ControlTab';
import { CompareTab } from './CompareTab';
import { EventList } from './RightPanel';
import { ModelTab } from './ModelTab';
import { SimulationResult } from '../core/sim/simulate';

const TABS: { k: BottomTab; label: string }[] = [
  { k: 'joints', label: 'Gelenke' },
  { k: 'torques', label: 'Momente & Belastung' },
  { k: 'tcp', label: 'TCP & Abstand' },
  { k: 'control', label: 'Regelung' },
  { k: 'compare', label: 'Vergleich & Optimierung' },
  { k: 'safety', label: 'Sicherheit' },
  { k: 'model', label: 'Modell & Annahmen' },
];

export function Dock() {
  const tab = useStore((s) => s.bottomTab);
  const setTab = useStore((s) => s.setBottomTab);
  const open = useStore((s) => s.panels.bottom);
  const toggle = useStore((s) => s.togglePanel);
  const nEvents = useStore((s) => s.result?.events.filter((e) => e.level !== 'ok').length ?? 0);
  const [h, setH] = useState(() => Math.round(Math.max(200, Math.min(340, window.innerHeight * 0.3))));
  const drag = useRef<{ y: number; h: number } | null>(null);
  useEffect(() => {
    const mv = (e: MouseEvent) => { if (drag.current) setH(Math.max(160, Math.min(window.innerHeight - 220, drag.current.h - (e.clientY - drag.current.y)))); };
    const up = () => (drag.current = null);
    window.addEventListener('mousemove', mv);
    window.addEventListener('mouseup', up);
    return () => { window.removeEventListener('mousemove', mv); window.removeEventListener('mouseup', up); };
  }, []);

  return (
    <section className={`dock ${open ? '' : 'collapsed'}`}>
      {open && <div className="dock-resize" onMouseDown={(e) => (drag.current = { y: e.clientY, h })} />}
      <nav className="tabs">
        {TABS.map((t) => (
          <button key={t.k} className={open && tab === t.k ? 'on' : ''} onClick={() => (open && tab === t.k ? toggle('bottom') : setTab(t.k))}>
            {t.label}{t.k === 'safety' && nEvents > 0 && <span className="count">{nEvents}</span>}
          </button>
        ))}
        <span style={{ flex: 1 }} />
        <button onClick={() => toggle('bottom')} title="Diagrammbereich ein-/ausklappen">{open ? '▾ einklappen' : '▴ ausklappen'}</button>
      </nav>
      {open && (
        <div className="dock-body scroll" style={{ height: h }}>
          {tab === 'joints' && <JointsTab />}
          {tab === 'torques' && <TorquesTab />}
          {tab === 'tcp' && <TcpTab />}
          {tab === 'control' && <ControlTab />}
          {tab === 'compare' && <CompareTab />}
          {tab === 'safety' && <SafetyTab />}
          {tab === 'model' && <ModelTab />}
        </div>
      )}
    </section>
  );
}

/** Shared hover/seek wiring for all time charts. */
export function useChartLink() {
  const t = useStore((s) => s.t);
  const hoverT = useStore((s) => s.hoverT);
  const setHoverT = useStore((s) => s.setHoverT);
  const setT = useStore((s) => s.setT);
  const pause = useStore((s) => s.pause);
  return {
    cursor: t,
    hover: hoverT,
    onHover: (x: number | null, cx?: number, cy?: number) => setHoverT(x, cx !== undefined ? [cx, cy!] : null),
    onSeek: (x: number) => { pause(); setT(x); },
  };
}

function JointToggles() {
  const sel = useStore((s) => s.selectedJoints);
  const toggle = useStore((s) => s.toggleJoint);
  return (
    <span className="joint-toggle">
      {sel.map((on, k) => (
        <button key={k} className={on ? 'on' : ''} style={{ color: JOINT_COLORS[k], borderColor: JOINT_COLORS[k] }} onClick={() => toggle(k)}>J{k + 1}</button>
      ))}
    </span>
  );
}

const col = (r: SimulationResult | null | undefined, f: (s: SimulationResult['samples'][number]) => number) => (r ? Float64Array.from(r.samples, f) : new Float64Array());

function jointSeries(r: SimulationResult, prev: SimulationResult | null, sel: boolean[], get: (s: SimulationResult['samples'][number], k: number) => number): Series[] {
  const out: Series[] = [];
  sel.forEach((on, k) => {
    if (!on) return;
    if (prev?.samples.length) out.push({ label: `J${k + 1}′`, color: JOINT_COLORS[k], y: col(prev, (s) => get(s, k)), x: col(prev, (s) => s.t), dashed: true, alpha: 0.45, width: 1, ghost: true });
    out.push({ label: `J${k + 1}`, color: JOINT_COLORS[k], y: col(r, (s) => get(s, k)) });
  });
  return out;
}

function JointsTab() {
  const result = useStore((s) => s.result);
  const prev = useStore((s) => (s.view.ghost ? s.previous?.result ?? null : null));
  const sel = useStore((s) => s.selectedJoints);
  const model = useStore((s) => s.scenario.model);
  const link = useChartLink();
  const [qty, setQty] = useState<'q' | 'qd' | 'qdd' | 'qddd'>('q');
  const x = useMemo(() => col(result, (s) => s.t), [result]);
  const all = useMemo(() => {
    if (!result) return null;
    return {
      q: jointSeries(result, prev, sel, (s, k) => s.q[k] * RAD),
      qd: jointSeries(result, prev, sel, (s, k) => s.qd[k] * RAD),
      qdd: jointSeries(result, prev, sel, (s, k) => s.qdd[k] * RAD),
      qddd: jointSeries(result, prev, sel, (s, k) => s.qddd[k] * RAD),
    };
  }, [result, prev, sel]);
  const single = sel.filter(Boolean).length === 1 ? sel.indexOf(true) : -1;
  const limits = useMemo(() => {
    if (single < 0) return [];
    const j = model.joints[single];
    if (qty === 'q') return [{ y: j.limits[0] * RAD, color: '#ef4444', label: 'min' }, { y: j.limits[1] * RAD, color: '#ef4444', label: 'max' }];
    if (qty === 'qd') return [{ y: j.vmax * RAD, color: '#ef4444', label: 'v max' }, { y: -j.vmax * RAD, color: '#ef4444' }];
    if (qty === 'qdd') return [{ y: j.amax * RAD, color: '#f59e0b', label: 'a max (Planung)' }, { y: -j.amax * RAD, color: '#f59e0b' }];
    return [{ y: j.jmax * RAD, color: '#f59e0b', label: 'Ruck max' }, { y: -j.jmax * RAD, color: '#f59e0b' }];
  }, [single, qty, model]);
  if (!result || !all) return <Empty />;
  const units = { q: '°', qd: '°/s', qdd: '°/s²', qddd: '°/s³' };
  return (
    <div className="card">
      <h4>
        <Seg value={qty} onChange={setQty} options={[{ v: 'q', label: 'Stellung q' }, { v: 'qd', label: 'Geschwindigkeit q̇' }, { v: 'qdd', label: 'Beschleunigung q̈' }, { v: 'qddd', label: 'Ruck' }]} />
        <JointToggles />
        <span className="r">Einzelne Achse wählen → Grenzwerte werden eingeblendet · Klick = Zeitpunkt anspringen</span>
      </h4>
      <TimeChart x={x} series={all[qty]} unit={units[qty]} limits={limits} height={230} {...link} />
    </div>
  );
}

function overloadBands(r: SimulationResult) {
  const bands: { x0: number; x1: number; color: string }[] = [];
  let start: number | null = null;
  r.samples.forEach((s, i) => {
    const over = s.util.some((u) => u > 1);
    if (over && start === null) start = s.t;
    if ((!over || i === r.samples.length - 1) && start !== null) { bands.push({ x0: start, x1: s.t, color: 'rgba(239,68,68,0.16)' }); start = null; }
  });
  return bands;
}

function TorquesTab() {
  const result = useStore((s) => s.result);
  const prev = useStore((s) => (s.view.ghost ? s.previous?.result ?? null : null));
  const sel = useStore((s) => s.selectedJoints);
  const model = useStore((s) => s.scenario.model);
  const link = useChartLink();
  const x = useMemo(() => col(result, (s) => s.t), [result]);
  const tau = useMemo(() => (result ? jointSeries(result, prev, sel, (s, k) => s.tau[k]) : []), [result, prev, sel]);
  const util = useMemo(() => (result ? jointSeries(result, prev, sel, (s, k) => s.util[k] * 100) : []), [result, prev, sel]);
  const bands = useMemo(() => (result ? overloadBands(result) : []), [result]);
  const single = sel.filter(Boolean).length === 1 ? sel.indexOf(true) : -1;
  const tauLimits = useMemo(() => (single >= 0 ? [{ y: model.joints[single].torqueMax, color: '#ef4444', label: 'τ max' }, { y: -model.joints[single].torqueMax, color: '#ef4444' }] : []), [single, model]);
  const utilLimits = useMemo(() => [{ y: 100, color: '#ef4444', label: '100 %' }, { y: 85, color: '#f59e0b', label: 'Warnung' }], []);
  const gravity = useMemo(() => (result && single >= 0 ? [{ label: `g(q) J${single + 1}`, color: '#94a3b8', y: col(result, (s) => s.tauGravity[single]), dashed: true, width: 1 }] : []), [result, single]);
  const tauSeries = useMemo(() => [...tau, ...gravity], [tau, gravity]);
  if (!result?.metrics) return <Empty />;
  const m = result.metrics;
  return (
    <div className="charts-grid">
      <div className="card">
        <h4>Gelenkmomente τ(t) <JointToggles /><span className="r">{single >= 0 ? 'grau gestrichelt: statisches Haltemoment' : 'eine Achse wählen für Grenzwerte'}</span></h4>
        <TimeChart x={x} series={tauSeries} unit="Nm" limits={tauLimits} bands={bands} height={190} {...link} />
      </div>
      <div className="card">
        <h4>Motorauslastung |τ|/τmax <span className="r">rot hinterlegt: Überlast</span></h4>
        <TimeChart x={x} series={util} unit="%" limits={utilLimits} bands={bands} yMin={0} height={190} {...link} format={(v) => v.toFixed(0)} />
      </div>
      <div className="card">
        <h4>Belastungs-Heatmap <span className="r">Zeile = Gelenk, Farbe = Auslastung · Klick springt</span></h4>
        <Heatmap result={result} names={model.joints.map((j) => j.name)} cursor={link.cursor} onSeek={link.onSeek} onHover={link.onHover} />
      </div>
      <div className="card">
        <h4>Kennwerte je Gelenk <span className="badge example">Grenzwerte = Beispielwerte</span></h4>
        <table className="data">
          <thead><tr><th>Achse</th><th>Spitze Nm</th><th>Mittel |τ|</th><th>RMS</th><th>τmax</th><th>Spitze %</th><th>RMS %</th><th style={{ width: 90 }}>Auslastung</th></tr></thead>
          <tbody>
            {m.joints.map((j, k) => (
              <tr key={k} className={j.peakUtil > 1 ? 'sel' : ''}>
                <td style={{ color: JOINT_COLORS[k], fontWeight: 600 }}>{model.joints[k].name}{j.peakUtil === m.peakUtil && ' ★'}</td>
                <td>{j.peak.toFixed(0)}</td>
                <td>{j.mean.toFixed(0)}</td>
                <td>{j.rms.toFixed(0)}</td>
                <td>{model.joints[k].torqueMax}</td>
                <td style={{ color: j.peakUtil > 1 ? 'var(--coll)' : j.peakUtil > 0.85 ? 'var(--warn)' : undefined }}>{(j.peakUtil * 100).toFixed(0)}</td>
                <td>{(j.rmsUtil * 100).toFixed(0)}</td>
                <td><UtilBar value={j.peakUtil} /></td>
              </tr>
            ))}
          </tbody>
        </table>
        <div className="hint" style={{ marginTop: 6 }}>★ kritischstes Gelenk. Momente aus RNEA inkl. Reibung, Rotorträgheit und externer Kraft. Zeitstreckung durch Momentengrenze: k = {result.torqueScaling.factor.toFixed(2)}.</div>
      </div>
    </div>
  );
}

function TcpTab() {
  const result = useStore((s) => s.result);
  const prev = useStore((s) => (s.view.ghost ? s.previous?.result ?? null : null));
  const safety = useStore((s) => s.scenario.safety);
  const link = useChartLink();
  const x = useMemo(() => col(result, (s) => s.t), [result]);
  const ghost = (f: (s: SimulationResult['samples'][number]) => number, label: string): Series[] => (prev?.samples.length ? [{ label, color: '#94a3b8', y: col(prev, f), x: col(prev, (s) => s.t), dashed: true, ghost: true, width: 1 }] : []);
  const speed = useMemo(() => [...ghost((s) => s.tcpSpeed * 1000, 'vorher'), { label: 'v TCP', color: '#38bdf8', y: col(result, (s) => s.tcpSpeed * 1000) }], [result, prev]); // eslint-disable-line react-hooks/exhaustive-deps
  const acc = useMemo(() => [...ghost((s) => s.tcpAcc, 'vorher'), { label: 'a TCP', color: '#f472b6', y: col(result, (s) => s.tcpAcc) }], [result, prev]); // eslint-disable-line react-hooks/exhaustive-deps
  const clr = useMemo(() => [...ghost((s) => Math.min(s.clearance, 1) * 1000, 'vorher'), { label: 'Abstand', color: '#a3e635', y: col(result, (s) => Math.min(s.clearance, 1) * 1000) }], [result, prev]); // eslint-disable-line react-hooks/exhaustive-deps
  const power = useMemo(() => [{ label: 'P mech', color: '#f59e0b', y: col(result, (s) => s.power.reduce((a, b) => a + b, 0)) }], [result]);
  const speedLimits = useMemo(() => (safety.reducedSpeed ? [{ y: safety.reducedSpeedLimit * 1000, color: '#ef4444', label: 'reduziert 250 mm/s' }] : []), [safety]);
  const clrLimits = useMemo(() => [{ y: safety.safetyDistance * 1000, color: '#f59e0b', label: 'Sicherheitsabstand' }, { y: 0, color: '#ef4444', label: 'Kontakt' }], [safety]);
  if (!result?.metrics) return <Empty />;
  return (
    <div className="charts-grid">
      <div className="card"><h4>TCP-Bahngeschwindigkeit <span className="r">max {(result.metrics.maxTcpSpeed * 1000).toFixed(0)} mm/s</span></h4><TimeChart x={x} series={speed} unit="mm/s" limits={speedLimits} yMin={0} height={170} {...link} /></div>
      <div className="card"><h4>TCP-Beschleunigung (Betrag) <span className="r">max {result.metrics.maxTcpAcc.toFixed(2)} m/s²</span></h4><TimeChart x={x} series={acc} unit="m/s²" yMin={0} height={170} {...link} /></div>
      <div className="card"><h4>Minimaler Abstand zu Hindernissen <span className="r">min {(result.metrics.minClearance * 1000).toFixed(0)} mm (≤ 1 m dargestellt)</span></h4><TimeChart x={x} series={clr} unit="mm" limits={clrLimits} height={170} {...link} format={(v) => v.toFixed(0)} /></div>
      <div className="card"><h4>Mechanische Leistung Σ τ·q̇ <span className="r">E = {result.metrics.energy.toFixed(0)} J (Modell)</span></h4><TimeChart x={x} series={power} unit="W" height={170} {...link} format={(v) => v.toFixed(0)} /></div>
    </div>
  );
}

function SafetyTab() {
  return (
    <div className="charts-grid">
      <div className="card">
        <h4>Ereignisse der aktuellen Planung</h4>
        <EventList />
      </div>
      <div className="card prose">
        <h4>Sicherheitskonzept der Simulation <span className="badge sim">vereinfachtes Modell</span></h4>
        <div className="disclaimer">Diese Anwendung ist ein Demonstrator. Sie ist <b>keine</b> zertifizierte Sicherheitssoftware, keine Robotersteuerung und ersetzt weder Risikobeurteilung noch validierte Schutzmaßnahmen.</div>
        <h3>Zustände</h3>
        <table className="data">
          <tbody>
            <tr><td><span className="status-pill lvl-ok">Normalbetrieb</span></td><td style={{ textAlign: 'left', whiteSpace: 'normal' }}>alle Prüfungen im Rahmen des Modells erfüllt</td></tr>
            <tr><td><span className="status-pill lvl-warning">Warnung</span></td><td style={{ textAlign: 'left', whiteSpace: 'normal' }}>Sicherheitsabstand unterschritten, Auslastung &gt; Warnschwelle, Nähe Gelenkgrenze/Singularität, Last nahe Nennlast</td></tr>
            <tr><td><span className="status-pill lvl-critical">Kritisch</span></td><td style={{ textAlign: 'left', whiteSpace: 'normal' }}>Momentenüberlast, statische Überlast, Geschwindigkeitsgrenzen, Arbeitsraum, Nennlast überschritten</td></tr>
            <tr><td><span className="status-pill lvl-collision">Kollision</span></td><td style={{ textAlign: 'left', whiteSpace: 'normal' }}>Durchdringung mit Hindernis, Schutzbereich, Boden oder (vereinfacht) Selbstkollision</td></tr>
            <tr><td><span className="status-pill lvl-invalid">Ungültig</span></td><td style={{ textAlign: 'left', whiteSpace: 'normal' }}>IK ohne Lösung, Planung fehlgeschlagen, Gelenkgrenze überschritten</td></tr>
            <tr><td><span className="status-pill lvl-stopped">Simulationsstopp</span></td><td style={{ textAlign: 'left', whiteSpace: 'normal' }}>NOT-HALT (Sim) – sofort; Stopp 1 – bahntreue Verzögerung, dann Halt; Quittierung nötig</td></tr>
          </tbody>
        </table>
        <h3>Bezug zu Normen (nur konzeptionell)</h3>
        <p>Begriffe wie reduzierte Geschwindigkeit, Schutzbereiche, Sicherheitsabstände und Stoppkategorien sind an ISO 10218-1/-2 (Industrieroboter, Integration), ISO/TS 15066 (kollaborierende Roboter) und IEC 60204-1 (Stoppkategorien) angelehnt. Es werden keine Anforderungen dieser Normen umgesetzt oder nachgewiesen; Grenzwerte sind Beispielwerte. Maßgeblich sind stets die aktuell gültigen Ausgaben der Normen.</p>
      </div>
    </div>
  );
}

function Empty() {
  const r = useStore((s) => s.result);
  return <div className="hint" style={{ padding: 12 }}>{r ? `Keine ausführbare Trajektorie: ${r.message}` : 'Noch keine Planung.'}</div>;
}
