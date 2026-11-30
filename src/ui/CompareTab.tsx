import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { useStore } from '../state/store';
import { CRITERIA, Candidate, Criterion } from '../core/optimize/optimize';
import { Slider, Toggle } from './controls';
import { LEVEL_LABEL } from '../core/safety/safety';
import { Metrics } from '../core/sim/simulate';

export function CompareTab() {
  const mode = useStore((s) => s.mode);
  if (mode === 'program')
    return (
      <div style={{ display: 'grid', gridTemplateColumns: 'minmax(330px, 420px) 1fr', gap: 10 }}>
        <BeforeAfter />
        <div className="card"><h4>Optimierung</h4><div className="hint">Die Kandidatenbewertung arbeitet auf einer einzelnen Bewegung. Wechseln Sie links auf „Einzelbewegung“, um Strategien zu vergleichen. Im Ablauf-Modus können Sie pro Schritt Bewegungsart, Profil und Geschwindigkeit wählen; der Vorher/Nachher-Vergleich zeigt die Wirkung auf den gesamten Zyklus.</div></div>
      </div>
    );
  return (
    <div style={{ display: 'grid', gridTemplateColumns: 'minmax(330px, 420px) 1fr', gap: 10 }}>
      <div style={{ display: 'flex', flexDirection: 'column', gap: 10 }}>
        <BeforeAfter />
        <WeightsCard />
      </div>
      <CandidatesCard />
    </div>
  );
}

const rows: { k: string; label: string; f: (m: Metrics) => number; unit: string; d: number; better: 'lower' | 'higher' }[] = [
  { k: 'T', label: 'Bewegungszeit', f: (m) => m.duration, unit: 's', d: 2, better: 'lower' },
  { k: 'L', label: 'TCP-Weglänge', f: (m) => m.pathLength * 1000, unit: 'mm', d: 0, better: 'lower' },
  { k: 'E', label: 'Energie (Modell)', f: (m) => m.energy, unit: 'J', d: 0, better: 'lower' },
  { k: 'U', label: 'max. Auslastung', f: (m) => m.peakUtil * 100, unit: '%', d: 0, better: 'lower' },
  { k: 'R', label: 'Ø RMS-Auslastung', f: (m) => m.rmsUtil * 100, unit: '%', d: 0, better: 'lower' },
  { k: 'A', label: 'max. q̈ / Grenze', f: (m) => m.maxAccNorm * 100, unit: '%', d: 0, better: 'lower' },
  { k: 'J', label: 'max. Ruck / Grenze', f: (m) => m.maxJerkNorm * 100, unit: '%', d: 0, better: 'lower' },
  { k: 'V', label: 'max. TCP-Geschw.', f: (m) => m.maxTcpSpeed * 1000, unit: 'mm/s', d: 0, better: 'lower' },
  { k: 'C', label: 'min. Abstand', f: (m) => m.minClearance * 1000, unit: 'mm', d: 0, better: 'higher' },
];

function BeforeAfter() {
  const result = useStore((s) => s.result);
  const previous = useStore((s) => s.previous);
  const pinned = useStore((s) => s.pinned);
  const setPinned = useStore((s) => s.setPinned);
  const a = previous?.result.metrics, b = result?.metrics;
  return (
    <div className="card">
      <h4>Ursprüngliche vs. neu berechnete Trajektorie
        <label className="r row" style={{ cursor: 'pointer' }}><input type="checkbox" checked={pinned} onChange={(e) => setPinned(e.target.checked)} /> Referenz fixieren</label>
      </h4>
      {!a || !b ? <div className="hint">Ändern Sie einen Parameter (z. B. Nutzlast, Ziel, Hindernis), um Vorher/Nachher zu vergleichen.</div> : (
        <table className="data">
          <thead><tr><th>Größe</th><th>{pinned ? 'Referenz' : 'vorher'}</th><th>aktuell</th><th>Δ</th></tr></thead>
          <tbody>
            <tr><td>Zustand</td><td>{LEVEL_LABEL[previous!.result.status]}</td><td>{LEVEL_LABEL[result!.status]}</td><td /></tr>
            {rows.map((r) => {
              const va = r.f(a), vb = r.f(b);
              const d = vb - va;
              const good = r.better === 'lower' ? d < 0 : d > 0;
              const rel = Math.abs(va) > 1e-9 ? (d / Math.abs(va)) * 100 : 0;
              return (
                <tr key={r.k}>
                  <td>{r.label}</td>
                  <td>{isFinite(va) ? va.toFixed(r.d) : '–'} {r.unit}</td>
                  <td>{isFinite(vb) ? vb.toFixed(r.d) : '–'} {r.unit}</td>
                  <td style={{ color: Math.abs(rel) < 0.5 ? 'var(--text-3)' : good ? 'var(--ok)' : 'var(--coll)' }}>{Math.abs(rel) < 0.5 ? '±0' : `${rel > 0 ? '+' : ''}${rel.toFixed(0)} %`}</td>
                </tr>
              );
            })}
          </tbody>
        </table>
      )}
    </div>
  );
}

function WeightsCard() {
  const weights = useStore((s) => s.weights);
  const setWeights = useStore((s) => s.setWeights);
  const opt = useStore((s) => s.optOptions);
  const setOpt = useStore((s) => s.setOptOptions);
  const run = useStore((s) => s.runOptimization);
  const busy = useStore((s) => s.optimizing);
  const sum = Object.values(weights).reduce((a, b) => a + b, 0) || 1;
  return (
    <div className="card" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
      <h4>Optimierungsziele (Gewichtung)</h4>
      {CRITERIA.map((c) => (
        <Slider key={c.key} label={c.label} value={weights[c.key]} min={0} max={100} step={5} fmt={(v) => `${((v / sum) * 100).toFixed(0)} %`} onChange={(v) => setWeights({ [c.key]: v } as Partial<Record<Criterion, number>>)} title={c.describe} />
      ))}
      <div className="row" style={{ flexWrap: 'wrap', gap: 10 }}>
        {(['ptp', 'lin', 'spline', 'rrt'] as const).map((p) => (
          <Toggle key={p} label={p.toUpperCase()} checked={opt.planners.includes(p)} onChange={(v) => setOpt({ planners: v ? [...opt.planners, p] : opt.planners.filter((x) => x !== p) })} />
        ))}
      </div>
      <div className="row" style={{ flexWrap: 'wrap', gap: 10 }}>
        {(['scurve', 'quintic', 'trapezoid'] as const).map((p) => (
          <Toggle key={p} label={{ scurve: 'S-Kurve', quintic: 'Polynom 5', trapezoid: 'Trapez' }[p]} checked={opt.profiles.includes(p)} onChange={(v) => setOpt({ profiles: v ? [...opt.profiles, p] : opt.profiles.filter((x) => x !== p) })} />
        ))}
      </div>
      <Toggle label="Kritische Kandidaten (z. B. Überlast) ausschließen" checked={opt.excludeCritical} onChange={(v) => setOpt({ excludeCritical: v })} />
      <button className="btn primary" disabled={busy} onClick={run}>{busy ? 'Berechne Kandidaten …' : '▶ Kandidaten erzeugen & bewerten'}</button>
      <div className="hint">Diskrete Mehrzielbewertung: Geometrien × Profile × Override {opt.speeds.map((s) => `${s * 100}%`).join('/')} (+ RRT mit +{(opt.extraMargin * 1000).toFixed(0)} mm Abstand). Kollisionen sind harte Ausschlusskriterien; Kriterien werden min-max-normiert und gewichtet summiert. Gewichtete Summen finden nur Lösungen auf der konvexen Hülle der Pareto-Front.</div>
    </div>
  );
}

function CandidatesCard() {
  const cands = useStore((s) => s.candidates);
  const preview = useStore((s) => s.previewCandidate);
  const setPreview = useStore((s) => s.setPreviewCandidate);
  const apply = useStore((s) => s.applyCandidate);
  if (!cands.length) return <div className="card"><h4>Kandidaten</h4><div className="hint">Noch keine Bewertung. Gewichte einstellen und „Kandidaten erzeugen“ klicken. Danach: Zeile wählen → Bahn in 3D (violett) · „Übernehmen“ setzt Planer/Profil/Override.</div></div>;
  const feasible = cands.filter((c) => isFinite(c.score));
  return (
    <div style={{ display: 'grid', gridTemplateColumns: '1fr 300px', gap: 10, minWidth: 0 }}>
      <div className="card" style={{ overflow: 'auto' }}>
        <h4>Rangliste <span className="r">{feasible.length} zulässig / {cands.length} Kandidaten · ◆ = Pareto-optimal</span></h4>
        <table className="data">
          <thead><tr><th>#</th><th>Kandidat</th><th>Score</th><th>T s</th><th>E J</th><th>Last %</th><th>q̈ %</th><th>Ruck %</th><th>Abst. mm</th><th>Zustand</th><th /></tr></thead>
          <tbody>
            {cands.slice(0, 40).map((c, i) => (
              <tr key={c.id} className={`click ${preview === c.id ? 'sel' : ''}`} onClick={() => setPreview(preview === c.id ? null : c.id)} style={{ opacity: isFinite(c.score) ? 1 : 0.45 }}>
                <td>{isFinite(c.score) ? i + 1 : '–'}</td>
                <td style={{ fontFamily: 'var(--sans)' }}>{c.pareto && <span style={{ color: '#c084fc' }}>◆ </span>}{c.label}</td>
                <td>{isFinite(c.score) ? c.score.toFixed(3) : 'unzulässig'}</td>
                <td>{fmtV(c, 'time', 1, 2)}</td>
                <td>{fmtV(c, 'energy', 1, 0)}</td>
                <td>{fmtV(c, 'load', 100, 0)}</td>
                <td>{fmtV(c, 'accel', 100, 0)}</td>
                <td>{fmtV(c, 'jerk', 100, 0)}</td>
                <td>{fmtV(c, 'safety', -1000, 0)}</td>
                <td style={{ color: `var(--${c.result.status === 'ok' ? 'ok' : c.result.status === 'warning' ? 'warn' : c.result.status === 'critical' ? 'crit' : c.result.status === 'collision' ? 'coll' : 'invalid'})` }}>{LEVEL_LABEL[c.result.status]}</td>
                <td>{isFinite(c.score) && <button className="btn" onClick={(e) => { e.stopPropagation(); apply(c.id); }}>Übernehmen</button>}</td>
              </tr>
            ))}
          </tbody>
        </table>
      </div>
      <div className="card">
        <h4>Zeit vs. Energie</h4>
        <Scatter cands={cands} />
        <div className="hint">Punkte: zulässige Kandidaten. Violett: Pareto-optimal (alle 6 Kriterien). Weiß umrandet: bester Score.</div>
      </div>
    </div>
  );
}

const fmtV = (c: Candidate, k: Criterion, s: number, d: number) => (isFinite(c.values[k]) ? (c.values[k] * s).toFixed(d) : '–');

function Scatter({ cands }: { cands: Candidate[] }) {
  const cv = useRef<HTMLCanvasElement>(null);
  const wrap = useRef<HTMLDivElement>(null);
  const [w, setW] = useState(280);
  const preview = useStore((s) => s.previewCandidate);
  const setPreview = useStore((s) => s.setPreviewCandidate);
  const h = 210;
  useLayoutEffect(() => {
    const ro = new ResizeObserver(() => wrap.current && setW(wrap.current.clientWidth));
    if (wrap.current) ro.observe(wrap.current);
    return () => ro.disconnect();
  }, []);
  const pts = cands.filter((c) => isFinite(c.score));
  const xs = pts.map((c) => c.values.time), ys = pts.map((c) => c.values.energy);
  const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
  const X = (v: number) => 36 + ((v - x0) / (x1 - x0 || 1)) * (w - 46);
  const Y = (v: number) => h - 22 - ((v - y0) / (y1 - y0 || 1)) * (h - 34);
  useEffect(() => {
    const c = cv.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1;
    c.width = w * dpr; c.height = h * dpr;
    const g = c.getContext('2d')!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    g.strokeStyle = '#243044'; g.strokeRect(36.5, 8.5, w - 46, h - 30);
    g.fillStyle = '#6b7a92'; g.font = '10px ui-monospace, Menlo, monospace';
    g.fillText(`${x0.toFixed(1)} s`, 36, h - 8); g.textAlign = 'right'; g.fillText(`${x1.toFixed(1)} s`, w - 10, h - 8);
    g.save(); g.translate(10, h / 2); g.rotate(-Math.PI / 2); g.textAlign = 'center'; g.fillText('Energie J', 0, 0); g.restore();
    pts.forEach((c, i) => {
      g.beginPath(); g.arc(X(c.values.time), Y(c.values.energy), c.id === preview ? 6 : 4, 0, Math.PI * 2);
      g.fillStyle = c.pareto ? '#c084fc' : '#38bdf8'; g.globalAlpha = c.pareto ? 1 : 0.6; g.fill(); g.globalAlpha = 1;
      if (i === 0) { g.strokeStyle = '#fff'; g.lineWidth = 2; g.stroke(); g.lineWidth = 1; }
    });
  }, [cands, w, preview]); // eslint-disable-line react-hooks/exhaustive-deps
  return (
    <div ref={wrap}>
      <canvas ref={cv} style={{ width: w, height: h, cursor: 'pointer' }} onClick={(e) => {
        const r = cv.current!.getBoundingClientRect();
        const mx = e.clientX - r.left, my = e.clientY - r.top;
        let best: Candidate | null = null, bd = 144;
        for (const c of pts) { const d = (X(c.values.time) - mx) ** 2 + (Y(c.values.energy) - my) ** 2; if (d < bd) { bd = d; best = c; } }
        if (best) setPreview(best.id);
      }} />
    </div>
  );
}
