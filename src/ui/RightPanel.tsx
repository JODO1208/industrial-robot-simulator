import { useStore, stateAt } from '../state/store';
import { Section, UtilBar, JOINT_COLORS } from './controls';
import { RAD } from '../core/math/linalg';
import { SafetyEvent } from '../core/safety/safety';
import { toABC } from '../core/math/linalg';

export function RightPanel() {
  const open = useStore((s) => s.panels.right);
  return (
    <aside className={`side right ${open ? '' : 'collapsed'}`}>
      <LiveState />
      <Events />
      <WhyPanel />
    </aside>
  );
}

function LiveState() {
  const t = useStore((s) => s.t);
  const result = useStore((s) => s.result);
  const dilation = useStore((s) => s.dilation);
  const model = useStore((s) => s.scenario.model);
  const st = stateAt(result, t);
  if (!st) return <Section title="Aktueller Zustand"><span className="hint">Keine gültige Trajektorie.</span></Section>;
  const abc = toABC(st.sample.tcpR).map((v) => v * RAD);
  const seg = result?.segments?.find((sg) => t >= sg.t0 && t <= sg.t1 + 1e-9);
  const d = dilation; // during a controlled stop actual velocities are scaled
  return (
    <Section title="Aktueller Zustand" right={<span className="mono hint">t = {t.toFixed(3)} s</span>}>
      {seg && (
        <div className="row" style={{ gap: 6, padding: '4px 6px', borderRadius: 6, background: 'var(--panel-2)' }}>
          <span className="mono" style={{ color: 'var(--accent)' }}>Schritt {seg.index + 1}</span>
          <b style={{ flex: 1, overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>{seg.name}</b>
          <span className="badge">{seg.kind === 'move' ? seg.planner?.toUpperCase() : seg.kind === 'grip' ? 'GREIFEN' : seg.kind === 'release' ? 'ABLEGEN' : 'WARTEN'}</span>
          <span className="badge" style={{ color: st.sample.carried ? '#7dd3fc' : undefined }}>{st.sample.carried ? 'mit Teil' : 'leer'}</span>
        </div>
      )}
      <div className="kv">
        <span>TCP X / Y / Z</span><span>{st.tcp.map((v) => (v * 1000).toFixed(1)).join(' / ')} mm</span>
        <span>TCP A / B / C</span><span>{abc.map((v) => v.toFixed(1)).join(' / ')} °</span>
        <span>TCP-Geschw.</span><span>{(st.tcpSpeed * d * 1000).toFixed(0)} mm/s</span>
        <span>TCP-Beschl.</span><span>{(st.tcpAcc * d * d).toFixed(2)} m/s²</span>
        <span>Abstand Hindernis</span><span style={{ color: st.sample.clearance < 0 ? 'var(--coll)' : undefined }}>{isFinite(st.sample.clearance) ? `${(st.sample.clearance * 1000).toFixed(0)} mm` : '–'}</span>
      </div>
      <table className="data" style={{ marginTop: 4 }}>
        <thead><tr><th>Achse</th><th>q °</th><th>q̇ °/s</th><th>q̈ °/s²</th><th>τ Nm</th><th style={{ width: 70 }}>Auslast.</th></tr></thead>
        <tbody>
          {model.joints.map((j, k) => (
            <tr key={k}>
              <td style={{ color: JOINT_COLORS[k], fontWeight: 600 }}>{j.name}</td>
              <td>{(st.q[k] * RAD).toFixed(1)}</td>
              <td>{(st.qd[k] * RAD * d).toFixed(0)}</td>
              <td>{(st.qdd[k] * RAD * d * d).toFixed(0)}</td>
              <td>{st.tau[k].toFixed(0)}</td>
              <td title={`${(st.util[k] * 100).toFixed(0)} % von ${j.torqueMax} Nm`}><UtilBar value={st.util[k]} /></td>
            </tr>
          ))}
        </tbody>
      </table>
      {d < 1 && <span className="hint" style={{ color: 'var(--stop)' }}>Gesteuerter Stopp: Zeitdehnung {(d * 100).toFixed(0)} % – Momente zeigen den Nominalverlauf.</span>}
    </Section>
  );
}

export const levelColor = (e: { level: SafetyEvent['level'] }) => `var(--${e.level === 'ok' ? 'ok' : e.level === 'warning' ? 'warn' : e.level === 'critical' ? 'crit' : e.level === 'collision' ? 'coll' : e.level === 'invalid' ? 'invalid' : 'stop'})`;

export function EventList({ compact = false }: { compact?: boolean }) {
  const result = useStore((s) => s.result);
  const hl = useStore((s) => s.highlightEvent);
  const setHl = useStore((s) => s.setHighlightEvent);
  const setT = useStore((s) => s.setT);
  const pause = useStore((s) => s.pause);
  const focus = useStore((s) => s.focus);
  const events = result?.events ?? [];
  if (!events.length) return <div className="hint" style={{ padding: 6 }}>✓ Keine Warnungen – Normalbetrieb im Rahmen des Modells.</div>;
  const sorted = [...events].sort((a, b) => (b.level === a.level ? (a.tStart ?? -1) - (b.tStart ?? -1) : rank(b) - rank(a)));
  return (
    <div>
      {sorted.slice(0, compact ? 12 : 200).map((e) => (
        <div key={e.id} className={`event ${hl === e.id ? 'sel' : ''}`} style={{ color: levelColor(e) }}
          onClick={() => {
            setHl(hl === e.id ? null : e.id);
            if (e.tStart !== null) { pause(); setT(e.tStart); }
            if (e.position) focus([...e.position]);
          }}>
          <span className="dot" />
          <div style={{ color: 'var(--text)' }}>
            <div className="title">{e.title}</div>
            <div className="detail">{e.detail}</div>
          </div>
          <span className="t">{e.tStart !== null ? `${e.tStart.toFixed(2)}–${e.tEnd!.toFixed(2)} s` : 'global'}</span>
        </div>
      ))}
    </div>
  );
}
const rank = (e: SafetyEvent) => ({ ok: 0, warning: 1, critical: 2, collision: 3, invalid: 4, stopped: 5 })[e.level];

function Events() {
  const n = useStore((s) => s.result?.events.length ?? 0);
  return (
    <Section title={`Sicherheit & Ereignisse (${n})`}>
      <EventList compact />
      <span className="hint">Klick: Zeitpunkt anspringen und Stelle in 3D markieren.</span>
    </Section>
  );
}

function WhyPanel() {
  const explanation = useStore((s) => s.explanation);
  const previous = useStore((s) => s.previous);
  const pinned = useStore((s) => s.pinned);
  const setPinned = useStore((s) => s.setPinned);
  if (!previous) return null;
  return (
    <Section title="Warum hat sich die Bewegung geändert?" right={
      <label className="row hint" style={{ cursor: 'pointer' }} title="Referenz festhalten statt immer mit der vorherigen Planung zu vergleichen">
        <input type="checkbox" checked={pinned} onChange={(e) => setPinned(e.target.checked)} /> Referenz fixieren
      </label>
    }>
      <ul className="explain">{explanation.map((x, i) => <li key={i}>{x}</li>)}</ul>
      <span className="hint">Grau gestrichelt in 3D/Diagrammen: {pinned ? 'fixierte Referenz' : 'vorherige Planung'}.</span>
    </Section>
  );
}
