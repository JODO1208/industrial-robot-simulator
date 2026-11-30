import { useStore, stateAt } from '../state/store';
import { RAD, toABC } from '../core/math/linalg';
import { JOINT_COLORS } from './controls';

/**
 * "Prognostizierter Zustand": kinematic and dynamic state of the planned trajectory at the
 * hovered time (from 3D path, timeline or charts). All values come from the model.
 */
export function HoverTooltip() {
  const hoverT = useStore((s) => s.hoverT);
  const client = useStore((s) => s.hoverClient);
  const result = useStore((s) => s.result);
  const model = useStore((s) => s.scenario.model);
  const payload = useStore((s) => s.scenario.payload);
  if (hoverT === null || !client || !result) return null;
  const st = stateAt(result, hoverT);
  if (!st) return null;
  const s = st.sample;
  const abc = toABC(s.tcpR).map((v) => v * RAD);
  const crit = st.util.map((u, k) => ({ u, k })).filter((x) => x.u > 0.85);
  const x = client[0] + 18 + 320 > window.innerWidth ? client[0] - 338 : client[0] + 18;
  const y = Math.min(client[1] + 12, window.innerHeight - 380);
  return (
    <div className="tooltip" style={{ left: x, top: Math.max(8, y) }}>
      <h5>Prognostizierter Zustand bei t = {hoverT.toFixed(2)} s</h5>
      <div className="kv" style={{ marginBottom: 6 }}>
        <span>TCP</span><span>X {(st.tcp[0] * 1000).toFixed(0)} · Y {(st.tcp[1] * 1000).toFixed(0)} · Z {(st.tcp[2] * 1000).toFixed(0)} mm</span>
        <span>Orient.</span><span>A {abc[0].toFixed(1)} · B {abc[1].toFixed(1)} · C {abc[2].toFixed(1)} °</span>
        <span>v / a TCP</span><span>{(st.tcpSpeed * 1000).toFixed(0)} mm/s · {st.tcpAcc.toFixed(2)} m/s²</span>
      </div>
      <table>
        <thead><tr><th>Achse</th><th>q °</th><th>q̇ °/s</th><th>q̈ °/s²</th><th>τ Nm</th><th>Last</th></tr></thead>
        <tbody>
          {model.joints.map((j, k) => (
            <tr key={k}>
              <td style={{ color: JOINT_COLORS[k] }}>{j.name}</td>
              <td>{(st.q[k] * RAD).toFixed(1)}</td>
              <td>{(st.qd[k] * RAD).toFixed(0)}</td>
              <td>{(st.qdd[k] * RAD).toFixed(0)}</td>
              <td>{st.tau[k].toFixed(0)}</td>
              <td style={{ color: st.util[k] > 1 ? '#ef4444' : st.util[k] > 0.85 ? '#f59e0b' : undefined }}>{(st.util[k] * 100).toFixed(0)}%</td>
            </tr>
          ))}
        </tbody>
      </table>
      <div style={{ marginTop: 6, color: 'var(--text-2)' }}>
        {crit.length ? <>Kritisch: {crit.map((c) => `J${c.k + 1} (${(c.u * 100).toFixed(0)} %)`).join(', ')}</> : 'Keine Achse über 85 % Auslastung.'}
        <br />Nutzlast {payload.mass.toFixed(1)} kg · Haltemoment J2 {s.tauGravity[1].toFixed(0)} Nm · Abstand {isFinite(s.clearance) ? `${(s.clearance * 1000).toFixed(0)} mm` : '–'}
      </div>
      <div className="hint" style={{ marginTop: 4 }}>Modellwerte (RNEA, Beispielparameter) – keine Messwerte.</div>
    </div>
  );
}
