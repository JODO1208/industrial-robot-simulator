import { useEffect, useMemo, useState } from 'react';
import { useStore, stateAt } from '../state/store';
import { TimeChart } from '../charts/TimeChart';
import { Slider, Toggle, Seg, NumberInput, JOINT_COLORS } from './controls';
import { PIDGains, simulateLoop, stepMetrics, pdCharacteristics, tuneForInertia } from '../core/control/pid';
import { massMatrix, precompute, frictionTorque } from '../core/dynamics/rnea';
import { dynParams, sampleAt } from '../core/sim/simulate';
import { RAD, DEG } from '../core/math/linalg';

/**
 * Joint control loop view. Plant parameters are taken from the robot model at the current
 * trajectory time (joint-side inertia M_ii(q) incl. payload, gravity load, friction), so
 * payload / pose changes visibly alter the closed-loop behaviour.
 */
export function ControlTab() {
  const scenario = useStore((s) => s.scenario);
  const result = useStore((s) => s.result);
  const tNow = useStore((s) => Math.round(s.t * 20) / 20);
  const [joint, setJoint] = useState(1);
  const [mode, setMode] = useState<'step' | 'track'>('step');
  const [gains, setGains] = useState<PIDGains>({ kp: 9000, ki: 30000, kd: 420, tf: 0.002, derivativeOnMeasurement: true, antiWindup: true });
  const [ampDeg, setAmpDeg] = useState(5);
  const [inertiaScale, setInertiaScale] = useState(1);
  const [extraLoad, setExtraLoad] = useState(0);
  const [gravComp, setGravComp] = useState(true);
  const [useGravity, setUseGravity] = useState(true);
  const [dist, setDist] = useState(150);
  const [tDist, setTDist] = useState(0.8);
  const [tcMs, setTcMs] = useState(2);
  const [duration, setDuration] = useState(1.5);
  const [ff, setFf] = useState(true);
  const [ffError, setFfError] = useState(0);
  const [wc, setWc] = useState(40);

  const jn = scenario.model.joints[joint];
  const dp = useMemo(() => dynParams(scenario), [scenario]);
  const pre = useMemo(() => precompute(dp), [dp]);

  // plant parameters at the current trajectory time
  const plantAt = useMemo(() => {
    const st = stateAt(result, tNow);
    const q = st?.q ?? result?.startQ ?? [0, 0, 0, 0, 0, 0];
    const M = massMatrix(dp, pre, q);
    const g = st ? st.sample.tauGravity[joint] : 0;
    return { J: M[joint][joint] * inertiaScale, g, q };
  }, [result, tNow, dp, pre, joint, inertiaScale]);

  // initial tuning for the selected axis (later model changes deliberately do NOT retune,
  // so the effect of payload / inertia on a fixed controller stays visible)
  useEffect(() => {
    setGains((g) => ({ ...g, ...tuneForInertia(plantAt.J, jn.viscous * scenario.frictionScale, wc) }));
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [joint]);

  const plant = { inertia: plantAt.J, damping: jn.viscous * scenario.frictionScale, coulomb: jn.coulomb * scenario.frictionScale, torqueMax: jn.torqueMax, actuatorTc: tcMs / 1000 };

  const sim = useMemo(() => {
    if (mode === 'step') {
      const load = (useGravity ? plantAt.g : 0) + extraLoad;
      const amp = ampDeg * DEG;
      const res = simulateLoop({
        plant, gains, Ts: 0.001, duration,
        ref: (t) => ({ q: t >= 0.05 ? amp : 0, qd: 0, qdd: 0 }),
        load: () => load,
        disturbance: (t) => (t >= tDist ? dist : 0),
        feedforward: gravComp ? () => load : undefined,
        q0: 0,
      });
      // metrics relative to step at 0.05 s
      const shifted = { ...res, t: res.t.map((t) => t - 0.05) };
      const m = stepMetrics({ ...shifted, y: res.y }, 0, amp, tDist < duration ? tDist - 0.05 : null);
      return { res, m, load };
    }
    // tracking of the planned joint trajectory
    if (!result?.samples.length) return null;
    const S = result.samples;
    const Jt = S.map((s) => massMatrix(dp, pre, s.q)[joint][joint] * inertiaScale);
    const at = (t: number) => {
      const { i, f } = sampleAt(S, t);
      const a = S[i], b = S[Math.min(i + 1, S.length - 1)];
      const L = (x: number, y: number) => x + (y - x) * f;
      return { q: L(a.q[joint], b.q[joint]), qd: L(a.qd[joint], b.qd[joint]), qdd: L(a.qdd[joint], b.qdd[joint]), tau: L(a.tau[joint], b.tau[joint]), J: L(Jt[i], Jt[Math.min(i + 1, S.length - 1)]) };
    };
    const T = S[S.length - 1].t;
    const res = simulateLoop({
      plant, gains, Ts: 0.001, duration: T + 0.3,
      ref: (t) => { const r = at(t); return { q: r.q, qd: r.qd, qdd: r.qdd }; },
      inertia: (t) => at(t).J,
      // everything except this joint's own inertia & friction acts as load (gravity, coupling, Coriolis)
      load: (t) => { const r = at(t); return r.tau - frictionTorque(dp, joint, r.qd) - r.J * r.qdd + extraLoad; },
      disturbance: (t) => (t >= tDist ? dist : 0),
      feedforward: ff ? (t) => at(t).tau * (1 - ffError) : undefined,
      q0: S[0].q[joint],
    });
    return { res, m: null, load: 0 };
  }, [mode, gains, ampDeg, plantAt, extraLoad, useGravity, dist, tDist, tcMs, duration, gravComp, result, ff, ffError, dp, pre, joint, inertiaScale, plant.inertia, plant.damping, plant.coulomb, plant.torqueMax]); // eslint-disable-line react-hooks/exhaustive-deps

  const x = useMemo(() => Float64Array.from(sim?.res.t ?? []), [sim]);
  const posSeries = useMemo(() => sim ? [
    { label: 'Soll', color: '#94a3b8', y: sim.res.ref.map((v) => v * RAD), dashed: true },
    { label: 'Ist', color: JOINT_COLORS[joint], y: sim.res.y.map((v) => v * RAD), width: 2 },
  ] : [], [sim, joint]);
  const errSeries = useMemo(() => sim ? [{ label: 'e', color: '#f472b6', y: sim.res.e.map((v) => v * RAD) }] : [], [sim]);
  const uSeries = useMemo(() => sim ? [
    { label: 'u', color: '#e2e8f0', y: sim.res.u, width: 1.8 },
    { label: 'P', color: '#38bdf8', y: sim.res.P, width: 1 },
    { label: 'I', color: '#a3e635', y: sim.res.I, width: 1 },
    { label: 'D', color: '#f59e0b', y: sim.res.D, width: 1 },
  ] : [], [sim]);
  const uLimits = useMemo(() => [{ y: jn.torqueMax, color: '#ef4444', label: 'τ max' }, { y: -jn.torqueMax, color: '#ef4444' }], [jn]);
  const bands = useMemo(() => {
    if (!sim) return [];
    const out: { x0: number; x1: number; color: string }[] = [];
    let s: number | null = null;
    sim.res.saturated.forEach((v, i) => { if (v && s === null) s = sim.res.t[i]; if ((!v || i === sim.res.t.length - 1) && s !== null) { out.push({ x0: s, x1: sim.res.t[i], color: 'rgba(239,68,68,0.15)' }); s = null; } });
    return out;
  }, [sim]);
  const [hover, setHover] = useState<number | null>(null);
  const ch = pdCharacteristics(plant.inertia, plant.damping, gains.kp, gains.kd);
  const setG = (p: Partial<PIDGains>) => setGains((g) => ({ ...g, ...p }));
  const fmt = (v: number | null, unit: string, k = 1, d = 0) => (v === null || !isFinite(v) ? '–' : `${(v * k).toFixed(d)} ${unit}`);
  const sat = sim ? sim.res.saturated.filter(Boolean).length / sim.res.saturated.length : 0;
  const eMax = sim ? Math.max(...sim.res.e.map(Math.abs)) : 0;
  const eRms = sim ? Math.sqrt(sim.res.e.reduce((a, v) => a + v * v, 0) / sim.res.e.length) : 0;
  const chartLink = { hover, onHover: (t: number | null) => setHover(t) };

  return (
    <div style={{ display: 'grid', gridTemplateColumns: '330px 1fr', gap: 10 }}>
      <div className="card" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
        <div className="row">
          <Seg value={mode} onChange={setMode} options={[{ v: 'step', label: 'Sprungantwort' }, { v: 'track', label: 'Trajektorienfolge' }]} />
        </div>
        <div className="row">
          <label style={{ minWidth: 60 }}>Achse</label>
          <select value={joint} onChange={(e) => setJoint(Number(e.target.value))}>
            {scenario.model.joints.map((j, k) => <option key={k} value={k}>{j.name}</option>)}
          </select>
        </div>
        <div className="hint">
          Strecke aus Robotermodell bei t = {tNow.toFixed(2)} s: J<sub>ii</sub> = {plantAt.J.toFixed(2)} kg·m² (inkl. Nutzlast & Rotorträgheit), Haltemoment g = {plantAt.g.toFixed(0)} Nm, Reibung b = {plant.damping.toFixed(1)} Nm·s/rad.
        </div>
        <Slider label="Kp" value={gains.kp} min={0} max={250000} step={500} fmt={(v) => v.toFixed(0)} onChange={(v) => setG({ kp: v })} title="Nm/rad" />
        <Slider label="Ki" value={gains.ki} min={0} max={2500000} step={5000} fmt={(v) => v.toFixed(0)} onChange={(v) => setG({ ki: v })} title="Nm/(rad·s)" />
        <Slider label="Kd" value={gains.kd} min={0} max={10000} step={10} fmt={(v) => v.toFixed(0)} onChange={(v) => setG({ kd: v })} title="Nm·s/rad" />
        <Slider label="D-Filter Tf" value={gains.tf * 1000} min={0} max={20} step={0.5} fmt={(v) => `${v.toFixed(1)} ms`} onChange={(v) => setG({ tf: v / 1000 })} />
        <div className="row" style={{ gap: 4 }}>
          <button className="btn" onClick={() => { const t = tuneForInertia(plant.inertia, plant.damping, wc); setG(t); }} title="Kp = J·ωc², Kd = 2ζJωc − b, Ki = Kp·ωc/10 (ζ = 0.9)">Auf aktuelle Trägheit auslegen</button>
          <div style={{ width: 70 }}><NumberInput value={wc} digits={0} min={5} max={200} onChange={setWc} title="Bandbreite ωc [rad/s]" /></div><span className="hint">rad/s</span>
        </div>
        <Toggle label="Anti-Windup (bedingte Integration)" checked={gains.antiWindup} onChange={(v) => setG({ antiWindup: v })} />
        <Toggle label="D-Anteil auf Istwert (kein Sollwertsprung-Kick)" checked={gains.derivativeOnMeasurement} onChange={(v) => setG({ derivativeOnMeasurement: v })} />
        <hr style={{ border: 0, borderTop: '1px solid var(--line)', width: '100%' }} />
        <Slider label="Trägheit ×" value={inertiaScale} min={0.25} max={4} step={0.05} fmt={(v) => v.toFixed(2)} onChange={setInertiaScale} />
        <Slider label="Zusatzlast" value={extraLoad} min={-300} max={300} step={5} fmt={(v) => `${v.toFixed(0)} Nm`} onChange={setExtraLoad} />
        <Slider label="Störmoment" value={dist} min={-500} max={500} step={5} fmt={(v) => `${v.toFixed(0)} Nm`} onChange={setDist} />
        <Slider label="Störung ab" value={tDist} min={0.1} max={mode === 'step' ? duration : 6} step={0.05} fmt={(v) => `${v.toFixed(2)} s`} onChange={setTDist} />
        <Slider label="Aktor Tc" value={tcMs} min={0} max={20} step={0.5} fmt={(v) => `${v.toFixed(1)} ms`} onChange={setTcMs} title="Zeitkonstante des Strom-/Momentenregelkreises" />
        {mode === 'step' ? (
          <>
            <Slider label="Sprung" value={ampDeg} min={0.5} max={30} step={0.5} fmt={(v) => `${v.toFixed(1)}°`} onChange={setAmpDeg} />
            <Slider label="Dauer" value={duration} min={0.3} max={5} step={0.1} fmt={(v) => `${v.toFixed(1)} s`} onChange={setDuration} />
            <Toggle label="Haltemoment g(q) als Last" checked={useGravity} onChange={setUseGravity} />
            <Toggle label="Gravitationskompensation (Vorsteuerung)" checked={gravComp} onChange={setGravComp} />
          </>
        ) : (
          <>
            <Toggle label="Momenten-Vorsteuerung (inverse Dynamik)" checked={ff} onChange={setFf} />
            <Slider label="Modellfehler FF" value={ffError} min={-0.5} max={0.5} step={0.05} fmt={(v) => `${(v * 100).toFixed(0)} %`} onChange={setFfError} />
          </>
        )}
      </div>

      <div style={{ display: 'flex', flexDirection: 'column', gap: 8, minWidth: 0 }}>
        <div className="metric-cards">
          {mode === 'step' && sim?.m ? (
            <>
              <div className="metric"><span>Überschwingen</span><b>{sim.m.overshootPct.toFixed(1)} %</b></div>
              <div className="metric"><span>Anstiegszeit 10–90 %</span><b>{fmt(sim.m.riseTime, 'ms', 1000)}</b></div>
              <div className="metric"><span>Einschwingzeit 2 %</span><b>{fmt(sim.m.settlingTime, 'ms', 1000)}</b></div>
              <div className="metric"><span>Stationäre Abw.</span><b>{fmt(sim.m.steadyStateError, '°', RAD, 3)}</b></div>
              <div className="metric"><span>Störung: max. Abw.</span><b>{fmt(sim.m.disturbancePeak, '°', RAD, 3)}</b></div>
              <div className="metric"><span>Störung: Ausregelzeit</span><b>{fmt(sim.m.disturbanceRecovery, 'ms', 1000)}</b></div>
            </>
          ) : (
            <>
              <div className="metric"><span>max |e|</span><b>{(eMax * RAD).toFixed(3)} °</b></div>
              <div className="metric"><span>RMS e</span><b>{(eRms * RAD).toFixed(3)} °</b></div>
              <div className="metric"><span>max |u|</span><b>{sim ? Math.max(...sim.res.u.map(Math.abs)).toFixed(0) : '–'} Nm</b></div>
            </>
          )}
          <div className="metric"><span>ωn (PD, linear)</span><b>{ch.wn.toFixed(1)}</b> <small>rad/s</small></div>
          <div className="metric"><span>Dämpfung ζ (PD)</span><b style={{ color: ch.zeta < 0.4 ? 'var(--warn)' : undefined }}>{ch.zeta.toFixed(2)}</b></div>
          <div className="metric"><span>Sättigung</span><b style={{ color: sat > 0 ? 'var(--coll)' : undefined }}>{(sat * 100).toFixed(0)} %</b> <small>der Zeit</small></div>
        </div>
        <div className="charts-grid">
          <div className="card"><h4>Soll- / Istwert <span className="r">{mode === 'step' ? 'relativ zur Ausgangslage' : 'Gelenkwinkel'}</span></h4><TimeChart x={x} series={posSeries} unit="°" height={150} {...chartLink} /></div>
          <div className="card"><h4>Regelabweichung e = Soll − Ist</h4><TimeChart x={x} series={errSeries} unit="°" height={150} {...chartLink} format={(v) => v.toFixed(3)} /></div>
          <div className="card"><h4>Stellgröße & PID-Anteile <span className="r">rot: Sättigung</span></h4><TimeChart x={x} series={uSeries} unit="Nm" limits={uLimits} bands={bands} height={150} {...chartLink} /></div>
        </div>
        <div className="hint">Modell: J·q̈ = τ<sub>Aktor</sub> − b·q̇ − τ<sub>c</sub>·tanh(q̇/0,02) − τ<sub>Last</sub> − τ<sub>Stör</sub>; Aktor 1. Ordnung, Regler 1 kHz (ZOH), RK4. Entkoppelte Einzelachse – keine Getriebeelastizität, keine Kaskadenregelung. Reglerparameter sind Beispielwerte.</div>
      </div>
    </div>
  );
}
