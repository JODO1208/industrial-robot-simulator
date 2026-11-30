import { useStore } from '../state/store';
import { Section, Vec3Input, Slider, Toggle, NumberInput } from './controls';
import { PLANNER_LABEL, PlannerType } from '../core/planning/planners';
import { ProgramStep, STEP_ICON, StepKind, defaultProgram, makeStep } from '../core/program/program';
import { ProfileType } from '../core/trajectory/profiles';
import { Vec3 } from '../core/math/linalg';
import { levelColor } from './RightPanel';

const PLANNER_SHORT: Record<PlannerType, string> = { ptp: 'PTP', lin: 'LIN', spline: 'SPLINE', rrt: 'RRT' };

/** Editor for the multi-step robot program ("Ablauf"). */
export function ProgramSection() {
  const program = useStore((s) => s.program);
  const result = useStore((s) => s.result);
  const selectedStep = useStore((s) => s.selectedStep);
  const selectStep = useStore((s) => s.selectStep);
  const updateProgram = useStore((s) => s.updateProgram);
  const updateStep = useStore((s) => s.updateStep);
  const selection = useStore((s) => s.selection);
  const select = useStore((s) => s.select);
  const t = useStore((s) => s.t);
  const segments = result?.segments ?? [];
  const current = segments.find((sg) => t >= sg.t0 && t <= sg.t1 + 1e-9);

  /** Previous move target before index i (or home) – used for sensible defaults. */
  const prevTarget = (i: number): { p: Vec3; abc: Vec3 } => {
    for (let k = i; k >= 0; k--) { const st = program.steps[k]; if (st?.kind === 'move') return st.target; }
    return program.home;
  };

  const add = (kind: StepKind, planner?: PlannerType) => {
    const idx = selectedStep ? program.steps.findIndex((s) => s.id === selectedStep) : program.steps.length - 1;
    const prev = prevTarget(idx);
    const step = kind === 'move'
      ? makeStep('move', { planner: planner ?? 'ptp', name: `${PLANNER_SHORT[planner ?? 'ptp']}-Bewegung`, target: { p: [prev.p[0], prev.p[1], prev.p[2] + 0.1] as Vec3, abc: [...prev.abc] as Vec3 } })
      : makeStep(kind);
    updateProgram((p) => ({ ...p, steps: [...p.steps.slice(0, idx + 1), step, ...p.steps.slice(idx + 1)] }), { immediate: true });
    useStore.setState({ selectedStep: step.id, selection: step.kind === 'move' ? { type: 'step', id: step.id } : null });
  };
  const move = (id: string, dir: -1 | 1) => updateProgram((p) => {
    const i = p.steps.findIndex((s) => s.id === id), j = i + dir;
    if (j < 0 || j >= p.steps.length) return p;
    const steps = [...p.steps];
    [steps[i], steps[j]] = [steps[j], steps[i]];
    return { ...p, steps };
  });
  const remove = (id: string) => { updateProgram((p) => ({ ...p, steps: p.steps.filter((s) => s.id !== id) })); if (selectedStep === id) selectStep(null); };

  const cycle = segments.length ? segments[segments.length - 1].t1 : 0;
  const sel = program.steps.find((s) => s.id === selectedStep);

  return (
    <Section title={`Ablauf (${program.steps.length} Schritte)`} right={<span className="mono hint">Zyklus {cycle.toFixed(2)} s</span>}>
      <div className="row" style={{ flexWrap: 'wrap', gap: 10 }}>
        <Toggle label="Zyklus wiederholen" checked={program.loop} onChange={(v) => updateProgram((p) => ({ ...p, loop: v }))} title="Wiedergabe springt am Ende an den Anfang" />
        <Toggle label="Start mit Werkstück" checked={program.startCarrying} onChange={(v) => updateProgram((p) => ({ ...p, startCarrying: v }))} />
      </div>

      <div className="field" style={{ gap: 4 }}>
        <div className="row">
          <span style={{ width: 9, height: 9, borderRadius: 5, background: '#22c55e' }} />
          <b style={{ fontSize: 12 }}>Grundstellung (Start/Ende)</b>
          <button className={`btn icon ${selection?.type === 'home' ? 'active' : ''}`} style={{ marginLeft: 'auto' }} title="Im 3D-Gizmo bearbeiten" onClick={() => select(selection?.type === 'home' ? null : { type: 'home' })}>✥</button>
        </div>
        <Vec3Input value={program.home.p} scale={1000} labels={['X mm', 'Y mm', 'Z mm']} onChange={(p) => updateProgram((pr) => ({ ...pr, home: { ...pr.home, p } }))} />
      </div>

      <div className="steps">
        {program.steps.map((st, i) => {
          const seg = segments.find((sg) => sg.stepId === st.id);
          const active = current?.stepId === st.id;
          return (
            <div key={st.id} className={`step ${selectedStep === st.id ? 'sel' : ''} ${active ? 'active' : ''} ${st.enabled ? '' : 'off'}`} onClick={() => selectStep(selectedStep === st.id ? null : st.id)}>
              <span className="idx mono">{i + 1}</span>
              <span className="ico">{STEP_ICON[st.kind]}</span>
              <span className="nm">
                {st.name}
                <small>{st.kind === 'move' ? `${PLANNER_SHORT[st.planner]} · ${(st.speed * 100).toFixed(0)} %${st.approach ? ' · Annäherung' : ''}` : st.kind === 'wait' ? 'Wartezeit' : st.kind === 'grip' ? 'Nutzlast aufnehmen' : 'Nutzlast abgeben'}</small>
              </span>
              <span className="dur mono" style={{ color: seg ? levelColor({ level: seg.status }) : 'var(--text-3)' }} title={seg?.message}>
                {seg ? `${(seg.t1 - seg.t0).toFixed(2)} s` : st.enabled ? '–' : 'aus'}
              </span>
              <span className="acts" onClick={(e) => e.stopPropagation()}>
                <input type="checkbox" checked={st.enabled} title="aktiv" onChange={(e) => updateStep(st.id, { enabled: e.target.checked })} />
                <button className="btn icon ghost" title="nach oben" onClick={() => move(st.id, -1)}>↑</button>
                <button className="btn icon ghost" title="nach unten" onClick={() => move(st.id, 1)}>↓</button>
                <button className="btn icon ghost danger" title="Schritt löschen" onClick={() => remove(st.id)}>✕</button>
              </span>
            </div>
          );
        })}
      </div>

      <div className="btn-group">
        {(['ptp', 'lin', 'spline', 'rrt'] as PlannerType[]).map((p) => <button key={p} className="btn" title={PLANNER_LABEL[p]} onClick={() => add('move', p)}>+ {PLANNER_SHORT[p]}</button>)}
        <button className="btn" onClick={() => add('grip')}>+ Greifen</button>
        <button className="btn" onClick={() => add('release')}>+ Ablegen</button>
        <button className="btn" onClick={() => add('wait')}>+ Warten</button>
      </div>
      <span className="hint">Neue Schritte werden hinter dem ausgewählten Schritt eingefügt. Jeder Schritt startet in der Gelenkstellung, in der der vorige endet.</span>

      {sel && <StepEditor step={sel} index={program.steps.indexOf(sel)} prevTarget={prevTarget(program.steps.indexOf(sel) - 1)} />}

      <div className="row">
        <button className="btn" onClick={() => { useStore.setState({ selectedStep: null, selection: null }); updateProgram(() => defaultProgram(), { immediate: true }); }}>Beispielablauf laden</button>
        <button className="btn" onClick={() => { useStore.setState({ selectedStep: null, selection: null }); updateProgram((p) => ({ ...p, steps: [] }), { immediate: true }); }}>Ablauf leeren</button>
      </div>
    </Section>
  );
}

function StepEditor({ step, index, prevTarget }: { step: ProgramStep; index: number; prevTarget: { p: Vec3; abc: Vec3 } }) {
  const updateStep = useStore((s) => s.updateStep);
  const selection = useStore((s) => s.selection);
  const select = useStore((s) => s.select);
  const pickMode = useStore((s) => s.pickMode);
  const setPickMode = useStore((s) => s.setPickMode);
  const teach = useStore((s) => s.teachStep);
  const up = (patch: Partial<ProgramStep>) => updateStep(step.id, patch);
  const isMove = step.kind === 'move';
  return (
    <div className="card" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
      <div className="row">
        <span className="mono" style={{ color: 'var(--accent)' }}>#{index + 1}</span>
        <input type="text" value={step.name} onChange={(e) => up({ name: e.target.value })} />
      </div>
      {isMove ? (
        <>
          <div className="field">
            <span>Bewegungsart</span>
            <select value={step.planner} onChange={(e) => up({ planner: e.target.value as PlannerType })}>
              {(Object.keys(PLANNER_LABEL) as PlannerType[]).map((k) => <option key={k} value={k}>{PLANNER_LABEL[k]}</option>)}
            </select>
          </div>
          <div className="row">
            <b style={{ fontSize: 12 }}>Zielpose</b>
            <span className="btn-group" style={{ marginLeft: 'auto' }}>
              <button className={`btn icon ${selection?.type === 'step' && selection.id === step.id ? 'active' : ''}`} title="Im 3D-Gizmo bearbeiten" onClick={() => select(selection?.type === 'step' && selection.id === step.id ? null : { type: 'step', id: step.id })}>✥</button>
              <button className={`btn icon ${pickMode === 'step' ? 'active' : ''}`} title="Zielpunkt in der Szene anklicken" onClick={() => setPickMode(pickMode === 'step' ? null : 'step')}>⌖</button>
              <button className="btn" title="Aktuelle TCP-Pose (Zeitpunkt der Timeline) als Ziel übernehmen" onClick={() => teach(step.id)}>Teach</button>
            </span>
          </div>
          <Vec3Input value={step.target.p} scale={1000} labels={['X mm', 'Y mm', 'Z mm']} onChange={(p) => up({ target: { ...step.target, p } })} />
          <Vec3Input value={step.target.abc} digits={1} step={5} labels={['A°', 'B°', 'C°']} onChange={(abc) => up({ target: { ...step.target, abc } })} />
          <Slider label="Geschwindigkeit" value={step.speed} min={0.05} max={1} step={0.05} fmt={(v) => `${(v * 100).toFixed(0)} %`} onChange={(v) => up({ speed: v })} title="Skaliert die globalen Grenzen (Override)" />
          <div className="row">
            <label>Profil</label>
            <select value={step.profile ?? ''} onChange={(e) => up({ profile: (e.target.value || null) as ProfileType | null })}>
              <option value="">global</option>
              <option value="scurve">S-Kurve</option>
              <option value="trapezoid">Trapez</option>
              <option value="quintic">Polynom 5</option>
            </select>
          </div>
          <Toggle label="Annäherungs-/Fügebewegung (kein Abstandswarnung)" checked={step.approach} onChange={(v) => up({ approach: v })} title="Für Greif-/Ablagebewegungen nahe an Vorrichtungen: Sicherheitsabstand wird nicht gewarnt, Kollisionen werden weiterhin geprüft" />
          {step.planner === 'spline' && (
            <div className="field">
              <div className="row">
                <b style={{ fontSize: 12 }}>Zwischenpunkte ({step.viaPoints.length})</b>
                <button className="btn" style={{ marginLeft: 'auto' }} onClick={() => {
                  const a = prevTarget.p, b = step.target.p;
                  up({ viaPoints: [...step.viaPoints, [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.max(a[2], b[2]) + 0.1]] });
                }}>+ Punkt</button>
              </div>
              {step.viaPoints.map((p, i) => (
                <div key={i} className="row" style={{ gap: 4 }}>
                  <span className="mono" style={{ color: '#f97316', width: 20 }}>P{i + 1}</span>
                  <Vec3Input value={p} scale={1000} labels={['X', 'Y', 'Z']} onChange={(v) => up({ viaPoints: step.viaPoints.map((q, k) => (k === i ? v : q)) })} />
                  <button className="btn icon danger" onClick={() => up({ viaPoints: step.viaPoints.filter((_, k) => k !== i) })}>✕</button>
                </div>
              ))}
            </div>
          )}
        </>
      ) : (
        <div className="row">
          <label>Dauer</label>
          <div style={{ width: 90 }}><NumberInput value={step.duration} digits={2} step={0.1} min={0.05} max={30} onChange={(v) => up({ duration: v })} /></div>
          <span className="hint">s</span>
        </div>
      )}
      {step.kind === 'grip' && <span className="hint">Ab hier ist das Werkstück (Masse, Schwerpunkt, Trägheit) Teil des Dynamikmodells.</span>}
      {step.kind === 'release' && <span className="hint">Ab hier trägt der Roboter kein Werkstück mehr.</span>}
    </div>
  );
}
