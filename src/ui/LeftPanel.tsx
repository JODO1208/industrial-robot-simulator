import { useStore } from '../state/store';
import { Section, NumberInput, Vec3Input, Slider, Toggle, Seg } from './controls';
import { PLANNER_LABEL, PlannerType } from '../core/planning/planners';
import { ProfileType } from '../core/trajectory/profiles';
import { ObstacleKind } from '../core/collision/world';
import { obstacleColor } from '../scene/Environment3D';
import { defaultScenario } from '../core/sim/defaults';
import { DEG, RAD } from '../core/math/linalg';
import { ProgramSection } from './ProgramEditor';

const pct = (v: number) => `${(v * 100).toFixed(0)} %`;

export function LeftPanel() {
  const open = useStore((s) => s.panels.left);
  const mode = useStore((s) => s.mode);
  const setMode = useStore((s) => s.setMode);
  return (
    <aside className={`side ${open ? '' : 'collapsed'}`}>
      <div className="mode-switch">
        <Seg value={mode} onChange={setMode} options={[
          { v: 'program', label: 'Ablauf (Programm)', title: 'Mehrschrittiges Roboterprogramm: Bewegungen, Greifen, Warten' },
          { v: 'single', label: 'Einzelbewegung', title: 'Eine Bewegung von Start zu Ziel' },
        ]} />
      </div>
      {mode === 'program' ? <ProgramSection /> : <TaskSection />}
      <PlanningSection />
      <ObstacleSection />
      <PayloadSection />
      <DynamicsSection />
      <SafetySection />
    </aside>
  );
}

function TaskSection() {
  const scn = useStore((s) => s.scenario);
  const update = useStore((s) => s.update);
  const pickMode = useStore((s) => s.pickMode);
  const setPickMode = useStore((s) => s.setPickMode);
  const select = useStore((s) => s.select);
  const selection = useStore((s) => s.selection);
  const pose = (key: 'start' | 'goal', label: string, color: string) => (
    <div className="field" style={{ gap: 4 }}>
      <div className="row">
        <span style={{ width: 9, height: 9, borderRadius: 5, background: color }} />
        <b style={{ fontSize: 12 }}>{label}</b>
        <span style={{ marginLeft: 'auto' }} className="btn-group">
          <button className={`btn icon ${selection?.type === key ? 'active' : ''}`} title="Im 3D-Gizmo bearbeiten" onClick={() => select(selection?.type === key ? null : { type: key })}>✥</button>
          <button className={`btn icon ${pickMode === key ? 'active' : ''}`} title="Punkt in der 3D-Szene anklicken" onClick={() => setPickMode(pickMode === key ? null : key)}>⌖</button>
        </span>
      </div>
      <Vec3Input value={scn[key].p} scale={1000} labels={['X mm', 'Y mm', 'Z mm']} onChange={(p) => update((s) => ({ ...s, [key]: { ...s[key], p } }))} />
      <Vec3Input value={scn[key].abc} digits={1} step={5} labels={['A° (um Z)', 'B° (um Y)', 'C° (um X)']} onChange={(abc) => update((s) => ({ ...s, [key]: { ...s[key], abc } }))} />
    </div>
  );
  return (
    <Section title="Aufgabe: Start & Ziel">
      {pose('start', 'Startpose (TCP)', '#22c55e')}
      {pose('goal', 'Zielpose (TCP)', '#38bdf8')}
      <div className="row" style={{ justifyContent: 'space-between' }}>
        <span className="hint">Orientierung: R = Rz(A)·Ry(B)·Rx(C). C = 180° → Werkzeug zeigt nach unten.</span>
      </div>
      <div className="field">
        <div className="row">
          <b style={{ fontSize: 12 }}>Zwischenpunkte ({scn.viaPoints.length})</b>
          <span style={{ marginLeft: 'auto' }} className="btn-group">
            <button className={`btn ${pickMode === 'via' ? 'active' : ''}`} onClick={() => setPickMode(pickMode === 'via' ? null : 'via')}>{pickMode === 'via' ? 'Fertig' : '+ in Szene'}</button>
            <button className="btn" onClick={() => update((s) => {
              const a = s.start.p, b = s.goal.p;
              return { ...s, planner: 'spline', viaPoints: [...s.viaPoints, [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, Math.max(a[2], b[2]) + 0.12]] };
            })}>+ Mitte</button>
          </span>
        </div>
        {scn.viaPoints.map((p, i) => (
          <div key={i} className="row" style={{ gap: 4 }}>
            <span className="mono" style={{ color: '#f97316', width: 20 }}>P{i + 1}</span>
            <Vec3Input value={p} scale={1000} labels={['X', 'Y', 'Z']} onChange={(v) => update((s) => ({ ...s, viaPoints: s.viaPoints.map((q, k) => (k === i ? v : q)) }))} />
            <button className="btn icon danger" title="Entfernen" onClick={() => update((s) => ({ ...s, viaPoints: s.viaPoints.filter((_, k) => k !== i) }))}>✕</button>
          </div>
        ))}
        {scn.viaPoints.length > 0 && scn.planner !== 'spline' && <span className="hint">Zwischenpunkte werden nur vom SPLINE-Planer verwendet.</span>}
      </div>
    </Section>
  );
}

function PlanningSection() {
  const scn = useStore((s) => s.scenario);
  const mode = useStore((s) => s.mode);
  const update = useStore((s) => s.update);
  const L = scn.limits;
  const setL = (patch: Partial<typeof L>) => update((s) => ({ ...s, limits: { ...s.limits, ...patch } }));
  return (
    <Section title={mode === 'program' ? 'Globale Bewegungsgrenzen' : 'Trajektorienplanung'}>
      {mode === 'program' && <span className="hint">Gelten für alle Schritte; jeder Schritt skaliert sie mit seiner eigenen Geschwindigkeit.</span>}
      {mode === 'single' && <div className="field">
        <span>Verfahren</span>
        <select value={scn.planner} onChange={(e) => update((s) => ({ ...s, planner: e.target.value as PlannerType }), { immediate: true })}>
          {(Object.keys(PLANNER_LABEL) as PlannerType[]).map((k) => <option key={k} value={k}>{PLANNER_LABEL[k]}</option>)}
        </select>
      </div>}
      <div className="row">
        <label>Profil</label>
        <Seg<ProfileType> value={L.profile} onChange={(v) => setL({ profile: v })} options={[
          { v: 'scurve', label: 'S-Kurve', title: '7-Phasen, ruckbegrenzt' },
          { v: 'trapezoid', label: 'Trapez', title: 'Trapez-Geschwindigkeit, Ruck unbegrenzt' },
          { v: 'quintic', label: 'Polynom 5', title: 'Quintisches Polynom' },
        ]} />
      </div>
      <Slider label="Geschw.-Override" value={L.velScale} min={0.05} max={1} step={0.05} fmt={pct} onChange={(v) => setL({ velScale: v })} title="Anteil der max. Gelenkgeschwindigkeiten" />
      <Slider label="Beschleunigung" value={L.accScale} min={0.05} max={1.5} step={0.05} fmt={pct} onChange={(v) => setL({ accScale: v })} />
      <Slider label="Ruck" value={L.jerkScale} min={0.05} max={1.5} step={0.05} fmt={pct} onChange={(v) => setL({ jerkScale: v })} />
      <Slider label="TCP v max" value={L.tcpVmax} min={0.05} max={3} step={0.05} fmt={(v) => `${(v * 1000).toFixed(0)} mm/s`} onChange={(v) => setL({ tcpVmax: v })} title="Bahngeschwindigkeit (LIN/SPLINE)" />
      <Slider label="TCP a max" value={L.tcpAmax} min={0.5} max={15} step={0.5} fmt={(v) => `${v.toFixed(1)} m/s²`} onChange={(v) => setL({ tcpAmax: v })} />
      {mode === 'single' && <div className="row">
        <label>Bewegungszeit</label>
        <Toggle label="vorgeben" checked={L.desiredDuration !== null} onChange={(c) => setL({ desiredDuration: c ? 3 : null })} />
        {L.desiredDuration !== null && <div style={{ width: 80 }}><NumberInput value={L.desiredDuration} digits={2} step={0.1} min={0.1} onChange={(v) => setL({ desiredDuration: v })} /></div>}
      </div>}
      {(scn.planner === 'rrt' || mode === 'program') && (
        <>
          <Slider label="RRT Schrittweite" value={scn.rrt.stepSize} min={0.05} max={0.5} step={0.01} fmt={(v) => `${(v * RAD).toFixed(0)}°`} onChange={(v) => update((s) => ({ ...s, rrt: { ...s.rrt, stepSize: v } }))} />
          <div className="row">
            <label>Seed</label>
            <div style={{ width: 70 }}><NumberInput value={scn.rrt.seed} digits={0} onChange={(v) => update((s) => ({ ...s, rrt: { ...s.rrt, seed: Math.round(v) } }))} /></div>
            <button className="btn" onClick={() => update((s) => ({ ...s, rrt: { ...s.rrt, seed: Math.floor(Math.random() * 1e6) } }), { immediate: true })}>Neu würfeln</button>
          </div>
          <Toggle label="Pfad glätten (C2-Spline statt Genauhalt)" checked={scn.rrt.smooth} onChange={(v) => update((s) => ({ ...s, rrt: { ...s.rrt, smooth: v } }))} />
        </>
      )}
    </Section>
  );
}

function ObstacleSection() {
  const obstacles = useStore((s) => s.scenario.obstacles);
  const selection = useStore((s) => s.selection);
  const select = useStore((s) => s.select);
  const add = useStore((s) => s.addObstacle);
  const upd = useStore((s) => s.updateObstacle);
  const remove = useStore((s) => s.removeObstacle);
  const gizmoMode = useStore((s) => s.gizmoMode);
  const setGizmoMode = useStore((s) => s.setGizmoMode);
  const sel = selection?.type === 'obstacle' ? obstacles.find((o) => o.id === selection.id) : undefined;
  const kinds: { k: ObstacleKind; label: string }[] = [
    { k: 'box', label: 'Box' }, { k: 'pillar', label: 'Säule' }, { k: 'workpiece', label: 'Werkstück' },
    { k: 'table', label: 'Tisch' }, { k: 'machine', label: 'Maschine' }, { k: 'zone', label: 'Schutzbereich' },
  ];
  return (
    <Section title={`Hindernisse & Umgebung (${obstacles.length})`}>
      <div className="btn-group">
        {kinds.map((k) => <button key={k.k} className="btn" onClick={() => add(k.k)}>+ {k.label}</button>)}
      </div>
      <div>
        {obstacles.map((o) => (
          <div key={o.id} className={`obstacle-item ${sel?.id === o.id ? 'sel' : ''}`} onClick={() => select(sel?.id === o.id ? null : { type: 'obstacle', id: o.id })}>
            <span className="swatch" style={{ background: obstacleColor(o), opacity: o.enabled ? 1 : 0.3 }} />
            <span style={{ opacity: o.enabled ? 1 : 0.5 }}>{o.name}</span>
            <input type="checkbox" checked={o.enabled} title="aktiv" onClick={(e) => e.stopPropagation()} onChange={(e) => upd(o.id, { enabled: e.target.checked })} />
          </div>
        ))}
      </div>
      {sel && (
        <div className="card" style={{ display: 'flex', flexDirection: 'column', gap: 6 }}>
          <div className="row">
            <input type="text" value={sel.name} onChange={(e) => upd(sel.id, { name: e.target.value })} />
            <button className="btn danger" onClick={() => remove(sel.id)}>Entfernen</button>
          </div>
          <div className="row">
            <label style={{ minWidth: 60 }}>Gizmo</label>
            <Seg value={gizmoMode} onChange={setGizmoMode} options={[{ v: 'translate', label: 'Verschieben' }, { v: 'rotate', label: 'Drehen' }, { v: 'scale', label: 'Skalieren' }]} />
          </div>
          <span className="hint">Position (mm)</span>
          <Vec3Input value={sel.position} scale={1000} onChange={(p) => upd(sel.id, { position: p })} />
          <span className="hint">Abmessungen (mm){sel.kind === 'pillar' ? ' – Ø, Ø, Höhe' : ''}</span>
          <Vec3Input value={sel.size} scale={1000} labels={['L', 'B', 'H']} onChange={(v) => upd(sel.id, { size: sel.kind === 'pillar' ? [v[0], v[0], v[2]] : v })} />
          <Slider label="Drehung (Z)" value={sel.yaw * RAD} min={-180} max={180} step={1} fmt={(v) => `${v.toFixed(0)}°`} onChange={(v) => upd(sel.id, { yaw: v * DEG })} />
          {sel.kind === 'zone' && <span className="hint">Schutzbereich: Der Roboter darf diesen Raum nicht betreten (Planung + Prüfung).</span>}
        </div>
      )}
      <div className="row">
        <button className="btn" onClick={() => useStore.getState().loadScenario(defaultScenario())}>Standardzelle laden</button>
        <button className="btn" onClick={() => useStore.getState().update((s) => ({ ...s, obstacles: [] }), { immediate: true })}>Alle entfernen</button>
      </div>
    </Section>
  );
}

function PayloadSection() {
  const scn = useStore((s) => s.scenario);
  const update = useStore((s) => s.update);
  const P = scn.payload, T = scn.tool;
  const setP = (patch: Partial<typeof P>) => update((s) => ({ ...s, payload: { ...s.payload, ...patch } }));
  const setT = (patch: Partial<typeof T>) => update((s) => ({ ...s, tool: { ...s.tool, ...patch } }));
  return (
    <Section title="Nutzlast & Werkzeug">
      <div className="row">
        <label>Werkstück</label>
        <div style={{ width: 80 }}><NumberInput value={P.mass} digits={1} step={0.5} min={0} max={60} onChange={(v) => setP({ mass: v })} /></div>
        <span className="hint">kg</span>
        <span className="btn-group" style={{ marginLeft: 'auto' }}>
          {[0, 5, 10, 25].map((m) => <button key={m} className={`btn icon ${P.mass === m ? 'active' : ''}`} onClick={() => setP({ mass: m })}>{m}</button>)}
        </span>
      </div>
      <Slider label="Masse" value={P.mass} min={0} max={40} step={0.5} fmt={(v) => `${v.toFixed(1)} kg`} onChange={(v) => setP({ mass: v })} />
      <span className="hint">Schwerpunkt im TCP-System (mm) – z zeigt in Werkzeugrichtung</span>
      <Vec3Input value={P.com} scale={1000} onChange={(v) => setP({ com: v })} />
      <span className="hint">Abmessungen Werkstück (mm) – für Trägheit (Quader) und Kollision</span>
      <Vec3Input value={P.size} scale={1000} labels={['L', 'B', 'H']} onChange={(v) => setP({ size: v })} />
      <hr style={{ border: 0, borderTop: '1px solid var(--line)', width: '100%' }} />
      <div className="row"><label>Werkzeugmasse</label><div style={{ width: 80 }}><NumberInput value={T.mass} digits={1} step={0.5} min={0} max={30} onChange={(v) => setT({ mass: v })} /></div><span className="hint">kg</span></div>
      <div className="row"><label>Werkzeuglänge</label><div style={{ width: 80 }}><NumberInput value={T.length * 1000} digits={0} step={10} min={0} max={600} onChange={(v) => setT({ length: v / 1000 })} /></div><span className="hint">mm (Flansch → TCP)</span></div>
      <span className="hint">Werkzeug-Schwerpunkt im TCP-System (mm)</span>
      <Vec3Input value={T.com} scale={1000} onChange={(v) => setT({ com: v })} />
      <span className="hint">Hauptträgheitsmomente Werkzeug (kg·m²)</span>
      <Vec3Input value={T.inertiaDiag} digits={4} step={0.001} labels={['Ixx', 'Iyy', 'Izz']} onChange={(v) => setT({ inertiaDiag: v })} />
      <div className="hint">Nennlast (Beispiel): {scn.model.ratedPayload} kg inkl. Werkzeug · aktuell {(P.mass + T.mass).toFixed(1)} kg</div>
    </Section>
  );
}

function DynamicsSection() {
  const scn = useStore((s) => s.scenario);
  const update = useStore((s) => s.update);
  return (
    <Section title="Dynamik & externe Lasten" defaultOpen={false}>
      <Toggle label="Momentenbasierte Zeitskalierung (|τ| ≤ τmax)" checked={scn.dynamicScaling} onChange={(v) => update((s) => ({ ...s, dynamicScaling: v }))} title="Hollerbach 1984: Bewegung wird gleichmäßig gestreckt, bis alle Gelenkmomente zulässig sind" />
      <Slider label="Reibung ×" value={scn.frictionScale} min={0} max={3} step={0.1} fmt={(v) => v.toFixed(1)} onChange={(v) => update((s) => ({ ...s, frictionScale: v }))} />
      <Slider label="Gravitation" value={scn.gravity} min={0} max={12} step={0.01} fmt={(v) => `${v.toFixed(2)} m/s²`} onChange={(v) => update((s) => ({ ...s, gravity: v }))} />
      <span className="hint">Externe Kraft am TCP (Welt, N) – z. B. Prozesskraft</span>
      <Vec3Input value={scn.externalForce} labels={['Fx', 'Fy', 'Fz']} onChange={(v) => update((s) => ({ ...s, externalForce: v }))} />
    </Section>
  );
}

function SafetySection() {
  const scn = useStore((s) => s.scenario);
  const update = useStore((s) => s.update);
  const S = scn.safety;
  const set = (patch: Partial<typeof S>) => update((s) => ({ ...s, safety: { ...s.safety, ...patch } }));
  return (
    <Section title="Sicherheitsparameter" defaultOpen={false} right={<span className="badge sim">Simulation</span>}>
      <Slider label="Sicherheitsabst." value={S.safetyDistance * 1000} min={0} max={200} step={5} fmt={(v) => `${v.toFixed(0)} mm`} onChange={(v) => set({ safetyDistance: v / 1000 })} />
      <Slider label="Planungsabst." value={S.planningMargin * 1000} min={0} max={200} step={5} fmt={(v) => `${v.toFixed(0)} mm`} onChange={(v) => set({ planningMargin: v / 1000 })} title="Mindestabstand, den der RRT-Planer einhält" />
      <Slider label="Warnschwelle τ" value={S.torqueWarnRatio} min={0.5} max={1} step={0.05} fmt={pct} onChange={(v) => set({ torqueWarnRatio: v })} />
      <Toggle label="Reduzierte Geschwindigkeit (TCP ≤ 250 mm/s)" checked={S.reducedSpeed} onChange={(v) => set({ reducedSpeed: v })} title="Konzept angelehnt an den Handbetrieb (T1) nach ISO 10218-1" />
      <Toggle label="Bodenkollision prüfen" checked={S.floor} onChange={(v) => set({ floor: v })} />
      <Toggle label="Selbstkollision (vereinfacht) prüfen" checked={S.selfCollision} onChange={(v) => set({ selfCollision: v })} />
      <span className="hint">Arbeitsraumgrenzen TCP (mm): min / max</span>
      <Vec3Input value={S.workspaceMin} scale={1000} onChange={(v) => set({ workspaceMin: v })} />
      <Vec3Input value={S.workspaceMax} scale={1000} onChange={(v) => set({ workspaceMax: v })} />
    </Section>
  );
}
