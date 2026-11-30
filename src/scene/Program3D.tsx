import { useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import { TransformControls, Line } from '@react-three/drei';
import * as THREE from 'three';
import { useStore } from '../state/store';
import { LabelSprite } from './Environment3D';
import { Vec3, mulMV, add } from '../core/math/linalg';
import { SimulationResult } from '../core/sim/simulate';

const toEuler = (abc: Vec3) => new THREE.Euler(abc[2] * (Math.PI / 180), abc[1] * (Math.PI / 180), abc[0] * (Math.PI / 180), 'ZYX');

/** Numbered target markers of the program steps + home; gizmo for the selected one. */
export function ProgramMarkers() {
  const program = useStore((s) => s.program);
  const selection = useStore((s) => s.selection);
  const selectStep = useStore((s) => s.selectStep);
  const select = useStore((s) => s.select);
  const updateStep = useStore((s) => s.updateStep);
  const updateProgram = useStore((s) => s.updateProgram);
  const gizmoMode = useStore((s) => s.gizmoMode);
  const refs = useRef<Record<string, THREE.Group | null>>({});
  const selKey = selection?.type === 'home' ? 'home' : selection?.type === 'step' ? selection.id : null;
  const selObj = selKey ? refs.current[selKey] : null;

  const moves = program.steps.map((s, i) => ({ s, i })).filter(({ s }) => s.kind === 'move');
  const chain = useMemo(() => [program.home.p, ...moves.filter(({ s }) => s.enabled).map(({ s }) => s.target.p)], [program]); // eslint-disable-line react-hooks/exhaustive-deps
  const selected = selection?.type === 'step' ? program.steps.find((s) => s.id === selection.id) : undefined;

  return (
    <group>
      {/* teach-point polygon (straight connections between targets) */}
      {chain.length > 1 && <Line points={chain} color="#475569" lineWidth={1} dashed dashSize={0.02} gapSize={0.02} />}
      <group ref={(g) => (refs.current.home = g)} position={program.home.p} rotation={toEuler(program.home.abc)}>
        <mesh onClick={(e) => { e.stopPropagation(); select({ type: 'home' }); }}>
          <sphereGeometry args={[0.03, 20, 20]} />
          <meshStandardMaterial color="#22c55e" emissive="#22c55e" emissiveIntensity={0.5} />
        </mesh>
        <axesHelper args={[0.08]} />
        <LabelSprite text="HOME" color="#22c55e" />
      </group>
      {moves.map(({ s, i }) => {
        const sel = selection?.type === 'step' && selection.id === s.id;
        const col = !s.enabled ? '#475569' : sel ? '#38bdf8' : s.approach ? '#a3e635' : '#7dd3fc';
        return (
          <group key={s.id} ref={(g) => (refs.current[s.id] = g)} position={s.target.p} rotation={toEuler(s.target.abc)}>
            <mesh onClick={(e) => { e.stopPropagation(); selectStep(s.id); }}>
              <sphereGeometry args={[sel ? 0.026 : 0.018, 16, 16]} />
              <meshStandardMaterial color={col} emissive={col} emissiveIntensity={0.5} />
            </mesh>
            <arrowHelper args={[new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 0, 0), 0.09, col, 0.025, 0.015]} />
            <LabelSprite text={`${i + 1}`} color={col} offset={[0.05, 0, 0.05]} />
          </group>
        );
      })}
      {selected?.planner === 'spline' && selected.viaPoints.map((p, k) => (
        <group key={k} position={p}>
          <mesh><octahedronGeometry args={[0.025]} /><meshStandardMaterial color="#f97316" emissive="#f97316" emissiveIntensity={0.4} /></mesh>
          <LabelSprite text={`P${k + 1}`} color="#f97316" />
        </group>
      ))}
      {selObj && (
        <TransformControls
          object={selObj}
          mode={gizmoMode === 'scale' ? 'translate' : gizmoMode}
          size={0.6}
          onObjectChange={() => {
            const p: Vec3 = [selObj.position.x, selObj.position.y, selObj.position.z];
            const e = new THREE.Euler().setFromQuaternion(selObj.quaternion, 'ZYX');
            const abc: Vec3 = [e.z * (180 / Math.PI), e.y * (180 / Math.PI), e.x * (180 / Math.PI)];
            if (selKey === 'home') updateProgram((pr) => ({ ...pr, home: { p, abc: gizmoMode === 'rotate' ? abc : pr.home.abc } }));
            else if (selKey) {
              const st = useStore.getState().program.steps.find((x) => x.id === selKey);
              if (st) updateStep(selKey, { target: { p, abc: gizmoMode === 'rotate' ? abc : st.target.abc } });
            }
          }}
        />
      )}
    </group>
  );
}

/** Where the workpiece rests while it is not in the gripper (pick pose before grip, place pose after release). */
export function RestingWorkpiece() {
  const result = useStore((s) => s.result);
  const payload = useStore((s) => s.scenario.payload);
  const ref = useRef<THREE.Group>(null);
  const poses = useMemo(() => restPoses(result, payload.com), [result, payload.com]);
  useFrame(() => {
    const g = ref.current;
    if (!g) return;
    const st = useStore.getState();
    const r = st.result;
    if (!r?.segments?.length || payload.mass <= 0) { g.visible = false; return; }
    const t = st.t;
    const seg = r.segments.find((s) => t >= s.t0 && t <= s.t1 + 1e-9) ?? r.segments[r.segments.length - 1];
    const carriedNow = seg.kind === 'grip' ? t > seg.t0 : seg.kind === 'release' ? t < seg.t0 : seg.carried;
    // before the first grip -> at pick pose; after a release -> at the last release pose
    const placed = poses.filter((ps) => ps.kind === 'place' && t >= ps.t).pop();
    const pick = poses.find((ps) => ps.kind === 'pick' && t <= ps.t);
    const pose = placed ?? pick ?? null;
    if (carriedNow || !pose) { g.visible = false; return; }
    g.visible = true;
    g.position.copy(pose.p);
    g.quaternion.copy(pose.q);
  });
  return (
    <group ref={ref} visible={false}>
      <mesh castShadow>
        <boxGeometry args={payload.size} />
        <meshStandardMaterial color="#7dd3fc" metalness={0.3} roughness={0.35} />
      </mesh>
    </group>
  );
}

function restPoses(r: SimulationResult | null, com: Vec3) {
  const out: { kind: 'pick' | 'place'; t: number; p: THREE.Vector3; q: THREE.Quaternion }[] = [];
  if (!r?.segments) return out;
  for (const seg of r.segments) {
    if (seg.kind !== 'grip' && seg.kind !== 'release') continue;
    const s = r.samples.find((x) => x.t >= seg.t0 - 1e-9);
    if (!s) continue;
    const c = add(mulMV(s.tcpR, com), s.tcp);
    const m = new THREE.Matrix4().set(s.tcpR[0], s.tcpR[1], s.tcpR[2], 0, s.tcpR[3], s.tcpR[4], s.tcpR[5], 0, s.tcpR[6], s.tcpR[7], s.tcpR[8], 0, 0, 0, 0, 1);
    out.push({ kind: seg.kind === 'grip' ? 'pick' : 'place', t: seg.t0, p: new THREE.Vector3(...c), q: new THREE.Quaternion().setFromRotationMatrix(m) });
  }
  return out;
}
