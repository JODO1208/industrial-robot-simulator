import { useEffect, useMemo, useRef } from 'react';
import { useFrame, ThreeEvent } from '@react-three/fiber';
import { Line, Html } from '@react-three/drei';
import * as THREE from 'three';
import { useStore, stateAt } from '../state/store';
import { SimulationResult } from '../core/sim/simulate';
import { Vec3 } from '../core/math/linalg';
import { LEVEL_RANK } from '../core/safety/safety';

const LEVEL_COLOR = { ok: '#22c55e', warning: '#f59e0b', critical: '#f97316', collision: '#ef4444', invalid: '#c084fc', stopped: '#e11d48' } as const;

/** Planned path (colour-coded by safety level), traversed part, ghost, RRT tree, markers. */
export function TrajectoryView() {
  const result = useStore((s) => s.result);
  const previous = useStore((s) => s.previous);
  const view = useStore((s) => s.view);
  const candidates = useStore((s) => s.candidates);
  const previewCandidate = useStore((s) => s.previewCandidate);
  const preview = candidates.find((c) => c.id === previewCandidate)?.result ?? null;

  return (
    <group>
      {result && view.tree && <RRTTree result={result} />}
      {result && view.path && <PlannedPath result={result} />}
      {previous && view.ghost && previous.result.samples.length > 1 && (
        <Line points={previous.result.samples.map((s) => s.tcp)} color="#94a3b8" lineWidth={1.5} dashed dashSize={0.03} gapSize={0.02} transparent opacity={0.65} />
      )}
      {preview && preview.samples.length > 1 && <Line points={preview.samples.map((s) => s.tcp)} color="#c084fc" lineWidth={3} />}
      {result && <EventMarkers result={result} />}
      {result && view.clearance && <LiveClearance />}
      {result && result.path.ikFailures.map((p, i) => (
        <mesh key={i} position={p}>
          <sphereGeometry args={[0.012, 8, 8]} />
          <meshBasicMaterial color="#c084fc" />
        </mesh>
      ))}
      {result && view.path && result.path.viaPoints.map((p, i) => (
        <mesh key={`w${i}`} position={p} rotation={[Math.PI / 4, 0, Math.PI / 4]}>
          <boxGeometry args={[0.025, 0.025, 0.025]} />
          <meshBasicMaterial color="#e879f9" />
        </mesh>
      ))}
    </group>
  );
}

function PlannedPath({ result }: { result: SimulationResult }) {
  const setHoverT = useStore((s) => s.setHoverT);
  const traversed = useRef<any>(null);
  const full = useRef<any>(null);
  const planAnim = useStore((s) => s.view.planAnimation);
  const pts = useMemo(() => result.samples.map((s) => new THREE.Vector3(...s.tcp)), [result]);
  const colors = useMemo(
    () => result.samples.map((s) => new THREE.Color(LEVEL_RANK[s.level] >= 1 ? LEVEL_COLOR[s.level] : '#38bdf8')),
    [result],
  );
  const dt = result.samples.length > 1 ? result.samples[1].t - result.samples[0].t : 1;

  useFrame(() => {
    const st = useStore.getState();
    const n = pts.length;
    if (traversed.current?.geometry) {
      const i = Math.max(1, Math.min(n - 1, Math.floor(st.t / dt) + 1));
      traversed.current.geometry.instanceCount = i;
    }
    if (full.current?.geometry) {
      // planning animation: reveal path after the tree
      const el = (performance.now() - st.planAnimStart) / 1000;
      const treeT = result.path.tree.length ? 1.2 : 0;
      const f = planAnim ? Math.max(0, Math.min(1, (el - treeT) / 0.7)) : 1;
      full.current.geometry.instanceCount = Math.max(1, Math.floor((n - 1) * f));
    }
  });

  if (pts.length < 2) return null;
  const onMove = (e: ThreeEvent<PointerEvent>) => {
    e.stopPropagation();
    let bi = 0, bd = Infinity;
    for (let i = 0; i < pts.length; i++) { const d = pts[i].distanceToSquared(e.point); if (d < bd) { bd = d; bi = i; } }
    setHoverT(result.samples[bi].t, [e.nativeEvent.clientX, e.nativeEvent.clientY]);
  };
  return (
    <group>
      <Line ref={full} points={pts} vertexColors={colors} lineWidth={2} transparent opacity={0.55} />
      <Line ref={traversed} points={pts} color="#e2e8f0" lineWidth={3.5} />
      {/* invisible wide line for hover picking */}
      <Line points={pts} color="#000" lineWidth={18} transparent opacity={0} depthWrite={false} onPointerMove={onMove} onPointerOut={() => setHoverT(null)} />
      <DirectionArrows result={result} />
    </group>
  );
}

function DirectionArrows({ result }: { result: SimulationResult }) {
  const arrows = useMemo(() => {
    const out: { p: Vec3; q: THREE.Quaternion }[] = [];
    const n = result.samples.length;
    const step = Math.max(1, Math.floor(n / 9));
    for (let i = step; i < n - 2; i += step) {
      const a = result.samples[i].tcp, b = result.samples[Math.min(n - 1, i + 2)].tcp;
      const d = new THREE.Vector3(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
      if (d.length() < 1e-5) continue;
      out.push({ p: a, q: new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.normalize()) });
    }
    return out;
  }, [result]);
  return (
    <group>
      {arrows.map((a, i) => (
        <mesh key={i} position={a.p} quaternion={a.q}>
          <coneGeometry args={[0.012, 0.035, 12]} />
          <meshBasicMaterial color="#7dd3fc" />
        </mesh>
      ))}
    </group>
  );
}

function RRTTree({ result }: { result: SimulationResult }) {
  const ref = useRef<THREE.LineSegments>(null);
  const planAnim = useStore((s) => s.view.planAnimation);
  const geo = useMemo(() => {
    const e = result.path.tree;
    const pos = new Float32Array(e.length * 6);
    const col = new Float32Array(e.length * 6);
    const ca = new THREE.Color('#22d3ee'), cb = new THREE.Color('#fb923c');
    e.forEach((ed, i) => {
      pos.set([...ed.a, ...ed.b], i * 6);
      const c = ed.tree === 0 ? ca : cb;
      col.set([c.r, c.g, c.b, c.r, c.g, c.b], i * 6);
    });
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(pos, 3));
    g.setAttribute('color', new THREE.BufferAttribute(col, 3));
    return g;
  }, [result]);
  useEffect(() => () => geo.dispose(), [geo]);
  useFrame(() => {
    if (!ref.current) return;
    const el = (performance.now() - useStore.getState().planAnimStart) / 1000;
    const f = planAnim ? Math.min(1, el / 1.2) : 1;
    geo.setDrawRange(0, Math.floor(result.path.tree.length * f) * 2);
  });
  if (!result.path.tree.length) return null;
  return (
    <lineSegments ref={ref} geometry={geo}>
      <lineBasicMaterial vertexColors transparent opacity={0.35} />
    </lineSegments>
  );
}

function EventMarkers({ result }: { result: SimulationResult }) {
  const highlight = useStore((s) => s.highlightEvent);
  const ring = useRef<THREE.Group>(null);
  useFrame(({ clock }) => {
    if (ring.current) { const s = 1 + 0.35 * Math.sin(clock.elapsedTime * 6); ring.current.scale.set(s, s, s); }
  });
  const evs = result.events.filter((e) => e.position && (e.level === 'collision' || e.code === 'CLEARANCE' || e.level === 'invalid' || e.code === 'TORQUE_OVERLOAD' || e.code === 'STATIC_OVERLOAD'));
  return (
    <group>
      {evs.map((e) => {
        const c = LEVEL_COLOR[e.level];
        const hl = e.id === highlight;
        const r = e.level === 'collision' ? 0.035 : 0.022;
        return (
          <group key={e.id}>
            <mesh position={e.position!}>
              <sphereGeometry args={[hl ? r * 1.6 : r, 16, 16]} />
              <meshBasicMaterial color={c} transparent opacity={0.9} depthTest={false} />
            </mesh>
            {e.level === 'collision' && (
              <group ref={hl || evs.length === 1 ? ring : undefined} position={e.position!}>
                <mesh>
                  <sphereGeometry args={[0.07, 20, 20]} />
                  <meshBasicMaterial color={c} transparent opacity={0.18} depthWrite={false} />
                </mesh>
              </group>
            )}
            {e.otherPosition && (
              <Line points={[e.position!, e.otherPosition]} color={c} lineWidth={2} dashed dashSize={0.015} gapSize={0.01} depthTest={false} />
            )}
            {hl && (
              <Html position={e.position!} center style={{ pointerEvents: 'none' }}>
                <div style={{ transform: 'translateY(-28px)', whiteSpace: 'nowrap', background: 'rgba(10,15,22,.92)', border: `1px solid ${c}`, color: c, padding: '2px 7px', borderRadius: 5, fontSize: 11 }}>{e.title}</div>
              </Html>
            )}
          </group>
        );
      })}
    </group>
  );
}

/** Closest robot–obstacle pair at the current time (line + distance label). */
function LiveClearance() {
  const t = useStore((s) => s.t);
  const result = useStore((s) => s.result);
  const st = stateAt(result, t);
  const c = st?.sample.contact;
  if (!c || c.distance > 0.35) return null;
  const col = c.distance < 0 ? '#ef4444' : c.distance < useStore.getState().scenario.safety.safetyDistance ? '#f59e0b' : '#22c55e';
  const mid: Vec3 = [(c.pRobot[0] + c.pOther[0]) / 2, (c.pRobot[1] + c.pOther[1]) / 2, (c.pRobot[2] + c.pOther[2]) / 2];
  return (
    <group>
      <Line points={[c.pRobot, c.pOther]} color={col} lineWidth={2} depthTest={false} />
      <Html position={mid} center style={{ pointerEvents: 'none' }}>
        <div style={{ whiteSpace: 'nowrap', background: 'rgba(10,15,22,.85)', border: `1px solid ${col}`, color: col, padding: '1px 6px', borderRadius: 4, fontSize: 10.5, fontFamily: 'ui-monospace, Menlo, monospace' }}>
          {(c.distance * 1000).toFixed(0)} mm
        </div>
      </Html>
    </group>
  );
}
