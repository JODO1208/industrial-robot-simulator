import { useMemo, useRef } from 'react';
import { ThreeEvent } from '@react-three/fiber';
import { Edges, TransformControls } from '@react-three/drei';
import * as THREE from 'three';
import { Obstacle, machineParts } from '../core/collision/world';
import { useStore } from '../state/store';
import { Vec3 } from '../core/math/linalg';

const KIND_COLOR: Record<Obstacle['kind'], string> = {
  box: '#64748b',
  pillar: '#94a3b8',
  machine: '#94a3b8',
  workpiece: '#78716c',
  zone: '#f59e0b',
  table: '#475569',
};
export const obstacleColor = (o: Obstacle) => KIND_COLOR[o.kind];

/** Click handler used for "pick point in scene" mode. Returns true if the click was consumed. */
export function usePickHandler() {
  const pickMode = useStore((s) => s.pickMode);
  const update = useStore((s) => s.update);
  const setPickMode = useStore((s) => s.setPickMode);
  return (e: ThreeEvent<MouseEvent>) => {
    if (!pickMode) return false;
    e.stopPropagation();
    const p: Vec3 = [e.point.x, e.point.y, Math.max(0.05, e.point.z) + 0.12];
    if (pickMode === 'step') {
      const st = useStore.getState();
      if (st.selectedStep) st.updateStep(st.selectedStep, { target: { ...(st.program.steps.find((x) => x.id === st.selectedStep)?.target ?? { abc: [0, 0, 180] }), p } });
    } else if (pickMode === 'goal') update((s) => ({ ...s, goal: { ...s.goal, p } }), { immediate: true });
    else if (pickMode === 'start') update((s) => ({ ...s, start: { ...s.start, p } }), { immediate: true });
    else update((s) => ({ ...s, viaPoints: [...s.viaPoints, p] }), { immediate: true });
    if (pickMode !== 'via') setPickMode(null);
    return true;
  };
}

export function Floor() {
  const pick = usePickHandler();
  const select = useStore((s) => s.select);
  return (
    <group>
      <mesh rotation={[0, 0, 0]} position={[0, 0, -0.001]} receiveShadow onClick={(e) => { if (!pick(e)) select(null); }}>
        <planeGeometry args={[12, 12]} />
        <meshStandardMaterial color="#121a25" roughness={0.95} metalness={0} />
      </mesh>
      <gridHelper args={[8, 32, '#2a3a52', '#1a2535']} rotation={[Math.PI / 2, 0, 0]} position={[0, 0, 0.001]} />
      {/* reach circle (approx.) */}
      <mesh position={[0, 0, 0.002]}>
        <ringGeometry args={[1.595, 1.605, 128]} />
        <meshBasicMaterial color="#38bdf8" transparent opacity={0.25} />
      </mesh>
    </group>
  );
}

export function WorkspaceBox() {
  const ws = useStore((s) => s.scenario.safety);
  const size: Vec3 = [ws.workspaceMax[0] - ws.workspaceMin[0], ws.workspaceMax[1] - ws.workspaceMin[1], ws.workspaceMax[2] - ws.workspaceMin[2]];
  const c: Vec3 = [(ws.workspaceMax[0] + ws.workspaceMin[0]) / 2, (ws.workspaceMax[1] + ws.workspaceMin[1]) / 2, (ws.workspaceMax[2] + ws.workspaceMin[2]) / 2];
  return (
    <mesh position={c}>
      <boxGeometry args={size} />
      <meshBasicMaterial transparent opacity={0} depthWrite={false} />
      <Edges color="#38bdf8" />
    </mesh>
  );
}

function ObstacleMesh({ o, hit, selected }: { o: Obstacle; hit: boolean; selected: boolean }) {
  const pick = usePickHandler();
  const select = useStore((s) => s.select);
  const onClick = (e: ThreeEvent<MouseEvent>) => {
    if (pick(e)) return;
    e.stopPropagation();
    select({ type: 'obstacle', id: o.id });
  };
  const base = obstacleColor(o);
  const color = hit ? '#ef4444' : base;
  const emissive = hit ? '#7f1d1d' : selected ? '#0c4a6e' : '#000000';
  const opacity = o.enabled ? 1 : 0.25;

  if (o.kind === 'zone') {
    return (
      <mesh onClick={onClick}>
        <boxGeometry args={o.size} />
        <meshStandardMaterial color={hit ? '#ef4444' : '#f59e0b'} transparent opacity={o.enabled ? 0.12 : 0.04} depthWrite={false} side={THREE.DoubleSide} />
        <Edges color={hit ? '#ef4444' : '#f59e0b'} />
      </mesh>
    );
  }
  if (o.kind === 'pillar') {
    return (
      <mesh position={[0, 0, o.size[2] / 2]} rotation={[Math.PI / 2, 0, 0]} onClick={onClick} castShadow receiveShadow>
        <cylinderGeometry args={[o.size[0] / 2, o.size[0] / 2, o.size[2], 32]} />
        <meshStandardMaterial color={color} emissive={emissive} roughness={0.7} transparent={!o.enabled} opacity={opacity} />
      </mesh>
    );
  }
  if (o.kind === 'machine') {
    const parts = machineParts(o.size);
    return (
      <group onClick={onClick}>
        {parts.map((p, i) => (
          <mesh key={i} position={p.c} castShadow={i === 0} receiveShadow>
            <boxGeometry args={p.s} />
            <Edges color={hit ? '#ef4444' : selected ? '#38bdf8' : '#64748b'} />
            {/* housing walls semi-transparent (like machine windows) so the loading area stays visible */}
            <meshStandardMaterial color={i === 0 ? '#475569' : color} emissive={emissive} metalness={0.3} roughness={0.5} transparent={i > 0 || !o.enabled} opacity={i > 0 ? 0.38 * opacity : opacity} depthWrite={i === 0} side={THREE.DoubleSide} />
          </mesh>
        ))}
        {/* machine table surface + spindle head (visual hints inside the collision envelope) */}
        <mesh position={[0.05, 0, 0.855]}>
          <boxGeometry args={[o.size[0] * 0.7, o.size[1] * 0.7, 0.01]} />
          <meshStandardMaterial color="#1e293b" metalness={0.6} roughness={0.3} />
        </mesh>
        <mesh position={[o.size[0] / 2 - 0.25, 0, o.size[2] - 0.35]}>
          <cylinderGeometry args={[0.09, 0.09, 0.45, 24]} />
          <meshStandardMaterial color="#64748b" metalness={0.7} roughness={0.3} />
        </mesh>
        <mesh position={[-o.size[0] / 2 + 0.003, 0, (0.85 + o.size[2]) / 2]}>
          <boxGeometry args={[0.002, o.size[1] * 0.98, 0.02]} />
          <meshBasicMaterial color="#f59e0b" />
        </mesh>
      </group>
    );
  }
  return (
    <mesh onClick={onClick} castShadow receiveShadow>
      <boxGeometry args={o.size} />
      <meshStandardMaterial color={color} emissive={emissive} roughness={0.65} metalness={0.15} transparent={!o.enabled} opacity={opacity} />
      {selected && <Edges color="#38bdf8" />}
    </mesh>
  );
}

export function Obstacles({ hitIds }: { hitIds: Set<string> }) {
  const obstacles = useStore((s) => s.scenario.obstacles);
  const selection = useStore((s) => s.selection);
  const gizmoMode = useStore((s) => s.gizmoMode);
  const updateObstacle = useStore((s) => s.updateObstacle);
  const groups = useRef<Record<string, THREE.Group | null>>({});
  const selId = selection?.type === 'obstacle' ? selection.id : null;
  const selObj = selId ? groups.current[selId] : null;
  const sel = obstacles.find((o) => o.id === selId);

  return (
    <group>
      {obstacles.map((o) => (
        <group key={o.id} ref={(g) => (groups.current[o.id] = g)} position={o.position} rotation={[0, 0, o.yaw]}>
          <ObstacleMesh o={o} hit={hitIds.has(o.id)} selected={o.id === selId} />
        </group>
      ))}
      {selObj && sel && (
        <TransformControls
          object={selObj}
          mode={gizmoMode}
          size={0.7}
          showX={gizmoMode !== 'rotate'}
          showY={gizmoMode !== 'rotate'}
          onObjectChange={() => {
            if (gizmoMode === 'translate') {
              const p = selObj.position;
              updateObstacle(sel.id, { position: [p.x, p.y, sel.kind === 'pillar' || sel.kind === 'machine' ? 0 : Math.max(sel.size[2] / 2 * (sel.kind === 'zone' ? 0 : 1), p.z)] });
            } else if (gizmoMode === 'rotate') updateObstacle(sel.id, { yaw: selObj.rotation.z });
          }}
          onMouseUp={() => {
            if (gizmoMode === 'scale') {
              const s = selObj.scale;
              const size: Vec3 = [Math.max(0.05, sel.size[0] * s.x), Math.max(0.05, sel.size[1] * s.y), Math.max(0.05, sel.size[2] * s.z)];
              selObj.scale.set(1, 1, 1);
              const patch: Partial<Obstacle> = { size };
              if (sel.kind === 'pillar') { size[1] = size[0] = Math.max(size[0], size[1]); }
              updateObstacle(sel.id, patch);
            }
          }}
        />
      )}
    </group>
  );
}

/** Start / goal / via markers incl. TCP orientation triad; draggable when selected. */
export function TargetMarkers() {
  const scn = useStore((s) => s.scenario);
  const selection = useStore((s) => s.selection);
  const select = useStore((s) => s.select);
  const update = useStore((s) => s.update);
  const gizmoMode = useStore((s) => s.gizmoMode);
  const refs = useRef<Record<string, THREE.Group | null>>({});
  const selKey = selection?.type === 'start' ? 'start' : selection?.type === 'goal' ? 'goal' : selection?.type === 'via' ? `via${selection.index}` : null;
  const selObj = selKey ? refs.current[selKey] : null;
  const toEuler = (abc: Vec3) => new THREE.Euler(abc[2] * (Math.PI / 180), abc[1] * (Math.PI / 180), abc[0] * (Math.PI / 180), 'ZYX');

  const marker = (key: 'start' | 'goal', color: string, label: string) => {
    const t = scn[key];
    return (
      <group key={key} ref={(g) => (refs.current[key] = g)} position={t.p} rotation={toEuler(t.abc)}>
        <mesh onClick={(e) => { e.stopPropagation(); select({ type: key }); }}>
          <sphereGeometry args={[0.03, 20, 20]} />
          <meshStandardMaterial color={color} emissive={color} emissiveIntensity={0.5} />
        </mesh>
        <mesh>
          <torusGeometry args={[0.055, 0.006, 8, 40]} />
          <meshBasicMaterial color={color} />
        </mesh>
        {/* approach direction (TCP z) */}
        <arrowHelper args={[new THREE.Vector3(0, 0, 1), new THREE.Vector3(0, 0, 0), 0.14, color, 0.035, 0.02]} />
        <axesHelper args={[0.08]} />
        <LabelSprite text={label} color={color} />
      </group>
    );
  };

  return (
    <group>
      {marker('start', '#22c55e', 'START')}
      {marker('goal', '#38bdf8', 'ZIEL')}
      {scn.viaPoints.map((p, i) => (
        <group key={i} ref={(g) => (refs.current[`via${i}`] = g)} position={p}>
          <mesh onClick={(e) => { e.stopPropagation(); select({ type: 'via', index: i }); }}>
            <octahedronGeometry args={[0.03]} />
            <meshStandardMaterial color="#f97316" emissive="#f97316" emissiveIntensity={0.4} />
          </mesh>
          <LabelSprite text={`P${i + 1}`} color="#f97316" />
        </group>
      ))}
      {selObj && (
        <TransformControls
          object={selObj}
          mode={gizmoMode === 'scale' ? 'translate' : selKey?.startsWith('via') ? 'translate' : gizmoMode}
          size={0.6}
          onObjectChange={() => {
            const p: Vec3 = [selObj.position.x, selObj.position.y, selObj.position.z];
            if (selKey === 'start' || selKey === 'goal') {
              const e = new THREE.Euler().setFromQuaternion(selObj.quaternion, 'ZYX');
              const abc: Vec3 = [e.z * (180 / Math.PI), e.y * (180 / Math.PI), e.x * (180 / Math.PI)];
              update((s) => ({ ...s, [selKey]: { p, abc: gizmoMode === 'rotate' ? abc : s[selKey].abc } }));
            } else if (selKey?.startsWith('via')) {
              const idx = Number(selKey.slice(3));
              update((s) => ({ ...s, viaPoints: s.viaPoints.map((v, k) => (k === idx ? p : v)) }));
            }
          }}
        />
      )}
    </group>
  );
}

export function LabelSprite({ text, color, offset = [0, 0, 0.09] }: { text: string; color: string; offset?: Vec3 }) {
  const tex = useMemo(() => {
    const c = document.createElement('canvas');
    c.width = 128; c.height = 40;
    const g = c.getContext('2d')!;
    g.fillStyle = 'rgba(10,15,22,0.85)';
    g.fillRect(0, 0, 128, 40);
    g.strokeStyle = color; g.lineWidth = 3; g.strokeRect(1.5, 1.5, 125, 37);
    g.fillStyle = color; g.font = 'bold 22px ui-monospace, Menlo, monospace'; g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText(text, 64, 21);
    const t = new THREE.CanvasTexture(c);
    t.colorSpace = THREE.SRGBColorSpace;
    return t;
  }, [text, color]);
  return (
    <sprite position={offset} scale={[0.13, 0.04, 1]} renderOrder={10}>
      <spriteMaterial map={tex} depthTest={false} transparent />
    </sprite>
  );
}
