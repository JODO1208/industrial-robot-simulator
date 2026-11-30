import { useEffect, useMemo, useRef } from 'react';
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { OrbitControls } from '@react-three/drei';
import * as THREE from 'three';
import { useStore, stateAt } from '../state/store';
import { Robot3D } from './Robot3D';
import { Floor, Obstacles, TargetMarkers, WorkspaceBox } from './Environment3D';
import { TrajectoryView } from './Trajectory3D';
import { ProgramMarkers, RestingWorkpiece } from './Program3D';

// Z-up world (robotics convention) – must be set before any Object3D/camera is created
THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

export type CameraPreset = 'iso' | 'front' | 'side' | 'top' | 'cell';
export const setCameraPreset = (p: CameraPreset) => window.dispatchEvent(new CustomEvent('robosim:camera', { detail: p }));

const PRESETS: Record<CameraPreset, { pos: [number, number, number]; target: [number, number, number] }> = {
  iso: { pos: [0.9, -3.9, 2.4], target: [0.55, -0.15, 0.75] },
  front: { pos: [4.2, 0, 1.1], target: [0.5, 0, 0.8] },
  side: { pos: [0.4, -4.2, 1.1], target: [0.4, 0, 0.8] },
  top: { pos: [0.4, -0.01, 5.2], target: [0.4, 0, 0] },
  cell: { pos: [-2.6, -2.2, 2.8], target: [0.5, -0.1, 0.6] },
};

function CameraRig() {
  const { camera } = useThree();
  const controls = useThree((s) => s.controls) as unknown as { target: THREE.Vector3; update: () => void } | null;
  const anim = useRef<{ pos: THREE.Vector3; target: THREE.Vector3; t0: number; fromPos: THREE.Vector3; fromTarget: THREE.Vector3 } | null>(null);

  useEffect(() => {
    const h = (e: Event) => {
      const p = PRESETS[(e as CustomEvent).detail as CameraPreset];
      if (!p || !controls) return;
      anim.current = { pos: new THREE.Vector3(...p.pos), target: new THREE.Vector3(...p.target), t0: performance.now(), fromPos: camera.position.clone(), fromTarget: controls.target.clone() };
    };
    window.addEventListener('robosim:camera', h);
    return () => window.removeEventListener('robosim:camera', h);
  }, [camera, controls]);

  // focus requests (e.g. click on a safety event)
  const focusPoint = useStore((s) => s.focusPoint);
  useEffect(() => {
    if (!focusPoint || !controls) return;
    const target = new THREE.Vector3(...focusPoint);
    const dir = camera.position.clone().sub(controls.target).normalize().multiplyScalar(1.6);
    anim.current = { pos: target.clone().add(dir), target, t0: performance.now(), fromPos: camera.position.clone(), fromTarget: controls.target.clone() };
  }, [focusPoint, camera, controls]);

  useFrame(() => {
    if (!controls) return;
    const a = anim.current;
    if (a) {
      const f = Math.min(1, (performance.now() - a.t0) / 650);
      const e = 1 - Math.pow(1 - f, 3);
      camera.position.lerpVectors(a.fromPos, a.pos, e);
      controls.target.lerpVectors(a.fromTarget, a.target, e);
      controls.update();
      if (f >= 1) anim.current = null;
      return;
    }
    const st = useStore.getState();
    if (st.view.follow) {
      const s = stateAt(st.result, st.t);
      if (s) {
        const tcp = new THREE.Vector3(...s.tcp);
        const delta = tcp.clone().sub(controls.target).multiplyScalar(0.12);
        controls.target.add(delta);
        camera.position.add(delta);
        controls.update();
      }
    }
  });
  return null;
}

/** Drives the playback clock from the render loop (single source of time). */
function PlaybackClock() {
  const tick = useStore((s) => s.tick);
  useFrame((_, dt) => tick(Math.min(dt, 0.05)));
  return null;
}

export function Scene() {
  const scenario = useStore((s) => s.scenario);
  const result = useStore((s) => s.result);
  const view = useStore((s) => s.view);
  const hoverT = useStore((s) => s.hoverT);
  const mode = useStore((s) => s.mode);

  const hitIds = useMemo(() => {
    const ids = new Set<string>();
    for (const s of result?.samples ?? []) if (s.contact && s.contact.distance < 0 && s.contact.obstacleId) ids.add(s.contact.obstacleId);
    return ids;
  }, [result]);

  const getQ = () => {
    const st = useStore.getState();
    const r = st.result;
    if (!r) return null;
    if (!r.samples.length) return r.startQ;
    // during the planning animation the robot waits in the start configuration
    const el = (performance.now() - st.planAnimStart) / 1000;
    if (st.view.planAnimation && st.run !== 'playing' && st.t === 0 && el < 2) return r.samples[0].q;
    return stateAt(r, st.t)!.q;
  };
  const getUtil = () => {
    const st = useStore.getState();
    if (!st.view.torqueColors) return null;
    return stateAt(st.result, st.t)?.util ?? null;
  };
  const getCarried = () => {
    const st = useStore.getState();
    if (st.mode !== 'program') return true;
    const s = stateAt(st.result, st.t);
    return s ? !!(s.a.carried && s.b.carried) || !!(s.f < 0.5 ? s.a.carried : s.b.carried) : false;
  };
  const getGhostQ = () => {
    const st = useStore.getState();
    if (st.hoverT === null) return null;
    return stateAt(st.result, st.hoverT)?.q ?? null;
  };

  return (
    <Canvas
      shadows
      dpr={[1, 2]}
      camera={{ position: PRESETS.iso.pos, fov: 40, near: 0.02, far: 60, up: [0, 0, 1] }}
      raycaster={{ params: { Line: { threshold: 0.02 }, Points: { threshold: 0.02 }, Mesh: {}, LOD: {}, Sprite: {} } as never }}
      gl={{ antialias: true, preserveDrawingBuffer: true }}
      onPointerMissed={() => useStore.getState().setHoverT(null)}
    >
      <color attach="background" args={['#0d131c']} />
      <fog attach="fog" args={['#0d131c', 9, 22]} />
      <hemisphereLight args={['#dbeafe', '#0b1017', 0.55]} />
      <ambientLight intensity={0.25} />
      <directionalLight position={[4, -3, 6]} intensity={1.6} castShadow shadow-mapSize={[2048, 2048]} shadow-camera-left={-4} shadow-camera-right={4} shadow-camera-top={4} shadow-camera-bottom={-4} />
      <directionalLight position={[-3, 4, 3]} intensity={0.45} />

      <Floor />
      {view.workspace && <WorkspaceBox />}
      <axesHelper args={[0.35]} position={[0, 0, 0.003]} />
      <Obstacles hitIds={hitIds} />
      {mode === 'program' ? <><ProgramMarkers /><RestingWorkpiece /></> : <TargetMarkers />}
      <Robot3D model={scenario.model} tool={scenario.tool} payload={scenario.payload} getQ={getQ} getUtil={getUtil} getCarried={getCarried} showAxes={view.axes} showFrames={view.frames} showCapsules={view.capsules} />
      {hoverT !== null && <Robot3D model={scenario.model} tool={scenario.tool} payload={scenario.payload} getQ={getGhostQ} ghost ghostColor="#38bdf8" />}
      <TrajectoryView />
      {view.tcp && <TcpMarker />}

      <OrbitControls makeDefault target={PRESETS.iso.target} enableDamping dampingFactor={0.12} maxDistance={14} minDistance={0.4} />
      <CameraRig />
      <PlaybackClock />
    </Canvas>
  );
}

function TcpMarker() {
  const ref = useRef<THREE.Group>(null);
  useFrame(() => {
    const st = useStore.getState();
    const s = stateAt(st.result, st.t);
    if (ref.current && s) ref.current.position.set(...s.tcp);
  });
  return (
    <group ref={ref}>
      <mesh renderOrder={20}>
        <sphereGeometry args={[0.014, 16, 16]} />
        <meshBasicMaterial color="#f8fafc" depthTest={false} />
      </mesh>
      <mesh renderOrder={20}>
        <ringGeometry args={[0.022, 0.028, 32]} />
        <meshBasicMaterial color="#38bdf8" depthTest={false} side={THREE.DoubleSide} />
      </mesh>
    </group>
  );
}
