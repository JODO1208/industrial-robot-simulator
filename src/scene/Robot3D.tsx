import { useMemo, useRef } from 'react';
import { useFrame } from '@react-three/fiber';
import * as THREE from 'three';
import { RobotModel, ToolSpec, PayloadSpec, Capsule, Axis, LocalBox, gripperGeometry } from '../core/robot/model';
import { Vec3 } from '../core/math/linalg';

/**
 * Procedural 3D model of the robot. The group hierarchy mirrors the kinematic model exactly:
 * every joint group sits at `offset` in its parent and rotates about its local axis, so the
 * rendered pose is by construction identical to forwardKinematics().
 */

export interface RobotVisualProps {
  model: RobotModel;
  tool: ToolSpec;
  payload: PayloadSpec;
  getQ: () => number[] | null;
  getUtil?: () => number[] | null;
  /** Program mode: whether the payload is currently in the gripper. */
  getCarried?: () => boolean;
  ghost?: boolean;
  ghostColor?: string;
  showFrames?: boolean;
  showAxes?: boolean;
  showCapsules?: boolean;
}

const JOINT_COLORS = ['#38bdf8', '#f59e0b', '#a3e635', '#f472b6', '#a78bfa', '#2dd4bf'];

function utilColor(u: number, out: THREE.Color) {
  // green -> amber -> red
  const c0 = new THREE.Color('#22c55e'), c1 = new THREE.Color('#f59e0b'), c2 = new THREE.Color('#ef4444');
  if (u < 0.7) out.copy(c0).lerp(c1, Math.max(0, u / 0.7));
  else out.copy(c1).lerp(c2, Math.min(1, (u - 0.7) / 0.3));
  return out;
}

const rotFor = (axis: Axis): [number, number, number] => (axis === 'x' ? [0, 0, Math.PI / 2] : axis === 'z' ? [Math.PI / 2, 0, 0] : [0, 0, 0]);

export function Robot3D(p: RobotVisualProps) {
  const jointRefs = useRef<(THREE.Group | null)[]>([]);
  const ringMats = useRef<(THREE.MeshStandardMaterial | null)[]>([]);
  const tmp = useMemo(() => new THREE.Color(), []);
  const payloadRef = useRef<THREE.Mesh>(null);

  const mats = useMemo(() => {
    if (p.ghost) {
      const g = new THREE.MeshStandardMaterial({ color: p.ghostColor ?? '#38bdf8', transparent: true, opacity: 0.22, depthWrite: false, roughness: 0.6 });
      return { body: g, dark: g, metal: g, accent: g, tool: g, payload: g };
    }
    return {
      body: new THREE.MeshStandardMaterial({ color: '#d9dee5', metalness: 0.25, roughness: 0.42 }),
      dark: new THREE.MeshStandardMaterial({ color: '#2b3139', metalness: 0.35, roughness: 0.55 }),
      metal: new THREE.MeshStandardMaterial({ color: '#9aa4b1', metalness: 0.85, roughness: 0.25 }),
      accent: new THREE.MeshStandardMaterial({ color: '#f59e0b', metalness: 0.2, roughness: 0.5 }),
      tool: new THREE.MeshStandardMaterial({ color: '#4b5563', metalness: 0.6, roughness: 0.35 }),
      payload: new THREE.MeshStandardMaterial({ color: '#7dd3fc', metalness: 0.3, roughness: 0.35, transparent: true, opacity: 0.9 }),
    };
  }, [p.ghost, p.ghostColor]);

  useFrame(() => {
    if (payloadRef.current) payloadRef.current.visible = p.getCarried ? p.getCarried() : true;
    const q = p.getQ();
    if (!q) return;
    p.model.joints.forEach((j, i) => {
      const g = jointRefs.current[i];
      if (!g) return;
      g.rotation.set(j.axis === 'x' ? q[i] : 0, j.axis === 'y' ? q[i] : 0, j.axis === 'z' ? q[i] : 0);
    });
    if (!p.ghost && p.getUtil) {
      const u = p.getUtil();
      ringMats.current.forEach((m, i) => {
        if (!m) return;
        if (u) { utilColor(u[i], tmp); m.color.copy(tmp); m.emissive.copy(tmp).multiplyScalar(u[i] > 1 ? 0.6 : 0.15); }
        else { m.color.set('#2b3139'); m.emissive.set('#000000'); }
      });
    }
  });

  const ring = (i: number, axis: Axis, r: number, len: number, pos: Vec3 = [0, 0, 0]) => (
    <mesh position={pos} rotation={rotFor(axis)} castShadow>
      <cylinderGeometry args={[r, r, len, 40]} />
      {p.ghost ? <primitive object={mats.dark} attach="material" /> : (
        <meshStandardMaterial ref={(m) => (ringMats.current[i] = m)} color="#2b3139" metalness={0.35} roughness={0.5} />
      )}
    </mesh>
  );

  const cyl = (axis: Axis, r: number, len: number, pos: Vec3, mat: THREE.Material, r2?: number) => (
    <mesh position={pos} rotation={rotFor(axis)} material={mat} castShadow receiveShadow>
      <cylinderGeometry args={[r2 ?? r, r, len, 36]} />
    </mesh>
  );
  const box = (size: Vec3, pos: Vec3, mat: THREE.Material) => (
    <mesh position={pos} material={mat} castShadow receiveShadow>
      <boxGeometry args={size} />
    </mesh>
  );

  const J = p.model.joints;
  const L = p.tool.length;
  const grip = gripperGeometry(p.tool);
  const extras = (i: number) => (
    <>
      {p.showAxes && <JointAxisLine axis={J[i].axis} color={JOINT_COLORS[i]} />}
      {p.showFrames && <axesHelper args={[0.12]} />}
      {p.showCapsules && J[i].capsules.map((c, k) => <CapsuleViz key={k} c={c} />)}
    </>
  );

  return (
    <group>
      {/* base (fixed) */}
      {box([0.62, 0.62, 0.03], [0, 0, 0.015], mats.dark)}
      {cyl('z', 0.24, 0.12, [0, 0, 0.075], mats.dark)}
      {cyl('z', 0.245, 0.012, [0, 0, 0.128], mats.accent)}
      {p.showCapsules && p.model.baseCapsules.map((c, k) => <CapsuleViz key={k} c={c} />)}

      <group ref={(g) => (jointRefs.current[0] = g)} position={J[0].offset}>
        {extras(0)}
        {ring(0, 'z', 0.22, 0.06, [0, 0, 0.165])}
        {box([0.36, 0.3, 0.24], [0.04, 0, 0.31], mats.body)}
        {cyl('y', 0.15, 0.34, [0.15, 0, 0.45], mats.body)}
        {cyl('z', 0.06, 0.16, [-0.08, 0.08, 0.33], mats.dark)}

        <group ref={(g) => (jointRefs.current[1] = g)} position={J[1].offset}>
          {extras(1)}
          {ring(1, 'y', 0.13, 0.36)}
          {box([0.15, 0.12, 0.6], [0, 0, 0.35], mats.body)}
          {box([0.155, 0.125, 0.04], [0, 0, 0.5], mats.accent)}
          {cyl('y', 0.11, 0.25, [0, 0, 0.7], mats.body)}

          <group ref={(g) => (jointRefs.current[2] = g)} position={J[2].offset}>
            {extras(2)}
            {ring(2, 'y', 0.105, 0.3)}
            {box([0.34, 0.2, 0.22], [0.03, 0, 0.115], mats.body)}
            {cyl('x', 0.07, 0.12, [-0.18, 0, 0.115], mats.dark)}

            <group ref={(g) => (jointRefs.current[3] = g)} position={J[3].offset}>
              {extras(3)}
              {ring(3, 'x', 0.078, 0.03, [0.2, 0, 0])}
              {cyl('x', 0.07, 0.42, [0.41, 0, 0], mats.body, 0.06)}
              {cyl('x', 0.058, 0.08, [0.65, 0, 0], mats.body)}

              <group ref={(g) => (jointRefs.current[4] = g)} position={J[4].offset}>
                {extras(4)}
                {ring(4, 'y', 0.062, 0.15)}
                {box([0.1, 0.1, 0.11], [0.03, 0, 0], mats.body)}

                <group ref={(g) => (jointRefs.current[5] = g)} position={J[5].offset}>
                  {extras(5)}
                  {ring(5, 'x', 0.05, 0.02, [-0.01, 0, 0])}
                  {/* tool: adapter, gripper body, fingers */}
                  {L > 0.01 && (
                    <>
                      {cyl('x', grip.adapterRadius, grip.adapterLen, [grip.adapterLen / 2, 0, 0], mats.tool)}
                      {box(grip.body.s, grip.body.c, mats.tool)}
                      {grip.fingers.map((f, k) => <group key={k}>{box(f.s, f.c, mats.metal)}</group>)}
                    </>
                  )}
                  {p.showCapsules && L > 0.01 && (
                    <>
                      <CapsuleViz c={{ a: [0, 0, 0], b: [grip.adapterLen, 0, 0], r: p.tool.radius }} />
                      <BoxViz b={grip.body} />
                      <BoxViz b={grip.fingerEnvelope} />
                    </>
                  )}
                  {/* TCP frame */}
                  <group position={[L, 0, 0]} rotation={[0, Math.PI / 2, 0]}>
                    {p.payload.mass > 0 && (
                      <mesh ref={payloadRef} position={p.payload.com} material={mats.payload} castShadow>
                        <boxGeometry args={p.payload.size} />
                      </mesh>
                    )}
                    {p.showFrames && !p.ghost && <axesHelper args={[0.1]} />}
                    {p.showCapsules && p.payload.mass > 0 && <BoxViz b={{ c: p.payload.com, s: p.payload.size }} color="#f472b6" />}
                  </group>
                </group>
              </group>
            </group>
          </group>
        </group>
      </group>
    </group>
  );
}

function JointAxisLine({ axis, color }: { axis: Axis; color: string }) {
  const geo = useMemo(() => {
    const d = axis === 'x' ? [1, 0, 0] : axis === 'y' ? [0, 1, 0] : [0, 0, 1];
    const g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.Float32BufferAttribute([-d[0] * 0.28, -d[1] * 0.28, -d[2] * 0.28, d[0] * 0.28, d[1] * 0.28, d[2] * 0.28], 3));
    return g;
  }, [axis]);
  return (
    <lineSegments geometry={geo} renderOrder={5}>
      <lineBasicMaterial color={color} depthTest={false} transparent opacity={0.9} />
    </lineSegments>
  );
}

export function CapsuleViz({ c, color = '#22d3ee' }: { c: Capsule; color?: string }) {
  const { pos, quat, len } = useMemo(() => {
    const a = new THREE.Vector3(...c.a), b = new THREE.Vector3(...c.b);
    const d = b.clone().sub(a);
    const len = d.length();
    const quat = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), len > 1e-9 ? d.normalize() : new THREE.Vector3(0, 1, 0));
    return { pos: a.add(b).multiplyScalar(0.5), quat, len };
  }, [c]);
  return (
    <mesh position={pos} quaternion={quat}>
      <capsuleGeometry args={[c.r, len, 6, 16]} />
      <meshBasicMaterial color={color} wireframe transparent opacity={0.35} />
    </mesh>
  );
}

export function BoxViz({ b, color = '#22d3ee' }: { b: LocalBox; color?: string }) {
  return (
    <mesh position={b.c}>
      <boxGeometry args={b.s} />
      <meshBasicMaterial color={color} wireframe transparent opacity={0.45} />
    </mesh>
  );
}
