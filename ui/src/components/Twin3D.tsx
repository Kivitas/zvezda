import { Html, Line, OrbitControls } from '@react-three/drei';
import { Canvas, useFrame, type ThreeEvent } from '@react-three/fiber';
import { useEffect, useMemo, useRef, useState } from 'react';
import * as THREE from 'three';
import { inEclipse, ORBIT, SUBSYSTEM, subsystemColor, TEMP_GRADIENT, TEMP_MAX, TEMP_MIN, tempColor } from '../lib/theme';
import { useTelemetry } from '../lib/hooks';
import { useStore } from '../store/store';
import type { Model, ModelNode } from '../types';

/** Model frame (+Z to the sun) to three.js frame (+Y up). */
const toThree = ([x, y, z]: [number, number, number]): [number, number, number] => [x, z, -y];
const toSize = ([x, y, z]: [number, number, number]): [number, number, number] => [x, z, y];
const isShell = (id: string) => id.startsWith('panel_') || id === 'radiator';

function nodeTemp(id: string): number | undefined {
  const s = useStore.getState().data.series;
  const v = (s.get(`thermal.${id}`) ?? s.get(`twin.${id}`))?.latest()?.[1];
  return v !== undefined && Number.isFinite(v) ? v : undefined;
}

function NodeBox({ node, onHover }: { node: ModelNode; onHover(id: string | null): void }) {
  const mat = useRef<THREE.MeshStandardMaterial>(null);
  const edge = useRef<THREE.LineBasicMaterial>(null);
  const selected = useStore((s) => s.selected === node.id);
  const select = useStore((s) => s.select);
  const shell = isShell(node.id);
  const size = toSize(node.size);
  const edges = useMemo(() => {
    const box = new THREE.BoxGeometry(...toSize(node.size));
    const geom = new THREE.EdgesGeometry(box);
    box.dispose();
    return geom;
  }, [node.size]);
  useEffect(() => () => edges.dispose(), [edges]);

  useFrame(({ clock }) => {
    const m = mat.current;
    if (!m) return;
    const t = nodeTemp(node.id);
    const over = t !== undefined && t > node.limit_c;
    const pulse = over ? 0.5 + 0.5 * Math.sin(clock.elapsedTime * 6) : 0;
    m.color.set(over ? '#ff2a3f' : t === undefined ? '#33405a' : tempColor(t));
    m.emissive.copy(m.color);
    m.emissiveIntensity = over ? 0.3 + pulse : shell ? 0.25 : 0.45;
    m.opacity = shell ? (selected ? 0.42 : over ? 0.3 + 0.3 * pulse : 0.13) : 0.95;
    edge.current?.color.set(selected ? '#ffffff' : subsystemColor(node.subsystem));
  });

  // translucent outer panels must not swallow clicks meant for the boards inside
  const target = (e: ThreeEvent<MouseEvent | PointerEvent>) =>
    !shell || e.intersections.every((i) => i.object.userData.shell !== false);

  return (
    <group position={toThree(node.pos)}>
      <mesh
        userData={{ shell }}
        onClick={(e) => {
          if (!target(e)) return;
          e.stopPropagation();
          select(node.id);
        }}
        onPointerOver={(e) => {
          if (!target(e)) return;
          e.stopPropagation();
          onHover(node.id);
        }}
        onPointerOut={() => onHover(null)}
      >
        <boxGeometry args={size} />
        <meshStandardMaterial ref={mat} transparent depthWrite={!shell} roughness={0.55} />
      </mesh>
      <lineSegments geometry={edges} raycast={() => null}>
        <lineBasicMaterial ref={edge} transparent opacity={selected ? 1 : shell ? 0.4 : 0.8} />
      </lineSegments>
    </group>
  );
}

const SONAR_MOUNT_ANGLES_RAD = [(35 * Math.PI) / 180, 0, (-35 * Math.PI) / 180];
const SONAR_CONE_LEN_M = 0.52;
const SONAR_DEAD_ZONE_M = 0.22;
const SONAR_HALF_FOV_RAD = (15 * Math.PI) / 180;

/** Subtle translucent ultrasonic FOV cones (3x 30 deg) + 22 cm dead-zone ring. */
function SensorFovCones() {
  const resources = useMemo(() => {
    const coneRadius = SONAR_CONE_LEN_M * Math.tan(SONAR_HALF_FOV_RAD);
    const coneGeom = new THREE.ConeGeometry(coneRadius, SONAR_CONE_LEN_M, 24, 1, true);
    coneGeom.translate(0, -SONAR_CONE_LEN_M / 2, 0);
    coneGeom.rotateZ(Math.PI / 2); // Apex at origin, opening along +X (front)

    const coneMat = new THREE.MeshBasicMaterial({
      color: SUBSYSTEM.sonar,
      transparent: true,
      opacity: 0.065,
      depthWrite: false,
      side: THREE.DoubleSide,
    });

    const ringGeom = new THREE.RingGeometry(SONAR_DEAD_ZONE_M - 0.003, SONAR_DEAD_ZONE_M + 0.003, 64);
    ringGeom.rotateX(-Math.PI / 2);

    const ringMat = new THREE.MeshBasicMaterial({
      color: '#ffc53d',
      transparent: true,
      opacity: 0.28,
      depthWrite: false,
      side: THREE.DoubleSide,
    });

    return { coneGeom, coneMat, ringGeom, ringMat };
  }, []);

  useEffect(() => {
    return () => {
      resources.coneGeom.dispose();
      resources.coneMat.dispose();
      resources.ringGeom.dispose();
      resources.ringMat.dispose();
    };
  }, [resources]);

  return (
    <group>
      {SONAR_MOUNT_ANGLES_RAD.map((ang, idx) => (
        <mesh
          key={idx}
          geometry={resources.coneGeom}
          material={resources.coneMat}
          rotation={[0, ang, 0]}
          raycast={() => null}
        />
      ))}
      <mesh
        geometry={resources.ringGeom}
        material={resources.ringMat}
        position={[0, -0.08, 0]}
        raycast={() => null}
      />
    </group>
  );
}

export const MAX_POINT_CLOUD_POINTS = 250_000;
const STRESS_POINT_CLOUD_COUNT = 100_000;

export interface PointCloudBuffers {
  positions: Float32Array;
  colors: Float32Array;
  count: number;
}

/**
 * Deterministic seeded PRNG (LCG) point-cloud buffer generator suitable for
 * direct upload to a Three.js BufferGeometry (THREE.Points + BufferAttribute).
 */
export function buildPointCloudBuffers(
  count = 100_000,
  radiusM = 2.0,
  seed = 42,
): PointCloudBuffers {
  const safeCount = Number.isFinite(count)
    ? Math.max(0, Math.min(MAX_POINT_CLOUD_POINTS, Math.floor(count)))
    : 100_000;
  const safeRadius = Number.isFinite(radiusM) && radiusM > 0 ? radiusM : 2.0;
  const positions = new Float32Array(safeCount * 3);
  const colors = new Float32Array(safeCount * 3);

  let state = Math.trunc(Number.isFinite(seed) ? seed : 42) >>> 0;
  const nextRand = (): number => {
    state = (Math.imul(1664525, state) + 1013904223) >>> 0;
    return state / 4294967296;
  };

  for (let i = 0; i < safeCount; i++) {
    const i3 = i * 3;
    const u = nextRand();
    const theta = nextRand() * Math.PI * 2;
    const cosPhi = 2 * nextRand() - 1;
    const sinPhi = Math.sqrt(Math.max(0, 1 - cosPhi * cosPhi));
    // Keep strictly within [0.12 * R, 0.9999 * R] so Float32 rounding stays <= radiusM
    const r = safeRadius * (0.12 + 0.8799 * Math.cbrt(u));

    positions[i3] = r * sinPhi * Math.cos(theta);
    positions[i3 + 1] = r * cosPhi * 0.45;
    positions[i3 + 2] = r * sinPhi * Math.sin(theta);

    const t = r / safeRadius;
    colors[i3] = 0.22 + 0.28 * (1 - t);
    colors[i3 + 1] = 0.65 + 0.28 * (1 - t);
    colors[i3 + 2] = 0.90 + 0.10 * (1 - t);
  }

  return { positions, colors, count: safeCount };
}

function PointCloudStress({ count = STRESS_POINT_CLOUD_COUNT }: { count?: number }) {
  const resources = useMemo(() => {
    const { positions, colors } = buildPointCloudBuffers(count, 1.8, 42);
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(positions, 3));
    geometry.setAttribute('color', new THREE.BufferAttribute(colors, 3));
    geometry.computeBoundingSphere();

    const material = new THREE.PointsMaterial({
      size: 0.012,
      sizeAttenuation: true,
      vertexColors: true,
      transparent: true,
      opacity: 0.72,
      depthWrite: false,
    });
    return { geometry, material };
  }, [count]);

  useEffect(() => {
    return () => {
      resources.geometry.dispose();
      resources.material.dispose();
    };
  }, [resources]);

  return <points geometry={resources.geometry} material={resources.material} raycast={() => null} />;
}

function Scene({
  model,
  onHover,
  stressCloud,
}: {
  model: Model;
  onHover(id: string | null): void;
  stressCloud: boolean;
}) {
  const sun = useRef<THREE.DirectionalLight>(null);
  const eclipse = useTelemetry(1000).tUs / 1e6;
  const dark = inEclipse(eclipse);
  const byId = new Map(model.nodes.map((n) => [n.id, n]));
  const sunColor = dark ? '#3b4d70' : '#ffd27a';
  return (
    <>
      <ambientLight intensity={0.55} />
      <directionalLight ref={sun} position={[0.1, 1, 0.2]} intensity={dark ? 0.15 : 1.3} color={sunColor} />
      <directionalLight position={[-1, -0.3, 0.6]} intensity={0.35} color="#4f7bd0" />
      {model.nodes.map((n) => <NodeBox key={n.id} node={n} onHover={onHover} />)}
      {model.links.map((l) => {
        const a = byId.get(l.a);
        const b = byId.get(l.b);
        if (!a || !b) return null;
        return (
          <Line
            key={`${l.a}-${l.b}-${l.kind ?? 'conductive'}`}
            points={[toThree(a.pos), toThree(b.pos)]}
            color={l.kind === 'radiative' ? '#ffb43a' : '#8fb2e8'}
            lineWidth={1}
            dashed={l.kind === 'radiative'}
            dashSize={0.012}
            gapSize={0.009}
            transparent
            opacity={0.28}
          />
        );
      })}
      {/* sun direction: the bus is sun-pointing along model +Z */}
      <Line points={[[0, 0.185, 0], [0, 0.25, 0]]} color={sunColor} lineWidth={2} />
      <mesh position={[0, 0.27, 0]}>
        <sphereGeometry args={[0.018, 20, 20]} />
        <meshBasicMaterial color={sunColor} />
      </mesh>
      <mesh position={[0, 0.27, 0]}>
        <sphereGeometry args={[0.032, 20, 20]} />
        <meshBasicMaterial color={sunColor} transparent opacity={dark ? 0.05 : 0.2} />
      </mesh>
      <SensorFovCones />
      {stressCloud && <PointCloudStress />}
      <gridHelper args={[1.4, 28, '#1b2a44', '#121d31']} position={[0, -0.25, 0]} />
      <OrbitControls enablePan={false} minDistance={0.4} maxDistance={2} target={[0, 0.02, 0]} />
    </>
  );
}

/** Where the spacecraft is on its orbit; the sun is to the right, eclipse to the left. */
function OrbitInset({ tS }: { tS: number }) {
  const a = (tS / ORBIT.periodS) * 2 * Math.PI;
  const half = ORBIT.eclipseFraction * Math.PI;
  const pt = (ang: number) => `${50 + 36 * Math.cos(ang)},${45 - 36 * Math.sin(ang)}`;
  const dark = inEclipse(tS);
  return (
    <figure className="orbit-inset">
      <svg viewBox="0 0 100 90" aria-label={`Orbit position, ${dark ? 'eclipse' : 'sunlit'}`}>
        <circle cx="50" cy="45" r="36" fill="none" stroke="#ffd27a" strokeOpacity="0.45" />
        <path d={`M ${pt(Math.PI - half)} A 36 36 0 0 0 ${pt(Math.PI + half)}`} fill="none" stroke="#33507c" strokeWidth="4" />
        <circle cx="50" cy="45" r="17" fill="#12305c" stroke="#3f7ad0" />
        <circle cx={50 + 36 * Math.cos(a)} cy={45 - 36 * Math.sin(a)} r="4" fill="#fff" />
        <path d="M94 45h6M91 39l5-3M91 51l5 3" stroke="#ffd27a" strokeWidth="2" />
      </svg>
      <figcaption>{dark ? 'In eclipse' : 'Sunlit'}</figcaption>
    </figure>
  );
}

export default function Twin3D({ model }: { model: Model }) {
  const [hover, setHover] = useState<string | null>(null);
  const [stressCloud, setStressCloud] = useState(false);
  const data = useTelemetry(500);
  const selected = useStore((s) => s.selected);
  const select = useStore((s) => s.select);
  const node = model.nodes.find((n) => n.id === hover);
  const over = model.nodes.filter((n) => (nodeTemp(n.id) ?? -1e9) > n.limit_c);
  return (
    <div className={`twin3d ${hover ? 'hovering' : ''}`}>
      <Canvas camera={{ position: [0.57, 0.39, 0.66], fov: 40, near: 0.05 }} dpr={[1, 2]}>
        <Scene model={model} onHover={setHover} stressCloud={stressCloud} />
        {node && (
          <Html position={toThree(node.pos)} style={{ pointerEvents: 'none' }}>
            <div className="tip">
              <b>{node.name}</b>
              <br />
              {nodeTemp(node.id)?.toFixed(1) ?? '--'} °C, limit {node.limit_c}
            </div>
          </Html>
        )}
      </Canvas>
      <OrbitInset tS={data.tUs / 1e6} />
      <ul className="node-list">
        {model.nodes.map((n) => {
          const t = nodeTemp(n.id);
          return (
            <li key={n.id}>
              <button onClick={() => select(n.id)} className={selected === n.id ? 'on' : ''}>
                <span className="swatch" style={{ background: t === undefined ? '#33405a' : tempColor(t) }} />
                <span>{n.id}</span>
                <span>{t?.toFixed(1) ?? '--'}</span>
              </button>
            </li>
          );
        })}
      </ul>
      <div className="colorbar">
        <span>{TEMP_MIN} °C</span>
        <i style={{ background: TEMP_GRADIENT }} />
        <span>{TEMP_MAX} °C</span>
        <button
          type="button"
          className={`twin-stress-btn ${stressCloud ? 'on' : ''}`}
          aria-pressed={stressCloud}
          onClick={() => setStressCloud((v) => !v)}
          title="Mount/unmount 100,000-point WebGL2 BufferGeometry stress cloud"
        >
          {stressCloud ? '100k pts stress: ON' : '100k pts stress'}
        </button>
      </div>
      {over.length > 0 && <div className="over-banner" role="alert">Above limit: {over.map((n) => n.name).join(', ')}</div>}
    </div>
  );
}
