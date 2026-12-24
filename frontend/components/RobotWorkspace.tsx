"use client";

import { Suspense, useEffect, useState } from "react";
import { Canvas } from "@react-three/fiber";
import { OrbitControls, Html } from "@react-three/drei";
import YaskawaManipulator from "./YaskawaManipulator";
import UrdfModel from "./UrdfModel";
import H1000dPositioner from "./H1000dPositioner";
import RobotTrack from "./RobotTrack";
import WeldScene from "./WeldScene";
import WeldUrdfRobot from "./WeldUrdfRobot";
import WeldPowerSource from "./WeldPowerSource";
import type { Joints } from "./AxisSliders";
import {
  ROBOT_MODELS,
  POSITIONER_MODELS,
  type PositionerModel,
} from "@/lib/models";
import {
  nearestStation,
  partPivot as stationPivot,
  partRotation,
  RAIL_LENGTH_M,
  ROBOT_BASE_Y,
  STATIONS,
} from "@/lib/cell";
import type { WeldProgram } from "@/lib/weldProgram";

export type SeamSegment = {
  start: [number, number, number];
  end: [number, number, number];
};

export type StationState = { tilt: number; rotate: number };

// Height of the rail carriage top the robot pedestal stands on.
const CARRIAGE_TOP_Y = 0.26;
// X position of the trailing power-source dolly on the carriage (matches RobotTrack).
const DOLLY_X = -0.62;
function Seam({ seg }: { seg: SeamSegment }) {
  const [x0, y0, z0] = seg.start;
  const [x1, y1, z1] = seg.end;
  const mid: [number, number, number] = [
    (x0 + x1) / 2,
    (y0 + y1) / 2,
    (z0 + z1) / 2,
  ];
  const len = Math.hypot(x1 - x0, y1 - y0, z1 - z0);
  // Visual marker stays compact; invisible hit sphere is finger-sized (~4–6 cm).
  const visualR = Math.max(0.012, Math.min(0.03, len * 0.05));
  const hitR = Math.max(0.055, visualR * 2.5);
  return (
    <group position={mid}>
      <mesh>
        <sphereGeometry args={[visualR, 12, 12]} />
        <meshStandardMaterial color="red" emissive="red" emissiveIntensity={0.6} />
      </mesh>
      <mesh visible={false}>
        <sphereGeometry args={[hitR, 8, 8]} />
        <meshBasicMaterial />
      </mesh>
    </group>
  );
}

function Loading() {
  return (
    <Html center>
      <div className="rounded border border-slate-200 bg-white/90 px-3 py-1 text-xs text-slate-700">
        Loading model…
      </div>
    </Html>
  );
}

function StationLabel({
  text,
  position,
}: {
  text: string;
  position: [number, number, number];
}) {
  return (
    <Html position={position} center distanceFactor={8}>
      <div className="whitespace-nowrap rounded border border-slate-200 bg-white/90 px-2 py-0.5 text-xs font-medium text-slate-700">
        {text}
      </div>
    </Html>
  );
}

function SelectedRobot({
  modelId,
  joints,
  arcOn,
}: {
  modelId: string;
  joints: Joints;
  arcOn: boolean;
}) {
  const model = ROBOT_MODELS.find((m) => m.id === modelId) ?? ROBOT_MODELS[0];
  // Robot X runs along the rail (scene Z), robot Y towards the stations (scene X).
  return (
    <group rotation={[0, -Math.PI / 2, 0]}>
      {model.kind === "urdf" ? (
        <group rotation={[-Math.PI / 2, 0, 0]}>
          <WeldUrdfRobot model={model} joints={joints} arcOn={arcOn} />
        </group>
      ) : (
        <YaskawaManipulator joints={joints} />
      )}
    </group>
  );
}

function SelectedPositioner({
  positioner,
  position,
  span,
  tilt,
  rotate,
}: {
  positioner: PositionerModel;
  span: number;
  position: [number, number, number];
  tilt: number;
  rotate: number;
}) {
  // Turn the positioner 90° about Y so its pedestal axis runs parallel to the
  // rail (rail runs along Z).
  const yaw: [number, number, number] = [0, Math.PI / 2, 0];

  if (positioner.kind === "procedural") {
    return (
      <group position={position} rotation={yaw}>
        <H1000dPositioner span={span} rotateDeg={rotate} color={positioner.color} />
      </group>
    );
  }
  const jointValuesDeg: Record<string, number> = {};
  if (positioner.axisMap?.tilt) jointValuesDeg[positioner.axisMap.tilt] = tilt;
  if (positioner.axisMap?.rotate) jointValuesDeg[positioner.axisMap.rotate] = rotate;
  return (
    <group position={position} rotation={yaw}>
      <UrdfModel
        url={positioner.url!}
        jointValuesDeg={jointValuesDeg}
        color={positioner.color}
      />
    </group>
  );
}

export default function RobotWorkspace({
  modelId,
  joints,
  seams = [],
  positionerId,
  railTravel = 0,
  stations = [
    { tilt: 0, rotate: 0 },
    { tilt: 0, rotate: 0 },
  ],
  program = null,
  simT = 0,
  arcOn = false,
}: {
  modelId: string;
  joints: Joints;
  seams?: SeamSegment[];
  positionerId?: string | null;
  railTravel?: number;
  stations?: StationState[];
  program?: WeldProgram | null;
  simT?: number;
  arcOn?: boolean;
}) {
  const positioner = positionerId
    ? POSITIONER_MODELS.find((p) => p.id === positionerId)
    : undefined;

  // The workpiece is clamped to the positioner table, so it rotates with it.
  const partStation = program ? nearestStation(program.mount) : 0;
  const partPivot = stationPivot(partStation);
  const partRotZ = partRotation(stations[partStation]?.rotate ?? 0);

  // Fill the flex parent explicitly — without absolute inset-0 the R3F canvas
  // can intermittently collapse to 0×0 height in the Verbotics-style layout.
  // Skip <Environment> (HDR fetch) — it flakes on restricted networks and
  // leaves a blank viewer; local lights are enough for the cell.
  // Cap DPR on phones/tablets to limit GPU heat and WebGL context loss on MA2010 STL.
  const [dpr, setDpr] = useState<[number, number]>([1, 2]);
  useEffect(() => {
    const coarse =
      typeof window.matchMedia === "function" &&
      window.matchMedia("(pointer: coarse)").matches;
    setDpr(coarse ? [1, 1.5] : [1, 2]);
  }, []);

  return (
    <div className="absolute inset-0 h-full w-full touch-none overscroll-none">
    <Canvas
      className="touch-none"
      camera={{ position: [4.4, 2.7, 5.0], fov: 45 }}
      gl={{ antialias: true, alpha: false, powerPreference: "high-performance" }}
      dpr={dpr}
      style={{
        width: "100%",
        height: "100%",
        display: "block",
        touchAction: "none",
      }}
      onCreated={({ gl }) => {
        gl.setClearColor("#ffffff", 1);
      }}
    >
      <color attach="background" args={["#ffffff"]} />
      <ambientLight intensity={0.7} />
      <directionalLight position={[5, 8, 5]} intensity={1.05} />
      <hemisphereLight intensity={0.4} groundColor="#d8dee6" />

      {/* Dedicated Yaskawa travel rail with the robot mounted on the carriage */}
      <Suspense fallback={null}>
        <RobotTrack length={RAIL_LENGTH_M} carriage={railTravel} />
      </Suspense>
      <mesh position={[0, (CARRIAGE_TOP_Y + ROBOT_BASE_Y) / 2, railTravel]} castShadow receiveShadow>
        <cylinderGeometry args={[0.22, 0.26, ROBOT_BASE_Y - CARRIAGE_TOP_Y, 32]} />
        <meshStandardMaterial color={0x2b3542} metalness={0.3} roughness={0.6} />
      </mesh>
      <group position={[0, ROBOT_BASE_Y, railTravel]}>
        <Suspense key={`robot-${modelId}`} fallback={<Loading />}>
          <SelectedRobot modelId={modelId} joints={joints} arcOn={arcOn} />
        </Suspense>
      </group>
      {/* Power source on the trailing dolly — rides with the robot */}
      <group position={[DOLLY_X, CARRIAGE_TOP_Y, railTravel]}>
        <WeldPowerSource position={[0, 0, 0]} />
      </group>

      {/* Two work stations, each with its own positioner */}
      {positioner &&
        STATIONS.map(({ id, pos, pedestalSpan }, i) => (
          <group key={`station-${i}`}>
            <Suspense key={`pos-${positioner.id}-${i}`} fallback={null}>
              <SelectedPositioner
                positioner={positioner}
                position={pos}
                span={pedestalSpan}
                tilt={stations[i]?.tilt ?? 0}
                rotate={stations[i]?.rotate ?? 0}
              />
            </Suspense>
            <StationLabel
              text={id}
              position={[pos[0], 1.7, pos[2]]}
            />
          </group>
        ))}

      {/* Generated welding program (part, seam, torch frames, TCP marker).
          Clamped to the positioner table, so it rotates with it about the axle. */}
      {program && (
        <group position={partPivot}>
          <group rotation={[0, 0, partRotZ]}>
            <group position={[-partPivot[0], -partPivot[1], -partPivot[2]]}>
              <WeldScene program={program} simT={simT} arcOn={arcOn} />
            </group>
          </group>
        </group>
      )}

      {seams.map((s, i) => (
        <Seam key={i} seg={s} />
      ))}

      <OrbitControls makeDefault enableDamping target={[0.8, 0.9, 2.1]} />
    </Canvas>
    </div>
  );
}
