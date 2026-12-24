"use client";

import { Suspense } from "react";
import { useLoader } from "@react-three/fiber";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import { withBase } from "@/lib/models";
import { TOOL0_TCP_M } from "@/lib/kinematics";

/** Tip of rm62_36deg.stl after turning it 180 deg about the flange axis [m]. */
const MESH_TIP: [number, number, number] = [-0.0645, 0, 0.3525];
const OFFSET = TOOL0_TCP_M.map((v, i) => v - MESH_TIP[i]) as [number, number, number];

/**
 * Bent MIG/MAG torch in the flange frame (Z out of the flange). The ESAB mesh is
 * a stand-in shifted so its tip sits on the measured TOOL 0 TCP; its neck is
 * 36 deg, the real tool is about 43 deg.
 */
export default function WeldingTorch({ arcOn = false }: { arcOn?: boolean }) {
  return (
    <group>
      <mesh position={[0, 0, OFFSET[2] / 2]} rotation={[Math.PI / 2, 0, 0]} castShadow>
        <cylinderGeometry args={[0.035, 0.035, OFFSET[2], 24]} />
        <meshStandardMaterial color={0x1f2937} metalness={0.4} roughness={0.5} />
      </mesh>
      <Suspense fallback={null}>
        <EsabTorchMesh />
      </Suspense>
      {arcOn && (
        <pointLight position={TOOL0_TCP_M} color="#ff9a3c" intensity={3} distance={0.8} />
      )}
    </group>
  );
}

function EsabTorchMesh() {
  const geo = useLoader(STLLoader, withBase("/models/torch_esab/rm62_36deg.stl"));
  return (
    <mesh
      geometry={geo}
      position={OFFSET}
      rotation={[0, 0, Math.PI]}
      scale={0.001}
      castShadow
    >
      <meshStandardMaterial color={0x3a4553} metalness={0.45} roughness={0.45} />
    </mesh>
  );
}
