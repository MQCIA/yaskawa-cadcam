"use client";

import { useEffect, useMemo } from "react";
import { useLoader } from "@react-three/fiber";
import * as THREE from "three";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import URDFLoader, { type URDFRobot } from "urdf-loader";
import WeldingTorch from "./WeldingTorch";
import { flangePose } from "@/lib/kinematics";
import { L_AXIS_HEIGHT, toMatrix4 } from "@/lib/cell";
import type { BuiltinModel } from "@/lib/models";
import { AXES, type Joints } from "./AxisSliders";

/**
 * URDF robot with the TOOL 0 torch, posed directly from joint angles. The torch
 * is placed by the solver's own forward kinematics, so it only sits on the
 * flange when the drawn robot and the solver agree.
 *
 * Drawn in the robot's Z-up frame with the origin on the mounting face.
 */
export default function WeldUrdfRobot({
  model,
  joints,
  arcOn,
}: {
  model: BuiltinModel;
  joints: Joints;
  arcOn: boolean;
}) {
  const color = model.color ?? 0x1f4fb0;
  const robot = useLoader(
    URDFLoader as unknown as new () => THREE.Loader,
    model.url!,
    (loader) => {
      const l = loader as unknown as InstanceType<typeof URDFLoader>;
      // Visual CAD only — never load the simplified collision hulls.
      l.parseVisual = true;
      l.parseCollision = false;
      l.loadMeshCb = (path, manager, material, done) => {
        new STLLoader(manager).load(
          path,
          (geo) => {
            const mesh = new THREE.Mesh(
              geo,
              new THREE.MeshStandardMaterial({ color, metalness: 0.25, roughness: 0.6 }),
            );
            mesh.castShadow = true;
            mesh.receiveShadow = true;
            done(mesh);
          },
          undefined,
          (err) => done(undefined as unknown as THREE.Object3D, err as Error),
        );
      };
    },
  ) as unknown as URDFRobot;

  useEffect(() => {
    for (const axis of AXES) {
      const name = model.jointMap?.[axis];
      if (name) robot.setJointValue(name, THREE.MathUtils.degToRad(joints[axis]));
    }
  }, [robot, joints, model]);

  const flange = useMemo(() => {
    const { r, p } = flangePose(AXES.map((a) => joints[a]));
    return new THREE.Matrix4().set(...toMatrix4(r, p));
  }, [joints]);

  return (
    <group>
      <primitive object={robot} />
      <group position={[0, 0, L_AXIS_HEIGHT]}>
        <group matrix={flange} matrixAutoUpdate={false}>
          <WeldingTorch arcOn={arcOn} />
        </group>
      </group>
    </group>
  );
}
