// Scene layout of the production cell and the scene <-> robot frame mapping.
//
// Scene: Y up, rail along Z, stations on +X, metres. The robot frame (see
// kinematics.ts) has X = scene Z, Y = scene X, Z = scene Y.
//
// Rail scale and the robot are exact. Station positions and heights are
// ESTIMATES from where the taught ST1/ST2 welds lie; the controller holds no
// calibration block for these two stations. Measure them before trusting a job.

import type { M3, V3 } from "./kinematics";

/** Top of the pedestal the robot stands on. Puts taught ST1 welds at table height. */
export const ROBOT_BASE_Y = 0.66;
/** Mounting face -> L axis (robot frame origin). */
export const L_AXIS_HEIGHT = 0.505;
const ORIGIN_Y = ROBOT_BASE_Y + L_AXIS_HEIGHT;

/** Rail position (cell X, mm) shown at scene Z = 0. */
const RAIL_CENTRE_MM = 3625;
export const RAIL_LENGTH_M = 6.6;
/** BC# range used by the production jobs, as scene Z [m]. */
export const RAIL_RANGE: [number, number] = [-2.84, 3.09];
export const railToCellMm = (railZ: number) => RAIL_CENTRE_MM + railZ * 1000;

/** Height of the table rotation axis; it runs along the rail. */
export const AXLE_Y = 0.95;
export const STATIONS: { id: string; pos: V3 }[] = [
  { id: "ST1", pos: [1.4, 0, 2.2] },
  { id: "ST2", pos: [1.7, 0, -1.9] },
];
/** Pedestal footprint and spacing, as drawn by H1000dPositioner. */
export const PEDESTAL = { offsetZ: 0.85, sizeX: 0.6, sizeZ: 0.34 };

export function nearestStation(mount: V3): number {
  let best = 0;
  STATIONS.forEach(({ pos }, i) => {
    const d = (p: V3) => Math.hypot(p[0] - mount[0], p[2] - mount[2]);
    if (d(pos) < d(STATIONS[best].pos)) best = i;
  });
  return best;
}

export const partPivot = (station: number): V3 => [
  STATIONS[station].pos[0],
  AXLE_Y,
  STATIONS[station].pos[2],
];

/** Scene rotation about Z of a part clamped to a table turned by `rotateDeg`. */
export const partRotation = (rotateDeg: number) => (-rotateDeg * Math.PI) / 180;

const turnZ = ([x, y, z]: V3, a: number): V3 => [
  x * Math.cos(a) - y * Math.sin(a),
  x * Math.sin(a) + y * Math.cos(a),
  z,
];

/** Point fixed to the part (drawn at table angle 0) -> scene. */
export function partToScene(p: V3, station: number, rotateDeg: number): V3 {
  const c = partPivot(station);
  const r = turnZ([p[0] - c[0], p[1] - c[1], p[2] - c[2]], partRotation(rotateDeg));
  return [r[0] + c[0], r[1] + c[1], r[2] + c[2]];
}
export const partDirToScene = (d: V3, rotateDeg: number): V3 => turnZ(d, partRotation(rotateDeg));

export const sceneToRobot = (p: V3, railZ: number): V3 => [p[2] - railZ, p[0], p[1] - ORIGIN_Y];
export const robotToScene = (p: V3, railZ: number): V3 => [p[1], p[2] + ORIGIN_Y, p[0] + railZ];
export const sceneDirToRobot = (d: V3): V3 => [d[2], d[0], d[1]];

/** 4x4 row-major elements for THREE.Matrix4.set(). */
export const toMatrix4 = (r: M3, p: V3) =>
  [...r[0], p[0], ...r[1], p[1], ...r[2], p[2], 0, 0, 0, 1] as const;
