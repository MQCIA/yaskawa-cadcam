// Distance from the robot arm and torch to the drawn cell.
//
// The arm and torch are capsules that enclose the MA2010 and torch meshes; the
// surroundings are boxes. Cables and the turning S-axis casting are not
// modelled, and ST1/ST2 positions are estimates (see cell.ts), so a clear
// result is no substitute for a MotoSim check.

import { apply, linkFrames, type Pose, type V3 } from "./kinematics";
import {
  AXLE_Y,
  PEDESTAL,
  PEDESTAL_FOOT,
  RAIL_LENGTH_M,
  ROBOT_BASE_Y,
  STATIONS,
  TABLE,
  partToScene,
  robotToScene,
} from "./cell";

export type LinkName = "upperArm" | "elbow" | "forearm" | "wrist" | "torch" | "nozzle";
export type ObstacleName =
  | "floor"
  | "rail"
  | "robotBase"
  | "powerSource"
  | "ST1"
  | "ST2"
  | "table"
  | "part";

export type Box = { center: V3; size: V3 };
export type Obstacle = Box & { name: ObstacleName };
type Frame = "upperArm" | "elbow" | "forearm" | "wrist" | "flange";
type Capsule = { link: LinkName; frame: Frame; a: V3; b: V3; radius: number };

/** Capsules in the link frames; `tests/clearance.test.ts` checks they enclose the meshes. */
export const CAPSULES: Capsule[] = [
  { link: "upperArm", frame: "upperArm", a: [0, -0.168, 0], b: [0, -0.168, 0.73], radius: 0.157 },
  { link: "elbow", frame: "elbow", a: [0, -0.14, 0], b: [0, 0.04, 0.05], radius: 0.217 },
  { link: "elbow", frame: "elbow", a: [0.02, 0, 0.18], b: [0.25, 0, 0.2], radius: 0.217 },
  { link: "forearm", frame: "forearm", a: [0.3, 0, 0.01], b: [1.08, 0, 0], radius: 0.134 },
  { link: "wrist", frame: "wrist", a: [0, 0, 0], b: [0.05, 0, 0], radius: 0.089 },
  { link: "torch", frame: "flange", a: [0.01, 0, 0.03], b: [0.01, 0, 0.18], radius: 0.066 },
  { link: "torch", frame: "flange", a: [0.01, 0, 0.18], b: [0.006, 0.001, 0.3], radius: 0.036 },
  // Ends short of the TCP: the tip has to be in the joint.
  { link: "nozzle", frame: "flange", a: [0.004, 0.001, 0.31], b: [-0.036, 0.001, 0.38], radius: 0.015 },
];

/** Required distance [m] of the arm and torch body from everything around them. */
export const SAFE_DISTANCE_M = 0.05;
/** The nozzle works inside the joint, on a part that lies on the table frame. */
export const NOZZLE_DISTANCE_M = { part: 0.002, table: 0.01 };
/** Beyond this distance [m] more room is no longer worth any extra motion. */
const COMFORT_DISTANCE_M = 0.6;

const box = (name: ObstacleName, lo: V3, hi: V3): Obstacle => ({
  name,
  center: lo.map((v, i) => (v + hi[i]) / 2) as V3,
  size: lo.map((v, i) => hi[i] - v) as V3,
});

/** Everything standing still while the table turns, in the scene frame. */
export function fixedObstacles(railZ: number): Obstacle[] {
  const half = RAIL_LENGTH_M / 2;
  return [
    box("floor", [-5, -0.5, -8], [5, 0, 8]),
    box("rail", [-0.7, 0, -half], [0.7, 0.3, half]),
    // Carriage plate under the power source, wider than the rail bed.
    box("rail", [-0.9, 0, railZ - 0.33], [-0.34, 0.26, railZ + 0.33]),
    // Pedestal plus the base casting of the arm.
    box("robotBase", [-0.26, 0, railZ - 0.4], [0.26, ROBOT_BASE_Y + 0.21, railZ + 0.26]),
    // Cabinet, wire feeder and gas bottle ride on the same carriage.
    box("powerSource", [-0.85, 0.26, railZ - 0.48], [-0.38, 1.24, railZ + 0.27]),
    // Wire spool on top of the feeder.
    box("powerSource", [-0.52, 1.24, railZ - 0.11], [-0.43, 1.33, railZ + 0.11]),
    ...STATIONS.flatMap(({ id, pos: [x, , z], pedestalSpan }) =>
      [-1, 1].flatMap((side) => {
        const c = z + (side * pedestalSpan) / 2;
        const inner = c - side * PEDESTAL.housingLength;
        const r = PEDESTAL.housingRadius;
        const foot = PEDESTAL_FOOT;
        return [
          box(id, [x - foot.sizeX / 2, 0, c - foot.sizeZ / 2], [x + foot.sizeX / 2, foot.height, c + foot.sizeZ / 2]),
          box(id, [x - PEDESTAL.sizeX / 2, 0, c - PEDESTAL.sizeZ / 2], [x + PEDESTAL.sizeX / 2, AXLE_Y, c + PEDESTAL.sizeZ / 2]),
          // Drive housing around the table axis.
          box(id, [x - r, AXLE_Y - r, Math.min(c, inner)], [x + r, AXLE_Y + r, Math.max(c, inner)]),
        ];
      }),
    ),
  ];
}

/** Table frame of a station at table angle zero, in the scene frame. */
export function tableObstacles(station: number): Obstacle[] {
  const { pos: [x, , z], pedestalSpan } = STATIONS[station];
  const { depth, bar, height, gap } = TABLE;
  const length = pedestalSpan - gap;
  const at = (dx: number, dz: number, sx: number, sz: number, sy = height) =>
    box("table", [x + dx - sx / 2, AXLE_Y - sy / 2, z + dz - sz / 2], [x + dx + sx / 2, AXLE_Y + sy / 2, z + dz + sz / 2]);
  return [
    at(0, 0, 0.1, pedestalSpan, 0.1),
    at(depth / 2, 0, bar, length),
    at(-depth / 2, 0, bar, length),
    at(0, length / 2, depth, bar),
    at(0, -length / 2, depth, bar),
    at(0, 0, depth, bar),
  ];
}

function pointBox(px: number, py: number, pz: number, { center: c, size: s }: Box): number {
  const x = Math.max(0, Math.abs(px - c[0]) - s[0] / 2);
  const y = Math.max(0, Math.abs(py - c[1]) - s[1] / 2);
  const z = Math.max(0, Math.abs(pz - c[2]) - s[2] / 2);
  return Math.sqrt(x * x + y * y + z * z);
}

/** Distance from a segment to a box; it is convex along the segment. */
export function segmentBox(a: V3, b: V3, target: Box): number {
  const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
  const f = (t: number) => pointBox(a[0] + d[0] * t, a[1] + d[1] * t, a[2] + d[2] * t, target);
  let lo = 0;
  let hi = 1;
  for (let i = 0; i < 14; i++) {
    const m1 = lo + (hi - lo) * 0.4;
    const m2 = lo + (hi - lo) * 0.6;
    if (f(m1) <= f(m2)) hi = m2;
    else lo = m1;
  }
  return Math.min(f(0), f(1), f((lo + hi) / 2));
}

export type Closest = { distance: number; link: LinkName; obstacle: ObstacleName };
export type Clearance = {
  /** Smallest distance to anything that does not turn with the table. */
  fixed: Closest;
  /** Smallest distance of the arm and torch body to the table and part. */
  work: Closest;
  /** Smallest distance of the nozzle to the table and part. */
  nozzle: Closest;
  /** Every required distance is kept. */
  ok: boolean;
  /** Rises as links come nearer than the comfort distance. */
  cost: number;
};

export type Surroundings = {
  railZ: number;
  station: number;
  rotateDeg: number;
  fixed: Obstacle[];
  /** Turning with the table, given at table angle zero. */
  turning: Obstacle[];
};

export function surroundings(
  station: number,
  { railZ, rotateDeg }: { railZ: number; rotateDeg: number },
  part: Box[],
): Surroundings {
  return {
    railZ,
    station,
    rotateDeg,
    fixed: fixedObstacles(railZ),
    turning: [...tableObstacles(station), ...part.map((b): Obstacle => ({ ...b, name: "part" }))],
  };
}

const place = ({ r, p }: Pose, v: V3): V3 => {
  const w = apply(r, v);
  return [w[0] + p[0], w[1] + p[1], w[2] + p[2]];
};

/** Distances of the arm and torch at joint angles `qDeg`. */
export function measureClearance(qDeg: number[], env: Surroundings): Clearance {
  const frames = linkFrames(qDeg);
  const out: Clearance = {
    fixed: { distance: Infinity, link: "torch", obstacle: "floor" },
    work: { distance: Infinity, link: "torch", obstacle: "table" },
    nozzle: { distance: Infinity, link: "nozzle", obstacle: "part" },
    ok: true,
    cost: 0,
  };
  const check = (c: Capsule, a: V3, b: V3, obstacles: Obstacle[], group: "fixed" | "work") => {
    let nearest = Infinity;
    const mid = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2, (a[2] + b[2]) / 2];
    const reach = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) / 2 + c.radius;
    for (const o of obstacles) {
      // The upper arm is bolted above the base; its far end is covered by the elbow.
      if (c.link === "upperArm" && o.name === "robotBase") continue;
      const atLeast = pointBox(mid[0], mid[1], mid[2], o) - reach;
      if (atLeast >= nearest && atLeast >= SAFE_DISTANCE_M) continue;
      const distance = segmentBox(a, b, o) - c.radius;
      const inJoint = c.link === "nozzle" && group === "work";
      const required = inJoint ? NOZZLE_DISTANCE_M[o.name as "part" | "table"] : SAFE_DISTANCE_M;
      if (distance < required) out.ok = false;
      const key = inJoint ? "nozzle" : group;
      if (distance < out[key].distance) out[key] = { distance, link: c.link, obstacle: o.name };
      // The seam fixes how near the nozzle comes, so it must not steer the plan.
      if (!inJoint) nearest = Math.min(nearest, distance);
    }
    if (nearest < COMFORT_DISTANCE_M) out.cost += (1 - nearest / COMFORT_DISTANCE_M) ** 2;
  };
  for (const c of CAPSULES) {
    const a = robotToScene(place(frames[c.frame], c.a), env.railZ);
    const b = robotToScene(place(frames[c.frame], c.b), env.railZ);
    check(c, a, b, env.fixed, "fixed");
    check(
      c,
      partToScene(a, env.station, -env.rotateDeg),
      partToScene(b, env.station, -env.rotateDeg),
      env.turning,
      "work",
    );
  }
  return out;
}
