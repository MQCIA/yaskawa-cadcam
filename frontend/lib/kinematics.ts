// Closed-form kinematics of the MA2010 with the production TOOL 0 torch.
// Mirror of backend/app/kinematics_engine.py; both test suites share the same
// reference poses. Robot frame: metres, origin on the S axis at L-axis height,
// X along the rail, Y towards ST1/ST2, Z up. Joint signs are the controller's.

export type V3 = [number, number, number];
/** Row-major 3x3 rotation matrix. */
export type M3 = [V3, V3, V3];
export type Pose = { r: M3; p: V3 };

const RAD = Math.PI / 180;

/** Link lengths, RC.PRM RC1G[1,3,5,8,12]. */
export const LINKS = { a1: 0.15, a2: 0.76, a3: 0.2, d4: 1.082, d6: 0.1 };

/** S,L,U,R,B,T limits [deg]. */
export const LIMITS_DEG: [number, number][] = [
  [-180, 180],
  [-105, 155],
  [-86, 160],
  [-150, 150],
  [-135, 90],
  [-210, 210],
];

/** TOOL.CND //TOOL 0 in the flange frame. */
export const TOOL0_TCP_M: V3 = [-0.05428, 0.001052, 0.415702];
const TOOL0_RPY_DEG: V3 = [1.3119, -42.6215, -6.8387];

/** 000.JBI C00001, a taught weld start on ST1. */
export const DEFAULT_SEED_DEG = [71.5441, 0.8859, -45.8147, -75.1115, -58.4109, 172.0853];

export const mul = (a: M3, b: M3): M3 =>
  a.map((row) => [0, 1, 2].map((j) => row[0] * b[0][j] + row[1] * b[1][j] + row[2] * b[2][j])) as M3;
export const apply = (m: M3, v: V3): V3 =>
  m.map((row) => row[0] * v[0] + row[1] * v[1] + row[2] * v[2]) as V3;
const transpose = (m: M3): M3 => [0, 1, 2].map((i) => [m[0][i], m[1][i], m[2][i]]) as M3;
const add = (a: V3, b: V3): V3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: V3, b: V3): V3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const cross = (a: V3, b: V3): V3 => [
  a[1] * b[2] - a[2] * b[1],
  a[2] * b[0] - a[0] * b[2],
  a[0] * b[1] - a[1] * b[0],
];
const unit = (a: V3): V3 => {
  const l = Math.hypot(...a);
  return [a[0] / l, a[1] / l, a[2] / l];
};

const rx = (t: number): M3 => {
  const [c, s] = [Math.cos(t), Math.sin(t)];
  return [[1, 0, 0], [0, c, -s], [0, s, c]];
};
const ry = (t: number): M3 => {
  const [c, s] = [Math.cos(t), Math.sin(t)];
  return [[c, 0, s], [0, 1, 0], [-s, 0, c]];
};
const rz = (t: number): M3 => {
  const [c, s] = [Math.cos(t), Math.sin(t)];
  return [[c, -s, 0], [s, c, 0], [0, 0, 1]];
};

/** Motoman Rx,Ry,Rz [deg] about fixed axes. */
export const rpyToMatrix = (x: number, y: number, z: number): M3 =>
  mul(rz(z * RAD), mul(ry(y * RAD), rx(x * RAD)));

export function matrixToRpy(r: M3): V3 {
  const y = Math.atan2(-r[2][0], Math.hypot(r[0][0], r[1][0]));
  if (Math.abs(Math.cos(y)) < 1e-9) return [Math.atan2(-r[1][2], r[1][1]) / RAD, y / RAD, 0];
  return [Math.atan2(r[2][1], r[2][2]) / RAD, y / RAD, Math.atan2(r[1][0], r[0][0]) / RAD];
}

const FLANGE = rpyToMatrix(180, -90, 0);
const TOOL_R = rpyToMatrix(...TOOL0_RPY_DEG);
const { a1, a2, a3, d4, d6 } = LINKS;

/** Flange pose (Z out of the flange) in the robot frame. */
export function flangePose(qDeg: number[]): Pose {
  const [q1, q2, q3, q4, q5, q6] = qDeg.map((v) => v * RAD);
  const r1 = rz(q1);
  const r3 = mul(r1, ry(q2 - q3));
  const shoulder = apply(r1, add([a1, 0, 0], apply(ry(q2), [0, 0, a2])));
  const wrist = add(shoulder, apply(r3, [d4, 0, a3]));
  const r6 = mul(mul(mul(r3, rx(-q4)), ry(-q5)), rx(-q6));
  return { r: mul(r6, FLANGE), p: add(wrist, apply(r6, [d6, 0, 0])) };
}

/** TOOL 0 TCP pose in the robot frame. */
export function forwardKinematics(qDeg: number[]): Pose {
  const f = flangePose(qDeg);
  return { r: mul(f.r, TOOL_R), p: add(f.p, apply(f.r, TOOL0_TCP_M)) };
}

function nearestTurn(deg: number, ref: number, [lo, hi]: [number, number]): number | null {
  let best: number | null = null;
  for (let k = -2; k <= 2; k++) {
    const a = deg + 360 * k;
    if (a < lo - 1e-6 || a > hi + 1e-6) continue;
    if (best === null || Math.abs(a - ref) < Math.abs(best - ref)) best = a;
  }
  return best;
}

/** Every in-limit joint solution for a TCP pose (at most eight). */
export function ikAll({ r, p }: Pose, ref: number[]): number[][] {
  const flangeR = mul(r, transpose(TOOL_R));
  const r6 = mul(flangeR, transpose(FLANGE));
  const w = sub(sub(p, apply(flangeR, TOOL0_TCP_M)), apply(r6, [d6, 0, 0]));
  const forearm = Math.hypot(d4, a3);
  const forearmAngle = Math.atan2(a3, d4);
  const radius = Math.hypot(w[0], w[1]);
  const heading = radius > 1e-6 ? Math.atan2(w[1], w[0]) : ref[0] * RAD;

  const out: number[][] = [];
  for (const [q1, rad] of [[heading, radius], [heading + Math.PI, -radius]]) {
    const x = rad - a1;
    const z = w[2];
    const cosElbow = (x * x + z * z - a2 * a2 - forearm * forearm) / (2 * a2 * forearm);
    if (Math.abs(cosElbow) > 1) continue;
    for (const elbow of [Math.acos(cosElbow), -Math.acos(cosElbow)]) {
      const upper =
        Math.atan2(z, x) - Math.atan2(forearm * Math.sin(elbow), a2 + forearm * Math.cos(elbow));
      const q2 = Math.PI / 2 - upper;
      const pitch = forearmAngle - (upper + elbow);
      const m = mul(transpose(mul(rz(q1), ry(pitch))), r6);
      const bend = Math.acos(Math.max(-1, Math.min(1, m[0][0])));
      let wrists: V3[];
      if (Math.sin(bend) < 1e-6) {
        // R and T are collinear: keep R at the reference, put the rest on T.
        const a = -ref[3] * RAD;
        const rest = mul(rx(-a), m);
        wrists = [[a, bend, Math.atan2(-rest[1][2], rest[1][1])]];
      } else {
        const a = Math.atan2(m[1][0], -m[2][0]);
        const c = Math.atan2(m[0][1], m[0][2]);
        wrists = [[a, bend, c], [a + Math.PI, -bend, c + Math.PI]];
      }
      for (const [a, b, c] of wrists) {
        const sol = [q1, q2, q2 - pitch, -a, -b, -c].map((v, i) =>
          nearestTurn(v / RAD, ref[i], LIMITS_DEG[i]),
        );
        if (sol.every((v) => v !== null)) out.push(sol as number[]);
      }
    }
  }
  return out;
}

export const maxStep = (a: number[], b: number[]) =>
  Math.max(...a.map((v, i) => Math.abs(v - b[i])));

/** The solution closest to `prev`, or null when the pose is out of reach. */
export function ikNear(pose: Pose, prev: number[]): number[] | null {
  let best: number[] | null = null;
  for (const q of ikAll(pose, prev)) {
    if (!best || maxStep(q, prev) < maxStep(best, prev)) best = q;
  }
  return best;
}

/**
 * Tool orientation for a torch pointing along `dir`, turned by `rollDeg` about
 * the torch axis. `ref` fixes the zero roll and must not be parallel to `dir`.
 */
export function torchRotation(dir: V3, rollDeg: number, ref: V3): M3 {
  const z = unit(dir);
  const y = unit(cross(z, ref));
  const x = cross(y, z);
  return mul(transpose([x, y, z]), rz(rollDeg * RAD));
}

export type PathSolution = { joints: (number[] | null)[]; rollDeg: number };

/**
 * Solve an ordered path in one continuous arm configuration, choosing a single
 * constant torch roll. Ranks by unreachable points, then largest joint jump,
 * then distance from `seed`.
 */
export function solvePath(
  poseAt: (index: number, rollDeg: number) => Pose,
  count: number,
  seed: number[] = DEFAULT_SEED_DEG,
): PathSolution {
  let best: PathSolution = { joints: Array(count).fill(null), rollDeg: 0 };
  let bestScore = [count, 0, Infinity];
  for (let rollDeg = 0; rollDeg < 360; rollDeg += 10) {
    const poses = Array.from({ length: count }, (_, i) => poseAt(i, rollDeg));
    let start = 0;
    let firsts: number[][] = [];
    while (start < count && !(firsts = ikAll(poses[start], seed)).length) start++;
    for (const first of firsts) {
      const joints: (number[] | null)[] = [...Array(start).fill(null), first];
      let prev = first;
      let jump = 0;
      for (let i = start + 1; i < count; i++) {
        const q = ikNear(poses[i], prev);
        joints.push(q);
        if (q) {
          jump = Math.max(jump, maxStep(q, prev));
          prev = q;
        }
      }
      const missing = joints.filter((q) => !q).length;
      const score = [missing, Math.round(jump), maxStep(first, seed)];
      const k = score.findIndex((v, i) => v !== bestScore[i]);
      if (k >= 0 && score[k] < bestScore[k]) {
        best = { joints, rollDeg };
        bestScore = score;
      }
    }
  }
  return best;
}
