// Chooses the torch roll and arm configuration at every point of a path.
//
// Turning the torch about its own axis leaves the wire on the seam at the same
// angle, but swings the bent neck and so moves the wrist. That freedom is used
// to keep the arm away from its surroundings first, and then to let the wrist
// (R, B, T) do the moving instead of the arm (S, L, U).
//
// The travel angle is held, as in every taught straight weld (it varies by at
// most 1 deg). Letting it lean by 10 deg saved under 10% of the arm motion.

import { DEFAULT_SEED_DEG, ikAll, LIMITS_DEG, maxStep, type Pose } from "./kinematics";

/** Cost of moving each axis: carrying the arm is dear, turning the torch is cheap. */
const AXIS_WEIGHT = [20, 20, 20, 2, 1, 1];
/** Largest step of one joint between neighbouring points [deg]. */
export const MAX_JOINT_STEP_DEG = 45;
/** Below this B angle [deg] R and T line up and the wrist is singular. */
export const MIN_WRIST_BEND_DEG = 5;

const CLEARANCE_WEIGHT = 4000;
const FORBIDDEN = 1e6;

export type PlannedPath = {
  /** Joint angles per point, null where the point is out of reach. */
  joints: (number[] | null)[];
  /** Torch roll per point [deg]. */
  rolls: number[];
  cost: number;
};

export type PlanOptions = { rollStep?: number; refine?: boolean };

type Node = { q: number[]; roll: number; cost: number };

function moveCost(a: number[], b: number[]): number {
  let cost = 0;
  let step = 0;
  for (let i = 0; i < 6; i++) {
    const d = b[i] - a[i];
    cost += AXIS_WEIGHT[i] * d * d;
    step = Math.max(step, Math.abs(d));
  }
  // The wrist can only change sides through its singular pose.
  return step > MAX_JOINT_STEP_DEG || a[4] * b[4] < 0 ? cost + FORBIDDEN : cost;
}

/** Every solution, with T also one full turn away where its limits allow it. */
function configurations(pose: Pose): number[][] {
  return ikAll(pose, DEFAULT_SEED_DEG).flatMap((q) => {
    const turned = [-360, 360]
      .map((d) => q[5] + d)
      .filter((t) => t >= LIMITS_DEG[5][0] && t <= LIMITS_DEG[5][1]);
    return [q, ...turned.map((t) => [...q.slice(0, 5), t])];
  });
}

/** Cheapest chain through the layers; layers without nodes are skipped. */
function shortestChain(layers: Node[][]): { chain: (Node | null)[]; cost: number } {
  const used = layers.map((_, i) => i).filter((i) => layers[i].length);
  const from: number[][] = [];
  let total: number[] = [];
  used.forEach((layer, k) => {
    const nodes = layers[layer];
    if (!k) {
      total = nodes.map((n) => n.cost);
      from.push([]);
      return;
    }
    const prev = layers[used[k - 1]];
    const back: number[] = [];
    const next = nodes.map((n, j) => {
      let best = Infinity;
      for (let i = 0; i < prev.length; i++) {
        if (total[i] >= best) continue;
        const c = total[i] + moveCost(prev[i].q, n.q);
        if (c < best) {
          best = c;
          back[j] = i;
        }
      }
      return best + n.cost;
    });
    total = next;
    from.push(back);
  });
  const chain: (Node | null)[] = layers.map(() => null);
  if (!used.length) return { chain, cost: 0 };
  const cost = Math.min(...total);
  let j = total.indexOf(cost);
  for (let k = used.length - 1; k >= 0; k--) {
    chain[used[k]] = layers[used[k]][j];
    j = from[k][j];
  }
  return { chain, cost };
}

/**
 * Plan `count` points. `poseAt` gives the TCP pose for a torch roll;
 * `clearanceAt` rates the surroundings at a set of joint angles.
 */
export function planPath(
  count: number,
  poseAt: (index: number, rollDeg: number) => Pose,
  clearanceAt: (qDeg: number[]) => { ok: boolean; cost: number },
  { rollStep = 10, refine = true }: PlanOptions = {},
): PlannedPath {
  const nodes = (i: number, roll: number): Node[] =>
    configurations(poseAt(i, roll)).map((q) => {
      const { ok, cost } = clearanceAt(q);
      const singular = Math.abs(q[4]) <= MIN_WRIST_BEND_DEG;
      return {
        q,
        roll,
        cost:
          cost * CLEARANCE_WEIGHT +
          (ok ? 0 : FORBIDDEN) +
          (singular ? FORBIDDEN : 0),
      };
    });
  const points = Array.from({ length: count }, (_, i) => i);
  const rolls = Array.from({ length: Math.round(360 / rollStep) }, (_, i) => i * rollStep);

  let { chain, cost } = shortestChain(points.map((i) => rolls.flatMap((roll) => nodes(i, roll))));
  if (refine) {
    for (const scale of [0.5, 0.25, 0.125]) {
      ({ chain, cost } = shortestChain(
        points.map((i) => {
          const c = chain[i];
          if (!c) return [];
          return [-2, -1, 0, 1, 2].flatMap((k) =>
            nodes(i, c.roll + k * scale * rollStep).filter(
              (n) => maxStep(n.q, c.q) < MAX_JOINT_STEP_DEG,
            ),
          );
        }),
      ));
    }
  }

  let roll = chain.find(Boolean)?.roll ?? 0;
  return {
    joints: chain.map((c) => c?.q ?? null),
    rolls: chain.map((c) => (roll = c?.roll ?? roll)),
    cost,
  };
}
