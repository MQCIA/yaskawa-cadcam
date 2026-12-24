import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import test from "node:test";
import {
  DEFAULT_SEED_DEG,
  flangePose,
  forwardKinematics,
  ikAll,
  LIMITS_DEG,
  matrixToRpy,
  maxStep,
  type V3,
} from "../lib/kinematics";
import { nearestStation, partToScene, RAIL_RANGE, robotToScene } from "../lib/cell";
import {
  buildDemoProgram,
  generateJbi,
  jointsAt,
  optimizeSequence,
  sampleProgram,
  solveProgram,
  weldFraction,
} from "../lib/weldProgram";

const near = (a: number[], b: number[], tol: number) =>
  a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) <= tol, `${a} != ${b}`));

// Produced by backend/app/kinematics_engine.py (forward_kinematics).
const REFERENCE: [number[], V3, V3][] = [
  [
    [0, 0, 0, 0, 0, 0],
    [1.747702, -0.001052, 0.90572],
    [171.268603, -46.937367, 7.372833],
  ],
  [
    [30, 20, -40, 50, -60, 70],
    [1.079501, 0.1823, -0.459684],
    [-108.990689, 58.745091, -158.368063],
  ],
  [DEFAULT_SEED_DEG, [-0.000198, 1.249023, -0.197102], [140.526964, -2.152436, -177.540186]],
];

test("forward kinematics agrees with the backend", () => {
  for (const [q, p, rpy] of REFERENCE) {
    const pose = forwardKinematics(q);
    near(pose.p, p, 2e-6);
    near(matrixToRpy(pose.r), rpy, 2e-4);
  }
});

test("inverse kinematics recovers random in-limit poses", () => {
  let s = 1;
  const rnd = () => (s = (s * 48271) % 2147483647) / 2147483647;
  for (let n = 0; n < 500; n++) {
    const q = LIMITS_DEG.map(([lo, hi]) => lo + (hi - lo) * rnd());
    const pose = forwardKinematics(q);
    const sols = ikAll(pose, q);
    assert.ok(sols.some((x) => maxStep(x, q) < 1e-5), `lost ${q}`);
    for (const x of sols) near(forwardKinematics(x).p, pose.p, 1e-9);
  }
});

/** Minimal URDF chain: the drawn robot must move exactly like the solver. */
function urdfFlange(file: string, qDeg: number[]): V3 {
  const xml = readFileSync(new URL(file, import.meta.url), "utf8");
  const nums = (t: string | undefined) => (t ?? "0 0 0").trim().split(/\s+/).map(Number) as V3;
  const joints = [...xml.matchAll(/<joint name="([^"]+)" type="(\w+)">([\s\S]*?)<\/joint>/g)].map(
    ([, name, type, body]) => ({
      name,
      type,
      xyz: nums(/xyz="([^"]+)"[^>]*rpy|rpy="[^"]*"\s+xyz="([^"]+)"/.exec(body)?.[1]),
      rpy: nums(/rpy="([^"]+)"/.exec(body)?.[1]),
      axis: nums(/<axis xyz="([^"]+)"/.exec(body)?.[1]),
    }),
  );
  const rot = ([x, y, z]: V3, a: number) => {
    const [c, s, v] = [Math.cos(a), Math.sin(a), 1 - Math.cos(a)];
    return [
      [c + x * x * v, x * y * v - z * s, x * z * v + y * s],
      [y * x * v + z * s, c + y * y * v, y * z * v - x * s],
      [z * x * v - y * s, z * y * v + x * s, c + z * z * v],
    ];
  };
  const mm = (a: number[][], b: number[][]) =>
    a.map((r) => [0, 1, 2].map((j) => r[0] * b[0][j] + r[1] * b[1][j] + r[2] * b[2][j]));
  let r = rot([0, 0, 1], 0);
  let p: V3 = [0, 0, -0.505];
  const move = (v: V3) => {
    p = p.map((c, i) => c + r[i][0] * v[0] + r[i][1] * v[1] + r[i][2] * v[2]) as V3;
  };
  joints
    .filter((j) => /^joint_\d_\w$/.test(j.name))
    .forEach((j, i) => {
      move(j.xyz);
      r = mm(r, mm(rot([0, 0, 1], j.rpy[2]), mm(rot([0, 1, 0], j.rpy[1]), rot([1, 0, 0], j.rpy[0]))));
      r = mm(r, rot(j.axis, (qDeg[i] * Math.PI) / 180));
    });
  move(joints.find((j) => j.name === "joint_6_t-tool0" && j.type === "fixed")?.xyz ?? [0, 0, 0]);
  return p;
}

test("URDF models share the solver's joint signs and link lengths", () => {
  for (const file of ["ma2010/ma2010.urdf", "ar2010/ar2010.urdf"]) {
    for (const [q] of REFERENCE) {
      near(urdfFlange(`../public/models/${file}`, q), flangePose(q).p, 1e-4);
    }
  }
});

const CELL = { railZ: 2.2, rotateDeg: 0 };

test("demo program is reachable, clear and away from singularities", () => {
  const prog = buildDemoProgram();
  const sol = solveProgram(prog, CELL);
  assert.deepEqual(sol.unreachable, []);
  assert.ok(sol.tcpClear);
  assert.ok(sol.singularitySafe);
  // 440 mm at 5 mm/s.
  assert.ok(Math.abs(prog.cycleSec - 88) < 15, `${prog.cycleSec}`);
});

for (const rotateDeg of [0, 20, -20]) {
  for (const railZ of [1.9, 2.2, 2.5]) {
    test(`torch tip stays on the seam: table ${rotateDeg} deg, rail ${railZ} m`, () => {
      const prog = buildDemoProgram();
      const cell = { railZ, rotateDeg };
      const sol = solveProgram(prog, cell);
      assert.deepEqual(sol.unreachable, []);
      const st = nearestStation(prog.mount);
      let prev: number[] | null = null;
      for (let k = 0; k <= 400; k++) {
        const q = jointsAt(prog, sol, k / 400);
        assert.ok(q);
        const want = partToScene(sampleProgram(prog, k / 400).pos, st, rotateDeg);
        near(robotToScene(forwardKinematics(q).p, railZ), want, 1e-6);
        if (prev) assert.ok(maxStep(q, prev) < 25, `jump at ${k}`);
        prev = q;
      }
    });
  }
}

test("unreachable points are named and block the export", () => {
  const prog = buildDemoProgram();
  const cell = { railZ: RAIL_RANGE[0], rotateDeg: 0 };
  const sol = solveProgram(prog, cell);
  assert.equal(
    sol.unreachable.length,
    prog.waypoints.filter((w) => w.kind !== "sense").length,
  );
  assert.throws(() => generateJbi(prog, sol, cell), /Unreachable: P001/);
});

test("touch points that are not exported cannot block or change the job", () => {
  const now = new Date(0);
  const prog = buildDemoProgram();
  const far = {
    ...prog,
    waypoints: prog.waypoints.map((w) => (w.kind === "sense" ? { ...w, pos: [9, 9, 9] as V3 } : w)),
  };
  const sol = solveProgram(far, CELL);
  assert.deepEqual(sol.unreachable, []);
  assert.ok(sol.tcpClear && sol.singularitySafe);
  assert.equal(sol.joints[1], null);
  assert.equal(
    generateJbi(far, sol, CELL, { now }),
    generateJbi(prog, solveProgram(prog, CELL), CELL, { now }),
  );
});

test("job follows the controller format and matches the simulated joints", () => {
  const prog = buildDemoProgram();
  const cell = { railZ: 2.2, rotateDeg: 10 };
  const sol = solveProgram(prog, cell);
  const jbi = generateJbi(prog, sol, cell);
  assert.match(jbi, /^[\x20-\x7e\r\n]+$/);
  assert.equal(jbi.replaceAll("\r\n", "").includes("\n"), false);
  assert.ok(!jbi.split("//INST")[0].includes("'"));
  assert.ok(!jbi.includes("MOVS"));

  const lines = jbi.split("\r\n");
  assert.ok(lines.includes("BC00000=927796")); // (3625 + 2200) mm * 159.278
  assert.ok(lines.includes("EC00000=19342,0"));
  assert.ok(lines.includes("///GROUP2 ST1"));

  const c1 = lines.find((l) => l.startsWith("C00001="))!.slice(7).split(",").map(Number);
  const start = prog.waypoints.findIndex((w) => w.tag === "ARCON");
  const deg = c1.map((p, i) => p / [1341.3833, 1907.6768, 1592.8945, 1022.8667, 980.2444, 454.7571][i]);
  near(deg, sol.joints[start]!, 2e-3);

  const inst = lines.slice(lines.indexOf("NOP"));
  const on = inst.indexOf("ARCON");
  assert.ok(inst.slice(0, on).some((l) => l.startsWith("MOVL C00001")));
  assert.ok(inst.slice(on).some((l) => l.startsWith("MOVL C00002")));
  assert.ok(inst.indexOf("ARCOF") > on);
});

test("weld fraction ignores approach and sense moves", () => {
  const prog = buildDemoProgram();
  const start = prog.waypoints.findIndex((w) => w.tag === "ARCON");
  const t0 = prog.segDurations.slice(0, start).reduce((a, b) => a + b, 0);
  assert.equal(weldFraction(prog, t0), 0);
  assert.ok(Math.abs(weldFraction(prog, t0 + 44) - 0.5) < 1e-6);
});

test("reversing a seam keeps the order of speeds and tags", () => {
  const prog = buildDemoProgram();
  const end = prog.seam[prog.seam.length - 1];
  prog.waypoints[0] = { ...prog.waypoints[0], pos: [end[0], end[1] + 0.1, end[2] + 0.1] };
  const out = optimizeSequence(prog);
  const weld = out.waypoints.filter((w) => w.kind === "weld");
  assert.deepEqual(weld[0].pos, end);
  assert.equal(weld[0].tag, "ARCON");
  assert.equal(weld[0].speed, 50);
  assert.equal(weld[weld.length - 1].tag, "ARCOF");

  // Touch points move to the new start, on the seam side of it; the retract to the new end.
  const sense = out.waypoints.filter((w) => w.kind === "sense");
  assert.equal(sense.length, 2);
  near(sense[1].pos, [end[0] - 0.03, end[1] + 0.04, end[2]], 1e-9);
  const last = out.waypoints[out.waypoints.length - 1];
  near(last.pos, [prog.seam[0][0], prog.seam[0][1] + 0.1, prog.seam[0][2] + 0.1], 1e-9);
  assert.deepEqual(solveProgram(out, CELL).unreachable, []);
});
