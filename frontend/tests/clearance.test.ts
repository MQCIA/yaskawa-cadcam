import assert from "node:assert/strict";
import { readdirSync, readFileSync } from "node:fs";
import test from "node:test";
import {
  CAPSULES,
  fixedObstacles,
  NOZZLE_DISTANCE_M,
  measureClearance,
  SAFE_DISTANCE_M,
  segmentBox,
  surroundings,
} from "../lib/clearance";
import { RAIL_RANGE, STATIONS } from "../lib/cell";
import { TOOL0_TCP_M, type V3 } from "../lib/kinematics";
import {
  bestRail,
  buildDemoProgram,
  CELL_PULSE,
  jointsAt,
  sampleProgram,
  solveProgram,
} from "../lib/weldProgram";

const here = (path: string) => new URL(path, import.meta.url);

function stlVertices(path: string): V3[] {
  const buf = readFileSync(here(path));
  const out: V3[] = [];
  for (let i = 0; i < buf.readUInt32LE(80); i++) {
    for (let v = 0; v < 3; v++) {
      const at = 84 + i * 50 + 12 + v * 12;
      out.push([buf.readFloatLE(at), buf.readFloatLE(at + 4), buf.readFloatLE(at + 8)]);
    }
  }
  return out;
}

const point = (p: V3) => ({ center: p, size: [0, 0, 0] as V3 });

test("distance from a segment to a box", () => {
  const box = { center: [0, 0, 0] as V3, size: [2, 2, 2] as V3 };
  assert.ok(Math.abs(segmentBox([-3, 2, 0], [3, 2, 0], box) - 1) < 1e-3);
  assert.ok(Math.abs(segmentBox([2, 0, 0], [5, 0, 0], box) - 1) < 1e-3);
  assert.equal(segmentBox([-3, 0, 0], [3, 0, 0], box), 0);
});

test("capsules enclose the robot and torch meshes", () => {
  const flip = ([x, y, z]: V3): V3 => {
    // Same placement as WeldingTorch.tsx: half a turn, then tip onto the TCP.
    const tip = [-0.0645, 0, 0.3525];
    return [-x / 1000, -y / 1000, z / 1000].map((v, i) => v + TOOL0_TCP_M[i] - tip[i]) as V3;
  };
  const meshes: [string, V3[], string[]][] = [
    ["upper arm", stlVertices("../public/models/ma2010/visual/link_2_l.stl"), ["upperArm"]],
    ["elbow", stlVertices("../public/models/ma2010/visual/link_3_u.stl"), ["elbow"]],
    ["forearm", stlVertices("../public/models/ma2010/visual/link_4_r.stl"), ["forearm"]],
    ["wrist", stlVertices("../public/models/ma2010/visual/link_5_b.stl"), ["wrist"]],
    [
      "torch",
      // The wire end beyond the nozzle is left out on purpose.
      stlVertices("../public/models/torch_esab/rm62_36deg.stl").map(flip).filter((p) => p[2] < 0.385),
      ["torch", "nozzle"],
    ],
  ];
  for (const [name, vertices, links] of meshes) {
    const capsules = CAPSULES.filter((c) => links.includes(c.link));
    let worst = -Infinity;
    for (const v of vertices) {
      worst = Math.max(worst, Math.min(...capsules.map((c) => segmentBox(c.a, c.b, point(v)) - c.radius)));
    }
    assert.ok(worst < 0.003, `${name} sticks out by ${worst}`);
  }
});

test("obstacles enclose the drawn rail, carriage, wire spool and pedestal feet", () => {
  const railZ = 0.4;
  const boxes = fixedObstacles(railZ).filter((o) => o.name !== "floor");
  const inside = (p: V3) => boxes.some((o) => segmentBox(p, p, o) === 0);
  // Mesh placement and dimensions as in RobotTrack, WeldPowerSource and H1000dPositioner.
  for (const [file, y, z] of [["base_link_3150", 1009, 0], ["carriage_link", -566, railZ]] as const) {
    for (const v of stlVertices(`../public/models/tsl600/visual/${file}.stl`)) {
      const p: V3 = [-(v[0] + 808) / 1000, (v[2] + 243) / 1000, (v[1] + y) / 1000 + z];
      assert.ok(inside([p[0], Math.max(0, p[1]), p[2]]), `${file} ${p}`);
    }
  }
  assert.ok(inside([-0.895, 0.25, railZ + 0.325]), "carriage plate");
  assert.ok(inside([-0.477, 1.319, railZ]), "wire spool");
  for (const { pos: [x, , z], pedestalSpan } of STATIONS) {
    for (const side of [-1, 1]) {
      const c = z + (side * pedestalSpan) / 2;
      assert.ok(inside([x - 0.425, 0.12, c + 0.25]) && inside([x + 0.425, 0.12, c - 0.25]), "foot");
    }
  }
});

test("the nozzle distance to the table is required and reported", () => {
  const prog = buildDemoProgram();
  const cell = { railZ: 2.37, rotateDeg: 0 };
  const sol = solveProgram(prog, cell);
  const { nozzle, work } = sol.nearest!;
  assert.ok(nozzle.distance >= NOZZLE_DISTANCE_M.part && nozzle.distance < work.distance);
  // Mid-seam the nozzle is above the table axle; raise the table by 5 mm.
  const q = sol.joints[prog.waypoints.findIndex((w) => w.kind === "weld") + 6]!;
  const env = surroundings(0, cell, []);
  assert.equal(measureClearance(q, env).ok, true);
  const raised = env.turning.map((o) => ({ ...o, center: [o.center[0], o.center[1] + 0.005, o.center[2]] as V3 }));
  const near = measureClearance(q, { ...env, turning: raised });
  assert.ok(near.nozzle.distance > NOZZLE_DISTANCE_M.part && near.nozzle.distance < NOZZLE_DISTANCE_M.table);
  assert.equal(near.ok, false);
});

test("taught ST1/ST2 poses do not touch the drawn pedestals", () => {
  const dir = here("../../backend/tests/fixtures/robot-cell/");
  let poses = 0;
  for (const file of readdirSync(dir).filter((f) => f.endsWith(".JBI"))) {
    const text = readFileSync(new URL(encodeURIComponent(file), dir), "latin1");
    const station = /GROUP2 ST([12])/.exec(text)?.[1];
    if (!station) continue;
    const rows = (re: RegExp) => [...text.matchAll(re)].map((m) => m[1].split(",").map(Number));
    const rail = rows(/^BC\d+=(.*?)\r?$/gm);
    rows(/^C\d+=(.*?)\r?$/gm).forEach((pulses, i) => {
      const railZ = rail[i][0] / CELL_PULSE.railPerMm / 1000 - 3.625;
      const env = {
        ...surroundings(Number(station) - 1, { railZ, rotateDeg: 0 }, []),
        fixed: fixedObstacles(railZ).filter((o) => o.name.startsWith("ST")),
      };
      const q = pulses.map((p, k) => p / CELL_PULSE.robotPerDeg[k]);
      const { distance, link, obstacle } = measureClearance(q, env).fixed;
      assert.ok(distance > 0, `${file} C${i}: ${link} is ${-distance} m inside ${obstacle}`);
      poses++;
    });
  }
  assert.ok(poses > 1000, `${poses}`);
});

for (const rotateDeg of [-30, 0, 30]) {
  test(`arm and torch stay clear all along the program: table ${rotateDeg} deg`, () => {
    const prog = buildDemoProgram();
    const cell = { railZ: 2.37, rotateDeg };
    const env = surroundings(0, cell, prog.plates);
    const sol = solveProgram(prog, cell);
    assert.ok(sol.clear && sol.singularitySafe);
    for (let k = 0; k <= 300; k++) {
      const s = sampleProgram(prog, k / 300);
      // TouchSense moves are not part of the job.
      if ([s.segment, s.segment + 1].some((i) => prog.waypoints[i].kind === "sense")) continue;
      const c = measureClearance(jointsAt(prog, sol, k / 300)!, env);
      // 2 mm of slack for the arc between checked poses.
      assert.ok(Math.min(c.fixed.distance, c.work.distance) > SAFE_DISTANCE_M - 0.002, `at ${k}`);
    }
  });
}

test("a table angle without a clear path is reported", () => {
  const sol = solveProgram(buildDemoProgram(), { railZ: 2.37, rotateDeg: 90 });
  assert.equal(sol.unreachable.length, 0);
  assert.equal(sol.clear, false);
  assert.ok(sol.nearest!.work.distance < 0);
});

test("the wrist carries at least half of the motion", () => {
  for (const rotateDeg of [0, 30]) {
    const prog = buildDemoProgram();
    const { travel } = solveProgram(prog, { railZ: bestRail(prog, { railZ: 2.37, rotateDeg }), rotateDeg });
    assert.ok(travel.wrist > travel.arm, `${travel.wrist} vs ${travel.arm}`);
  }
});

test("the planned rail position leaves more room than standing opposite the part", () => {
  const prog = buildDemoProgram();
  const cell = { railZ: 2.37, rotateDeg: 0 };
  const railZ = bestRail(prog, cell);
  assert.ok(railZ >= RAIL_RANGE[0] && railZ <= RAIL_RANGE[1]);
  const [before, after] = [cell, { ...cell, railZ }].map((c) => solveProgram(prog, c));
  assert.ok(after.clear);
  assert.ok(after.nearest!.fixed.distance > before.nearest!.fixed.distance + 0.03);
});
