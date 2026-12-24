// Client-side weld program: demo part, path, joint solution and DX200 .JBI.
//
// Waypoints are fixed to the part and given in scene coordinates at table angle
// zero. `solveProgram` places them in the robot frame for the actual rail and
// table position; the simulation and the .JBI both use that one joint solution.
//
// Prototype: validate every job in MotoSim before it reaches a controller.

import {
  ikNear,
  maxStep,
  solvePath,
  torchRotation,
  type Pose,
  type V3,
} from "./kinematics";
import {
  AXLE_Y,
  PEDESTAL,
  RAIL_LENGTH_M,
  ROBOT_BASE_Y,
  STATIONS,
  nearestStation,
  partDirToScene,
  partToScene,
  railToCellMm,
  sceneDirToRobot,
  sceneToRobot,
} from "./cell";

export type Vec3 = V3;
/** INFORM interpolation of the move that ends on a waypoint. */
export type MoveType = "MOVJ" | "MOVL" | "MOVC";

export type Waypoint = {
  id: string;
  pos: Vec3;
  /** Torch direction, from the tip into the joint. */
  dir: Vec3;
  move: MoveType;
  /** Speed of the move onto this waypoint: V= in mm/s, or VJ= in % for MOVJ. */
  speed: number;
  kind: "approach" | "sense" | "weld" | "retract";
  tag?: "ARCON" | "ARCOF" | "TOUCH";
};

export type WeldScheduleRow = {
  condition: number;
  job: number;
  currentA: number;
  voltageV: number;
  wireMmin: number;
  /** V= in mm/s (5.0 = 30 cm/min). */
  travelMmS: number;
  process: string;
};

export type WeldProgram = {
  name: string;
  mount: Vec3;
  plates: { size: Vec3; center: Vec3 }[];
  seam: Vec3[];
  waypoints: Waypoint[];
  segDurations: number[];
  cycleSec: number;
  weldLenMm: number;
  schedule: WeldScheduleRow;
  sequenceOptimized: boolean;
};

/**
 * Motoweld schedules mined from the DX200 dump (see docs/CELL_WELD_MAP.md).
 * ``job`` = MACRO1 MJ#(0) ARGFn = Motoweld PROG-NR.
 * A/V come from the shared ARCSRT.CND template (200 A / 20.0 V); wire ≈ Motoweld
 * WELDER.DAT curve at 200 A. Travel speeds match live jobs for that ARGF.
 */
export const LORCH_S8_SCHEDULES: WeldScheduleRow[] = [
  { condition: 1, job: 8, currentA: 200, voltageV: 20.0, wireMmin: 7.2, travelMmS: 5.0, process: "Motoweld" },
  { condition: 2, job: 5, currentA: 200, voltageV: 20.0, wireMmin: 7.2, travelMmS: 4.2, process: "Motoweld" },
  { condition: 3, job: 4, currentA: 200, voltageV: 20.0, wireMmin: 7.2, travelMmS: 5.0, process: "Motoweld" },
  { condition: 4, job: 1, currentA: 200, voltageV: 20.0, wireMmin: 7.2, travelMmS: 5.0, process: "Motoweld" },
];

/** Weave files WEV#(n) from WEAV.CND (amp L/R mm, angle L/R °, frequency Hz). */
export type WeaveFileRow = {
  wevNo: number;
  mode: number;
  ampLmm: number;
  ampRmm: number;
  angleLdeg: number;
  angleRdeg: number;
  frequencyHz: number;
  label: string;
};

export const WEAVE_FILES: WeaveFileRow[] = [
  { wevNo: 1, mode: 0, ampLmm: 2.0, ampRmm: 2.0, angleLdeg: 70, angleRdeg: 70, frequencyHz: 2.0, label: "WEV#(1) sym 2 mm / 70° / 2 Hz" },
  { wevNo: 15, mode: 1, ampLmm: 3.0, ampRmm: 3.0, angleLdeg: 45, angleRdeg: 45, frequencyHz: 3.0, label: "WEV#(15) sym 3 mm / 45° / 3 Hz" },
  { wevNo: 16, mode: 1, ampLmm: 2.0, ampRmm: 2.0, angleLdeg: 45, angleRdeg: 0, frequencyHz: 2.0, label: "WEV#(16) 2 mm / 45°·0° / 2 Hz" },
  { wevNo: 21, mode: 0, ampLmm: 4.0, ampRmm: 0.0, angleLdeg: 0, angleRdeg: 0, frequencyHz: 2.0, label: "WEV#(21) 4 mm L / 2 Hz (default)" },
];

export const DEFAULT_WEAVE_NO = 21;

/** Air move, linear approach onto the seam, TouchSense placeholder [mm/s]. */
const AIR_MM_S = 500;
const APPROACH_MM_S = 50;
const SENSE_MM_S = 11;
const AIR_VJ = 50;

/** Demo part mount: just above the ST1 table. */
export const DEMO_MOUNT: Vec3 = [STATIONS[0].pos[0], AXLE_Y + 0.03, STATIONS[0].pos[2]];

const add = (a: Vec3, b: Vec3): Vec3 => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a: Vec3, b: Vec3): Vec3 => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const lerp = (a: Vec3, b: Vec3, t: number): Vec3 =>
  a.map((v, i) => v + (b[i] - v) * t) as Vec3;
const dist = (a: Vec3, b: Vec3) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
const pad = (n: number) => `P${String(n).padStart(3, "0")}`;

export const speedLabel = (w: Waypoint) =>
  w.move === "MOVJ" ? `VJ=${w.speed}%` : `V=${w.speed.toFixed(1)} mm/s`;

/** Renumber waypoints and rebuild the timing. */
function finish(prog: WeldProgram): WeldProgram {
  const waypoints = prog.waypoints.map((w, i) => ({ ...w, id: pad(i + 1) }));
  const segDurations = waypoints.slice(1).map((w, i) => {
    // MOVJ speed is a percentage of joint speed; approximate it with the air speed.
    const mmS = w.move === "MOVJ" ? AIR_MM_S : w.speed;
    return (dist(waypoints[i].pos, w.pos) * 1000) / mmS;
  });
  return { ...prog, waypoints, segDurations, cycleSec: segDurations.reduce((s, d) => s + d, 0) };
}

const isArcSegment = (prog: WeldProgram, i: number) =>
  prog.waypoints[i].kind === "weld" && prog.waypoints[i + 1].kind === "weld";

export const hasTouchSense = (prog: WeldProgram) => prog.waypoints.some((w) => w.kind === "sense");

/** Touch points beside the seam start; `next` is the following seam point. */
function sensePoints(seamStart: Vec3, next: Vec3, dir: Vec3): Waypoint[] {
  const along = lerp([0, 0, 0], sub(next, seamStart), 0.03 / (dist(next, seamStart) || 1));
  return [[0, 0.04, 0.02] as Vec3, add(along, [0, 0.04, 0])].map((offset) => ({
    id: "",
    pos: add(seamStart, offset),
    dir,
    move: "MOVL",
    speed: SENSE_MM_S,
    kind: "sense",
    tag: "TOUCH",
  }));
}

/** Build a T-fillet demo weld program mounted on the given positioner. */
export function buildDemoProgram(mount: Vec3 = DEMO_MOUNT, condition = 1): WeldProgram {
  const sch =
    LORCH_S8_SCHEDULES.find((s) => s.condition === condition) ?? LORCH_S8_SCHEDULES[0];

  const plates = [
    { size: [0.5, 0.02, 0.34] as Vec3, center: add(mount, [0, 0.01, 0]) },
    { size: [0.5, 0.24, 0.02] as Vec3, center: add(mount, [0, 0.14, -0.15]) },
  ];

  const seamStart = add(mount, [-0.22, 0.021, -0.139]);
  const seamEnd = add(mount, [0.22, 0.021, -0.139]);
  const N = 12;
  const seam = Array.from({ length: N + 1 }, (_, i) => lerp(seamStart, seamEnd, i / N));

  const dir: Vec3 = [0, -Math.SQRT1_2, -Math.SQRT1_2];
  const lift: Vec3 = [0, 0.1, 0.1];

  return finish({
    name: "DEMO_TFILLET",
    mount,
    plates,
    seam,
    waypoints: [
      { id: "", pos: add(seamStart, lift), dir, move: "MOVJ", speed: AIR_VJ, kind: "approach" },
      ...sensePoints(seamStart, seamEnd, dir),
      ...seam.map(
        (pos, i): Waypoint => ({
          id: "",
          pos,
          dir,
          move: "MOVL",
          speed: i === 0 ? APPROACH_MM_S : sch.travelMmS,
          kind: "weld",
          tag: i === 0 ? "ARCON" : i === N ? "ARCOF" : undefined,
        }),
      ),
      { id: "", pos: add(seamEnd, lift), dir, move: "MOVL", speed: AIR_MM_S, kind: "retract" },
    ],
    segDurations: [],
    cycleSec: 0,
    weldLenMm: dist(seamStart, seamEnd) * 1000,
    schedule: sch,
    sequenceOptimized: false,
  });
}

/** Insert TouchSense points before the first weld if missing. */
export function ensureTouchSense(prog: WeldProgram): WeldProgram {
  const first = prog.waypoints.findIndex((w) => w.kind === "weld");
  if (hasTouchSense(prog) || first < 0) return prog;
  const start = prog.waypoints[first];
  const next = prog.waypoints[first + 1] ?? start;
  return finish({
    ...prog,
    waypoints: [
      ...prog.waypoints.slice(0, first),
      ...sensePoints(start.pos, next.pos, start.dir),
      ...prog.waypoints.slice(first),
    ],
  });
}

/** Weld from the end nearer to the approach point. */
export function optimizeSequence(prog: WeldProgram): WeldProgram {
  const approach = prog.waypoints.find((w) => w.kind === "approach");
  const weld = prog.waypoints.filter((w) => w.kind === "weld");
  if (
    !approach ||
    weld.length < 2 ||
    dist(approach.pos, weld[weld.length - 1].pos) + 0.001 >= dist(approach.pos, weld[0].pos)
  ) {
    return { ...prog, sequenceOptimized: true };
  }
  const endShift = sub(weld[0].pos, weld[weld.length - 1].pos);
  let i = weld.length;
  const reversed = finish({
    ...prog,
    sequenceOptimized: true,
    seam: [...prog.seam].reverse(),
    // Speed and tags belong to the position in the sequence, not to the point.
    waypoints: prog.waypoints
      .filter((w) => w.kind !== "sense")
      .map((w) => {
        if (w.kind === "retract") return { ...w, pos: add(w.pos, endShift) };
        if (w.kind !== "weld") return w;
        i -= 1;
        return { ...w, pos: weld[i].pos, dir: weld[i].dir };
      }),
  });
  return hasTouchSense(prog) ? ensureTouchSense(reversed) : reversed;
}

export const planMotions = (prog: WeldProgram) => optimizeSequence(ensureTouchSense(prog));

/** Interpolate the TCP (part coordinates) at program progress p in [0,1]. */
export function sampleProgram(prog: WeldProgram, p: number) {
  const elapsedSec = Math.max(0, Math.min(1, p)) * prog.cycleSec;
  let rest = elapsedSec;
  let i = 0;
  while (i < prog.segDurations.length - 1 && rest > prog.segDurations[i]) {
    rest -= prog.segDurations[i++];
  }
  const local = Math.min(1, rest / (prog.segDurations[i] || 1));
  const [a, b] = [prog.waypoints[i], prog.waypoints[i + 1]];
  return {
    pos: lerp(a.pos, b.pos, local),
    dir: lerp(a.dir, b.dir, local),
    segment: i,
    local,
    /** Waypoint the robot is moving to, or standing on. */
    wpIndex: local > 1e-6 ? i + 1 : i,
    arcOn: isArcSegment(prog, i) && p > 0 && p < 1,
    elapsedSec,
  };
}

/** Welded fraction of the seam at elapsed time t. */
export function weldFraction(prog: WeldProgram, t: number): number {
  let before = 0;
  let weld = 0;
  prog.segDurations.forEach((d, i) => {
    if (isArcSegment(prog, i)) weld += d;
    else if (!weld) before += d;
  });
  return weld ? Math.max(0, Math.min(1, (t - before) / weld)) : 0;
}

// ---------------------------------------------------------------------------
// Joint solution
// ---------------------------------------------------------------------------

export type CellState = { railZ: number; rotateDeg: number };

export type ProgramSolution = {
  joints: (number[] | null)[];
  /** Ids of the exported waypoints the robot cannot reach. */
  unreachable: string[];
  /** TCP path of the exported job only: arm and torch bodies are not checked. */
  tcpClear: boolean;
  singularitySafe: boolean;
  poseFor: (pos: Vec3, dir: Vec3) => Pose;
};

type Box = { center: Vec3; size: Vec3 };

function hits(a: Vec3, b: Vec3, { center, size }: Box, margin: number): boolean {
  const steps = 24;
  for (let i = 0; i <= steps; i++) {
    const p = lerp(a, b, i / steps);
    if (p.every((v, k) => Math.abs(v - center[k]) <= size[k] / 2 + margin)) return true;
  }
  return false;
}

/** Rail bed, robot pedestal and positioner pedestals, in the scene frame. */
function cellBoxes(railZ: number): Box[] {
  return [
    { center: [0, 0.13, 0], size: [1.4, 0.26, RAIL_LENGTH_M] },
    { center: [0, ROBOT_BASE_Y / 2, railZ], size: [0.75, ROBOT_BASE_Y, 0.65] },
    ...STATIONS.flatMap(({ pos }) =>
      [-1, 1].map((s): Box => ({
        center: [pos[0], (AXLE_Y + 0.18) / 2, pos[2] + s * PEDESTAL.offsetZ],
        size: [PEDESTAL.sizeX, AXLE_Y + 0.18, PEDESTAL.sizeZ],
      })),
    ),
  ];
}

/** TouchSense points are simulated but not exported, see `generateJbi`. */
const isExported = (w: Waypoint) => w.kind !== "sense";

/** True when the exported TCP air moves stay clear of the part and the drawn cell. */
export function isTcpClear(prog: WeldProgram, { railZ, rotateDeg }: CellState): boolean {
  const station = nearestStation(prog.mount);
  const boxes = cellBoxes(railZ);
  const job = prog.waypoints.filter(isExported);
  return job.slice(1).every((b, i) => {
    const a = job[i];
    if (a.kind === "weld" && b.kind === "weld") return true;
    const scene = (w: Waypoint) => partToScene(w.pos, station, rotateDeg);
    return (
      !prog.plates.some((box) => hits(a.pos, b.pos, box, 0)) &&
      !boxes.some((box) => hits(scene(a), scene(b), box, 0.02))
    );
  });
}

/**
 * Solve every waypoint for the current rail and table position. TouchSense
 * points follow the exported path and never influence it.
 */
export function solveProgram(prog: WeldProgram, cell: CellState): ProgramSolution {
  const station = nearestStation(prog.mount);
  const toRobotDir = (d: Vec3) => sceneDirToRobot(partDirToScene(d, cell.rotateDeg));
  const first = toRobotDir(prog.waypoints[0].dir);
  const ref: Vec3 = Math.abs(first[0]) < 0.9 ? [1, 0, 0] : [0, 1, 0];
  const poseFor = (pos: Vec3, dir: Vec3, rollDeg: number): Pose => ({
    r: torchRotation(toRobotDir(dir), rollDeg, ref),
    p: sceneToRobot(partToScene(pos, station, cell.rotateDeg), cell.railZ),
  });

  const wps = prog.waypoints;
  const job = wps.filter(isExported);
  const { joints: jobJoints, rollDeg } = solvePath(
    (i, roll) => poseFor(job[i].pos, job[i].dir, roll),
    job.length,
  );
  let near = jobJoints.find(Boolean) ?? null;
  let k = 0;
  const joints = wps.map((w) => {
    const q = isExported(w)
      ? jobJoints[k++]
      : near && ikNear(poseFor(w.pos, w.dir, rollDeg), near);
    near = q ?? near;
    return q;
  });
  return {
    joints,
    unreachable: job.filter((_, i) => !jobJoints[i]).map((w) => w.id),
    tcpClear: isTcpClear(prog, cell),
    // B near zero lines up R and T; a large step between neighbouring points
    // means the wrist or elbow flips on the way.
    singularitySafe: jobJoints.every((q, i) => {
      const prev = jobJoints[i - 1];
      return q && Math.abs(q[4]) > 5 && (!prev || maxStep(q, prev) < 45);
    }),
    poseFor: (pos, dir) => poseFor(pos, dir, rollDeg),
  };
}

/** Joint angles at program progress p, or null where the robot cannot follow. */
export function jointsAt(prog: WeldProgram, sol: ProgramSolution, p: number): number[] | null {
  const s = sampleProgram(prog, p);
  const [a, b] = [sol.joints[s.segment], sol.joints[s.segment + 1]];
  if (s.local < 1e-6) return a;
  if (s.local > 1 - 1e-6) return b;
  if (!a || !b) return null;
  if (prog.waypoints[s.segment + 1].move === "MOVJ") {
    return a.map((v, k) => v + (b[k] - v) * s.local);
  }
  return ikNear(sol.poseFor(s.pos, s.dir), a);
}

// ---------------------------------------------------------------------------
// DX200 .JBI
// ---------------------------------------------------------------------------

/** Pulse scaling from the DX200 dump, see backend/app/pulse_config.py. */
export const CELL_PULSE = {
  /** S,L,U,R,B,T pulses per degree (RC1G softlimits / MA2010 limits). */
  robotPerDeg: [
    1341.3833333333334,
    1907.6768049155146,
    1592.8945494186046,
    1022.8666666666667,
    980.2444444444444,
    454.75714285714287,
  ],
  /** ST1/ST2 TURN-1: 4096 pulses/rev, 170:1. */
  stationPerDeg: (4096 * 170) / 360,
  /** RECT-X: 4096 pulses per 25.716 mm. */
  railPerMm: 4096 / 25.716,
} as const;

export const degToJointPulses = (qDeg: number[]) =>
  qDeg.map((q, i) => Math.round(q * CELL_PULSE.robotPerDeg[i]));

/** ISO-like stamp in the controller's format. */
function jbiDate(d: Date): string {
  const two = (n: number) => String(n).padStart(2, "0");
  return `${d.getFullYear()}/${two(d.getMonth() + 1)}/${two(d.getDate())} ${two(d.getHours())}:${two(d.getMinutes())}`;
}

/**
 * DX200 job in the layout of 000.JBI: PULSE positions, GROUP1 RB1,BS1 +
 * GROUP2 of the station holding the part. Throws if an exported point is unreachable.
 *
 * TouchSense points are left out: the cell searches with MOVL ... SRCH RIN#(1)=ON
 * and then shifts the path, and those SRCH-* jobs are not in this repository.
 */
export function generateJbi(
  prog: WeldProgram,
  sol: ProgramSolution,
  cell: CellState,
  opts: { weaveNo?: number; now?: Date } = {},
): string {
  if (sol.unreachable.length) throw new Error(`Unreachable: ${sol.unreachable.join(", ")}`);
  const pts = prog.waypoints
    .map((w, i) => ({ w, q: sol.joints[i]! }))
    .filter(({ w }) => isExported(w));
  const sch = prog.schedule;
  const no = (i: number) => String(i).padStart(5, "0");
  const bc = Math.round(railToCellMm(cell.railZ) * CELL_PULSE.railPerMm);
  const ec = Math.round(cell.rotateDeg * CELL_PULSE.stationPerDeg);

  const lines = [
    "/JOB",
    `//NAME ${prog.name}`,
    "//POS",
    `///NPOS ${pts.length},${pts.length},${pts.length},0,0,0`,
    "///TOOL 0",
    "///POSTYPE PULSE",
    "///PULSE",
    ...pts.map(({ q }, i) => `C${no(i)}=${degToJointPulses(q).join(",")}`),
    ...pts.map((_, i) => `BC${no(i)}=${bc}`),
    ...pts.map((_, i) => `EC${no(i)}=${ec},0`),
    "//INST",
    `///DATE ${jbiDate(opts.now ?? new Date())}`,
    "///COMM OFFLINE - CHECK",
    "///ATTR SC,RW",
    "///GROUP1 RB1,BS1",
    `///GROUP2 ${STATIONS[nearestStation(prog.mount)].id}`,
    "NOP",
  ];
  pts.forEach(({ w }, i) => {
    const speed = w.move === "MOVJ" ? `VJ=${w.speed.toFixed(2)}` : `V=${w.speed.toFixed(1)}`;
    lines.push(`${w.move} C${no(i)} BC${no(i)} ${speed} DEC=20  +MOVJ EC${no(i)} VJ=80.00`);
    if (w.tag === "ARCON") {
      lines.push(
        "TIMER T=0.50",
        `MACRO1 MJ#(0) ARGF${sch.job}`,
        `'ARGF${sch.job} ${sch.currentA}A ${sch.voltageV.toFixed(1)}V wire ${sch.wireMmin.toFixed(1)}`,
        "ARCON",
        `WVON WEV#(${opts.weaveNo ?? DEFAULT_WEAVE_NO})`,
      );
    } else if (w.tag === "ARCOF") {
      lines.push("ARCOF", "WVOF");
    }
  });
  lines.push("END");
  return `${lines.join("\r\n")}\r\n`;
}

