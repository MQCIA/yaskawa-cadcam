"use client";

/**
 * UI modelled on Verbotics Weld:
 *  - Top ribbon (Plan / Settings / View)
 *  - Left dock: Workspace | Welds | Program + Details
 *  - Center: 3D viewer with simulation bar underneath
 *  - Right dock (ALWAYS visible): Robot — joint jog, Home/Zero, tool, status
 *
 * Manual joint jogging lives permanently in the right Robot dock, matching
 * Verbotics' Robot Positioning panel.
 */

import { useState, useDeferredValue, useEffect, useRef, useMemo } from "react";
import dynamic from "next/dynamic";
import AxisSliders, { defaultJoints, fromJoints, toJoints, type Joints } from "@/components/AxisSliders";
import { useI18n, LanguageToggle } from "@/lib/i18n";
import type { SeamSegment } from "@/components/RobotWorkspace";
import { analyzeCad } from "@/lib/api";
import { nearestStation, RAIL_RANGE, railToCellMm } from "@/lib/cell";
import { forwardKinematics } from "@/lib/kinematics";
import { ROBOT_MODELS, POSITIONER_MODELS } from "@/lib/models";
import {
  buildDemoProgram,
  sampleProgram,
  bestRail,
  generateJbi,
  hasTouchSense,
  jointsAt,
  solveProgram,
  speedLabel,
  DEMO_MOUNT,
  LORCH_S8_SCHEDULES,
  WEAVE_FILES,
  DEFAULT_WEAVE_NO,
  ensureTouchSense,
  optimizeSequence,
  planMotions,
  type ProgramSolution,
  type WeldProgram,
} from "@/lib/weldProgram";

const RobotWorkspace = dynamic(() => import("@/components/RobotWorkspace"), {
  ssr: false,
});

type LeftTab = "workspace" | "welds" | "program";
type Ribbon = "plan" | "settings" | "view";
type MobileTab = "scene" | "cad" | "robot" | "jbi";

const btnPrimary =
  "rounded bg-[#e87722] px-3 py-1.5 text-sm font-semibold text-white transition hover:brightness-110 disabled:cursor-not-allowed disabled:opacity-40";
const btnGhost =
  "rounded border border-slate-300 bg-white px-3 py-1.5 text-sm text-slate-700 transition hover:bg-slate-50 disabled:cursor-not-allowed disabled:opacity-40";
const btnRibbon =
  "flex cursor-pointer flex-col items-center gap-0.5 rounded px-2 py-1 text-[10px] leading-tight text-slate-700 transition hover:bg-orange-50 disabled:opacity-40 sm:px-3 sm:py-1.5 sm:text-[11px]";

export default function Home() {
  const { t } = useI18n();
  const [modelId, setModelId] = useState("ma2010");
  const [joints, setJoints] = useState<Joints>(defaultJoints());
  const [seams, setSeams] = useState<SeamSegment[]>([]);
  const [status, setStatus] = useState("");

  const [positionerId, setPositionerId] = useState<string | null>("turn_st1");
  const [railTravel, setRailTravel] = useState(DEMO_MOUNT[2]);
  const [stations, setStations] = useState([
    { tilt: 0, rotate: 0 },
    { tilt: 0, rotate: 0 },
  ]);

  const [program, setProgram] = useState<WeldProgram | null>(null);
  const [weldCondition, setWeldCondition] = useState(1);
  const [weaveNo, setWeaveNo] = useState(DEFAULT_WEAVE_NO);
  const [simT, setSimT] = useState(0);
  const [simPlaying, setSimPlaying] = useState(false);
  const [simSpeed, setSimSpeed] = useState(10);

  // Verbotics-style: joint jog is always available; ON until the user plays a plan.
  const [manualJog, setManualJog] = useState(true);

  const [ribbon, setRibbon] = useState<Ribbon>("plan");
  const [leftTab, setLeftTab] = useState<LeftTab>("workspace");
  const [selectedStation, setSelectedStation] = useState<0 | 1 | null>(null);
  const [mobileTab, setMobileTab] = useState<MobileTab>("scene");

  const rafRef = useRef<number | undefined>(undefined);
  const lastRef = useRef<number | undefined>(undefined);

  const setStation = (i: number, patch: Partial<{ tilt: number; rotate: number }>) =>
    setStations((prev) => prev.map((s, idx) => (idx === i ? { ...s, ...patch } : s)));

  useEffect(() => {
    if (!simPlaying || !program) return;
    lastRef.current = undefined;
    const tick = (ts: number) => {
      if (lastRef.current == null) lastRef.current = ts;
      const dt = (ts - lastRef.current) / 1000;
      lastRef.current = ts;
      setSimT((prev) => Math.min(1, prev + (dt * simSpeed) / program.cycleSec));
      rafRef.current = requestAnimationFrame(tick);
    };
    rafRef.current = requestAnimationFrame(tick);
    return () => {
      if (rafRef.current) cancelAnimationFrame(rafRef.current);
    };
  }, [simPlaying, simSpeed, program]);

  useEffect(() => {
    if (simT >= 1 && simPlaying) setSimPlaying(false);
  }, [simT, simPlaying]);

  const wpProgress = useMemo(() => {
    if (!program) return [] as number[];
    const cum = [0];
    for (const d of program.segDurations) cum.push(cum[cum.length - 1] + d);
    return cum.map((c) => c / program.cycleSec);
  }, [program]);

  const activeModel = ROBOT_MODELS.find((m) => m.id === modelId);
  const activePositioner = POSITIONER_MODELS.find((p) => p.id === positionerId);

  const partStation = program ? nearestStation(program.mount) : 0;
  const rotateDeg = stations[partStation].rotate;
  // Planning takes a few hundred ms, so it follows the sliders instead of blocking them.
  const liveCell = useMemo(() => ({ railZ: railTravel, rotateDeg }), [railTravel, rotateDeg]);
  const cell = useDeferredValue(liveCell);
  const solution = useMemo(() => (program ? solveProgram(program, cell) : null), [program, cell]);

  const sample = program ? sampleProgram(program, simT) : null;
  const followPath = !manualJog && !!program;
  // Where the path is out of reach the robot waits at the last point it could reach.
  const shownJoints = useMemo(() => {
    if (!followPath || !program || !solution) return joints;
    const q = jointsAt(program, solution, simT);
    if (q) return toJoints(q);
    const at = sampleProgram(program, simT).segment;
    const last = solution.joints.slice(0, at + 1).filter(Boolean).pop();
    return last ? toJoints(last) : joints;
  }, [followPath, program, solution, simT, joints]);
  const tcpMm = forwardKinematics(fromJoints(shownJoints)).p.map((v) => (v * 1000).toFixed(0));
  const arcOn = followPath && !!sample?.arcOn && !solution?.unreachable.length;

  /** Why no job may be exported right now, or null. */
  const exportBlockFor = (solution: ProgramSolution | null) => !solution
    ? t("mobile.jbiEmpty")
    : modelId !== "ma2010"
    ? t("export.blockModel")
    : activePositioner?.hasTilt
    ? t("export.blockPositioner")
    : solution.unreachable.length
    ? t("export.blockReach", {
        n: solution.unreachable.length,
        first: solution.unreachable[0],
      })
    : null;
  const exportBlock = exportBlockFor(solution);
  // Distances are measured for the MA2010 and the cell's one-axis stations only.
  const clearanceKnown = modelId === "ma2010" && !activePositioner?.hasTilt;

  function makeProgram(cond: number) {
    const prog = buildDemoProgram(DEMO_MOUNT, cond);
    setProgram(prog);
    setSimT(0);
    setSimPlaying(false);
    setModelId("ma2010");
    setRailTravel(DEMO_MOUNT[2]);
    setStation(0, { rotate: 0 });
    setLeftTab("welds");
    setStatus(
      t("status.programReady", {
        mm: prog.weldLenMm.toFixed(0),
        sec: prog.cycleSec.toFixed(1),
      }),
    );
  }

  function loadDemo() {
    makeProgram(weldCondition);
  }

  function identifyWelds() {
    if (!program) {
      makeProgram(weldCondition);
      setStatus(t("status.identifyDemo"));
    } else {
      setLeftTab("welds");
      setStatus(t("status.identifyExisting", { n: program.seam.length }));
    }
  }

  function planWelds() {
    if (!program) {
      setStatus(t("status.planNeedPart"));
      return;
    }
    const planned = planMotions(program);
    const railZ = bestRail(planned, liveCell);
    const plan = solveProgram(planned, { ...liveCell, railZ });
    setProgram(planned);
    setRailTravel(railZ);
    setLeftTab("program");
    setStatus(
      t("status.planDone", {
        collision: t(!clearanceKnown ? "arcnc.unchecked" : plan.clear ? "arcnc.yes" : "arcnc.no"),
        rail: railToCellMm(railZ).toFixed(0),
        mm: clearanceKnown && plan.nearest ? (plan.nearest.fixed.distance * 1000).toFixed(0) : "—",
      }),
    );
  }

  function addTouchSense() {
    if (!program) {
      setStatus(t("status.planNeedPart"));
      return;
    }
    const next = ensureTouchSense(program);
    setProgram(next);
    setLeftTab("program");
    setStatus(t("status.touchSenseAdded"));
  }

  function optimizeWeldSequence() {
    if (!program) {
      setStatus(t("status.planNeedPart"));
      return;
    }
    const next = optimizeSequence(program);
    setProgram(next);
    setLeftTab("program");
    setStatus(t("status.sequenceOptimized"));
  }

  function changeCondition(c: number) {
    setWeldCondition(c);
    if (program) makeProgram(c);
  }

  function downloadJbi() {
    // The shown solution may still lag behind the sliders; the job must not.
    const current = program && cell !== liveCell ? solveProgram(program, liveCell) : solution;
    const block = exportBlockFor(current);
    if (block || !program || !current) {
      setStatus(block ?? "");
      return;
    }
    const text = generateJbi(program, current, liveCell, { weaveNo });
    const url = URL.createObjectURL(new Blob([text], { type: "text/plain" }));
    const a = document.createElement("a");
    a.href = url;
    a.download = `${program.name}.JBI`;
    a.click();
    URL.revokeObjectURL(url);
    const n = program.waypoints.filter((w) => w.kind !== "sense").length;
    setStatus(
      current.clear && current.singularitySafe
        ? t("status.exportPulse", { n })
        : t("status.exportWarn", { n }),
    );
  }

  function togglePlay() {
    if (!program) return;
    setManualJog(false);
    if (simT >= 1) setSimT(0);
    setSimPlaying((p) => !p);
  }

  function onJointsChange(next: Joints) {
    setJoints(next);
    if (!manualJog) {
      setSimPlaying(false);
      setManualJog(true);
    }
  }

  function takeJog() {
    setJoints(shownJoints);
    setSimPlaying(false);
    setManualJog(true);
    setStatus(t("status.jogOn"));
  }

  function homeJoints() {
    setSimPlaying(false);
    setManualJog(true);
    setJoints(defaultJoints());
    setStatus(t("status.home"));
  }

  function zeroJoints() {
    homeJoints();
    setStatus(t("status.zero"));
  }

  function stepTo(dir: 1 | -1) {
    if (!program) return;
    setSimPlaying(false);
    setManualJog(false);
    const eps = 1e-4;
    if (dir === 1) {
      const next = wpProgress.find((p) => p > simT + eps);
      setSimT(next ?? 1);
    } else {
      const prev = [...wpProgress].reverse().find((p) => p < simT - eps);
      setSimT(prev ?? 0);
    }
  }

  async function onFile(e: React.ChangeEvent<HTMLInputElement>) {
    const file = e.target.files?.[0];
    if (!file) return;
    setStatus(t("status.importing"));
    try {
      const result = await analyzeCad(file);
      setSeams(result.segments ?? []);
      setLeftTab("workspace");
      setStatus(t("status.imported", { name: file.name, n: result.seam_count ?? 0 }));
    } catch (err) {
      makeProgram(weldCondition);
      setStatus(
        t("status.cadFallback", { err: (err as Error).message }),
      );
    }
  }

  const curWp = program && sample ? program.waypoints[sample.wpIndex] : null;
  const instruction = curWp
    ? `${curWp.move} ${curWp.id}  ${speedLabel(curWp)}${curWp.tag ? "  " + curWp.tag : ""}`
    : "—";

  const jbiPreview = useMemo(() => {
    if (exportBlock || !program || !solution) return "";
    return generateJbi(program, solution, cell, { weaveNo });
  }, [exportBlock, program, solution, cell, weaveNo]);

  const activeSchedule =
    LORCH_S8_SCHEDULES.find((s) => s.condition === weldCondition) ?? LORCH_S8_SCHEDULES[0];

  const robotStatus = manualJog
    ? { ok: true, label: t("robot.statusManual") }
    : solution?.unreachable.length
    ? { ok: false, label: t("robot.statusUnreachable", { n: solution.unreachable.length }) }
    : program
    ? { ok: true, label: t("robot.statusPath") }
    : { ok: true, label: t("robot.statusIdle") };

  const leftTabBtn = (id: LeftTab, label: string) => (
    <button
      key={id}
      onClick={() => setLeftTab(id)}
      className={`flex-1 border-b-2 px-2 py-1.5 text-xs font-semibold transition ${
        leftTab === id
          ? "border-[#e87722] text-[#e87722] bg-orange-50"
          : "border-transparent text-slate-500 hover:text-slate-700"
      }`}
    >
      {label}
    </button>
  );

  const ribbonTab = (id: Ribbon, label: string) => (
    <button
      key={id}
      onClick={() => setRibbon(id)}
      className={`px-4 py-1 text-xs font-semibold uppercase tracking-wide transition ${
        ribbon === id
          ? "border-b-2 border-[#e87722] text-[#e87722]"
          : "text-slate-500 hover:text-slate-700"
      }`}
    >
      {label}
    </button>
  );

  const mobileNavBtn = (id: MobileTab, label: string, icon: string) => (
    <button
      key={id}
      type="button"
      onClick={() => setMobileTab(id)}
      className={`flex min-h-[3.25rem] flex-1 flex-col items-center justify-center gap-0.5 px-1 text-[10px] font-semibold transition ${
        mobileTab === id ? "text-[#e87722]" : "text-slate-500"
      }`}
    >
      <span className="text-base leading-none">{icon}</span>
      <span className="max-w-[4.5rem] truncate">{label}</span>
    </button>
  );

  return (
    <main className="flex h-[100dvh] flex-col overflow-hidden bg-[#f4f6f8] text-slate-800">
      {/* Title bar */}
      <header className="flex shrink-0 items-center justify-between gap-2 border-b border-slate-200 bg-white px-2 py-1.5 sm:px-3">
        <div className="flex min-w-0 items-center gap-2 sm:gap-3">
          <span className="flex h-6 w-6 shrink-0 items-center justify-center rounded bg-[#e87722] text-[11px] font-bold text-white">
            VW
          </span>
          <div className="min-w-0">
            <div className="truncate text-sm font-semibold leading-tight">
              {t("app.title")}
              <span className="ml-2 hidden text-[10px] font-normal text-slate-500 sm:inline">
                {t("app.styleHint")}
              </span>
            </div>
            <div className="hidden text-[10px] text-slate-500 sm:block">{t("app.subtitle")}</div>
          </div>
        </div>
        <div className="flex shrink-0 items-center gap-1.5 sm:gap-2">
          <LanguageToggle />
          <button onClick={loadDemo} className={`${btnGhost} hidden !px-2 !py-1 text-xs sm:inline-flex`}>
            {t("header.newProject")}
          </button>
          <button
            onClick={downloadJbi}
            disabled={!program}
            className={`${btnPrimary} !px-2 !py-1 text-xs sm:!px-3 sm:!py-1.5 sm:text-sm`}
          >
            {t("header.generateCode")}
          </button>
        </div>
      </header>

      {/* Ribbon */}
      <div className="shrink-0 border-b border-slate-200 bg-white">
        <div className="flex gap-1 px-2 pt-1">
          {ribbonTab("plan", t("ribbon.plan"))}
          {ribbonTab("settings", t("ribbon.settings"))}
          {ribbonTab("view", t("ribbon.view"))}
        </div>
        <div className="flex items-center gap-1 overflow-x-auto whitespace-nowrap no-scrollbar px-2 py-1.5 sm:py-2">
          {ribbon === "plan" && (
            <>
              <label className={btnRibbon}>
                <span className="text-base">📂</span>{t("plan.importPart")}<input
                  type="file"
                  accept=".step,.stp,.stl,.obj,.ply,.glb"
                  onChange={onFile}
                  className="hidden"
                />
              </label>
              <button onClick={loadDemo} className={btnRibbon}>
                <span className="text-base">🧱</span>{t("plan.loadDemo")}</button>
              <div className="mx-1 hidden h-8 w-px shrink-0 bg-slate-200 sm:block" />
              <button onClick={identifyWelds} className={btnRibbon}>
                <span className="text-base">🔍</span>{t("plan.identifyWelds")}</button>
              <button
                onClick={() => {
                  setRibbon("settings");
                  setLeftTab("welds");
                  setMobileTab("cad");
                }}
                className={btnRibbon}
              >
                <span className="text-base">⚙️</span>{t("plan.weldSettings")}</button>
              <button onClick={planWelds} className={btnRibbon} disabled={!program}>
                <span className="text-base">🛤</span>
                {t("arcnc.planMotion")}
              </button>
              <button onClick={addTouchSense} className={btnRibbon} disabled={!program}>
                <span className="text-base">👆</span>
                {t("arcnc.addSense")}
              </button>
              <button onClick={optimizeWeldSequence} className={btnRibbon} disabled={!program}>
                <span className="text-base">🔀</span>
                {t("arcnc.optimizeSeq")}
              </button>
              <div className="mx-1 hidden h-8 w-px shrink-0 bg-slate-200 sm:block" />
              <button
                onClick={() => {
                  setLeftTab("program");
                  setMobileTab("scene");
                  togglePlay();
                }}
                className={btnRibbon}
                disabled={!program}
              >
                <span className="text-base">▶</span>{t("plan.simulate")}</button>
              <button
                onClick={() => {
                  setMobileTab("jbi");
                  downloadJbi();
                }}
                className={btnRibbon}
                disabled={!program}
              >
                <span className="text-base">💾</span>
                {t("plan.generateCode")}
              </button>
            </>
          )}
          {ribbon === "settings" && (
            <>
              <div className="flex shrink-0 items-center gap-2 px-2 text-xs text-slate-700">
                <span>{t("settings.weldCondition")}</span>
                <select
                  value={weldCondition}
                  onChange={(e) => changeCondition(Number(e.target.value))}
                  className="rounded bg-slate-100 px-2 py-1"
                >
                  {LORCH_S8_SCHEDULES.map((s) => (
                    <option key={s.condition} value={s.condition}>
                      ARGF{s.job} — {s.currentA}A / {s.voltageV.toFixed(1)}V /{" "}
                      {s.travelMmS.toFixed(1)} mm/s
                    </option>
                  ))}
                </select>
              </div>
              <div className="flex shrink-0 items-center gap-2 px-2 text-xs text-slate-700">
                <span>WEV#</span>
                <select
                  value={weaveNo}
                  onChange={(e) => setWeaveNo(Number(e.target.value))}
                  className="rounded bg-slate-100 px-2 py-1"
                >
                  {WEAVE_FILES.map((w) => (
                    <option key={w.wevNo} value={w.wevNo}>
                      {w.label}
                    </option>
                  ))}
                </select>
              </div>
              <div className="flex shrink-0 items-center gap-2 px-2 text-xs text-slate-700">
                <span>{t("settings.robot")}</span>
                <select
                  value={modelId}
                  onChange={(e) => setModelId(e.target.value)}
                  className="rounded bg-slate-100 px-2 py-1"
                >
                  {ROBOT_MODELS.map((m) => (
                    <option key={m.id} value={m.id}>
                      {m.label}
                    </option>
                  ))}
                </select>
              </div>
              <div className="flex shrink-0 items-center gap-2 px-2 text-xs text-slate-700">
                <span>{t("settings.positioner")}</span>
                <select
                  value={positionerId ?? ""}
                  onChange={(e) => setPositionerId(e.target.value || null)}
                  className="rounded bg-slate-100 px-2 py-1"
                >
                  <option value="">{t("settings.none")}</option>
                  {POSITIONER_MODELS.map((p) => (
                    <option key={p.id} value={p.id}>
                      {p.label}
                    </option>
                  ))}
                </select>
              </div>
            </>
          )}
          {ribbon === "view" && (
            <div className="px-2 text-xs text-slate-500">{t("view.help")}</div>
          )}
        </div>
      </div>

      <div className="hidden shrink-0 bg-amber-50 px-3 py-0.5 text-[11px] text-amber-800 sm:block">
        {t("app.warning")}
      </div>

      {/* ArcNC-style workflow strip — horizontal scroll on phones */}
      <div className="flex shrink-0 items-center gap-1 overflow-x-auto whitespace-nowrap no-scrollbar border-b border-slate-200 bg-white px-2 py-1.5 text-[11px] sm:px-3">
        <span className="mr-1 shrink-0 font-semibold uppercase tracking-wide text-slate-500 sm:mr-2">
          {t("arcnc.workflow")}
        </span>
        {[
          ["arcnc.cad", !!program],
          ["arcnc.detect", !!program],
          ["arcnc.plan", clearanceKnown && !!solution?.clear],
          ["arcnc.sense", !!program && hasTouchSense(program)],
          ["arcnc.sim", simT > 0 || simPlaying],
          ["arcnc.export", !exportBlock],
          ["arcnc.jbi", !exportBlock],
        ].map(([key, done], i) => (
          <span
            key={String(key)}
            className={`inline-flex shrink-0 rounded-full border px-2 py-0.5 font-medium sm:px-2.5 ${
              done
                ? "border-emerald-300 bg-emerald-50 text-emerald-800"
                : "border-slate-200 bg-slate-50 text-slate-500"
            }`}
          >
            {done ? "✓ " : `${i + 1}. `}
            {t(String(key)).replace(/^\d+\.\s*/, "")}
          </span>
        ))}
      </div>

      {/* Main layout: stacked mobile panels / 3-column desktop */}
      <div className="flex min-h-0 flex-1">
        {/* LEFT DOCK — CAD / Welds (mobile tab + always on lg) */}
        <aside
          className={`${
            mobileTab === "cad" ? "flex" : "hidden"
          } w-full min-w-0 flex-col border-r border-slate-200 bg-white lg:flex lg:w-72 lg:shrink-0`}
        >
          <div className="flex border-b border-slate-200">
            {leftTabBtn("workspace", t("left.workspace"))}
            {leftTabBtn("welds", t("left.welds"))}
            {leftTabBtn("program", t("left.program"))}
          </div>

          <div className="flex-1 overflow-y-auto p-2 text-sm">
            {leftTab === "workspace" && (
              <div className="space-y-1">
                <div className="px-1 text-[10px] font-semibold uppercase text-slate-500">{t("workspace.cell")}</div>
                <button
                  onClick={() => setSelectedStation(null)}
                  className="flex w-full items-center gap-2 rounded px-2 py-1 text-left hover:bg-slate-100"
                >
                  <span className="text-[#e87722]">●</span> {t("workspace.robot")} ·{" "}
                  {activeModel?.label ?? modelId}
                </button>
                <div className="flex items-center gap-2 px-2 py-1 text-slate-700">
                  <span className="text-slate-500">●</span>
                  <span className="shrink-0">{t("mobile.railBs1")}</span>
                  <input
                    type="range"
                    min={RAIL_RANGE[0]}
                    max={RAIL_RANGE[1]}
                    step={0.01}
                    value={railTravel}
                    onChange={(e) => {
                      setRailTravel(Number(e.target.value));
                      setStatus("");
                    }}
                    className="touch-range touch-pan-y ml-auto min-w-0 flex-1 accent-[#e87722]"
                  />
                  <span className="w-12 text-right font-mono text-[10px]">
                    {(railToCellMm(railTravel) / 1000).toFixed(2)}m
                  </span>
                </div>
                {[0, 1].map((i) => (
                  <button
                    key={i}
                    onClick={() => setSelectedStation(i as 0 | 1)}
                    className={`flex w-full items-center gap-2 rounded px-2 py-2 text-left hover:bg-slate-100 ${
                      selectedStation === i ? "bg-slate-100 text-[#e87722]" : ""
                    }`}
                  >
                    <span className="text-slate-500">●</span>{" "}
                    {t("mobile.stStation", { n: i + 1 })} —{" "}
                    {activePositioner?.label ?? t("workspace.positioner")}
                  </button>
                ))}
                <div className="mt-3 px-1 text-[10px] font-semibold uppercase text-slate-500">{t("workspace.parts")}</div>
                <div className="rounded px-2 py-1 text-slate-700">
                  {program ? (
                    <>
                      <div className="font-medium text-slate-800">{program.name}</div>
                      <div className="text-[11px] text-slate-500">{t("workspace.mountedOn")}</div>
                    </>
                  ) : (
                    <span className="text-slate-500">{t("workspace.noPart")}</span>
                  )}
                </div>
                {seams.length > 0 && (
                  <div className="text-[11px] text-slate-500">
                    {t("workspace.extraSeams", { n: seams.length })}
                  </div>
                )}
              </div>
            )}

            {leftTab === "welds" && (
              <div className="space-y-2">
                {program ? (
                  <div className="rounded border border-slate-200 bg-slate-50 p-2">
                    <div className="flex items-center justify-between">
                      <span className="font-medium">{t("welds.seam1")}</span>
                      <span className="rounded bg-orange-50 px-1.5 py-0.5 text-[10px] text-orange-700">{t("welds.fillet")}</span>
                    </div>
                    <div className="mt-1 text-[11px] text-slate-500">
                      {t("welds.length", { mm: program.weldLenMm.toFixed(0), n: program.waypoints.length })}
                    </div>
                    <label className="mt-2 block text-[10px] text-slate-500">{t("welds.process")}</label>
                    <select
                      value={weldCondition}
                      onChange={(e) => changeCondition(Number(e.target.value))}
                      className="mt-0.5 w-full rounded bg-slate-100 px-2 py-2 text-xs"
                    >
                      {LORCH_S8_SCHEDULES.map((s) => (
                        <option key={s.condition} value={s.condition}>
                          Motoweld ARGF{s.job} · {s.currentA}A / {s.voltageV.toFixed(1)}V · V=
                          {s.travelMmS.toFixed(1)} mm/s
                        </option>
                      ))}
                    </select>
                    <label className="mt-2 block text-[10px] text-slate-500">WEV# (WEAV.CND)</label>
                    <select
                      value={weaveNo}
                      onChange={(e) => setWeaveNo(Number(e.target.value))}
                      className="mt-0.5 w-full rounded bg-slate-100 px-2 py-1 text-xs"
                    >
                      {WEAVE_FILES.map((w) => (
                        <option key={w.wevNo} value={w.wevNo}>
                          {w.label}
                        </option>
                      ))}
                    </select>
                    <div className="mt-2 grid grid-cols-2 gap-2">
                      <label className="block text-[10px] text-slate-500">
                        {t("mobile.argf")}
                        <div className="mt-0.5 rounded border border-slate-200 bg-white px-2 py-2 font-mono text-xs text-slate-800">
                          ARGF{activeSchedule.job}
                        </div>
                      </label>
                      <label className="block text-[10px] text-slate-500">
                        {t("mobile.wev")}
                        <input
                          type="number"
                          min={1}
                          max={99}
                          value={weaveNo}
                          onChange={(e) => setWeaveNo(Math.max(1, Number(e.target.value) || 1))}
                          className="mt-0.5 w-full rounded border border-slate-200 bg-white px-2 py-2 font-mono text-xs text-slate-800"
                        />
                      </label>
                    </div>
                  </div>
                ) : (
                  <p className="px-1 text-xs text-slate-500">{t("welds.empty")}</p>
                )}
              </div>
            )}

            {leftTab === "program" && (
              <div className="space-y-1">
                {program ? (
                  <div className="max-h-full overflow-y-auto font-mono text-[11px]">
                    {program.waypoints.map((wp, i) => (
                      <button
                        key={wp.id}
                        onClick={() => {
                          setManualJog(false);
                          setSimPlaying(false);
                          setSimT(wpProgress[i] ?? 0);
                        }}
                        className={`flex w-full items-center gap-2 rounded px-2 py-0.5 text-left ${
                          solution?.joints[i] === null
                            ? "bg-red-50 text-red-700"
                            : sample && i === sample.wpIndex
                            ? "bg-[#fff1e6] text-[#e87722]"
                            : "text-slate-700 hover:bg-slate-100"
                        }`}
                      >
                        <span className="w-8 text-slate-500">{wp.id}</span>
                        <span className="w-10">{wp.move}</span>
                        <span className="w-14 truncate text-[10px] uppercase text-slate-400">
                          {t(`program.kind.${wp.kind}`)}
                        </span>
                        <span className="flex-1 truncate">{speedLabel(wp)}</span>
                        <span className={wp.tag === "TOUCH" ? "text-blue-600" : "text-orange-600"}>
                          {wp.tag === "TOUCH" ? t("welds.tagTouch") : wp.tag ?? ""}
                        </span>
                      </button>
                    ))}
                  </div>
                ) : (
                  <p className="px-1 text-xs text-slate-500">{t("program.empty")}</p>
                )}
              </div>
            )}
          </div>

          {/* Details */}
          <div className="border-t border-slate-200 bg-[#f7f8fa] p-2">
            <div className="mb-1 text-[10px] font-semibold uppercase text-slate-500">{t("details.title")}</div>
            {selectedStation != null && activePositioner ? (
              <div className="space-y-2 text-xs">
                <div className="font-medium">Stół {selectedStation + 1}</div>
                {activePositioner.hasTilt && (
                  <label className="flex items-center gap-2">
                    <span className="w-12 text-slate-500">{t("details.tilt")}</span>
                    <input
                      type="range"
                      min={-135}
                      max={135}
                      step={0.5}
                      value={stations[selectedStation].tilt}
                      onChange={(e) =>
                        setStation(selectedStation, { tilt: Number(e.target.value) })
                      }
                      className="touch-range touch-pan-y flex-1 accent-[#e87722]"
                    />
                    <span className="w-10 text-right font-mono">
                      {stations[selectedStation].tilt.toFixed(0)}°
                    </span>
                  </label>
                )}
                {activePositioner.hasRotate && (
                  <label className="flex items-center gap-2">
                    <span className="w-12 text-slate-500">{t("details.rotate")}</span>
                    <input
                      type="range"
                      min={-360}
                      max={360}
                      step={0.5}
                      value={stations[selectedStation].rotate}
                      onChange={(e) => {
                        setStation(selectedStation, { rotate: Number(e.target.value) });
                        setStatus("");
                      }}
                      className="touch-range touch-pan-y flex-1 accent-[#e87722]"
                    />
                    <span className="w-10 text-right font-mono">
                      {stations[selectedStation].rotate.toFixed(0)}°
                    </span>
                  </label>
                )}
              </div>
            ) : program ? (
              <dl className="grid grid-cols-2 gap-x-2 gap-y-0.5 text-[11px] text-slate-700">
                <dt className="text-slate-500">{t("details.part")}</dt>
                <dd className="font-mono">{program.name}</dd>
                <dt className="text-slate-500">{t("details.weldLen")}</dt>
                <dd className="font-mono">{program.weldLenMm.toFixed(0)} mm</dd>
                <dt className="text-slate-500">{t("details.cycle")}</dt>
                <dd className="font-mono">{program.cycleSec.toFixed(1)} s</dd>
                <dt className="text-slate-500">{t("details.mode")}</dt>
                <dd>{manualJog ? t("details.modeManual") : t("details.modePath")}</dd>
              </dl>
            ) : (
              <p className="text-[11px] text-slate-500">{t("details.empty")}</p>
            )}
            {status && <p className="mt-2 text-[10px] text-slate-500">{status}</p>}
          </div>
        </aside>

        {/* CENTER — Viewer + sim bar (mobile scene tab + always on lg) */}
        <div
          className={`${
            mobileTab === "scene" ? "flex" : "hidden"
          } relative min-w-0 flex-1 flex-col lg:flex`}
        >
          <div className="relative min-h-0 flex-1 touch-none">
            <RobotWorkspace
              modelId={modelId}
              joints={shownJoints}
              seams={seams}
              positionerId={positionerId}
              railTravel={railTravel}
              stations={stations}
              program={program}
              simT={simT}
              arcOn={arcOn}
            />

            {program && sample && (
              <div className="pointer-events-none absolute left-2 top-2 rounded border border-slate-200 bg-white/90 px-2 py-1 font-mono text-[10px] text-slate-700 sm:left-3 sm:top-3 sm:px-2.5 sm:py-1.5 sm:text-[11px]">
                <div className="mb-0.5 font-sans text-[10px] font-semibold uppercase text-slate-500">
                  {program.name}
                </div>
                <div className="flex items-center gap-2">
                  <span
                    className={`inline-block h-2 w-2 rounded-full ${
                      arcOn ? "animate-pulse bg-orange-400" : "bg-slate-200"
                    }`}
                  />
                  ARC {arcOn ? "ON" : "OFF"}
                  <span className="text-slate-500">·</span>
                  {sample.elapsedSec.toFixed(1)}/{program.cycleSec.toFixed(1)}s
                </div>
              </div>
            )}

            {/* Floating mini player on phones — sits above bottom nav */}
            <div className="pointer-events-auto absolute inset-x-2 bottom-2 z-10 rounded-lg border border-slate-200 bg-white/95 p-2 shadow-sm backdrop-blur lg:hidden">
              <div className="mb-1 truncate px-0.5 font-mono text-[10px] text-slate-500">
                {instruction}
              </div>
              <div className="flex items-center gap-1.5">
                <button
                  onClick={() => stepTo(-1)}
                  disabled={!program}
                  className={`${btnGhost} !min-h-10 !px-2 !py-1`}
                  title={t("sim.prev")}
                >
                  ⏮
                </button>
                <button
                  onClick={togglePlay}
                  disabled={!program}
                  className={`${btnPrimary} !min-h-10 !px-3 !py-1 text-xs`}
                >
                  {simPlaying ? t("sim.pause") : simT >= 1 ? t("sim.replay") : t("sim.play")}
                </button>
                <button
                  onClick={() => stepTo(1)}
                  disabled={!program}
                  className={`${btnGhost} !min-h-10 !px-2 !py-1`}
                  title={t("sim.next")}
                >
                  ⏭
                </button>
                <input
                  type="range"
                  min={0}
                  max={1}
                  step={0.001}
                  value={simT}
                  disabled={!program}
                  onChange={(e) => {
                    setSimPlaying(false);
                    setManualJog(false);
                    setSimT(Number(e.target.value));
                  }}
                  className="touch-range touch-pan-y min-w-0 flex-1 accent-[#e87722]"
                />
              </div>
            </div>
          </div>

          {/* Desktop / tablet landscape sim bar */}
          <div className="hidden items-center gap-2 border-t border-slate-200 bg-white px-3 py-1.5 lg:flex">
            <button
              onClick={() => stepTo(-1)}
              disabled={!program}
              className={`${btnGhost} !px-2 !py-1`}
              title={t("sim.prev")}
            >
              ⏮
            </button>
            <button
              onClick={togglePlay}
              disabled={!program}
              className={`${btnPrimary} !px-4 !py-1`}
            >
              {simPlaying ? t("sim.pause") : simT >= 1 ? t("sim.replay") : t("sim.play")}
            </button>
            <button
              onClick={() => stepTo(1)}
              disabled={!program}
              className={`${btnGhost} !px-2 !py-1`}
              title={t("sim.next")}
            >
              ⏭
            </button>
            <button
              onClick={() => {
                setSimPlaying(false);
                setSimT(0);
              }}
              disabled={!program}
              className={`${btnGhost} !px-2 !py-1`}
              title={t("sim.reset")}
            >
              ⟲
            </button>
            <div className="min-w-0 flex-1 truncate px-2 font-mono text-[11px] text-slate-500">
              {instruction}
            </div>
            <select
              value={simSpeed}
              onChange={(e) => setSimSpeed(Number(e.target.value))}
              className="rounded bg-slate-100 px-2 py-1 text-xs"
            >
              <option value={1}>1×</option>
              <option value={5}>5×</option>
              <option value={10}>10×</option>
              <option value={20}>20×</option>
            </select>
            <input
              type="range"
              min={0}
              max={1}
              step={0.001}
              value={simT}
              disabled={!program}
              onChange={(e) => {
                setSimPlaying(false);
                setManualJog(false);
                setSimT(Number(e.target.value));
              }}
              className="touch-range touch-pan-y w-40 accent-[#e87722]"
            />
          </div>
        </div>

        {/* RIGHT DOCK — Robot (mobile tab + always on lg) */}
        <aside
          className={`${
            mobileTab === "robot" ? "flex" : "hidden"
          } w-full min-w-0 flex-col border-l border-slate-200 bg-white lg:flex lg:w-80 lg:shrink-0`}
        >
          <div className="border-b border-slate-200 px-3 py-2">
            <div className="text-xs font-semibold uppercase tracking-wide text-slate-700">{t("robot.title")}</div>
            <div className="text-[10px] text-slate-500">
              {activeModel?.label ?? modelId} · {t("robot.jointJog")}
            </div>
          </div>

          <div className="flex-1 overflow-y-auto p-3">
            <div
              className={`mb-3 rounded px-2 py-1.5 text-center text-xs font-semibold ${
                manualJog
                  ? "bg-[#fff1e6] text-[#e87722]"
                  : "bg-slate-100 text-slate-500"
              }`}
            >
              {manualJog ? t("robot.modeManual") : t("robot.modePath")}
            </div>

            <div className="mb-2 flex gap-2">
              <button onClick={homeJoints} className={`${btnGhost} flex-1 !py-1 text-xs`}>{t("robot.home")}</button>
              <button onClick={zeroJoints} className={`${btnGhost} flex-1 !py-1 text-xs`}>{t("robot.zero")}</button>
              {!manualJog && (
                <button
                  onClick={takeJog}
                  className={`${btnPrimary} flex-1 !py-1 text-xs`}
                >{t("robot.takeJog")}</button>
              )}
            </div>

            <div className="mb-1 text-[10px] font-semibold uppercase text-slate-500">{t("robot.joints")}</div>
            <AxisSliders joints={shownJoints} onChange={onJointsChange} />

            <div className="mb-1 mt-4 text-[10px] font-semibold uppercase text-slate-500">{t("robot.tool")}</div>
            <dl className="grid grid-cols-[1fr_auto] gap-x-2 gap-y-0.5 font-mono text-[11px] text-slate-700">
              <dt className="text-slate-500">{t("robot.frame")}</dt>
              <dd>{t("robot.frameWorld")}</dd>
              <dt className="text-slate-500">{t("robot.tcp")}</dt>
              <dd>{tcpMm.join(", ")}</dd>
              <dt className="text-slate-500">{t("robot.rail")}</dt>
              <dd>{railToCellMm(railTravel).toFixed(0)} mm</dd>
            </dl>

            <div className="mb-1 mt-4 text-[10px] font-semibold uppercase text-slate-500">{t("robot.status")}</div>
            <div
              className={`rounded px-2 py-1.5 text-xs font-medium ${
                robotStatus.ok
                  ? "bg-emerald-50 text-emerald-700"
                  : "bg-red-50 text-red-700"
              }`}
            >
              {robotStatus.ok ? "●" : "⚠"} {robotStatus.label}
            </div>

            {program && solution && (
              <div className="mt-3 rounded border border-slate-200 bg-slate-50 p-2">
                <div className="mb-1.5 text-[10px] font-semibold uppercase text-slate-500">
                  {t("arcnc.planner")}
                </div>
                <ul className="space-y-1 text-[11px]">
                  {(
                    [
                      ["arcnc.reachable", !solution.unreachable.length],
                      ["arcnc.collisionFree", clearanceKnown ? solution.clear : null],
                      ["arcnc.touchSense", hasTouchSense(program)],
                      ["arcnc.sequence", program.sequenceOptimized],
                      ["arcnc.singularity", solution.singularitySafe],
                    ] as const
                  ).map(([k, ok]) => (
                    <li key={k} className="flex items-center justify-between gap-2">
                      <span className="text-slate-600">{t(k)}</span>
                      <span className={ok ? "font-semibold text-emerald-700" : "font-semibold text-amber-700"}>
                        {t(ok === null ? "arcnc.unchecked" : ok ? "arcnc.yes" : "arcnc.no")}
                      </span>
                    </li>
                  ))}
                </ul>
                {clearanceKnown && solution.nearest && (
                  <dl className="mt-2 space-y-1.5 border-t border-slate-200 pt-1.5 text-[11px]">
                    {(
                      [
                        ["clearance.fixed", solution.nearest.fixed],
                        ["clearance.work", solution.nearest.work],
                        ["clearance.nozzle", solution.nearest.nozzle],
                      ] as const
                    ).map(([k, c]) => (
                      <div key={k}>
                        <dt className="text-slate-600">{t(k)}</dt>
                        <dd className="font-semibold text-slate-800">
                          {c.distance > 0 ? `${(c.distance * 1000).toFixed(0)} mm` : t("clearance.hit")}
                          <span className="font-normal text-slate-500">
                            {" "}· {t(`link.${c.link}`)} ↔ {t(`obstacle.${c.obstacle}`)}
                          </span>
                        </dd>
                      </div>
                    ))}
                    <div>
                      <dt className="text-slate-600">{t("clearance.travel")}</dt>
                      <dd className="font-semibold text-slate-800">
                        {solution.travel.wrist.toFixed(0)}° / {solution.travel.arm.toFixed(0)}°
                      </dd>
                    </div>
                  </dl>
                )}
              </div>
            )}

            <div className="mb-1 mt-4 text-[10px] font-semibold uppercase text-slate-500">
              {t("mobile.railBs1")} · ST1–ST4
            </div>
            <div className="mb-2 flex flex-wrap gap-1">
              {[1, 2, 3, 4].map((n) => (
                <button
                  key={n}
                  type="button"
                  disabled={n > 2}
                  title={n > 2 ? t("workspace.stationNotModelled") : undefined}
                  onClick={() => {
                    if (n <= 2) setSelectedStation((n - 1) as 0 | 1);
                    setMobileTab("cad");
                    setLeftTab("workspace");
                  }}
                  className={`rounded border px-2.5 py-2 text-xs font-semibold disabled:opacity-40 ${
                    selectedStation === n - 1
                      ? "border-[#e87722] bg-orange-50 text-[#e87722]"
                      : "border-slate-200 text-slate-600"
                  }`}
                >
                  ST{n}
                </button>
              ))}
            </div>

            <p className="mt-2 text-[10px] leading-snug text-slate-500">
              {t("robot.help")}
            </p>
          </div>
        </aside>

        {/* JBI CODE — mobile-only panel */}
        <aside
          className={`${
            mobileTab === "jbi" ? "flex" : "hidden"
          } w-full min-w-0 flex-col bg-white lg:hidden`}
        >
          <div className="flex items-center justify-between gap-2 border-b border-slate-200 px-3 py-2">
            <div>
              <div className="text-xs font-semibold uppercase tracking-wide text-slate-700">
                {t("mobile.jbi")}
              </div>
              <div className="text-[10px] text-slate-500">
                INFORM · ARGF{activeSchedule.job} · WEV#({weaveNo})
              </div>
            </div>
            <button
              type="button"
              onClick={downloadJbi}
              disabled={!!exportBlock}
              className={`${btnPrimary} !px-3 !py-2 text-xs`}
            >
              {t("mobile.jbiDownload")}
            </button>
          </div>
          <div className="min-h-0 flex-1 overflow-auto p-2">
            {!exportBlock ? (
              <pre className="overflow-x-auto whitespace-pre rounded border border-slate-200 bg-[#0f172a] p-3 font-mono text-[11px] leading-relaxed text-emerald-300">
                {jbiPreview}
              </pre>
            ) : (
              <p className="px-1 text-xs text-slate-500">{exportBlock}</p>
            )}
          </div>
        </aside>
      </div>

      {/* Bottom navigation — phones / tablets below lg */}
      <nav
        className="flex shrink-0 border-t border-slate-200 bg-white pb-[env(safe-area-inset-bottom)] lg:hidden"
        aria-label="Mobile"
      >
        {mobileNavBtn("scene", t("mobile.scene"), "◈")}
        {mobileNavBtn("cad", t("mobile.cad"), "◫")}
        {mobileNavBtn("robot", t("mobile.robot"), "⚙")}
        {mobileNavBtn("jbi", t("mobile.jbi"), "{ }")}
      </nav>
    </main>
  );
}
