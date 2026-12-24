"use client";

import {
  createContext,
  useCallback,
  useContext,
  useEffect,
  useMemo,
  useState,
  type ReactNode,
} from "react";

export type Locale = "pl" | "en";

/** Flat string dictionary. Use `{name}` placeholders with `t(key, { name: "…" })`. */
export type Dict = Record<string, string>;

const pl: Dict = {
  // App chrome
  "app.title": "Yaskawa Nawigator Spawania",
  "app.subtitle": "DX200 · MA2010 · RECT-X · TURN ST1 · Motoweld",
  "app.styleHint": "UI w stylu Verbotics Weld",
  "app.warning":
    "⚠ Prototyp — kinematyka robota i toru pochodzi ze sterownika, ale położenie ST1/ST2 to szacunek, więc odstępy i kolizje też. Przewody nie są sprawdzane, a parametry spoiny nie są potwierdzone. Weryfikuj w MotoSim.",

  // Header
  "header.newProject": "Nowy projekt / Demo",
  "header.generateCode": "Generuj kod",
  "header.lang": "Język",

  // Ribbon tabs
  "ribbon.plan": "Plan",
  "ribbon.settings": "Ustawienia",
  "ribbon.view": "Widok",

  // Plan actions
  "plan.importPart": "Importuj część",
  "plan.loadDemo": "Załaduj demo",
  "plan.identifyWelds": "Wykryj spoiny",
  "plan.weldSettings": "Ustawienia spoiny",
  "plan.plan": "Planuj",
  "plan.simulate": "Symuluj",
  "plan.generateCode": "Generuj kod",

  // Settings
  "settings.weldCondition": "Warunek spoiny (ARCON)",
  "settings.robot": "Robot",
  "settings.positioner": "Pozycjoner",
  "settings.none": "Brak",

  // View help
  "view.help":
    "LPM obrót · PPM przesuw · kółko zoom. Ręczny ruch osi robota jest zawsze po prawej (jak w Verbotics Weld).",

  // Left tabs
  "left.workspace": "Stanowisko",
  "left.welds": "Spoiny",
  "left.program": "Program",

  // Mobile bottom navigation
  "mobile.scene": "Scena 3D",
  "mobile.cad": "CAD i Spoiny",
  "mobile.robot": "Robot i Jog",
  "mobile.jbi": "Kod .JBI",
  "mobile.jbiEmpty": "Brak programu — załaduj demo lub zaimportuj CAD.",
  "mobile.jbiDownload": "Pobierz .JBI",
  "mobile.argf": "Motoweld ARGF",
  "mobile.wev": "WEV# (weave)",
  "mobile.stStation": "Stacja ST{n}",
  "mobile.railBs1": "Tor BS1",
  "arcnc.jbi": "7. Kod .JBI",

  // Workspace
  "workspace.cell": "Komórka",
  "workspace.robot": "Robot",
  "workspace.rail": "Przejazd szyny",
  "workspace.table": "Stół {n}",
  "workspace.parts": "Części",
  "workspace.noPart": "Brak części — Importuj część lub Załaduj demo",
  "workspace.mountedOn": "Zamocowano na Stole 1 · próbka T-fillet",
  "workspace.extraSeams": "Dodatkowe spoiny z CAD: {n}",
  "workspace.positioner": "pozycjoner",

  // Welds
  "welds.seam1": "Spoina 1",
  "welds.fillet": "pachwinowa",
  "welds.length": "Długość {mm} mm · {n} punktów",
  "welds.process": "Proces spawania",
  "welds.empty": "Brak spoin. Użyj Plan → Wykryj spoiny.",

  // Program
  "program.empty": "Brak programu. Najpierw zaplanuj spoiny.",

  // Details
  "details.title": "Szczegóły",
  "details.tilt": "Pochylenie",
  "details.rotate": "Obrót",
  "details.part": "Część",
  "details.weldLen": "Dł. spoiny",
  "details.cycle": "Cykl",
  "details.mode": "Tryb",
  "details.modeManual": "Ręczny jog",
  "details.modePath": "IK ścieżki",
  "details.empty": "Wybierz element komórki lub załaduj część.",

  // Simulation bar
  "sim.prev": "Poprzedni",
  "sim.play": "Odtwórz",
  "sim.pause": "Pauza",
  "sim.replay": "Ponów",
  "sim.next": "Następny",
  "sim.reset": "Reset",

  // Robot dock
  "robot.title": "Robot",
  "robot.jointJog": "ruch osi",
  "robot.modeManual": "● Ręczny ruch osi",
  "robot.modePath": "Sterowanie ścieżką / IK (Odtwórz)",
  "robot.home": "Baza",
  "robot.zero": "Zero",
  "robot.takeJog": "Przejmij jog",
  "robot.joints": "Osie",
  "robot.tool": "Narzędzie",
  "robot.frame": "Układ",
  "robot.frameWorld": "Robot (mm)",
  "robot.tcp": "TCP",
  "robot.rail": "Tor BS1 (X komórki)",
  "robot.status": "Status",
  "robot.statusManual": "OK (ręczny jog)",
  "robot.statusPath": "OK (ścieżka)",
  "robot.statusIdle": "OK",
  "robot.help":
    "Przesuwaj S/L/U/R/B/T, żeby ręcznie ruszać robotem w limitach MA2010. Odtwórz przełącza na ścieżkę; suwaki pokazują wtedy te same osie, które trafiają do .JBI.",

  // Axis help
  "axis.S": "Obrót podstawy",
  "axis.L": "Ramię dolne",
  "axis.U": "Ramię górne",
  "axis.R": "Obrót ramienia",
  "axis.B": "Zgięcie nadgarstka",
  "axis.T": "Obrót uchwytu",
  "axis.home": "Baza (0°)",

  // Status messages
  "status.programReady":
    "Program gotowy: T-fillet · {mm} mm · cykl ≈ {sec} s",
  "status.identifyDemo":
    "Wykryj spoiny (demo): utworzono 1 spoinę pachwinową z próbki T.",
  "status.identifyExisting":
    "Wykryj spoiny: spoina z {n} punktami już jest w projekcie.",
  "status.planNeedPart": "Zaimportuj / załaduj część przed planowaniem.",
  "status.planDone":
    "Plan ruchu gotowy · tor ustawiony na {rail} mm · bez kolizji: {collision} · najmniejszy odstęp od stałych elementów: {mm} mm.",
  "status.home": "Robot → pozycja bazowa (wszystkie osie 0°).",
  "status.zero": "Robot → Zero (wszystkie wartości osi = 0°).",
  "status.jogOn": "Ręczny ruch osi WŁĄCZONY.",
  "status.importing": "Import CAD…",
  "status.imported": "Zaimportowano {name}: {n} kandydat(ów) spoiny.",
  "status.cadFallback":
    "Backend CAD niedostępny ({err}). Załadowano demo T-fillet.",
  "robot.statusUnreachable": "Poza zasięgiem: {n} pkt",
  "arcnc.reachable": "Wszystkie punkty w zasięgu",
  "status.exportWarn": "Wyeksportowano .JBI ({n} punktów), ale planer zgłasza zbyt mały odstęp lub osobliwość. Popraw przed użyciem.",
  "export.blockModel": "Eksport tylko dla MA2010 — dla innych modeli brak przelicznika impulsów.",
  "export.blockPositioner": "Eksport zablokowany: ST1/ST2 to pozycjoner jednoosiowy (TURN-1), wybrany ma pochylenie.",
  "export.blockReach": "Eksport zablokowany: {n} pkt poza zasięgiem (pierwszy {first}). Przesuń tor lub obróć stół.",
  "workspace.stationNotModelled": "Stanowisko nie jest odwzorowane w scenie",
  "status.exportPulse": "Wyeksportowano PULSE .JBI ({n} punktów). Sprawdź w MotoSim.",
  "arcnc.workflow": "Przepływ ArcNC",
  "arcnc.cad": "1. CAD",
  "arcnc.detect": "2. Spoiny",
  "arcnc.plan": "3. Plan ruchu",
  "arcnc.sense": "4. TouchSense",
  "arcnc.sim": "5. Symulacja",
  "arcnc.export": "6. Kod",
  "arcnc.planner": "Wynik planera",
  "arcnc.collisionFree": "Ramię i palnik bez kolizji",
  "clearance.fixed": "Najbliżej stałego elementu",
  "clearance.work": "Ramię i palnik: najbliżej stołu lub detalu",
  "clearance.nozzle": "Dysza w złączu: najbliżej stołu lub detalu",
  "clearance.hit": "KOLIZJA",
  "clearance.travel": "Ruch: palnik R+B+T / ramię S+L+U",
  "link.upperArm": "ramię dolne",
  "link.elbow": "łokieć",
  "link.forearm": "przedramię",
  "link.wrist": "nadgarstek",
  "link.torch": "palnik",
  "link.nozzle": "dysza",
  "obstacle.floor": "podłoga",
  "obstacle.rail": "tor",
  "obstacle.robotBase": "cokół robota",
  "obstacle.powerSource": "źródło spawalnicze",
  "obstacle.ST1": "słupek ST1",
  "obstacle.ST2": "słupek ST2",
  "obstacle.table": "rama stołu",
  "obstacle.part": "detal",
  "arcnc.touchSense": "TouchSense",
  "arcnc.sequence": "Sekwencja zoptymalizowana",
  "arcnc.singularity": "Bez singularności",
  "arcnc.yes": "TAK",
  "arcnc.no": "NIE",
  "arcnc.unchecked": "NIE SPRAWDZONO",
  "arcnc.optimizeSeq": "Optymalizuj kolejność",
  "arcnc.addSense": "Dodaj TouchSense",
  "program.kind.retract": "Odlegnięcie",
  "program.kind.weld": "Spoina",
  "program.kind.approach": "Dojazd",
  "status.sequenceOptimized": "Zoptymalizowano kolejność spawania.",
  "status.touchSenseAdded":
    "Dodano punkty TouchSense (tylko symulacja — eksport SRCH wymaga jobów SRCH-* ze sterownika).",
  "arcnc.planMotion": "Planuj ruchy (auto)",
  "welds.tagTouch": "TOUCH",
  "program.kind.sense": "TouchSense",
  "program.kind.travel": "Dojazd",

};

const en: Dict = {
  "app.title": "Yaskawa Welding Navigator",
  "app.subtitle": "DX200 · MA2010 · RECT-X · TURN ST1 · Motoweld",
  "app.styleHint": "Verbotics Weld–style UI",
  "app.warning":
    "⚠ Prototype — robot and rail kinematics come from the controller, but ST1/ST2 positions are estimates, and so are clearances. Cables are not checked and weld parameters are unverified. Validate in MotoSim.",

  "header.newProject": "New Project / Demo",
  "header.generateCode": "Generate Code",
  "header.lang": "Language",

  "ribbon.plan": "Plan",
  "ribbon.settings": "Settings",
  "ribbon.view": "View",

  "plan.importPart": "Import Part",
  "plan.loadDemo": "Load Demo",
  "plan.identifyWelds": "Identify Welds",
  "plan.weldSettings": "Weld Settings",
  "plan.plan": "Plan",
  "plan.simulate": "Simulate",
  "plan.generateCode": "Generate Code",

  "settings.weldCondition": "Weld condition (ARCON)",
  "settings.robot": "Robot",
  "settings.positioner": "Positioner",
  "settings.none": "None",

  "view.help":
    "LMB rotate · RMB pan · scroll zoom. Robot joint jog is always on the right (Verbotics-style).",

  "left.workspace": "Workspace",
  "left.welds": "Welds",
  "left.program": "Program",

  // Mobile bottom navigation
  "mobile.scene": "3D Scene",
  "mobile.cad": "CAD & Welds",
  "mobile.robot": "Robot & Jog",
  "mobile.jbi": ".JBI Code",
  "mobile.jbiEmpty": "No program — load demo or import CAD.",
  "mobile.jbiDownload": "Download .JBI",
  "mobile.argf": "Motoweld ARGF",
  "mobile.wev": "WEV# (weave)",
  "mobile.stStation": "Station ST{n}",
  "mobile.railBs1": "Track BS1",
  "arcnc.jbi": "7. .JBI Code",

  "workspace.cell": "Cell",
  "workspace.robot": "Robot",
  "workspace.rail": "Rail travel",
  "workspace.table": "Table {n}",
  "workspace.parts": "Parts",
  "workspace.noPart": "No part — Import Part or Load Demo",
  "workspace.mountedOn": "Mounted on Table 1 · T-fillet coupon",
  "workspace.extraSeams": "Extra CAD seams: {n}",
  "workspace.positioner": "positioner",

  "welds.seam1": "Seam 1",
  "welds.fillet": "fillet",
  "welds.length": "Length {mm} mm · {n} waypoints",
  "welds.process": "Weld process",
  "welds.empty": "No welds yet. Use Plan → Identify Welds.",

  "program.empty": "No program. Plan welds first.",

  "details.title": "Details",
  "details.tilt": "Tilt",
  "details.rotate": "Rotate",
  "details.part": "Part",
  "details.weldLen": "Weld len",
  "details.cycle": "Cycle",
  "details.mode": "Mode",
  "details.modeManual": "Manual jog",
  "details.modePath": "Path IK",
  "details.empty": "Select a cell item or load a part.",

  "sim.prev": "Previous",
  "sim.play": "Play",
  "sim.pause": "Pause",
  "sim.replay": "Replay",
  "sim.next": "Next",
  "sim.reset": "Reset",

  "robot.title": "Robot",
  "robot.jointJog": "joint jog",
  "robot.modeManual": "● Manual joint jog",
  "robot.modePath": "Path / IK control (Play)",
  "robot.home": "Home",
  "robot.zero": "Zero",
  "robot.takeJog": "Take jog",
  "robot.joints": "Joints",
  "robot.tool": "Tool",
  "robot.frame": "Frame",
  "robot.frameWorld": "Robot (mm)",
  "robot.tcp": "TCP",
  "robot.rail": "Rail BS1 (cell X)",
  "robot.status": "Status",
  "robot.statusManual": "Valid (manual jog)",
  "robot.statusPath": "Valid (path)",
  "robot.statusIdle": "Valid",
  "robot.help":
    "Move S/L/U/R/B/T to jog the robot within MA2010 limits. Play switches to the path; the sliders then show the same axes that go into the .JBI.",

  "axis.S": "Base rotation",
  "axis.L": "Lower arm",
  "axis.U": "Upper arm",
  "axis.R": "Arm roll",
  "axis.B": "Wrist bend",
  "axis.T": "Torch roll",
  "axis.home": "Home (0°)",

  "status.programReady":
    "Program ready: T-fillet · {mm} mm · cycle ≈ {sec} s",
  "status.identifyDemo":
    "Identify Welds (demo): 1 fillet seam created from T-coupon.",
  "status.identifyExisting":
    "Identify Welds: seam with {n} points already in project.",
  "status.planNeedPart": "Import / load a part before planning.",
  "status.planDone":
    "Motion plan ready · rail set to {rail} mm · collision-free: {collision} · smallest distance to fixed elements: {mm} mm.",
  "status.home": "Robot → Home pose (all axes 0°).",
  "status.zero": "Robot → Zero (all joint values set to 0°).",
  "status.jogOn": "Manual joint jog ON.",
  "status.importing": "Importing CAD…",
  "status.imported": "Imported {name}: {n} candidate seam(s).",
  "status.cadFallback":
    "CAD backend unavailable ({err}). Loaded demo T-fillet instead.",
  "robot.statusUnreachable": "Out of reach: {n} pts",
  "arcnc.reachable": "All points in reach",
  "status.exportWarn": "Exported .JBI ({n} points), but the planner reports too little clearance or a singularity. Fix it before use.",
  "export.blockModel": "Export is available for MA2010 only — no pulse scaling for other models.",
  "export.blockPositioner": "Export blocked: ST1/ST2 are single-axis positioners (TURN-1), the selected one tilts.",
  "export.blockReach": "Export blocked: {n} pts out of reach (first {first}). Move the rail or turn the table.",
  "workspace.stationNotModelled": "Station is not modelled in the scene",
  "status.exportPulse": "Exported PULSE .JBI ({n} points). Validate in MotoSim.",
  "arcnc.workflow": "ArcNC workflow",
  "arcnc.cad": "1. CAD",
  "arcnc.detect": "2. Seams",
  "arcnc.plan": "3. Motion plan",
  "arcnc.sense": "4. TouchSense",
  "arcnc.sim": "5. Simulate",
  "arcnc.export": "6. Code",
  "arcnc.planner": "Planner result",
  "arcnc.collisionFree": "Arm and torch collision-free",
  "clearance.fixed": "Closest to a fixed element",
  "clearance.work": "Arm and torch: closest to the table or part",
  "clearance.nozzle": "Nozzle in the joint: closest to the table or part",
  "clearance.hit": "COLLISION",
  "clearance.travel": "Motion: torch R+B+T / arm S+L+U",
  "link.upperArm": "lower arm",
  "link.elbow": "elbow",
  "link.forearm": "forearm",
  "link.wrist": "wrist",
  "link.torch": "torch",
  "link.nozzle": "nozzle",
  "obstacle.floor": "floor",
  "obstacle.rail": "rail",
  "obstacle.robotBase": "robot pedestal",
  "obstacle.powerSource": "power source",
  "obstacle.ST1": "ST1 pedestal",
  "obstacle.ST2": "ST2 pedestal",
  "obstacle.table": "table frame",
  "obstacle.part": "part",
  "arcnc.touchSense": "TouchSense",
  "arcnc.sequence": "Sequence optimized",
  "arcnc.singularity": "Singularity-safe",
  "arcnc.yes": "YES",
  "arcnc.no": "NO",
  "arcnc.unchecked": "NOT CHECKED",
  "arcnc.optimizeSeq": "Optimize sequence",
  "arcnc.addSense": "Add TouchSense",
  "arcnc.planMotion": "Plan motions (auto)",
  "welds.tagTouch": "TOUCH",
  "program.kind.sense": "TouchSense",
  "program.kind.travel": "Travel",
  "status.touchSenseAdded":
    "Added TouchSense points (simulation only — SRCH export needs the SRCH-* jobs from the controller).",
  "status.sequenceOptimized": "Optimized weld sequence.",
  "program.kind.approach": "Approach",
  "program.kind.weld": "Weld",
  "program.kind.retract": "Retract",

};

const DICTS: Record<Locale, Dict> = { pl, en };

export type TFunc = (key: string, vars?: Record<string, string | number>) => string;

type I18nCtx = {
  locale: Locale;
  setLocale: (l: Locale) => void;
  t: TFunc;
};

const Ctx = createContext<I18nCtx | null>(null);

const STORAGE_KEY = "yaskawa-weld-locale";

function format(template: string, vars?: Record<string, string | number>) {
  if (!vars) return template;
  return template.replace(/\{(\w+)\}/g, (_, k: string) =>
    vars[k] != null ? String(vars[k]) : `{${k}}`,
  );
}

export function I18nProvider({ children }: { children: ReactNode }) {
  const [locale, setLocaleState] = useState<Locale>("pl");

  useEffect(() => {
    try {
      const saved = localStorage.getItem(STORAGE_KEY) as Locale | null;
      if (saved === "pl" || saved === "en") setLocaleState(saved);
    } catch {
      /* ignore */
    }
  }, []);

  const setLocale = useCallback((l: Locale) => {
    setLocaleState(l);
    try {
      localStorage.setItem(STORAGE_KEY, l);
    } catch {
      /* ignore */
    }
    if (typeof document !== "undefined") {
      document.documentElement.lang = l;
    }
  }, []);

  useEffect(() => {
    document.documentElement.lang = locale;
  }, [locale]);

  const t = useCallback<TFunc>(
    (key, vars) => {
      const dict = DICTS[locale] ?? pl;
      const raw = dict[key] ?? DICTS.en[key] ?? key;
      return format(raw, vars);
    },
    [locale],
  );

  const value = useMemo(() => ({ locale, setLocale, t }), [locale, setLocale, t]);

  return <Ctx.Provider value={value}>{children}</Ctx.Provider>;
}

export function useI18n() {
  const ctx = useContext(Ctx);
  if (!ctx) throw new Error("useI18n must be used within I18nProvider");
  return ctx;
}

/** Compact PL | EN toggle for the app header. */
export function LanguageToggle() {
  const { locale, setLocale, t } = useI18n();
  return (
    <div
      className="flex items-center rounded border border-slate-300 bg-white p-0.5 text-xs"
      title={t("header.lang")}
      role="group"
      aria-label={t("header.lang")}
    >
      {(["pl", "en"] as Locale[]).map((l) => (
        <button
          key={l}
          type="button"
          onClick={() => setLocale(l)}
          className={`rounded px-2 py-1 font-semibold uppercase transition ${
            locale === l
              ? "bg-[#e87722] text-white"
              : "text-slate-500 hover:text-slate-800"
          }`}
        >
          {l}
        </button>
      ))}
    </div>
  );
}
