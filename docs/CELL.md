# Production DX200 cell (dump from the robot pendant / CF)

Parsed from `D:\YASKAWA\z robota` → `reference/robot-cell-dx200` (2026-09-15).

## Hardware

| Item | Value |
|------|--------|
| Controller | DX200 `DN2.27.00A(US/PL)` — **ARC WELDING** |
| Robot R1 | **MA02010-A0\*** (MA2010) |
| Base B1 | **RECT-X** (linear travel) → INFORM group **BS1** |
| Station | S1–S4 **TURN** → INFORM group **ST1** |
| Welder | **MOTOWELD-E Series 350A** (`WELDER.DAT`) |
| TOOL 0 TCP | `-54.280, 1.052, 415.702` mm |
| TOOL 0 RPY | `1.3119, -42.6215, -6.8387` deg |

## Pulse scaling (mined)

From `RC.PRM` (`RC1G` softlimits + MA2010 limits, `RC2G`–`RC6G` drive ratios).
Implemented in `backend/app/pulse_config.py` and `frontend/lib/weldProgram.ts` (`CELL_PULSE`),
checked against the controller's own calibration in `backend/tests/test_mechanics.py`.

| Axis | Softlimit pulses (±) | Limit deg | ≈ pulses/deg |
|------|----------------------|-----------|--------------|
| S | ±241449 | ±180 | **1341.38** |
| L | +295690 / −200306 | +155 / −105 | **1907.68** |
| U | +254863 / −136989 | +160 / −86 | **1592.89** |
| R | ±153430 | ±150 | **1022.87** |
| B | +88222 / −132333 | +90 / −135 | **980.24** |
| T | ±95499 | ±210 | **454.76** |
| ST1, ST2 (TURN-1) | gear 170:1 (`RC3G[980]`) | | **1934.22** |
| ST3, ST4 axis 1 (tilt) | gear 119:1 (`RC5G[980]`) | | **1353.96** |
| ST3, ST4 axis 2 (rotate) | gear 153:1 (`RC5G[981]`) | | **1740.80** |
| BS1 (RECT-X) | 25.716 mm/rev (`RC2G[980]`) | | **159.278 pulses/mm** |

The old station value 1019.69 read the `-91771` step in `RBCALIB.DAT` as 90°. FK of the
calibration poses shows it is about 53° on axis 2 of ST3.

Encoder resolution (`SV1G`): **4096**.

## Robot mechanics

- **Link lengths** `RC1G[1,3,5,8,12]` = 150 / 760 / 200 / 1082 / 100 mm (the MA2010 URDF agrees).
- **Joint signs:** L+ leans forward, U+ raises the forearm, R/B/T turn about the negative URDF axes.
- **Robot frame:** origin on the S axis at L-axis height, 505 mm above the mounting face.
  X runs **along the rail**, ST1/ST2 are on +Y, ST3/ST4 on −Y.
- **Tool angles:** fixed axes, `R = Rz·Ry·Rx`. TOOL 0 is a bent torch: its axis leaves the
  flange at about 43°, 416 mm out. IK must solve for this TCP, not for the flange.
- **Rail:** `BC# / 159.278` = position in the cell frame in mm; the park pulse 878036 is 5513 mm.
- **Speeds:** `V=` is mm/s. The taught 3.3 / 4.2 / 5.0 / 5.8 / 6.7 / 7.5 are 20–45 cm/min in steps of 5.
- **Weld start:** move onto the seam, then `TIMER`, `MACRO1`, `ARCON`, `WVON`.

Evidence: FK of the `RBCALIB.DAT` poses lands within about 15 mm of the ST3 and ST4 origins
stored by the controller (`SRANG`), and `1-DEFRO-5.JBI` turns ST3 by 363° for a full
circumferential weld.

**Not verified:** ST1 and ST2 have no calibration block. Their gear ratio rests on the
parameter alone; the rotation sign, axis position and height are estimates from taught welds.
The pedestals are drawn as close together as the taught poses allow without touching the arm or
torch (drive housings at least 0.94 m from the ST1 centre and 1.24 m from the ST2 centre), so the
real ones can only be further apart. `frontend/tests/clearance.test.ts` checks this.

## Path planning

`frontend/lib/planner.ts` chooses the torch roll at every point, and "Plan motions" the rail position:

1. Arm and torch body stay at least 50 mm from everything; the nozzle, which works
   inside the joint, keeps 2 mm from the part and 10 mm from the table frame.
2. Beyond that, more room around the arm is preferred, up to 0.6 m.
3. Among similar paths the wrist (R, B, T) moves rather than the arm (S, L, U).

The torch turns only about its own axis. The travel angle is held, because the taught straight
welds hold it within 1°.

## Real job grammar (see `jobs/000.JBI`)

```
///NPOS n,n,n,0,0,0
///TOOL 0
///POSTYPE PULSE
C#####=s,l,u,r,b,t     (joint pulses)
BC#####=…              (base RECT-X pulses)
EC#####=a,b            (station pulses; TURN-1 → a,0)
///GROUP1 RB1,BS1
///GROUP2 ST1
MOVJ C# BC# VJ=… DEC=20  +MOVJ EC# VJ=…
ARCON / ARCOF
WVON WEV#(n) / WVOF
MACRO1 MJ#(0) ARGFn
```

No `ARCON ASF#(...)` on this cell — conditions come from `ARCSRT.CND` / macros.

## Motoweld ARGF / WEAV / TouchSense (M3)

Full map: **[CELL_WELD_MAP.md](CELL_WELD_MAP.md)** · code: `backend/app/welding_config.py`.

| Topic | Dump fact |
|-------|-----------|
| `MACRO1 MJ#(0) ARGFn` | Motoweld **PROG-NR = n** (`MACRO.DAT` MACRO1 1, tag `PROG-NR:`) |
| `ARCSRT.CND` | All 1000 EN blocks identical → **200 A / 20.0 V / 100 %** |
| Live ARGF | **1, 4, 5, 8** (also 6, 10) — travel V≈4.2–7.5 in jobs |
| `WEV#(1)` | 2 mm / 70° / 2 Hz |
| `WEV#(15)` | 3 mm / 45° / 3 Hz |
| `WEV#(16)` | 2 mm / 45°·0° / 2 Hz |
| `WEV#(21)` | 4 mm L / 2 Hz — **default** production weave |
| TouchSense | `SRCH-1D1.JBI`: `MOVL P001 V=15.0 SRCH RIN#(1)=ON T=0.20 DIS=10.0` |

## App integration

- Default robot model: **MA2010** (`ROBOT_MODEL=MA2010`)
- Default positioner: **TURN-ST1** (`POSITIONER=TURN-ST1`)
- Default JBI profile: **`ma2010_cell`**
- Pass IK `joint_angles_deg` into `generate_jbi` / `/api/generate-jbi` → full **PULSE** C#
- Without joints the API writes a RECTAN listing marked `REVIEW ONLY`
- The viewer computes joints in the browser (`frontend/lib/kinematics.ts`) and exports exactly
  the joints it shows; it refuses to export when a point is out of reach

Large binaries (`CMOS.BIN`, `ALL.PRM`, …) stay under `reference/` (gitignored).

## Agent index

- **Weld / ARGF / WEAV map:** [CELL_WELD_MAP.md](CELL_WELD_MAP.md)
- **Per-file dump catalog:** [CELL_DUMP_CATALOG.md](CELL_DUMP_CATALOG.md)
- **Machine scan JSON:** [_dump_scan.json](_dump_scan.json)
- **Cursor skill:** `.cursor/skills/dx200-cell-dump/` (lookup + concept gaps)
