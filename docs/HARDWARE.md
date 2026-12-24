# Cell hardware configuration

Production dump: `reference/robot-cell-dx200` (see [CELL.md](CELL.md)).

| Component | Value | Where configured |
|-----------|--------|------------------|
| Robot | Yaskawa **MA2010** (MA02010-A0*) on DX200 | `backend/app/robot_config.py` (`ROBOT_MODEL=MA2010`) |
| Base | **RECT-X** → INFORM **BS1** | `BC#` = cell X in mm × 159.278 |
| Positioner | **TURN ST1** (S1–S4 TURN) | `POSITIONER=TURN-ST1` |
| Power source | **MOTOWELD-E Series 350A** | `backend/app/welding_config.py` |
| Pulse↔deg/mm | `RC.PRM` RC1G–RC6G | `backend/app/pulse_config.py` |

## Robot (MA2010)

Link lengths, limits and **pulse-per-degree** values come from `RC.PRM`. The AR models
are approximate and have no pulse scaling, so PULSE export is refused for them.

```bash
ROBOT_MODEL=MA2010 POSITIONER=TURN-ST1 uvicorn app.main:app --reload
```

Validate FK / pulse jobs against the pendant and MotoSim before any controller load.

## Positioner (TURN ST1)

Jobs use `///GROUP2 ST1` with `EC#=pulse,0` (TURN-1). Scaling is **1934.22 pulse/°**
(170:1 gear, `RC3G`). Optional `POSITIONER=H1000D` keeps the older UI placeholder.

## Power source (Motoweld-E)

Cell jobs use plain `ARCON` / `ARCOF` (no `ASF#`). UI schedule numbers are examples
only — real amps/volts live in `ARCSRT.CND` / macros on the controller.
