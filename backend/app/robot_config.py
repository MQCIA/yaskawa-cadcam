"""
Robot + external-axis configuration.

Production cell (``SYSTEM.SYS``): MA2010 (MA02010-A0*) on RECT-X (BS1), stations
S1/S2 TURN-1 and S3/S4 TURN-2, MOTOWELD-E 350A.

MA2010 link lengths, softlimits and pulse scaling come from the controller's own
``RC.PRM``; TOOL 0 comes from ``TOOL.CND``. The AR models are approximate and may
be used for visualisation only (no PULSE export).

WARNING: validate every path in MotoSim EG-VRC before loading the controller.
"""

from __future__ import annotations

import os
from dataclasses import dataclass

from .pulse_config import (
    MA2010_LIMITS_DEG,
    MA2010_PULSES_PER_DEGREE,
    STATION_PULSES_PER_DEGREE,
)

# TOOL.CND //TOOL 0, in the flange frame: TCP [mm] and Rx,Ry,Rz [deg].
TOOL0_TCP_MM: tuple[float, float, float] = (-54.280, 1.052, 415.702)
TOOL0_RPY_DEG: tuple[float, float, float] = (1.3119, -42.6215, -6.8387)


@dataclass(frozen=True)
class RobotModel:
    """Motoman 6R arm with a spherical wrist. Lengths in metres.

    The robot frame has its origin on the S axis at L-axis height (Motoman
    convention), so the height above the mounting face is not part of the model.
    """

    name: str
    reach_mm: float
    payload_kg: float
    a1: float  # S axis -> L axis, horizontal
    a2: float  # L axis -> U axis
    a3: float  # U axis -> R axis, vertical
    d4: float  # U axis -> wrist centre
    d6: float  # wrist centre -> flange
    limits_deg: tuple[tuple[float, float], ...]  # S,L,U,R,B,T
    pulses_per_degree: tuple[float, ...] | None = None  # None => no PULSE export
    approximate: bool = True


_AR_LIMITS = ((-170, 170), (-90, 155), (-175, 250), (-200, 200), (-150, 150), (-455, 455))

MODELS: dict[str, RobotModel] = {
    m.name: m
    for m in (
        # RC1G[1,3,5,8,12] = 150000, 760000, 200000, 1082000, 100000 micrometres.
        RobotModel(
            "MA2010", 2010, 10, 0.150, 0.760, 0.200, 1.082, 0.100,
            tuple(MA2010_LIMITS_DEG), tuple(MA2010_PULSES_PER_DEGREE), approximate=False,
        ),
        RobotModel("AR900", 927, 6, 0.040, 0.445, 0.040, 0.440, 0.080, _AR_LIMITS),
        RobotModel("AR1440", 1440, 6, 0.155, 0.614, 0.200, 0.640, 0.100, _AR_LIMITS),
        RobotModel("AR1730", 1730, 8, 0.160, 0.760, 0.200, 0.780, 0.100, _AR_LIMITS),
        RobotModel("AR2010", 2010, 12, 0.150, 0.760, 0.200, 1.082, 0.100, _AR_LIMITS),
        RobotModel("AR3120", 3124, 20, 0.155, 1.150, 0.250, 1.412, 0.100, _AR_LIMITS),
    )
}

AXIS_NAMES = ["S", "L", "U", "R", "B", "T"]


# ---------------------------------------------------------------------------
# External axes: production TURN station + optional H1000D placeholder.
# ---------------------------------------------------------------------------
@dataclass
class ExternalAxis:
    name: str
    kind: str            # "rotary" or "linear"
    axis_label: str      # DX200 external/station axis label, e.g. "ST1"
    qlim_deg: tuple[float, float] = (-360.0, 360.0)
    pulses_per_degree: float = 1000.0


@dataclass
class Positioner:
    name: str
    payload_kg: float
    axes: list[ExternalAxis]
    approximate: bool = True


# SYSTEM.SYS: S1/S2 TURN-1, S3/S4 TURN-2. Jobs coordinate via GROUP2 ST1.
POSITIONER_TURN_ST1 = Positioner(
    name="TURN-ST1",
    payload_kg=0.0,
    axes=[
        ExternalAxis(
            name="TURN-1",
            kind="rotary",
            axis_label="ST1",
            qlim_deg=(-360.0, 360.0),
            pulses_per_degree=STATION_PULSES_PER_DEGREE["ST1"][0],
        ),
    ],
    approximate=False,  # gear ratio from RC3G; mechanical limits still cell-specific
)

POSITIONER_H1000D = Positioner(
    name="H1000D",
    payload_kg=1000.0,
    axes=[
        ExternalAxis(
            name="H1000D-rotary",
            kind="rotary",
            axis_label="ST1",
            qlim_deg=(-360.0, 360.0),
            pulses_per_degree=STATION_PULSES_PER_DEGREE["ST1"][0],
        ),
    ],
)


# ---------------------------------------------------------------------------
# Active selection (override with env vars, e.g. ROBOT_MODEL=AR2010).
# ---------------------------------------------------------------------------
def _select_model() -> RobotModel:
    # Default MA2010 matches the production DX200 dump (SYSTEM.SYS R1: MA02010-A0*).
    key = os.getenv("ROBOT_MODEL", "MA2010").upper()
    if key not in MODELS:
        raise ValueError(
            f"Unknown ROBOT_MODEL '{key}'. Available: {', '.join(MODELS)}"
        )
    return MODELS[key]


def _select_positioner() -> Positioner:
    key = os.getenv("POSITIONER", "TURN-ST1").upper().replace("_", "-")
    if key in ("TURN-ST1", "TURN", "ST1"):
        return POSITIONER_TURN_ST1
    if key in ("H1000D", "H1000"):
        return POSITIONER_H1000D
    raise ValueError(f"Unknown POSITIONER '{key}'. Available: TURN-ST1, H1000D")


ACTIVE_MODEL: RobotModel = _select_model()
ACTIVE_POSITIONER: Positioner = _select_positioner()
