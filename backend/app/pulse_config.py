"""
Pulse <-> degree / mm conversion for the production DX200 cell, read from the CF dump.

Sources (all cross-checked in ``tests/test_mechanics.py``)
-------
* Robot: ``RC.PRM`` / ``RC1G[924..937]`` softlimits paired with MA2010 joint limits.
  Check: ``RC1G[956..961]`` (max pulse/s) / pulses-per-degree gives the data-sheet
  axis speeds 197/190/210/410/410/610 deg/s.
* Rail RECT-X: ``RC2G[980]=25716`` = 25.716 mm per motor revolution.
* Stations: gear ratio ``RCnG[980..981] / RCnG[972..973]`` = 170 (TURN-1),
  119 and 153 (TURN-2, axis 1 and 2).
* Encoder: ``SV1G`` = 4096 pulses per motor revolution.

``RBCALIB.DAT`` confirms rail, ST3 and ST4 geometrically: FK of the taught
calibration poses reproduces the ratios and the station origins (``SRANG``).
ST1/ST2 have no calibration block, so their ratio rests on the parameter alone
and the sign of their rotation is unverified.
"""

from __future__ import annotations

from dataclasses import dataclass


# RC1G softlimits (pulses) — positive / negative per S,L,U,R,B,T
RC1G_SOFTLIMIT_POS = (241449, 295690, 254863, 153430, 88222, 95499)
RC1G_SOFTLIMIT_NEG = (-241449, -200306, -136989, -153430, -132333, -95499)

# URDF / MA2010 joint limits used to derive pulses_per_degree (deg)
MA2010_LIMITS_DEG: list[tuple[float, float]] = [
    (-180.0, 180.0),   # S
    (-105.0, 155.0),   # L
    (-86.0, 160.0),    # U
    (-150.0, 150.0),   # R
    (-135.0, 90.0),    # B
    (-210.0, 210.0),   # T
]


def _ppd_from_softlimits() -> list[float]:
    """pulses/deg = |softlimit_pulse| / |limit_deg| (avg of + and − sides)."""
    out: list[float] = []
    for i, (lo, hi) in enumerate(MA2010_LIMITS_DEG):
        pos = RC1G_SOFTLIMIT_POS[i] / hi if hi else 0.0
        neg = abs(RC1G_SOFTLIMIT_NEG[i] / lo) if lo else pos
        out.append((pos + neg) / 2.0)
    return out


# Derived: ≈ [1341.38, 1907.68, 1592.89, 1022.87, 980.24, 454.76]
MA2010_PULSES_PER_DEGREE: list[float] = _ppd_from_softlimits()

ENCODER_RESOLUTION: int = 4096  # SV1G, pulses per motor revolution

# RCnG[980..981] / RCnG[972..973]: motor turns per station-axis turn.
STATION_GEAR_RATIOS: dict[str, tuple[float, ...]] = {
    "ST1": (170.0,),
    "ST2": (170.0,),
    "ST3": (119.0, 153.0),
    "ST4": (119.0, 153.0),
}
STATION_PULSES_PER_DEGREE: dict[str, tuple[float, ...]] = {
    name: tuple(ENCODER_RESOLUTION * r / 360.0 for r in ratios)
    for name, ratios in STATION_GEAR_RATIOS.items()
}

BASE_MM_PER_MOTOR_REV: float = 25.716  # RC2G[980]
BASE_PULSES_PER_MM: float = ENCODER_RESOLUTION / BASE_MM_PER_MOTOR_REV  # ~159.278

BASE_PARK_PULSE: int = 878036  # jobs/000.JBI BC#


@dataclass(frozen=True)
class PulseConfig:
    """Cell pulse scaling used by the postprocessor."""

    robot_pulses_per_degree: tuple[float, ...] = tuple(MA2010_PULSES_PER_DEGREE)
    base_pulses_per_mm: float = BASE_PULSES_PER_MM
    base_park_pulse: int = BASE_PARK_PULSE
    encoder_resolution: int = ENCODER_RESOLUTION


CELL_PULSE = PulseConfig()


def deg_to_joint_pulses(
    q_deg: list[float],
    pulses_per_degree: list[float] | tuple[float, ...] | None = None,
) -> list[int]:
    """Convert S,L,U,R,B,T degrees → INFORM C# pulse integers."""
    ppd = list(pulses_per_degree or CELL_PULSE.robot_pulses_per_degree)
    if len(q_deg) != len(ppd):
        raise ValueError(f"Expected {len(ppd)} joint angles, got {len(q_deg)}")
    return [int(round(q * p)) for q, p in zip(q_deg, ppd)]


def joint_pulses_to_deg(
    pulses: list[int],
    pulses_per_degree: list[float] | tuple[float, ...] | None = None,
) -> list[float]:
    ppd = list(pulses_per_degree or CELL_PULSE.robot_pulses_per_degree)
    if len(pulses) != len(ppd):
        raise ValueError(f"Expected {len(ppd)} pulse values, got {len(pulses)}")
    return [p / s for p, s in zip(pulses, ppd)]


def check_softlimits(pulses: list[int]) -> None:
    """Raise if any C# pulse lies outside the controller's RC1G softlimits."""
    for axis, p, lo, hi in zip("SLURBT", pulses, RC1G_SOFTLIMIT_NEG, RC1G_SOFTLIMIT_POS):
        if not lo <= p <= hi:
            raise ValueError(f"{axis} axis pulse {p} outside softlimits [{lo}, {hi}]")


def station_deg_to_ec(
    rotate_deg: float,
    *,
    station: str = "ST1",
    tilt_deg: float = 0.0,
) -> tuple[int, int]:
    """Station angle -> EC# pair. TURN-1 is ``(rotate, 0)``, TURN-2 ``(tilt, rotate)``."""
    if station not in STATION_PULSES_PER_DEGREE:
        raise ValueError(f"Unknown station {station!r}")
    ppd = STATION_PULSES_PER_DEGREE[station]
    if len(ppd) == 1:
        if tilt_deg:
            raise ValueError(f"{station} has a single axis and cannot tilt")
        return int(round(rotate_deg * ppd[0])), 0
    return int(round(tilt_deg * ppd[0])), int(round(rotate_deg * ppd[1]))


def base_mm_to_bc(mm: float | None = None) -> int:
    """Rail position in the cell frame [mm] -> BC#. ``None`` keeps the 000.JBI park pulse."""
    if mm is None:
        return BASE_PARK_PULSE
    return int(round(mm * BASE_PULSES_PER_MM))
