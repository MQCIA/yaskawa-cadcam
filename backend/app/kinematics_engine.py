"""
Closed-form kinematics for Motoman 6R arms with a spherical wrist.

Conventions (checked against ``RBCALIB.DAT`` in ``tests/test_mechanics.py``):

* Joint signs are the controller's: L+ leans forward, U+ raises the forearm,
  R/B/T turn about the negative URDF axes. Zero = upper arm up, forearm level.
* Poses are the TCP (TOOL 0 included) in the robot frame, metres and degrees.
  ``rx, ry, rz`` are Motoman fixed-axis angles: ``R = Rz(rz) @ Ry(ry) @ Rx(rx)``.
* The tool Z axis points out of the torch, into the joint.

``frontend/lib/kinematics.ts`` mirrors this file; both test suites use the same
reference poses.
"""

from __future__ import annotations

import math

import numpy as np

from .pulse_config import joint_pulses_to_deg
from .robot_config import (
    ACTIVE_MODEL,
    AXIS_NAMES,
    TOOL0_RPY_DEG,
    TOOL0_TCP_MM,
    RobotModel,
)

# 000.JBI C00001 (weld start on ST1): picks the arm configuration used in production.
DEFAULT_SEED_DEG = joint_pulses_to_deg([95968, 1690, -72978, -76829, -57257, 78257])

_SINGULAR = 1e-6


def _rx(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _ry(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rz(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(rx: float, ry: float, rz: float) -> np.ndarray:
    a, b, c = (math.radians(v) for v in (rx, ry, rz))
    return _rz(c) @ _ry(b) @ _rx(a)


def matrix_to_rpy(r: np.ndarray) -> tuple[float, float, float]:
    ry = math.atan2(-r[2, 0], math.hypot(r[0, 0], r[1, 0]))
    if abs(math.cos(ry)) < 1e-9:
        return math.degrees(math.atan2(-r[1, 2], r[1, 1])), math.degrees(ry), 0.0
    return (
        math.degrees(math.atan2(r[2, 1], r[2, 2])),
        math.degrees(ry),
        math.degrees(math.atan2(r[1, 0], r[0, 0])),
    )


# Link 6 (X along the T axis) -> flange (Z along the T axis).
_FLANGE = rpy_to_matrix(180.0, -90.0, 0.0)
_TOOL_R = rpy_to_matrix(*TOOL0_RPY_DEG)
_TOOL_P = np.array(TOOL0_TCP_MM) / 1000.0


def get_robot() -> RobotModel:
    return ACTIVE_MODEL


def _fk_matrix(q_deg, model: RobotModel) -> tuple[np.ndarray, np.ndarray]:
    q1, q2, q3, q4, q5, q6 = (math.radians(float(v)) for v in q_deg)
    r1 = _rz(q1)
    r3 = r1 @ _ry(q2 - q3)
    wrist = (
        r1 @ (np.array([model.a1, 0, 0]) + _ry(q2) @ np.array([0, 0, model.a2]))
        + r3 @ np.array([model.d4, 0, model.a3])
    )
    r6 = r3 @ _rx(-q4) @ _ry(-q5) @ _rx(-q6)
    flange_r = r6 @ _FLANGE
    p = wrist + r6 @ np.array([model.d6, 0, 0]) + flange_r @ _TOOL_P
    return flange_r @ _TOOL_R, p


def forward_kinematics(q_deg: list[float], model: RobotModel = ACTIVE_MODEL) -> dict:
    """Joint angles [deg] -> TCP pose in the robot frame."""
    r, p = _fk_matrix(q_deg, model)
    rx, ry, rz = matrix_to_rpy(r)
    return {
        "x": float(p[0]), "y": float(p[1]), "z": float(p[2]),
        "rx": rx, "ry": ry, "rz": rz,
    }


def _nearest_turn(angle: float, ref: float, lo: float, hi: float) -> float | None:
    """The 360-degree equivalent of ``angle`` inside the limits, closest to ``ref``."""
    best = None
    for k in range(-2, 3):
        a = angle + 360.0 * k
        if lo - 1e-6 <= a <= hi + 1e-6 and (best is None or abs(a - ref) < abs(best - ref)):
            best = a
    return best


def _ik_all(
    r_tcp: np.ndarray, p_tcp: np.ndarray, ref: list[float], model: RobotModel
) -> list[list[float]]:
    """Every in-limit joint solution for a TCP pose (at most eight)."""
    flange_r = r_tcp @ _TOOL_R.T
    r6 = flange_r @ _FLANGE.T
    w = p_tcp - flange_r @ _TOOL_P - r6 @ np.array([model.d6, 0, 0])
    forearm = math.hypot(model.d4, model.a3)
    forearm_angle = math.atan2(model.a3, model.d4)
    radius = math.hypot(w[0], w[1])
    heading = math.atan2(w[1], w[0]) if radius > _SINGULAR else math.radians(ref[0])

    out: list[list[float]] = []
    for q1, r in ((heading, radius), (heading + math.pi, -radius)):
        x, z = r - model.a1, w[2]
        cos_elbow = (x * x + z * z - model.a2**2 - forearm**2) / (2 * model.a2 * forearm)
        if abs(cos_elbow) > 1.0:
            continue
        for elbow in (math.acos(cos_elbow), -math.acos(cos_elbow)):
            upper = math.atan2(z, x) - math.atan2(
                forearm * math.sin(elbow), model.a2 + forearm * math.cos(elbow)
            )
            q2 = math.pi / 2 - upper
            pitch = forearm_angle - (upper + elbow)
            q3 = q2 - pitch
            m = (_rz(q1) @ _ry(pitch)).T @ r6  # = Rx(-R) Ry(-B) Rx(-T)
            bend = math.acos(max(-1.0, min(1.0, m[0, 0])))
            if math.sin(bend) < _SINGULAR:
                # R and T are collinear: keep R at the reference, put the rest on T.
                a = -math.radians(ref[3])
                rest = _rx(-a) @ m
                wrists = [(a, bend, math.atan2(-rest[1, 2], rest[1, 1]))]
            else:
                a = math.atan2(m[1, 0], -m[2, 0])
                c = math.atan2(m[0, 1], m[0, 2])
                wrists = [(a, bend, c), (a + math.pi, -bend, c + math.pi)]
            for a, b, c in wrists:
                q = [math.degrees(v) for v in (q1, q2, q3, -a, -b, -c)]
                sol = [
                    _nearest_turn(v, ref[i], *model.limits_deg[i]) for i, v in enumerate(q)
                ]
                if all(v is not None for v in sol):
                    out.append(sol)  # type: ignore[arg-type]
    return out


def _step(a: list[float], b: list[float]) -> float:
    return max(abs(x - y) for x, y in zip(a, b))


def _follow(
    poses: list[tuple[np.ndarray, np.ndarray]],
    start: int,
    first: list[float],
    model: RobotModel,
) -> list[list[float] | None]:
    """Track the path from one start configuration, always taking the nearest solution."""
    chain: list[list[float] | None] = [None] * start + [first]
    prev = first
    for r, p in poses[start + 1 :]:
        sols = _ik_all(r, p, prev, model)
        best = min(sols, key=lambda q: _step(q, prev)) if sols else None
        chain.append(best)
        prev = best or prev
    return chain


def _score(chain: list[list[float] | None], seed: list[float]) -> tuple[int, float, float]:
    """Rank chains: fewest unreachable points, then smallest jump, then closest to seed."""
    ok = [q for q in chain if q is not None]
    jump = max((_step(a, b) for a, b in zip(ok, ok[1:])), default=0.0)
    return len(chain) - len(ok), round(jump), _step(ok[0], seed) if ok else math.inf


def solve_ik_path(
    points: list[dict],
    q_seed_deg: list[float] | None = None,
    *,
    free_tool_roll: bool = False,
    model: RobotModel = ACTIVE_MODEL,
) -> dict:
    """Solve an ordered TCP path in one continuous arm configuration.

    ``free_tool_roll`` lets the solver pick one constant rotation about the torch
    axis for the whole path; use it when only the torch direction is prescribed.
    Unreachable points come back as ``None``.
    """
    seed = [float(v) for v in (q_seed_deg or DEFAULT_SEED_DEG)]
    base = [
        (
            rpy_to_matrix(p.get("rx", 0.0), p.get("ry", 0.0), p.get("rz", 0.0)),
            np.array([p["x"], p["y"], p["z"]], dtype=float),
        )
        for p in points
    ]
    best: list[list[float] | None] = [None] * len(base)
    best_score = _score(best, seed)
    best_roll = 0.0
    for roll in range(0, 360, 10) if free_tool_roll else (0,):
        turn = _rz(math.radians(roll))
        poses = [(r @ turn, p) for r, p in base]
        start, firsts = next(
            ((i, s) for i, pose in enumerate(poses) if (s := _ik_all(*pose, seed, model))),
            (0, []),
        )
        for first in firsts:
            chain = _follow(poses, start, first, model)
            score = _score(chain, seed)
            if score < best_score:
                best, best_score, best_roll = chain, score, float(roll)

    solved = [q for q in best if q is not None]
    return {
        "axis_names": AXIS_NAMES,
        "joint_angles_deg": best,
        "diagnostics": [
            {"index": i, "success": q is not None} for i, q in enumerate(best)
        ],
        "all_reachable": len(solved) == len(best),
        "max_joint_step_deg": max(
            (_step(a, b) for a, b in zip(solved, solved[1:])), default=0.0
        ),
        "tool_roll_deg": best_roll,
    }
