"""
FastAPI application: kinematics, DX200 postprocessing and CAD seam detection.

Run with:  uvicorn app.main:app --reload  (from the ``backend`` directory)
"""

from __future__ import annotations

import os
import tempfile

from fastapi import FastAPI, File, HTTPException, UploadFile
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import PlainTextResponse
from pydantic import BaseModel, Field

from .kinematics_engine import forward_kinematics, get_robot, solve_ik_path
from .dx200_postprocessor import PostprocessorConfig, WeldSegment, generate_jbi
from .path_planning import plan_from_seams
from .robot_config import ACTIVE_MODEL, ACTIVE_POSITIONER, AXIS_NAMES, MODELS
from .welding_config import (
    ACTIVE_POWER_SOURCE,
    LORCH_S8_SCHEDULES,
    WEAVE_FILES,
)

app = FastAPI(
    title="Yaskawa CAD/CAM prototype API",
    version="0.1.0-prototype",
    description=(
        "PROTOTYPE ONLY. Poses are the TOOL 0 TCP in the robot frame, metres. "
        "Never drive real hardware with this output without validation."
    ),
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],  # tighten for anything beyond local dev
    allow_methods=["*"],
    allow_headers=["*"],
)


# --------------------------------------------------------------------------- #
#  Schemas
# --------------------------------------------------------------------------- #
class TcpPoint(BaseModel):
    """TOOL 0 TCP in the robot frame: metres, Motoman Rx/Ry/Rz in degrees."""

    x: float
    y: float
    z: float
    rx: float = 0.0
    ry: float = 0.0
    rz: float = 0.0


class IkRequest(BaseModel):
    points: list[TcpPoint]
    q_seed_deg: list[float] | None = Field(
        default=None, description="Optional 6-value seed pose in degrees."
    )
    free_tool_roll: bool = Field(
        default=False, description="Let the solver choose the rotation about the torch axis."
    )


class WeldSegmentIn(BaseModel):
    start_index: int
    end_index: int
    weld_speed: float = 5.0  # mm/s
    arc_file: int = 1


class SeamIn(BaseModel):
    start: list[float]
    end: list[float]


class PlanRequest(BaseModel):
    seams: list[SeamIn]
    samples_per_seam: int = 5
    approach_height: float = 0.05
    weld_speed: float = 5.0  # mm/s
    arc_file: int = 1


class JbiRequest(BaseModel):
    points: list[TcpPoint]
    weld_segments: list[WeldSegmentIn] = []
    job_name: str = "WELD_AUTO"
    tool_no: int = 0
    move_speed: float = 10.0
    station: str = "ST1"
    station_deg: list[float] | None = Field(
        default=None, description="Optional per-point station rotation (deg)."
    )
    base_mm: float | None = Field(
        default=None, description="Rail position in the cell frame (mm); default 000.JBI park."
    )
    joint_angles_deg: list[list[float]] | None = Field(
        default=None,
        description="Optional per-point [S,L,U,R,B,T] deg — enables PULSE C# export.",
    )


# --------------------------------------------------------------------------- #
#  Endpoints
# --------------------------------------------------------------------------- #
@app.get("/api/robot")
def robot_info():
    robot = get_robot()
    return {
        "name": ACTIVE_MODEL.name,
        "reach_mm": ACTIVE_MODEL.reach_mm,
        "payload_kg": ACTIVE_MODEL.payload_kg,
        "dof": len(robot.limits_deg),
        "axis_names": AXIS_NAMES,
        "approximate_params": ACTIVE_MODEL.approximate,
        "joint_limits_deg": ACTIVE_MODEL.limits_deg,
        "pulses_per_degree": ACTIVE_MODEL.pulses_per_degree,
        "warning": (
            "MA2010 geometry and pulse scaling come from the DX200 dump (RC1G); "
            "other models are approximate. Validate in MotoSim before controller load."
        ),
    }


@app.get("/api/config")
def cell_config():
    """Full cell configuration: robot catalogue, positioner, power source."""
    return {
        "active_robot": ACTIVE_MODEL.name,
        "available_robots": [
            {"name": m.name, "reach_mm": m.reach_mm, "payload_kg": m.payload_kg}
            for m in MODELS.values()
        ],
        "positioner": {
            "name": ACTIVE_POSITIONER.name,
            "payload_kg": ACTIVE_POSITIONER.payload_kg,
            "axes": [
                {
                    "name": a.name,
                    "kind": a.kind,
                    "label": a.axis_label,
                    "qlim_deg": a.qlim_deg,
                    "pulses_per_degree": a.pulses_per_degree,
                }
                for a in ACTIVE_POSITIONER.axes
            ],
        },
        "power_source": {
            "name": ACTIVE_POWER_SOURCE.name,
            "interface": ACTIVE_POWER_SOURCE.interface,
            "default_argf": ACTIVE_POWER_SOURCE.default_argf,
            "default_weave": ACTIVE_POWER_SOURCE.default_weave,
            "schedules": [
                {
                    "condition_no": s.condition_no,
                    "lorch_job": s.lorch_job,
                    "argf": s.lorch_job,
                    "current_a": s.current_a,
                    "voltage_v": s.voltage_v,
                    "wire_speed": s.wire_speed,
                    "travel_speed": s.travel_speed,
                    "default_weave": s.default_weave,
                    "arcsrt_en": s.arcsrt_en,
                    "process": s.process,
                    "gas": s.gas,
                    "note": s.note,
                }
                for s in LORCH_S8_SCHEDULES.values()
            ],
            "weaves": [
                {
                    "wev_no": w.wev_no,
                    "mode": w.mode,
                    "amp_l_mm": w.amp_l_mm,
                    "amp_r_mm": w.amp_r_mm,
                    "angle_l_deg": w.angle_l_deg,
                    "angle_r_deg": w.angle_r_deg,
                    "frequency_hz": w.frequency_hz,
                    "used_in_jobs": w.used_in_jobs,
                }
                for w in WEAVE_FILES.values()
            ],
        },
        "warning": "Validate pulse jobs in MotoSim before loading the DX200.",
    }


@app.post("/api/calculate-ik")
def calculate_ik(req: IkRequest):
    if not req.points:
        raise HTTPException(400, "No points supplied")
    points = [p.model_dump() for p in req.points]
    return solve_ik_path(
        points, q_seed_deg=req.q_seed_deg, free_tool_roll=req.free_tool_roll
    )


@app.post("/api/plan-path")
def plan_path(req: PlanRequest):
    """Turn detected seams into an ordered TCP path + weld ranges."""
    if not req.seams:
        raise HTTPException(400, "No seams supplied")
    planned = plan_from_seams(
        [s.model_dump() for s in req.seams],
        samples_per_seam=req.samples_per_seam,
        approach_height=req.approach_height,
        weld_speed=req.weld_speed,
        arc_file=req.arc_file,
    )
    return {
        "points": planned.points,
        "weld_segments": [
            {"start_index": w.start_index, "end_index": w.end_index,
             "weld_speed": w.weld_speed, "arc_file": w.arc_file}
            for w in planned.weld_segments
        ],
    }


@app.post("/api/forward-kinematics")
def fk(q_deg: list[float]):
    if len(q_deg) != len(AXIS_NAMES):
        raise HTTPException(400, f"Expected {len(AXIS_NAMES)} joint values")
    return forward_kinematics(q_deg)


@app.post("/api/generate-jbi", response_class=PlainTextResponse)
def generate_job(req: JbiRequest):
    if not req.points:
        raise HTTPException(400, "No points supplied")
    if req.joint_angles_deg is not None:
        if ACTIVE_MODEL.pulses_per_degree is None:
            raise HTTPException(422, f"No pulse scaling for {ACTIVE_MODEL.name}")
        if len(req.joint_angles_deg) != len(req.points):
            raise HTTPException(422, "joint_angles_deg must have one row per point")
    cfg = PostprocessorConfig(
        job_name=req.job_name,
        tool_no=req.tool_no,
        move_speed=req.move_speed,
        station=req.station,
        base_mm=req.base_mm,
    )
    segments = [
        WeldSegment(
            start_index=s.start_index,
            end_index=s.end_index,
            weld_speed=s.weld_speed,
            arc_file=s.arc_file,
        )
        for s in req.weld_segments
    ]
    try:
        return generate_jbi(
            [p.model_dump() for p in req.points],
            segments,
            cfg,
            station_deg=req.station_deg,
            joint_angles_deg=req.joint_angles_deg,
        )
    except (KeyError, ValueError) as exc:
        raise HTTPException(422, str(exc)) from exc


@app.post("/api/analyze-cad")
async def analyze_cad(
    file: UploadFile = File(...),
    angle_tol_deg: float = 20.0,
    target_angle_deg: float = 90.0,
):
    # Imported lazily so the rest of the API works even without trimesh present.
    from .cad_analysis import detect_seams

    suffix = os.path.splitext(file.filename or "")[1] or ".stl"
    with tempfile.NamedTemporaryFile(delete=False, suffix=suffix) as tmp:
        tmp.write(await file.read())
        tmp_path = tmp.name
    try:
        return detect_seams(
            tmp_path, angle_tol_deg=angle_tol_deg, target_angle_deg=target_angle_deg
        )
    except Exception as exc:  # noqa: BLE001
        raise HTTPException(422, f"Could not analyze file: {exc}") from exc
    finally:
        os.unlink(tmp_path)


@app.get("/")
def root():
    return {
        "service": "Yaskawa CAD/CAM prototype",
        "status": "ok",
        "disclaimer": "Prototype. Validate in MotoSim.",
    }
