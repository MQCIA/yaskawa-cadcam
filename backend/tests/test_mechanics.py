"""Check the robot model against measurements taken from the production controller."""

from __future__ import annotations

import re
from pathlib import Path

import numpy as np
import pytest
from fastapi.testclient import TestClient

from app.dx200_postprocessor import PostprocessorConfig, WeldSegment, generate_jbi
from app.kinematics_engine import (
    _fk_matrix,
    forward_kinematics,
    rpy_to_matrix,
    solve_ik_path,
)
from app.main import app
from app.pulse_config import (
    BASE_PULSES_PER_MM,
    MA2010_PULSES_PER_DEGREE,
    STATION_PULSES_PER_DEGREE,
    joint_pulses_to_deg,
)
from app.robot_config import MODELS

CELL = Path(__file__).parent / "fixtures" / "robot-cell"
MA2010 = MODELS["MA2010"]


def _rc(group: int) -> list[int]:
    text = (CELL / "RC.PRM").read_text(encoding="latin-1")
    block = re.search(rf"^///RC{group}G\s*$(.*?)(?=^//|\Z)", text, re.M | re.S)
    return [int(v) for v in re.findall(r"-?\d+", block[1])]


def _calibration(station: int):
    """TCP points [mm], station pulses, rail pulse and station origin of one RBCALIB block."""
    text = (CELL / "RBCALIB.DAT").read_text(encoding="latin-1")
    block = text.split(f"//RBCALIB {station}")[1].split("//RBCALIB")[0]
    pulses = [[int(v) for v in c.split(",")] for c in re.findall(r" C\d+=(\S+)", block)]
    tcp = [_fk_matrix(joint_pulses_to_deg(c), MA2010)[1] * 1000 for c in pulses]
    ec = [[int(v) for v in e.split(",")] for e in re.findall(r" E\d+=(\S+)", block)]
    bc = int(re.search(r" B0000=(\d+)", block)[1])
    origin = [float(v) for v in re.search(r"SRANG (\S+)", block)[1].split(",")[:3]]
    return tcp, ec, bc, np.array(origin)


def _circle(a, b, c):
    u, v = b - a, c - a
    n = np.cross(u, v)
    centre = a + (np.cross(n, u) * (v @ v) + np.cross(v, n) * (u @ u)) / (2 * n @ n)
    return centre, n / np.linalg.norm(n)


def _arc_deg(a, b, c):
    """Unsigned angle swept from a to c on the circle through a, b, c."""
    o, n = _circle(a, b, c)
    total = 0.0
    for p, q in ((a, b), (b, c)):
        x, y = p - o, q - o
        total += np.degrees(np.arctan2(n @ np.cross(x, y), x @ y))
    return total


def test_link_lengths_match_controller():
    rc = _rc(1)
    mm = [round(v * 1000) for v in (MA2010.a1, MA2010.a2, MA2010.a3, MA2010.d4, MA2010.d6)]
    assert [rc[i] for i in (1, 3, 5, 8, 12)] == [v * 1000 for v in mm]


def test_pulse_scaling_gives_round_axis_speeds():
    speeds = [p / s for p, s in zip(_rc(1)[956:962], MA2010_PULSES_PER_DEGREE)]
    assert speeds == pytest.approx([197, 190, 210, 410, 410, 610], abs=0.1)


@pytest.mark.parametrize("station", [3, 4])
def test_station_ratio_from_calibration_arcs(station):
    tcp, ec, _, _ = _calibration(station)
    tilt, rotate = STATION_PULSES_PER_DEGREE[f"ST{station}"]
    assert abs(ec[2][1] - ec[0][1]) / _arc_deg(*tcp[:3]) == pytest.approx(rotate, rel=0.03)
    assert abs(ec[4][0] - ec[2][0]) / _arc_deg(*tcp[2:]) == pytest.approx(tilt, rel=0.03)


@pytest.mark.parametrize("station", [3, 4])
def test_station_origin_matches_controller(station):
    """FK + rail scale must land where the controller measured the station."""
    tcp, _, bc, origin = _calibration(station)
    o2, n2 = _circle(*tcp[:3])
    o1, n1 = _circle(*tcp[2:])
    k = np.linalg.lstsq(np.array([n1, -n2]).T, o2 - o1, rcond=None)[0]
    found = (o1 + k[0] * n1 + o2 + k[1] * n2) / 2 + [bc / BASE_PULSES_PER_MM, 0, 0]
    assert np.linalg.norm(found - origin) < 15.0


def test_rail_and_station_gears_match_parameters():
    assert BASE_PULSES_PER_MM == pytest.approx(4096 / (_rc(2)[980] / 1000))
    for group, station in ((3, "ST1"), (4, "ST2"), (5, "ST3"), (6, "ST4")):
        rc = _rc(group)
        for i, ppd in enumerate(STATION_PULSES_PER_DEGREE[station]):
            assert ppd == pytest.approx(4096 * rc[980 + i] / rc[972 + i] / 360)


def test_circumferential_job_is_one_turn():
    """1-DEFRO-5.JBI welds once around a tube with the robot standing still."""
    turn = (726117 - 94527) / STATION_PULSES_PER_DEGREE["ST3"][1]
    assert 360 < turn < 370


def test_taught_welds_point_the_torch_down():
    text = (CELL / "12.JBI").read_text(encoding="latin-1")
    c13 = re.search(r"^C00013=(\S+)", text, re.M)[1]
    r, _ = _fk_matrix(joint_pulses_to_deg([int(v) for v in c13.split(",")]), MA2010)
    assert r[2, 2] < -0.95


def test_joint_signs():
    z = lambda q: forward_kinematics(q)["z"]  # noqa: E731
    home = z([0] * 6)
    assert z([0, 20, 0, 0, 0, 0]) < home  # L+ leans forward
    assert z([0, 0, 20, 0, 0, 0]) > home  # U+ raises the forearm


def test_ik_recovers_every_taught_pose():
    text = (CELL / "000.JBI").read_text(encoding="latin-1")
    taught = [
        joint_pulses_to_deg([int(v) for v in c.split(",")])
        for c in re.findall(r"^C\d+=(\S+)", text, re.M)
    ]
    res = solve_ik_path([forward_kinematics(q) for q in taught], q_seed_deg=taught[0])
    assert res["all_reachable"]
    assert np.allclose(res["joint_angles_deg"], taught, atol=1e-4)


def test_motoman_rpy_order():
    assert rpy_to_matrix(180, 0, 0)[:, 2] == pytest.approx([0, 0, -1])
    assert rpy_to_matrix(90, 0, 90)[:, 2] == pytest.approx([1, 0, 0], abs=1e-12)


def test_unreachable_points_are_reported():
    down = {"rx": 180.0, "ry": 0.0, "rz": 0.0}
    res = solve_ik_path(
        [{"x": 5.0, "y": 0, "z": 0, **down}, {"x": 0.9, "y": 0, "z": -0.1, **down}],
        free_tool_roll=True,
    )
    assert not res["all_reachable"]
    assert [d["success"] for d in res["diagnostics"]] == [False, True]


def test_arc_strikes_on_the_weld_start():
    pts = [{"x": 0.9, "y": y, "z": 0.1, "rx": 180} for y in (0.0, 0.1, 0.2, 0.3)]
    jbi = generate_jbi(pts, [WeldSegment(1, 2, arc_file=2)], PostprocessorConfig())
    inst = jbi.split("NOP\r\n")[1].splitlines()
    on = inst.index("ARCON")
    assert any("C00001" in line for line in inst[:on])
    assert not any("C00002" in line for line in inst[:on])
    assert "MACRO1 MJ#(0) ARGF5" in inst  # condition 2, not a fixed ARGF8


def test_softlimits_block_export():
    pts = [{"x": 1.0, "y": 0, "z": 0, "rx": 180}]
    with pytest.raises(ValueError, match="S axis"):
        generate_jbi(pts, joint_angles_deg=[[190, 0, 0, 0, 0, 0]])
    res = TestClient(app).post(
        "/api/generate-jbi",
        json={"points": pts, "joint_angles_deg": [[190, 0, 0, 0, 0, 0]]},
    )
    assert res.status_code == 422


def test_station_and_rail_reach_the_job():
    pts = [{"x": 1.0, "y": 0, "z": 0, "rx": 180}]
    jbi = generate_jbi(
        pts, config=PostprocessorConfig(station="ST3", base_mm=1000.0), station_deg=[90.0]
    )
    assert "///GROUP2 ST3" in jbi
    assert "EC00000=0,156672" in jbi
    assert "BC00000=159278" in jbi


def test_job_text_follows_the_controller_format():
    pts = [{"x": 0.9, "y": y, "z": 0.1, "rx": 180} for y in (0.0, 0.1, 0.2)]
    jbi = generate_jbi(pts, [WeldSegment(1, 2)])
    assert jbi.isascii() and jbi.endswith("END\r\n") and "\n" not in jbi.replace("\r\n", "")
    header, inst = jbi.split("//INST")
    assert "'" not in header
    comments = [line for line in inst.splitlines() if line.startswith("'")]
    assert comments and all(len(line) <= 33 for line in comments)
