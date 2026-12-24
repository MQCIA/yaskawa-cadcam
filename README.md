# Yaskawa CAD/CAM Prototype (DX200 · MA2010)

[![CI](https://github.com/MQCIA/yaskawa-cadcam/actions/workflows/ci.yml/badge.svg)](https://github.com/MQCIA/yaskawa-cadcam/actions/workflows/ci.yml)

A **prototype** welding CAD/CAM web application for a Yaskawa 6-axis welding
cell: a 3D workspace (React-Three-Fiber), a kinematics backend
(FastAPI + closed-form IK), a Yaskawa DX200 `.JBI` postprocessor, and a CAD
seam-detection endpoint.

**Roadmap:** [`docs/ROADMAP.md`](docs/ROADMAP.md) · **Cell:** [`docs/CELL.md`](docs/CELL.md) · **Dump catalog:** [`docs/CELL_DUMP_CATALOG.md`](docs/CELL_DUMP_CATALOG.md)

**Configured cell** (see [`docs/HARDWARE.md`](docs/HARDWARE.md) / [`docs/CELL.md`](docs/CELL.md)):
- Robot: **Yaskawa MA2010** (MA02010-A0*) on DX200 — default `ROBOT_MODEL=MA2010`
  (AR-series catalogue still selectable)
- Base / station: **RECT-X (BS1)** + **TURN (ST1)** — default `POSITIONER=TURN-ST1`
- Power source: **MOTOWELD-E Series 350A** (plain `ARCON`; no `ASF#` on this cell)
> ## ⚠️ SAFETY — READ BEFORE DOING ANYTHING WITH REAL HARDWARE
>
> This project **cannot** and **does not** guarantee "immediate, error-free"
> operation on a physical robot, and no software honestly can. It drives an
> industrial arc-welding manipulator; incorrect output causes collisions,
> equipment damage, fire and injury.
>
> MA2010 geometry, limits and pulse scaling come from one controller's parameter
> dump and fit that cell only. Before this is anything more than a visualiser you MUST:
> 1. Measure the ST1/ST2 rotation axis, height and rotation sign and enter them in
>    `frontend/lib/cell.ts`. The shipped values are **estimates**.
> 2. Compare a few exported poses with the pendant, and confirm that TOOL 0 on the
>    controller still matches `robot_config.py`.
> 3. Dry-run **every** generated path in **MotoSim EG-VRC** with collision
>    checking, and have a qualified Yaskawa integrator sign off, before loading
>    onto a live controller.
>
> Treat all generated code as a draft for expert review, never as
> ready-to-run.

---

## Architecture

```
frontend/   Next.js 14 (App Router) + TypeScript + Tailwind
            React-Three-Fiber 3D workspace, axis jog sliders, CAD upload
backend/    FastAPI + numpy + trimesh
            kinematics engine, DX200 postprocessor, CAD seam detection
```

### Phase 1 — 3D frontend (`frontend/`)
- `components/RobotWorkspace.tsx` — `<Canvas>` with `OrbitControls`, an
  infinite `Grid` floor, and multi-source lighting.
- **Real example models** (see [`docs/MODELS.md`](docs/MODELS.md)): a "Robot
  model" dropdown loads articulated **Yaskawa MOTOMAN-AR2010** or **MA2010**
  (URDF + STL, 6 axes) and a "Positioner" dropdown loads a **MotoPos D500**
  2-axis rotary positioner — both driven by the sliders. The travel rail can
  use TSL-600 style meshes. Models are vendored from ROS-Industrial `motoman`
  (Apache-2.0) / Verbotics visual dump and served from `public/models/`.
  `components/UrdfModel.tsx` / `WeldUrdfRobot.tsx` load them with `urdf-loader`.
- `components/YaskawaManipulator.tsx` — a "Procedural placeholder" option: a
  **nested** kinematic chain (base → S → L → U → R → B → T) built from
  primitives, for when no mesh model is loaded.
- `components/AxisSliders.tsx` — per-axis sliders bound to React state.

To add your exact AR model or the H1000D positioner, follow
[`docs/MODELS.md`](docs/MODELS.md) (download meshes + xacro, run
`tools/xacro_to_urdf.py`, register in `frontend/lib/models.ts`).

### Phase 2 — Kinematics backend (`backend/app/kinematics_engine.py`)
- Closed-form FK/IK for the TOOL 0 TCP with controller joint signs and softlimits.
  `frontend/lib/kinematics.ts` is the same solver for the browser.
- `POST /api/calculate-ik` — takes an ordered list of TCP poses
  `{x,y,z,rx,ry,rz}` (robot frame, metres) and returns the 6 joint angles per point
  in one continuous arm configuration, or `null` for points out of reach.

### Phase 3 — DX200 postprocessor (`backend/app/dx200_postprocessor.py`)
- Converts a path into an INFORM III `.JBI` in the layout of the production jobs
  (`000.JBI`): PULSE `C#`/`BC#`/`EC#`, `RB1,BS1` + station group, `MACRO1`,
  `ARCON`/`ARCOF`, `WVON`/`WVOF`. A `cartesian_review` profile writes RECTAN.
- `POST /api/generate-jbi`.

### Phase 4 — CAD seam detection (`backend/app/cad_analysis.py`)
- `POST /api/analyze-cad` — loads a mesh and returns candidate fillet seams:
  internal edges with a dihedral angle near 90° that are **concave**. Returns
  3D start/end segments for the frontend to highlight in red.
- STL/OBJ/PLY/GLB load natively; **STEP** needs an extra converter
  (`pip install cascadio`, or a `gmsh` backend). B-Rep-accurate seam
  recognition really needs OpenCASCADE (`pythonocc-core`) — see limitations.

---

## Live preview (GitHub Pages)

A static export of the 3D workspace is auto-deployed on every push to `main`:

**https://mqcia.github.io/yaskawa-cadcam/**

The preview runs entirely client-side: simulation, IK and `.JBI` export work without a
server. Only CAD seam analysis needs the FastAPI backend — run it locally or deploy it
separately, and point `NEXT_PUBLIC_API_URL` at it.

The static build is produced with `STATIC_EXPORT=1 NEXT_PUBLIC_BASE_PATH=/yaskawa-cadcam
npm run build` (see `.github/workflows/pages.yml`).

## Quick start (Docker)

```bash
docker compose up --build
# frontend -> http://localhost:3000   backend -> http://localhost:8000 (/docs)
```

Or use the Makefile: `make help` lists all targets (`backend-dev`,
`frontend-dev`, `backend-test`, `pipeline`, `up`, …).

## End-to-end pipeline demo

Runs every phase without a server (CAD mesh → seam detection → path planning →
inverse kinematics → DX200 `.JBI`) and writes `backend/out/WELD_AUTO.JBI`:

```bash
cd backend && . .venv/bin/activate && python pipeline_example.py
```

The combined `POST /api/plan-path` endpoint turns detected seams into an ordered
TCP path (approach → welded points → retract) plus the weld ranges for ARCON/ARCOF.

## Tests

```bash
cd backend && . .venv/bin/activate && pip install -r requirements-dev.txt && python -m pytest -q
cd frontend && npm test
```

## Running locally

### Backend
```bash
cd backend
python -m virtualenv .venv && source .venv/bin/activate   # or python -m venv
pip install -r requirements.txt
uvicorn app.main:app --reload            # http://localhost:8000  (/docs for Swagger)
python smoke_test.py                     # offline verification of all modules
```

### Frontend
```bash
cd frontend
npm install
npm run dev                              # http://localhost:3000
# set NEXT_PUBLIC_API_URL if the backend is not on http://localhost:8000
```

---

## Known limitations / honest status
- **Robot, rail and TOOL 0** match the controller's parameters and its ST3/ST4
  calibration to about 15 mm. Nothing has been compared with MotoSim or a pendant.
- **ST1/ST2** position, height and rotation sign are estimates.
- **Collisions:** the arm and torch are checked as capsules around their meshes against
  boxes for the drawn cell. Cables, the turning S-axis casting and clamps are not
  modelled, and the result is only as good as the estimated ST1/ST2 layout.
- **Reach:** "Plan motions" picks the rail position; it does not move during the
  program. The UI names unreachable points and blocks the export.
- **TouchSense** is simulated but not exported (see `docs/CELL_WELD_MAP.md`).
- **Imported CAD** only shows detected seams; it does not become a weld program yet.
- **Weld parameters** are not a qualified WPS.
- **STEP** import is optional and not wired by default; seam detection is a
  tessellation heuristic on single solids — multi-body contact detection needs
  a real CAD kernel.
- No authentication or persistence.

These are the pieces that must be filled in with your real data and validated
in simulation before any production use.

---

## Publishing this repository

This repository was initialised locally (branch
`cursor/yaskawa-cadcam-prototype-868a`). To publish it to your own remote:

```bash
# from the repo root
git remote add origin <your-repo-url>     # e.g. git@github.com:you/yaskawa-cadcam.git
git push -u origin cursor/yaskawa-cadcam-prototype-868a
# or publish it as main:
git branch -M main && git push -u origin main
```

Create the empty remote repo first (e.g. `gh repo create yaskawa-cadcam --private`).
