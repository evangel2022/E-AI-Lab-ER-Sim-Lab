# ER-Sim Lab

### A Real-Physics Humanoid Robot Simulation Lab

<p>
  <img src="https://img.shields.io/badge/license-MIT-2ea44f" alt="MIT License">
  <img src="https://img.shields.io/badge/Python-3.14-blue" alt="Python 3.14">
  <img src="https://img.shields.io/badge/MuJoCo-4.2.0-orange" alt="MuJoCo 4.2.0">
  <img src="https://img.shields.io/badge/Web-React%20%2B%20Three.js-0d9488" alt="React and Three.js">
  <img src="https://img.shields.io/badge/Platform-Windows%2011%20Tested-blue" alt="Windows 11 Tested">
  <img src="https://img.shields.io/badge/E2E-P4%20%2B%20P5%20Passed-8957e5" alt="P4 and P5 Passed">
  <img src="https://img.shields.io/badge/Release-P6%20RC3.1-f07830" alt="P6 RC3.1">
</p>

**Author:** Lei Meng · **Email:** [evangel2022@163.com](mailto:evangel2022@163.com)

**A physics-based simulation environment for humanoid robot manipulation, warehouse logistics, and multi-robot interaction.**

[Quick Start](#quick-start) · [Features](#features) · [Documentation](#documentation)

![ER-Sim Lab — Warehouse Logistics task in the Web console](docs/images/hero_er_sim_lab.png)

*Warehouse Logistics (P4): a TALOS fixed-base cell after a verified two-carton shelf-to-pallet run. Task state, contact events, carton telemetry and final metrics are streamed live from MuJoCo over WebSocket.*

---

<a id="documentation"></a>

## Table of Contents

- [1. Why ER-Sim Lab?](#1-why-er-sim-lab)
- [2. What You Can Do](#2-what-you-can-do)
- [3. Demo Scenes & Screenshots](#3-demo-scenes--screenshots)
- [4. Features & Technical Highlights](#4-features--technical-highlights)
- [5. Architecture & Tech Stack](#5-architecture--tech-stack)
- [6. System Requirements](#6-system-requirements)
- [7. Installation](#7-installation)
- [8. Start, Deploy & Stop](#8-start-deploy--stop)
- [9. Usage Guide](#9-usage-guide)
- [10. Verification & Evidence](#10-verification--evidence)
- [11. Troubleshooting & FAQ](#11-troubleshooting--faq)
- [12. Known Limitations & Research Scope](#12-known-limitations--research-scope)
- [13. Project Status & Roadmap](#13-project-status--roadmap)
- [14. License & Third-Party Notices](#14-license--third-party-notices)
- [15. Author & Contact](#15-author--contact)

---

## 1. Why ER-Sim Lab?

Humanoid manipulation is expensive to test on hardware, hard to observe when it fails, and easy to fake in a demo. ER-Sim Lab was built around five concrete problems:

1. **Robotics experiments are expensive and hard to repeat.**
   A real robot arm, cameras, cups, cartons, a shelf and a safe workspace are costly to assemble, and every physical run starts from a slightly different state. ER-Sim Lab replaces that setup with MuJoCo scenes, reusable robot models and a deterministic reset/run loop, lowering the barrier to repeatable manipulation experiments.

2. **Animated demos cannot prove real physical manipulation.**
   Moving a mesh along a scripted curve shows nothing about grasp stability, friction or contact. Here, joint motion, object contact, friction, collisions and settling are computed by MuJoCo; the browser renders backend poses. Cargo positions are written by physics, not by client-side animation. Contact force, event traces and terminal states come from the simulation backend.

3. **Manipulation processes are hard to debug.**
   Seeing only the final result hides *why* a grasp failed. The Web console shows the 3D scene, current task phase, event timeline, contact counts and forces, perception overlays (where applicable), closed-loop error, placement error, recovery state and per-trial metrics — while the task is running.

4. **Complex tasks lack repeatable verification.**
   One successful demo is not evidence. The project runs frozen formal trial matrices, fault injection (`grasp_miss`, `slip`, `collision`, `timeout`, `unreachable`, abort), recovery attempts and explicit terminal-state checks. Successes and failures are both recorded; failure cases are retained rather than filtered out.

5. **Multi-robot interaction is hard to observe and reproduce.**
   Two-robot contact, approach/avoidance, blocking, push contests and interruption need synchronized state for both robots. ER-Sim Lab provides two independently controlled fixed-base TALOS arms in one MuJoCo world, with real tool–tool contact force, both robot state machines, event logs and interruption/recovery experiments — clearly labelled simulation-only research.

---

## 2. What You Can Do

| Capability | What it gives you | Maturity / evidence |
|---|---|---|
| **Home Service manipulation** | Coffee-cup grasping and transfer with a TALOS arm + project parallel-jaw adapter: fixed-base P1 cup transfer, P2 RGB-D adaptive closed-loop transfer, P3/P3.1 multi-cup handle capture, wrist-yaw alignment, recovery and telemetry. | Research pipeline, validated by frozen trials and browser E2E. P1 20/20 trials; P2 45/45 + 7/7 faults; P3/P3.1 generalization suites with disclosed limitations. |
| **Warehouse Logistics** | RGB-D carton recognition, shelf-to-pallet picking, continuous two-carton transfer, 2-carton stacking, 3-carton sequence, pallet stability checks, injected faults and recovery. | Validated: 13/14 formal trials, stack 2/2, 3-carton 2/2, faults 6/6, recovery 2/3; P4 browser E2E 34/34. |
| **Multi-Robot Interaction** | Two independent fixed-base TALOS arms exploring contact, approach/avoidance, blocking, attack/defence push contests, controller-hold interruption and recovery. | Simulation-only research: formal matrix 16/16 + guard 1/1; browser E2E 31/31. Not a real-world attack/defence system. |
| **Physics validation** | Real MuJoCo rigid-body dynamics, contact/friction/collision, explicit terminal states, event traces and machine-readable result matrices. | Frozen formal matrices and fault/recovery suites across P0–P5; evidence and SHA-256 manifests are retained in the project's internal release records. |
| **Web 3D visualization** | Real-time Three.js scene driven by authoritative backend poses: robots, props, shelf/pallet, cameras, lighting and environment assets. | 8 scenarios in one console; P4/P5 browser E2E passed in a clean RC2/RC3 environment (runtime unchanged in RC3.1). |
| **Task control & telemetry** | Start / abort / reset / pause (and single-step in applicable scenes), task-phase timeline, contact/force data, placement and stability metrics, recovery state, WebSocket status. | Server-authoritative controls and state; browser E2E covers normal, failure, abort, interrupt and refresh/reconnect paths. |

**Clear scope:** ER-Sim Lab is a **simulation research platform**. It does **not** claim real-robot hardware deployment, a general-purpose autonomous humanoid, arbitrary-environment generalization, or safety certification. See [Known Limitations](#12-known-limitations--research-scope).

---

## 3. Demo Scenes & Screenshots

All images below are **actual screenshots of the running application**. They were captured from the accepted P0–P5 scenes and the RC2/RC3 Web console; no AI concept art or composited fake results are used. Older screenshots may show fewer tabs (earlier milestones); the current RC3.1 console exposes all eight scenes.

### 3.1 Home Service — dining lab and cup transfer

The Home Service family covers `01 HOME SERVICE` (P0.1: powered stance, wave command, gravity probe on a dining set), `04 HOME GRASP` (P1: cup transfer), `05 HOME ADAPTIVE` (P2: RGB-D adaptive closed-loop cup transfer) and `06 HOME GENERALIST` (P3/P3.1: mug / espresso / tumbler with handle, yaw and recovery).

![Home Service scene with G1, dining table and gravity probe](docs/images/scene_home_service.png)

*`01 HOME SERVICE` (P0.1): Unitree G1 holds a powered stance beside a Poly Haven dining set while a gravity probe falls onto the table and settles under real contact physics.*

| Cup grasp — lift & carry (P1, `04 HOME GRASP`) | Cup placement — completed (P1, `04 HOME GRASP`) |
|---|---|
| ![Cup grasp and lift](docs/images/home_service_cup_grasp.png) | ![Cup placement completed](docs/images/home_service_cup_place.png) |
| *Real TALOS arm joints + project parallel-jaw adapter lift a porcelain cup; the UI shows phase, contact and telemetry. This run reports 8.0 mm XY error and 20.8 s task time.* | *The cup is placed on the target pad; `TASK_COMPLETED` / SUCCESS state, event log and final metrics are shown. The P1 formal matrix completed 20/20 trials.* |

### 3.2 Warehouse Logistics — P4 shelf-to-pallet handling

`07 WAREHOUSE LOGISTICS`: TALOS identifies coloured cartons from RGB-D, plans IK-checked grasps, transfers them shelf → pallet, verifies support/tilt/speed and reports per-carton placement error. It supports 2-carton, 2-carton stack and 3-carton layouts plus injected faults and recovery.

![Warehouse Logistics task completed](docs/images/warehouse_logistics_transfer.png)

*P4 two-carton run completed in the browser: TASK_COMPLETED, 2/2 cartons, both supported and stable, PASS in the panel. RC2 P4 browser E2E passed 34/34 checks (normal ×2, collision, abort, reload-after-terminal).*

![Warehouse Logistics collision failure](docs/images/warehouse_logistics_collision.png)

*Collision fault branch: a shifted approach makes real contact with the shelf structure → `COLLISION`; the UI shows FAILED and the failure reason, with no false success. E03 measured a 92.46 N shelf contact.*

### 3.3 Multi-Robot Interaction — P5 two-TALOS arena

`08 MULTI-ROBOT ARENA`: two independent fixed-base TALOS arms (A/B) share one MuJoCo world. Tool–tool contacts are real MuJoCo contacts; other robot collisions are intentionally disabled for this research scope. Behaviours: `contact`, `avoid`, `block`, `attack_defence`, `interrupt`.

![Multi-Robot Arena contact completed](docs/images/multi_robot_contact.png)

*P5 contact behaviour completed in the browser: real tool–tool contact, task state machine, peak force, contact episodes, minimum distance and PASS panel. RC2 P5 browser E2E passed 31/31 checks (contact ×2, interrupt/recovery, abort, reload mid-task).*

![Multi-Robot Arena interrupt and recovery](docs/images/multi_robot_interrupt_recovered.png)

*Interrupt / recovery: controller hold for a short window, then resumed approach with real contact and a normal terminal state.*

### 3.4 Arena Clash and auxiliary physics scenes

`03 ARENA CLASH` (P2/P3 research scene): two different humanoid models (G1 and TALOS) share a world; a controlled root-force impulse produces real robot-to-robot contact. `02 WAREHOUSE OPS` (P1 scene): a carton stack settles on a pallet under gravity, friction and contacts while G1 holds station.

| Arena Clash — dual-humanoid contact | Warehouse Ops — gravity/contact settling |
|---|---|
| ![Arena Clash contact](docs/images/arena_dual_humanoid_contact.png) | ![Warehouse Ops carton stack](docs/images/warehouse_ops_overview.png) |
| *`03 ARENA CLASH`: G1 / TALOS contact event in progress.* | *`02 WAREHOUSE OPS`: carton stack settles on the staging pallet.* |

### 3.5 Web console, task state and telemetry

![Home Generalist telemetry and completed task](docs/images/web_ui_telemetry.png)

*`06 HOME GENERALIST` (P3/P3.1): perception, grasp, lift, transport and place progress; telemetry, perception/estimate panel and SUCCESS state — all driven by the backend session.*

The console is more than a viewport: the side panel exposes task phase, server-authoritative controls, event timeline, contact and force telemetry, placement/stability metrics, recovery counters and WebSocket state. See [Usage Guide](#9-usage-guide) for controls per scene.

---

<a id="features"></a>

## 4. Features & Technical Highlights

- **Real physics, not canned animation.** MuJoCo 4.2.0 computes articulated joints, rigid-body contacts, friction and collisions at 1 ms simulation steps. The frontend renders authoritative backend poses and never writes cargo/tool positions.
- **Multiple validated robot scenarios.** Unitree G1 (29 DoF), PAL TALOS (44 DoF) and a project-designed parallel-jaw cup adapter; P4/P5 use TALOS fixed-base cells.
- **Perception in the loop.** RGB-D camera capture, HSV colour segmentation/connected components and back-projection estimate cartons, cups, handles, targets and obstacles. P4 uses perceived carton/slot poses for control; ground truth is only for offline diagnostics/evaluation.
- **Closed-loop control and explicit safety states.** IK pre-checks, joint/pose margins, contact feedback for grasp/slip detection, numeric guards and safe terminals (`IK_FAILED`, `GRASP_FAILED`, `OBJECT_DROPPED`, `COLLISION`, `TIMEOUT`, `RECOVERY_FAILED`, `ABORTED`, …).
- **Fault injection and recovery.** `grasp_miss`, `slip`, `collision`, `timeout`, `unreachable` and abort paths are exercised in formal matrices; recovery attempts are recorded (including failures such as the P4 R02 slip re-grasp).
- **Browser task-level E2E.** Headless Chromium drives the real UI through normal, repeated, failure, abort, interruption, reload/reconnect and telemetry assertions — not just a scene-ready probe. P4: 34/34; P5: 31/31.
- **Reproducible formal matrices.** Frozen designs, CSV/JSON results, SHA-256 manifests and read-only historical evidence are kept in the internal release records; old P0–P3.1 evidence is protected from accidental overwrite (including a disclosed historical integrity-file incident, preserved as such).
- **One console, eight scenes.** 01 Home Service · 02 Warehouse Ops · 03 Arena Clash · 04 Home Grasp · 05 Home Adaptive · 06 Home Generalist · 07 Warehouse Logistics · 08 Multi-Robot Arena.

---

## 5. Architecture & Tech Stack

```text
┌──────────────────────────────────────────────────────────────────────┐
│  Browser (Chrome / Edge, WebGL 2)                                    │
│  React 19 + TypeScript + Three.js                                    │
│  • 3D scene: robots, props, cameras, environment assets              │
│  • Task panels: Start / Abort / Pause / Reset, telemetry, events     │
└───────────────▲───────────────────────────────┬──────────────────────┘
                │ state @ ~60 Hz (WebSocket)    │ commands (JSON)
                │                               ▼
┌───────────────┴──────────────────────────────────────────────────────┐
│  FastAPI + Uvicorn (127.0.0.1:8000)                                  │
│  • /api/meta, /api/health, /api/scenarios, /api/assets, /api/licenses│
│  • /ws/sim/{scenario_id}: server-authoritative state + commands      │
│  • Static: built Web app (web/dist) + robot/asset files              │
└───────────────┬──────────────────────────────────────────────────────┘
                ▼
┌──────────────────────────────────────────────────────────────────────┐
│  Simulation sessions (Python)                                        │
│  • MuJoCo 4.2.0 worlds & step loops (1 ms step, 8 substeps/frame)    │
│  • P0.1/P1/P2/P3/P3.1/P4/P5 controllers, IK, perception, recovery    │
│  • Real contacts, faults, numeric guards, terminal-state machines    │
│  • RGB-D render + perception; per-trial traces/evidence              │
└──────────────────────────────────────────────────────────────────────┘
```

| Layer | Technology |
|---|---|
| Physics | **MuJoCo 4.2.0** (rigid bodies, contacts, friction, constraints) |
| Robots | **MuJoCo Menagerie** models: Unitree G1 (BSD-3-Clause), PAL TALOS (Apache-2.0); H1/T1 registered; project parallel-jaw adapter |
| Backend | **Python 3.14**, FastAPI, Uvicorn, websockets, NumPy, OpenCV (headless), Pillow, trimesh |
| Frontend | **React 19 + TypeScript + Three.js** (Vite build, bundled into `web/dist`) |
| Assets | **Poly Haven** models/HDRIs (CC0), Menagerie robot meshes, project-generated procedural assets |
| Tests | pytest (physics, control, API/WS, browser-path regressions), Playwright/Chrome for release E2E |
| Packaging | Versioned ZIP release archives with SHA-256 manifests and independent verification |

---

## 6. System Requirements

**Verified platform:** Windows 11 x64 (build 10.0.26300), Python 3.14.4 (CPython), Node.js 26.13.0 / npm 11.20.0, MuJoCo 4.2.0, Chrome 160 (optional browser E2E), NVIDIA RTX 5050 on the development machine. **Only Windows was tested**; Linux, macOS, WSL and Docker are untested. Some helper scripts are PowerShell (`.ps1`).

| Item | Requirement / tested value |
|---|---|
| OS | **Windows 11 x64 (verified)**. PowerShell 5.1+ for helper scripts. No verified Linux/macOS instructions. |
| Python | **3.14.x** (3.14.4 tested). Dependencies are pinned to versions with Windows CPython 3.14 wheels; older/newer Pythons are not tested. |
| Node.js / npm | **Optional** — only needed to rebuild `web/dist` or run `npm run verify`. Tested with Node 26.13.0 / npm 11.20.0. A prebuilt `web/dist` ships in the archive. |
| MuJoCo | 4.2.0, installed automatically from `requirements.lock.txt`; no separate MuJoCo install needed. |
| Browser | Current Chrome or Edge with **WebGL 2**. Chrome 160 was used for headless E2E; no browser is bundled. |
| GPU / WebGL | A working hardware WebGL 2 GPU is recommended. Headless E2E uses Chromium **SwiftShader** (software WebGL) and is functional but slow; use a GPU-backed browser for interactive use. |
| Recommended hardware | Windows 11 x64 PC with a discrete GPU (the development machine used an RTX 5050). |
| Minimum verified configuration | The same verified Windows 11 x64 environment above; lower-spec machines and software-only rendering are expected to be slow — no formal minimum benchmark is claimed. |
| Network | Local loopback only (`127.0.0.1`). The server binds to localhost, has no authentication and is **not** intended for direct public/LAN exposure. |

---

<a id="quick-start"></a>

## 7. Installation

The release archive `ER-Sim-Lab-P6-RC3.1.zip` contains the application source, assets, prebuilt Web UI, dependency manifests, tests, documentation and real screenshots. Extract it to a folder you control.

```powershell
# 1. Extract the release archive (adjust the path to where you downloaded it)
Expand-Archive -Path .\ER-Sim-Lab-P6-RC3.1.zip -DestinationPath .
cd .\ER-Sim-Lab-P6-RC3.1

# 2. Create a project Python virtual environment
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip

# 3. Install the exact verified Python dependency closure
.\.venv\Scripts\python.exe -m pip install -r requirements.lock.txt

# 4. (Optional) Rebuild the Web UI. A prebuilt web/dist is already included.
cd web
npm ci
npm run build
cd ..

# 5. Check the installation (in-process app + 8 scenario manifests)
.\.venv\Scripts\python.exe scripts\smoke_test.py
```

Notes:

- Use **Python 3.14 x64** on Windows; `requirements.lock.txt` is the exact validated closure, while `requirements.txt` lists direct pins (useful if you need to resolve for a different environment — not tested here).
- `npm ci` / `npm run build` are **optional** for simply running ER-Sim Lab. They are required if you modify the React source. Node.js/npm must be on `PATH`.
- After a successful install, `smoke_test.py` prints `PASS` and reports 8 scenarios. This check also verifies the prebuilt Web UI is served.
- Optional developer checks: `.\.venv\Scripts\python.exe -X utf8 -m pytest tests -q`.

---

## 8. Start, Deploy & Stop

### 8.1 Recommended: managed scripts (Windows PowerShell)

```powershell
# Start in the background (default port 8000); waits until /api/health is OK
powershell -ExecutionPolicy Bypass -File .\scripts\start_er_sim_lab.ps1

# Open http://127.0.0.1:8000/ and use the browser UI
# Stop this project's server on port 8000
powershell -ExecutionPolicy Bypass -File .\scripts\stop_er_sim_lab.ps1
```

- **Default URL:** `http://127.0.0.1:8000/` · **Health check:** `http://127.0.0.1:8000/api/health` (returns `status: ok`, 8 scenarios and `build_errors`).
- **Another port:** `start_er_sim_lab.ps1 -Port 8010`; then open `http://127.0.0.1:8010/` and stop with `stop_er_sim_lab.ps1 -Port 8010`. The script writes PID/log files under `run/`.
- **Open a browser automatically:** add `-OpenBrowser`. If `web/dist` is missing, add `-BuildWeb` (requires Node/npm).
- The script only manages this project's own uvicorn instance; it refuses to take over a port held by an unrelated process.

### 8.2 Foreground (simplest for debugging)

```powershell
.\.venv\Scripts\python.exe -m uvicorn app.main:app --host 127.0.0.1 --port 8000
# Ctrl+C to stop
```

Check `http://127.0.0.1:8000/api/health` in another terminal or browser. The production Web UI is served by FastAPI from `web/dist`; no separate frontend server is needed.

### 8.3 Frontend development server (optional)

```powershell
# Terminal 1: backend on port 8000 (foreground or start script)
# Terminal 2: Vite dev server with proxy to 127.0.0.1:8000
cd web
npm run dev
# open http://127.0.0.1:5173/
```

`npm run preview` serves the built UI on `127.0.0.1:4173` with the same proxy. `npm run verify` is an optional Playwright-based Web sanity check (`CHROME_PATH` can point to your Chrome executable).

### 8.4 Port conflicts

If port 8000 is already in use, the start script reports it and stops rather than killing an unknown process. Either stop the instance you own (`stop_er_sim_lab.ps1 -Port 8000`) or choose another backend port (`start_er_sim_lab.ps1 -Port 8010`). To inspect the listener:

```powershell
Get-NetTCPConnection -LocalPort 8000 -State Listen -ErrorAction SilentlyContinue
```

The Vite dev server uses fixed port 5173 (`strictPort`); stop any previous dev server before starting another.

---

## 9. Usage Guide

Open `http://127.0.0.1:8000/`. The top bar switches between eight scenes; each scene has a left-hand overview, a central 3D viewport (drag to orbit, scroll to zoom, right-drag to pan) and a right-hand task/telemetry panel. Wait for the **LIVE** indicator and the scene's **IDLE** state before starting a task.

### 9.1 Home Service — `01 HOME SERVICE` and `04 HOME GRASP`

**`01 HOME SERVICE` (P0.1)** — observe the Unitree G1, dining set and gravity probe. Use **Wave right arm** (server-authoritative joint target), **Reset**, **Pause**, and camera presets. The probe falls under gravity and settles through real contact; there is **no cup-grasp task** in this tab.

**`04 HOME GRASP` (P1) — cup grasping and placement:**

1. Click `04 HOME GRASP`; wait for the TALOS cell, table and cup to load and the status to become `IDLE`.
2. Observe the robot, cup, target pad and the 3D panel (cup, obstacles, phase timeline).
3. Click **START TASK**. The backend plans IK-checked poses and runs the real TALOS arm.
4. Watch the phases: `GRASP` → `LIFT` → `TRANSPORT` → `PLACE`; the task panel and event log update from live state. Contact/force and telemetry data are visible during the run.
5. Watch the **PLACE** verification: the cup is released above the target pad and settles; the panel shows success/failure, XY error, task time and event trace. A successful P1 run finishes with **SUCCESS**.
6. Use **PAUSE / RESUME**, **SINGLE STEP** (advance the simulation step-by-step), **ABORT** (safe stop; UI reports the terminal state) and **RESET** (return to the initial setup). Use camera presets to inspect the grasp and target.

`05 HOME ADAPTIVE` (P2) and `06 HOME GENERALIST` (P3/P3.1) extend the same workflow with RGB-D perception, target selection, closed-loop adaptation, multiple cup types, yaw/handle alignment and recovery. They expose additional perception/debug controls and recovery state; read the on-screen labels and evaluate them as research features (see [Limitations](#12-known-limitations--research-scope)).

### 9.2 Warehouse Logistics — `07 WAREHOUSE LOGISTICS`

1. Open `07 WAREHOUSE LOGISTICS`; wait for TALOS, shelf, pallet, slot mats and carton props to load (`IDLE`).
2. In **PLAN / CONTROL**, choose a layout (`2 cartons · s+m`, stack layout, or `3 cartons · s+m+l` as offered), a fault (`none`, `grasp_miss`, `slip`, `collision`, `timeout`, `unreachable`) and whether recovery is enabled. For a first run keep layout `2 cartons`, fault `none`, recovery enabled.
3. Click **START P4 TASK**. Observe RGB-D observation → planning → approach → grasp → lift → transport → place → release verification. The cartons are moved by MuJoCo; the panel lists each carton as on shelf / placed and shows placement error, support and tilt.
4. Review the result: `TASK_COMPLETED` / `PASS` with `cargo_moved`, mean/max placement error, `pallet_stable`, `all_supported`, `all_tilt_ok`, event trace and final metrics. A failure shows `FAILED` with its fail reason (e.g. `COLLISION`), never a success state.
5. Use **Abort** during a run, **Reset** to restore the shelf, **Pause** to inspect the scene, and the camera presets to view the shelf or pallet. Reloading the page after completion shows the preserved terminal state (no false new success).

### 9.3 Multi-Robot Interaction — `08 MULTI-ROBOT ARENA`

1. Open `08 MULTI-ROBOT ARENA`; wait for both TALOS arms, the table and tool props to become ready.
2. Read the **SIMULATION-ONLY RESEARCH** notice. Choose a behaviour in the panel: `contact`, `avoid`, `block`, `attack_defence` or `interrupt` (behaviour-specific controls appear where applicable).
3. Click **START P5 BEHAVIOUR**. Observe both robots' state machines, contact state, peak force, contact episodes, minimum distance, tool coordinates and event log.
4. For `contact`, a real tool–tool contact occurs; `avoid` shows approach/withdrawal without contact; `block` holds/deflects; `attack_defence` runs a controlled push contest (simulation-only); `interrupt` holds the controller for a short window and then resumes.
5. Use **Abort**, **Reset**, **Pause** and camera presets. A page refresh during an active contact task reconnects to the backend session; the terminal state is delivered from authoritative backend state (no false success). On a slow software renderer, allow sufficient time for the task to finish.

### 9.4 Physics Validation — how to read the evidence

- **Real contacts, not animations:** every motion comes from MuJoCo rigid-body dynamics; the Web UI renders backend body poses. Cargo/tool positions are not moved by frontend scripts.
- **Terminal states are explicit:** success (`TASK_COMPLETED`), safe failures (`IK_FAILED`, `GRASP_FAILED`, `OBJECT_DROPPED`, `COLLISION`, `TIMEOUT`, `RECOVERY_FAILED`) and `ABORTED` are distinguished in the API/UI; failures are never labelled PASS.
- **Telemetry:** contact counts, measured normal-force peaks, task phase, event trace, placement error, tilt/support, minimum distance and recovery counters are streamed from the simulation session.
- **Formal trials vs. manual demos:** clicking Start is a live demonstration. Formal conclusions come from frozen matrices with fixed seeds, perturbations and acceptance thresholds (e.g. P4 14 formal trials; P5 16 formal + guard). Demonstration runs may differ due to live interaction/reset state; they do not overwrite formal results.
- **Retained history:** historical P0–P3.1 evidence is read-only protected; three P3.1 failure samples are preserved; a historical P3.1 integrity-text overwrite incident is disclosed and preserved (see [Limitations](#12-known-limitations--research-scope)).

---

## 10. Verification & Evidence

The release-engineering evidence is retained in the project's internal acceptance records (not part of the public package, except summaries). Headline results, all backed by recorded trials/checks:

| Area | Verified result |
|---|---|
| **Automated tests** | **46 passed** (`pytest tests -q`, 183.06 s) in the RC2/RC3 codebase, including physics, API/WS, P4/P5 and RC2 hardening regressions. RC3 isolated-env full suite passed 46; RC3.1 changes README/release docs only (no runtime code or dependency change) — its release validation is recorded in `RC3.1_RELEASE_NOTES.md`. |
| **P1 — Home Grasp** | **20/20** frozen cup-transfer trials completed; P1 browser E2E 13/13. |
| **P2 — Home Adaptive** | **45/45** frozen formal trials; **7/7** fault branches; Web E2E 23/23. |
| **P3 — Home Generalist** | 60 formal generalization trials at 90.0% success; recovery and multi-cup research suite (reservations disclosed). |
| **P3.1 — Reliability fixes** | PASS with reservations; three failure samples retained (`P31_U_espresso_10`, `P31_H20_mug_09`, `P31_SLIP_05_espresso`), three-failure re-run matched outcomes **3/3**. |
| **P4 — Warehouse Logistics** | Formal **13/14 (92.86%)** — F06 combined yaw+offset+noise safely rejected at IK pre-check; stack **2/2**; 3-carton **2/2**; 28/30 cartons moved; place error mean **10.60 mm**, max **18.42 mm**; faults **6/6**; recovery **2/3** (R02 slip re-grasp safely fails); P4 browser E2E **34/34**. |
| **P5 — Multi-Robot Interaction** | Formal matrix **16/16** + guard **1/1**; real tool–tool contact in 13/16 trials (avoid 0 N); P5 browser E2E **31/31**; simulation-only research. |
| **History protection** | 4,531 pre-RC3/RC2 files read-only protected with SHA manifest and negative overwrite tests (including RC1/RC2 archives, RC2 extracted validation copy, P0–P5 reports/CSV/evidence, incident copy); legacy verifier overwrite blocked; RC1/RC2 hashes unchanged. |
| **RC3.1 archive** | Built as a separate, simplified public package from the validated RC3 runtime tree + corrected README headers; independent `--verify`, clean isolated install/build/start/smoke and selected regression checks performed on the final ZIP bytes — see `RC3.1_RELEASE_NOTES.md` and internal `RC3.1_INSTALL_VALIDATION.md`. |

**Reproducing tests from the public package:**

```powershell
.\.venv\Scripts\python.exe -X utf8 -m pytest tests -q
```

The browser E2E scripts are part of the internal release-engineering toolkit (not shipped in the public archive); they drive the real UI with headless Chromium and verify terminal states, telemetry, failures, abort, interrupt/recovery and refresh/reconnect.

---

## 11. Troubleshooting & FAQ

| Symptom | What to check / do (verified paths) |
|---|---|
| **`pip install` fails** | Use **Python 3.14 x64 on Windows** and the exact `requirements.lock.txt`; upgrade pip and retry. Check network/proxy access to PyPI. If a wheel is missing, confirm you are not on an unsupported Python/OS (only Windows 3.14 was tested). Run `.\.venv\Scripts\python.exe -m pip check` afterwards. |
| **`npm ci` fails** | Use Node 26 / npm 11; remove `web\node_modules` and retry `npm ci`. If you only want to run the app, skip rebuilding — a prebuilt `web/dist` ships in the archive. `npm run build` must run inside `web\`. |
| **MuJoCo initialization error** | Ensure `pip install -r requirements.lock.txt` completed in the project's `.venv` and run `.\.venv\Scripts\python.exe scripts\smoke_test.py` to see the failing import. Only the verified Windows 11 / Python 3.14.4 combination is supported; use the explicit `.venv\Scripts\python.exe` rather than a global Python. |
| **Black/blank 3D view or WebGL errors** | Use a current Chrome/Edge with WebGL 2 and hardware acceleration. Headless/software rendering (SwiftShader) works but is much slower. Check the browser console/WebGL context messages; reload after a GPU context loss. |
| **WebSocket does not connect / `LIVE` stays off** | Open the app through `http://127.0.0.1:8000/` (same origin as the API); confirm `http://127.0.0.1:8000/api/health` returns `ok`. If you put a reverse proxy in front, it must forward `/ws` upgrades, `/api`, `/assets` and `/app`; no such deployment is pre-validated here. Check the backend log in `run\` (start script) or the console. |
| **Backend fails to start** | Run the foreground command to see the error. Confirm `.venv` exists and dependencies are installed, and that port 8000 is free. The start script refuses to take over an unrelated process. |
| **Port 8000 already in use** | Stop your own server: `powershell -ExecutionPolicy Bypass -File .\scripts\stop_er_sim_lab.ps1 -Port 8000`. Or start on another port: `start_er_sim_lab.ps1 -Port 8010` and open `http://127.0.0.1:8010/`. Use `Get-NetTCPConnection -LocalPort 8000 -State Listen` to identify the listener; do not kill processes you do not own. |
| **Task seems very slow in headless/software rendering** | SwiftShader runs far below real time; contact tasks may take 1–2 minutes wall time for ~4 s simulated. Use a hardware-GPU browser for interactive use; do not close the page early while a task is running. |
| **Page refresh during/after a task** | The backend keeps session state; the page reconnects over WebSocket. P4 reload-after-terminal and P5 reload-mid-task were verified in RC2 E2E (terminal state delivered, real contact recorded, UI PASS; no false success). Wait for `LIVE` and the restored task state after reload; if the connection was lost, the client retries automatically. |
| **`CORS` / `HTTP 403` on WebSocket via custom host** | The app is designed for localhost. Use the default URL; if you serve behind another hostname/reverse proxy, configure it to proxy WebSocket upgrades and same-origin paths. No remote deployment is claimed as tested. |
| **Is this safe to expose to the internet?** | No. It binds to `127.0.0.1` by default, has no authentication, and is a research tool. Do not expose it directly; add your own authentication/reverse proxy and review the license and security posture first. |
| **Can it control a real robot?** | No. This is a simulation-only research platform. There is no hardware interface or safety-certified controller. |

---

## 12. Known Limitations & Research Scope

- **Simulation only; no real hardware deployment.** No real-robot drivers, hardware calibration, safety certification, or real-world attack/defence capability. P5 is simulation-only research.
- **Windows 11 x64 + Python 3.14 only tested.** Linux/macOS/WSL/Docker and other Python versions are untested; some helper scripts are Windows PowerShell.
- **Fixed-base manipulation scope.** P1–P4 use fixed-base TALOS arms with a project parallel-jaw adapter; no mobile base, dual-arm coordination, human collaboration, conveyor, or deformable objects.
- **P4 boundaries:** combined yaw +2.5°, offset (+4,−5) mm and noise 0.8 (F06) is safely rejected at IK pre-check; slip recovery R02 (`RECOVERY_FAILED`) remains unresolved; stack is 2-high on slot A only; 3-carton is the s+m+l layout; perception is colour-based (HSV + synthetic noise/offset) and slot identities rely on the initial frame; contact forces are uncalibrated and pad creep contributes to 5–18 mm placement errors; arm-link/visual collisions are disabled (pads, cargo, shelf/pallet only).
- **P5 research limits:** two fixed-base TALOS arms with spherical tools; **tool–tool contact only**; contact forces are solver peaks, not calibrated; “attack/defence” is a controlled push contest; interruption is controller hold; no learned policy; no full-body/human–robot physical interaction.
- **P0–P3 research limits:** P1/P2/P3/P3.1 are research milestones with their own reservations (colour/perception assumptions, fixed layouts/cameras, calibrated resets, limited generalization, project adapter instead of native gripper, etc.). P3.1 retains three failure samples — `RECOVERY_FAILED`, `IK_FAILED`, `RECOVERY_FAILED` — and is reported as PASS with reservations, not unconditional success.
- **Historical P3.1 integrity incident:** during an earlier release cycle, `P3.1_INTEGRITY_VERIFY.txt` was overwritten by re-running a legacy verifier; the original PASS text is unrecoverable. The incident is preserved and disclosed (`PASS_WITH_DISCLOSED_INCIDENT`), the original hashed evidence/CSV/report remained intact (451/451), no PASS text was fabricated or restored, and historical files are now read-only protected. RC3 does not claim the original verification text was recovered.
- **Assets and dependencies:** third-party models/assets keep their own licenses (TALOS Apache-2.0; Unitree G1/H1 BSD-3-Clause; Poly Haven CC0; bundled fonts OFL 1.1; dependencies per audit). Not all third-party components were written for this project, and their licenses are not changed by the project's MIT license. This is a simulation research tool, **not safety-certified and not a commercial product claim**.

---

## 13. Project Status & Roadmap

**Current release: P6 RC3.1 (public release), 2026-12-25.** Engineering status: P4/P5 browser task-level E2E passed; historical evidence read-only protected and reviewed; RC3.1 rebuilds the public archive with the corrected README headers and updated version references. Runtime code, dependencies and tests are unchanged from the validated RC3 baseline.

**Potential future work (not implemented / not promised):**

- Broader tabletop layouts, carton sizes and stack heights for P4; more robust slip re-grasp and IK fallback strategies.
- Additional robot morphologies and whole-body / human–robot interaction research for P5.
- Camera/lighting robustness and learned perception/policies beyond the current classical pipeline.
- Linux/macOS support and GPU-accelerated browser capture; remote multi-user deployment with authentication.
- Richer tutorial notebooks and reproducible benchmark scripts.

These are research directions only; no timeline or capability is promised.

---

## 14. License & Third-Party Notices

- **Project-owned code, documentation, scripts and project-generated assets:** **MIT License**, `Copyright (c) 2026 Lei Meng`. See [LICENSE](LICENSE). The rightsholder confirmed the MIT license and public release of this release candidate on 2026-12-25.
- **Third-party components are not relicensed under MIT** and remain under their own licenses:
  - MuJoCo 4.2.0 and MuJoCo Menagerie tooling — Apache-2.0;
  - PAL TALOS — Apache-2.0; Unitree G1 / H1 — BSD-3-Clause; Booster T1 — Apache-2.0 (registered; not used by the main scenarios);
  - Poly Haven models, textures and HDRIs — CC0-1.0;
  - React / React DOM / scheduler / Three.js — MIT; bundled fonts (Space Grotesk, JetBrains Mono, Instrument Serif) — SIL Open Font License 1.1;
  - Python and Node dependencies — their respective licenses (see the dependency manifests and audit inventory).
- **Attribution and notice files included:** [NOTICE](NOTICE), [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md), `assets/licenses/**`, `assets/robots/*/LICENSE`, `assets/polyhaven/*/_source.json`, `config/asset_registry.json`.
- No robot vendor or asset author endorses this project. No third-party content is presented as project-owned. The audit inventory is engineering documentation, not legal advice; if you redistribute, keep the third-party notices and license texts and comply with each license.
- The earlier RC1/RC2/RC3 archives remain frozen and unchanged; RC3.1 does **not** rewrite them. The rightsholder confirmation is recorded in the internal license review and in this README; the public attribution/notice files are [NOTICE](NOTICE) and [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).

---

## 15. Author & Contact

**Author:** Lei Meng

**Email:** [evangel2022@163.com](mailto:evangel2022@163.com)

Project: **ER-Sim Lab — A Real-Physics Humanoid Robot Simulation Lab**

For questions, bug reports, research collaboration or licensing inquiries, email the author. No employer, institution, academic title or organizational affiliation is claimed or implied. Please open a reproducible issue or email with the scene name, steps, screenshots and logs when reporting a problem.

**Acknowledgements:** MuJoCo (Google DeepMind), MuJoCo Menagerie and the robot model authors (PAL Robotics, Unitree Robotics, Booster Robotics), Poly Haven asset authors, and the maintainers of the open-source Python/JavaScript dependencies that make this lab possible. Their licenses are listed above; their names do not imply endorsement.

*ER-Sim Lab — P6 RC3.1 · 2026-12-25 · Built for reproducible robot manipulation research, not for marketing claims.*
