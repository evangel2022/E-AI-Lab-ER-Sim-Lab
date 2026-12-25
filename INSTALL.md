# Installing & Running ER-Sim Lab (P6 RC3.1)

This guide is for a new user who has not worked on the project. It covers supported environment,
installation from the public release archive, first run, stopping the server, optional frontend
build, tests, and common problems. For the product overview and screenshots see
[README.md](README.md) (English) or [README.zh-CN.md](README.zh-CN.md) (简体中文).

> **Platform note:** ER-Sim Lab P6 RC3.1 was tested on **Windows 11 x64** with **Python 3.14.4**.
> Linux, macOS, WSL and Docker are **not yet supported/verified**. Some helper scripts are Windows
> PowerShell (`.ps1`).

## 1. What you need

| Item | Requirement |
|---|---|
| OS | Windows 11 x64 (verified: Windows 11 build 10.0.26300). PowerShell 5.1+ for helper scripts. |
| Python | **3.14.x x64** (verified: 3.14.4). `requirements.lock.txt` pins the exact validated dependency closure, including MuJoCo 4.2.0, FastAPI, Uvicorn, NumPy, OpenCV, Pillow, trimesh, pytest. |
| Node.js / npm | **Optional** — only to rebuild `web/dist` or run `npm run verify`. Verified: Node 26.13.0 / npm 11.20.0. The archive ships a prebuilt `web/dist`. |
| Browser | Current Chrome or Edge with WebGL 2. A hardware GPU is recommended for interactive use. Headless software WebGL works but is slow. |
| Disk | Archive ~200 MB compressed; plan ~1–2 GB for extraction, Python venv and optional `node_modules`. |
| Network | Needed for `pip install` / `npm ci` unless your environment has a package cache. The app itself runs on localhost only. |
| Hardware | A Windows 11 x64 PC with a discrete GPU is recommended (development machine used an RTX 5050). No formal minimum benchmark is claimed. |

If you only want to **look at the UI** without installing Python, you cannot: the backend computes
the physics and serves the Web UI. Installation is required.

## 2. Extract the release archive

Download `ER-Sim-Lab-P6-RC3.1.zip` and verify it against the published SHA-256 (the `.sha256` sidecar
contains the expected value):

```powershell
Get-FileHash .\ER-Sim-Lab-P6-RC3.1.zip -Algorithm SHA256
Get-Content .\ER-Sim-Lab-P6-RC3.1.zip.sha256
Expand-Archive -Path .\ER-Sim-Lab-P6-RC3.1.zip -DestinationPath .
cd .\ER-Sim-Lab-P6-RC3.1
```

Inside you will find `README.md`, `README.zh-CN.md`, `LICENSE`, `NOTICE`,
`THIRD_PARTY_LICENSES.md`, `docs/images/`, `app/`, `config/`, `assets/`, `web/`, `scripts/`, `tests/`,
`requirements*.txt`, and `SHA256SUMS` (file integrity manifest).

## 3. Create the Python environment & install

```powershell
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.lock.txt
```

- Use the **project's** `.venv\Scripts\python.exe` explicitly (no need to activate).
- `requirements.lock.txt` is the exact closure used for release validation. `requirements.txt` is the
  direct-pin list (for environments that must resolve dependencies themselves; not verified here).
- If your network is slow/blocked, configure a PyPI mirror or proxy for pip before installing.
  This is an environment issue, not a code fix.

Verify the Python side:

```powershell
.\.venv\Scripts\python.exe -m pip check
.\.venv\Scripts\python.exe scripts\smoke_test.py
```

`smoke_test.py` builds the real FastAPI app in-process, checks `/api/health`, the 8 scenario
manifests, assets/licenses endpoints and the built Web UI. Success ends with `PASS in … s;
scenarios=[… 8 items …]`.

## 4. (Optional) Rebuild the Web UI

A prebuilt `web/dist` is included; **skip this section for a normal run**. To rebuild from source:

```powershell
cd web
npm ci
npm run build
cd ..
```

- Requires Node.js 26 / npm 11 (verified). `npm ci` uses `web/package-lock.json`.
- `npm run build` runs TypeScript checking (`tsc --noEmit`) and Vite production build into
  `web/dist` (served by FastAPI).
- Optional frontend checks: `npm run typecheck`; `npm run verify` (Playwright-based Web sanity check;
  set `CHROME_PATH` to your Chrome executable if needed).

## 5. Start the server

### Option A — managed startup (recommended, background)

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\start_er_sim_lab.ps1
```

- Starts `uvicorn app.main:app --host 127.0.0.1 --port 8000` using `.venv`, waits for `/api/health`,
  and prints the URL. PID/log files go to `run/`.
- Open **http://127.0.0.1:8000/** in your browser.
- Health check: **http://127.0.0.1:8000/api/health** → JSON with `status: "ok"`, `scenarios` (8) and
  `build_errors: {}`.
- Use another port: `start_er_sim_lab.ps1 -Port 8010` → open `http://127.0.0.1:8010/`.
- Add `-OpenBrowser` to open the default browser. Add `-BuildWeb` to build `web/dist` first if
  missing (requires Node/npm).
- If the port is occupied by a non-ER-Sim-Lab process, the script reports it and stops; it does not
  kill unrelated processes.

### Option B — foreground (simplest for debugging)

```powershell
.\.venv\Scripts\python.exe -m uvicorn app.main:app --host 127.0.0.1 --port 8000
# Ctrl+C to stop
```

Open `http://127.0.0.1:8000/` when it says Uvicorn is running.

### Optional frontend dev server (UI development only)

```powershell
# backend must be running on 127.0.0.1:8000
cd web
npm run dev
# open http://127.0.0.1:5173/  (Vite proxies /api, /assets, /ws to :8000)
```

`npm run preview` serves the built UI on `127.0.0.1:4173` with the same proxy. For normal use, the
backend at `:8000` already serves the production UI — do not run `npm run dev` unless you are
editing the frontend.

## 6. Stop the server

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\stop_er_sim_lab.ps1
```

- Use `-Port 8010` if you started on another port.
- The script targets only this project's uvicorn process for that port; it never kills Chrome or
  unrelated Python processes. `-DryRun` lists targets without stopping.
- Foreground mode: press `Ctrl+C` in its terminal.
- If you need to check what is listening:
  `Get-NetTCPConnection -LocalPort 8000 -State Listen -ErrorAction SilentlyContinue`.

## 7. First-run walkthrough

1. Open `http://127.0.0.1:8000/`; the top bar shows 8 scenes. Wait for **LIVE** (WebSocket connected).
2. **Home Service:** open `01 HOME SERVICE` and try **Wave right arm**, **Reset**, **Pause**.
   For cup manipulation open `04 HOME GRASP` and click **START TASK**; observe grasp → lift →
   transport → place and the SUCCESS/FAILED panel. `PAUSE`, `SINGLE STEP`, `ABORT`, `RESET` are in
   the task panel. See [README §9](README.md#9-usage-guide) for details.
3. **Warehouse Logistics:** open `07 WAREHOUSE LOGISTICS`; keep layout `2 cartons · s+m`, fault
   `none`, recovery enabled; click **START P4 TASK**; observe the two cartons move shelf → pallet and
   check the PASS panel/telemetry. Fault branches can be selected in the panel.
4. **Multi-Robot Interaction:** open `08 MULTI-ROBOT ARENA`; choose `contact` and click
   **START P5 BEHAVIOUR**; observe real tool–tool contact and the PASS panel. This scene is
   **simulation-only research**.
5. **Physics validation:** see [README §9.4](README.md#94-physics-validation--how-to-read-the-evidence)
   for how to read real contact data, terminal states, telemetry, and formal-vs-demo results.

On a software renderer (headless Chromium SwiftShader), tasks run far slower than real time
(e.g. ~4 s simulated contact can take 1–2 min wall). Use a GPU browser for interactive use and do not
close the tab early.

## 8. Run tests (optional, developer)

```powershell
.\.venv\Scripts\python.exe -X utf8 -m pytest tests -q
```

The suite covers physics, assets, API/WebSocket behavior, P1–P5 control/contact logic and RC2
regression tests. It takes a few minutes (46 tests in ~3 minutes on the verified machine). Browser
E2E scripts used for release validation are part of the internal engineering toolkit and are not
shipped in the public archive.

## 9. What is in the archive (and what is not)

**Included:** `app/` (FastAPI + MuJoCo simulation), `config/` (8 scenarios, P4/P5 scene configs,
asset/license registries), `assets/` (robot/scene assets + license texts), `third_party/` (pinned
Menagerie source archives), `web/` (React/Three.js source + prebuilt `dist` + package manifests),
`tests/`, minimal user scripts (`start_er_sim_lab.ps1`, `stop_er_sim_lab.ps1`, `smoke_test.py`),
`docs/images/` (real screenshots), `docs/API_CONTRACT.md`, bilingual READMEs, `INSTALL.md`,
`LICENSE`, `NOTICE`, `THIRD_PARTY_LICENSES.md`, `RC3.1_RELEASE_NOTES.md`, `RC3.1_KNOWN_LIMITATIONS.md`,
dependency manifests and the integrity manifest.

**Not included (kept in the internal project workspace, read-only protected):** historical P0–P5
acceptance reports, formal trial CSV/JSON matrices, internal root-cause/engineering logs, historical
screenshots/traces/evidence, RC1/RC2 archives and validation copies, internal release audits. The
public archive is a simplified distribution for understanding, installing and using the project; it
does not contain the full internal acceptance archive.

**Not bundled:** `.venv`, `node_modules`, browser binaries / Playwright browsers, development caches.
Install them from `requirements.lock.txt` / `web/package-lock.json` as above.

## 10. Troubleshooting

| Problem | What to try |
|---|---|
| `pip install` fails | Confirm Windows x64 + Python 3.14 (`python --version`). Use `.venv` and `requirements.lock.txt`; upgrade pip (`python -m pip install --upgrade pip`); check proxy/network. Verify with `pip check`. Do not mix a global Python's packages into `.venv`. |
| `npm ci` fails | Confirm Node 26 / npm 11 (`node --version`, `npm --version`); run inside `web`; remove `web\node_modules` and retry. **You can skip rebuilding** and use the prebuilt `web/dist`; only `node_modules` is needed for dev/build/verify. |
| MuJoCo fails to import/initialize | Run `.\.venv\Scripts\python.exe scripts\smoke_test.py` to see the exact error. Reinstall `requirements.lock.txt` inside `.venv`; confirm Python 3.14 x64 on Windows (only tested combo). Run with `.venv\Scripts\python.exe`, not a different Python. |
| Blank 3D canvas / WebGL errors | Use current Chrome/Edge with WebGL 2 and hardware acceleration enabled. Software rendering (SwiftShader) is slow. Check browser console for WebGL/context errors; reload the page. |
| `LIVE` never appears / WebSocket fails | Open the app at `http://127.0.0.1:8000/` (same origin); check `/api/health` is `ok`; check the uvicorn log in `run/` or the foreground terminal. If a reverse proxy is used, it must forward `/ws` upgrades plus `/api`, `/assets`, `/app`; no such deployment was validated for RC3. |
| Backend will not start | Run the foreground command to see the traceback. Confirm `.venv` exists and dependencies are installed; check the port is free. Do not run two servers on the same port. |
| Port 8000 already in use | Stop your own instance: `stop_er_sim_lab.ps1 -Port 8000`; or start on another port: `start_er_sim_lab.ps1 -Port 8010` and open `http://127.0.0.1:8010/`. Identify the listener with `Get-NetTCPConnection -LocalPort 8000 -State Listen` — do not kill processes you do not own. |
| Page refresh / reconnect | Backend sessions keep state; the page reconnects over WebSocket. P4 reload-after-terminal and P5 reload-mid-task were verified: terminal state is shown and no false success is produced. Wait for `LIVE` and restored task state; the client retries automatically if the link drops. |
| Tasks are very slow | Check whether the browser fell back to software WebGL (headless/SwiftShader). Use a hardware GPU and keep the scene tab in the foreground. Under software rendering, allow 1–2 minutes for contact tasks; do not close the tab early. |
| Want a clean reinstall | Stop the server, remove `.venv`, `web\node_modules`, `run`, then repeat sections 3–4. Keep `assets/` and `web/package-lock.json`; do not delete `web/dist` unless you will rebuild it. |
| Is it safe for the internet? | No. The server binds `127.0.0.1`, has no authentication and is a research tool. Do not expose it directly; use your own auth/reverse proxy and review licenses/security first. |

For anything not covered here, email the author with the scene name, reproduction steps, screenshot
and logs — see [README §15](README.md#15-author--contact).

## 11. Licensing & third-party notice

Project-owned code/documentation/generated assets: MIT (`LICENSE`, Copyright (c) 2026 Lei Meng).
Third-party robots, scene assets, fonts and dependencies remain under their own licenses and are not
relicensed by MIT. See `NOTICE`, `THIRD_PARTY_LICENSES.md`, `assets/licenses/**` and
`assets/robots/*/LICENSE`. Do not remove those notices when redistributing.

---

*ER-Sim Lab — P6 RC3.1 · 2026-12-25 · Questions: [evangel2022@163.com](mailto:evangel2022@163.com)*
