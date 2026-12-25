# Third-Party Licenses & Attribution — ER-Sim Lab P6 RC3.1

This document is the human-readable third-party inventory for ER-Sim Lab P6 RC3.1 (originally compiled
for RC1/RC2; the third-party inventory is unchanged in RC3/RC3.1). The full per-package list and automated
audit checks are recorded in the internal RC2/RC3/RC3.1 license audit files; see also [`NOTICE`](NOTICE)
and the internal RC3.1 license review. **It is an engineering inventory, not legal advice.** License identifiers are taken
from repository license texts and installed package metadata, never invented. Where package metadata
only exposes a generic classifier (e.g. "BSD License"), that is noted; the authoritative terms are in
the upstream distribution and its license files.

## 0. Scope and the project's own license — confirmed by the rightsholder (2026-12-25)

- **Third-party components covered here keep their own licenses.** Nothing in this file relicenses
  ER-Sim Lab's own code, documentation, scripts or project-generated assets.
- **ER-Sim Lab's own work is licensed MIT.** The project rightsholder (Lei Meng) explicitly confirmed
  on 2026-12-25 that project-owned code may be released under the MIT License and approved public
  release of this release candidate. Root `LICENSE` ("MIT License — Copyright (c) 2026 Lei Meng")
  covers ER-Sim Lab's own code, documentation, scripts and project-generated assets only.
  `web/package.json` records `"license": "MIT"` and `"author": "Lei Meng"`; the root `LICENSE` governs
  the repository. Third-party components are **not** relicensed by the project MIT license and keep
  the licenses listed below. This confirmation does not extend to any other contributor,
  institution or third-party rightsholder.
- **Bundled assets:** the robot models, Poly Haven models/HDRIs and the Menagerie source archives are
  distributed inside this package (and inside the release zip). Their license texts are retained in
  `assets/licenses/`, `assets/robots/*/LICENSE`, and `assets/licenses/npm/`.
- **Not bundled:** RoboCasa (audited only), the developer `.venv`, `web/node_modules`, Playwright
  browser binaries, and historical `evidence/` (separate in the source workspace, covered by the
  historical P0–P3.1 checksum manifests).

## 1. Robots (MuJoCo Menagerie)

Pinned source: [`mujoco_menagerie` commit `0b8773ab17a2472e819ac366cd9f73d4df352435`](https://github.com/google-deepmind/mujoco_menagerie/tree/0b8773ab17a2472e819ac366cd9f73d4df352435),
distributed via `mujoco-menagerie==2026.12.10`; archives pinned in `third_party/menagerie_archives/`
and hashed in `reports/menagerie_fetch.json` and `config/asset_registry.json` (SHA-256 verified by the
audit).

| Asset | Upstream | License | Evidence (in this package) | Redistribution obligations |
|---|---|---|---|---|
| `unitree_g1` (G1, 29 DoF) | Unitree Robotics via MuJoCo Menagerie | **BSD-3-Clause** | `assets/robots/unitree_g1/LICENSE`, `assets/licenses/menagerie/unitree_g1-LICENSE.txt` | Retain copyright notice, conditions and disclaimer; do not use the copyright holder's name to endorse derived products without permission. |
| `unitree_h1` (H1) | Unitree Robotics via MuJoCo Menagerie | **BSD-3-Clause** | `assets/robots/unitree_h1/LICENSE`, `assets/licenses/menagerie/unitree_h1-LICENSE.txt` | Same as above. Audited/registered; not used in the main scenario set. |
| `pal_talos` (TALOS, 44 hinge joints) | PAL Robotics via MuJoCo Menagerie | **Apache-2.0** | `assets/robots/pal_talos/LICENSE`, `assets/licenses/menagerie/pal_talos-LICENSE.txt` | Include a copy of the Apache-2.0 license, retain notices/NOTICE content, state significant changes, patent grant applies. |
| `booster_t1` (T1) | Booster Robotics via MuJoCo Menagerie | **Apache-2.0** | `assets/robots/booster_t1/LICENSE`, `assets/licenses/menagerie/booster_t1-LICENSE.txt` | Same as above. Audited/registered; not used in the main scenario set. |

The generic Menagerie repository license is retained at `assets/licenses/menagerie/mujoco_menagerie-root-LICENSE.txt`
(Apache-2.0 for the Menagerie repository tooling; each robot keeps its own license as listed above).

**Attribution in the app:** scenario `attribution` lists carry "Unitree G1 — Menagerie, BSD-3-Clause",
"PAL TALOS — Menagerie, Apache-2.0" etc.; the web UI displays scenario attribution. The P4/P5
attributions list TALOS as Apache-2.0 and the added Poly Haven environments as CC0. The audit checks
for contradictory TALOS/G1 license labels in attribution entries (a TALOS-only BSD label would be
flagged; a combined "Apache-2.0 / BSD-3-Clause" note naming both is accepted).

## 2. Poly Haven environment models and HDRIs — CC0-1.0

License: **CC0 1.0 Universal** (public-domain dedication) per [Poly Haven's license page](https://polyhaven.com/license).
Evidence retained: `assets/licenses/polyhaven/PolyHaven-LICENSE.html`, `config/license_registry.json`
(entry `CC0-1.0`), per-asset `assets/polyhaven/<id>/_source.json` and `config/asset_registry.json`.
The audit verifies each `_source.json` license/source/authors and every listed file's size + SHA-256
(68 files across 13 models).

CC0 requires no attribution, but Poly Haven asks for credit as good practice and the project retains
authors and source URLs.

### 2.1 Environment models (2k glTF, 13)

| Asset ID | Author(s) | Source |
|---|---|---|
| `dining_table` | Aron Łyczek | https://polyhaven.com/a/dining_table |
| `dining_chair_02` | James Ray Cock | https://polyhaven.com/a/dining_chair_02 |
| `tea_set_01` | James Ray Cock, Rico Cilliers, Jurita Burger | https://polyhaven.com/a/tea_set_01 |
| `modern_wooden_cabinet` | Patrik Pangerl | https://polyhaven.com/a/modern_wooden_cabinet |
| `potted_plant_01` | Rico Cilliers | https://polyhaven.com/a/potted_plant_01 |
| `Sofa_01` | Kirill Sannikov | https://polyhaven.com/a/Sofa_01 |
| `steel_frame_shelves_01` | James Ray Cock | https://polyhaven.com/a/steel_frame_shelves_01 |
| `cardboard_box_01` | Rahul Chaudhary | https://polyhaven.com/a/cardboard_box_01 |
| `wooden_crate_01` | James Ray Cock | https://polyhaven.com/a/wooden_crate_01 |
| `Barrel_01` | Jorge Camacho | https://polyhaven.com/a/Barrel_01 |
| `WetFloorSign_01` | Fran Calvente | https://polyhaven.com/a/WetFloorSign_01 |
| `concrete_road_barrier` | Amal Kumar | https://polyhaven.com/a/concrete_road_barrier |
| `old_tyre` | MP | https://polyhaven.com/a/old_tyre |

Note: `potted_plant_01` is registered and audited but **not used** in scenarios (alpha defect found in
P0); `tea_set_01` is also the source of the P1/P2/P3 derived cup assets (§4). The warehouse pallet is
project-generated auxiliary geometry, not a Poly Haven asset.

### 2.2 HDRIs (1k, 2)

| Asset ID | Author(s) | Source | Local file |
|---|---|---|---|
| `studio_small_03` | Greg Zaal | https://polyhaven.com/a/studio_small_03 | `assets/hdri/studio_small_03_1k.hdr` |
| `industrial_sunset_02_puresky` | Jarod Guest, Sergej Majboroda | https://polyhaven.com/a/industrial_sunset_02_puresky | `assets/hdri/industrial_sunset_02_puresky_1k.hdr` |

## 3. Project-generated geometry and derived assets (not third-party)

These are ER-Sim Lab work, not third-party final art and not counted in the third-party inventory.
They are listed so the boundary is explicit:

- **Auxiliary geometry** (`config/asset_registry.json` type `auxiliary_geometry`): `wh_pallet_aux`
  (warehouse staging pallet), P1/P2/P3 target markers, obstacles, table colliders, gravity probe, floor
  and other procedural collision/visual helpers. Registry label: "Project-generated auxiliary geometry
  — not a third-party final art asset".
- **P1/P2/P3/P4/P5 procedural hardware and assets**: parallel-jaw cup adapter, gripper blocks, cups
  derived from `tea_set_01` (CC0), P2 target/obstacle, P3.1 markers, P4 procedural shelf/pallet/cartons/
  slot mats/RGB-D calibration, P5 tools/markers/interaction table. See `P1_ASSET_LICENSES.md`,
  `P2_ASSET_LICENSES.md`, `P3_ASSET_LICENSES.md`, `P4_ASSET_LICENSES.md` and `P5_ASSET_LICENSES.md`
  for source/derivation details (P4/P5 use **no new third-party asset files**; P4/P5 geometry and the
  P5 two-robot assembly are project-generated, while TALOS meshes remain Apache-2.0 and environment
  glTFs/HDRI remain Poly Haven CC0).
- **`assets/derived/robot_visual/`**: visual STL derivatives of the Menagerie robot meshes; they inherit
  the license of the source robot (G1/H1 BSD-3-Clause, TALOS/T1 Apache-2.0) and are covered by the
  `assets/robots/*/LICENSE` files retained in this package.
- **`assets/p1`, `assets/p2`, `assets/p3`**: project-generated/derived assets, listed in the audit
  (`P6_LICENSE_AUDIT.json` → `project_generated_assets`).

This project-generated work is covered by the project-level MIT `LICENSE` (§0); third-party
components remain under their own licenses.

## 4. Fonts (bundled in `web/dist`)

| Font family | Package | Version | License | License text in package |
|---|---|---|---|---|
| JetBrains Mono (variable) | `@fontsource-variable/jetbrains-mono` | 5.3.1 | SIL Open Font License 1.1 | `assets/licenses/npm/jetbrains-mono-OFL.txt` |
| Space Grotesk (variable) | `@fontsource-variable/space-grotesk` | 5.3.1 | SIL Open Font License 1.1 | `assets/licenses/npm/space-grotesk-OFL.txt` |
| Instrument Serif | `@fontsource/instrument-serif` | 5.3.1 | SIL Open Font License 1.1 | `assets/licenses/npm/instrument-serif-OFL.txt` |

The P6 package adds the copied OFL texts under `assets/licenses/npm/` because the fonts are embedded
in the prebuilt `web/dist` bundle while `web/node_modules` is not shipped. OFL obligations: retain the
copyright and license notice with the fonts, do not sell the fonts by themselves, do not use Reserved
Font Names for modified versions. Texts are verbatim copies from the installed packages.

## 5. Python dependencies

Install entry point: `requirements.txt` (14 direct pins). Exact closure from the developer environment:
`requirements.lock.txt` (49 packages). License values below are from installed distribution metadata:
`License-Expression` (PEP 639) where available, otherwise the license classifier or License field. The
raw signal for every package is in `P6_LICENSE_AUDIT.json` → `python_dependencies`.

### 5.1 Direct dependencies

| Package | Version | License (metadata) | Used for |
|---|---|---|---|
| `mujoco` | 4.2.0 | Apache-2.0 | Physics engine |
| `mujoco-menagerie` | 2026.12.10 | Apache-2.0 | Menagerie download/verification tooling |
| `fastapi` | 0.115.6 | MIT (classifier) | HTTP/WebSocket API |
| `uvicorn[standard]` | 0.34.0 | BSD-3-Clause | ASGI server |
| `websockets` | 16.0 | BSD-3-Clause | WebSocket transport |
| `numpy` | 2.4.2 | BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0 | Numerics |
| `pillow` | 12.2.0 | MIT-CMU | Image I/O in scripts |
| `trimesh` | 5.2.6 | MIT (classifier) | Asset processing scripts |
| `opencv-python-headless` | 5.1.0.95 | Apache-2.0 (classifier "Apache Software License") | P4 RGB-D colour perception (`cv2`) |
| `pytest` | 9.1.1 | MIT | Tests |
| `pytest-asyncio` | 1.4.0 | Apache-2.0 | Tests |
| `httpx` | 0.28.1 | BSD-3-Clause | FastAPI TestClient |
| `matplotlib` | 3.10.9 | PSF-style matplotlib License Agreement (classifier "Python Software Foundation License"); bundles third-party notices | Analysis/plots (optional) |
| `playwright` | 1.58.0 | Apache-2.0 | E2E scripts driving locally installed Chrome (optional) |

`playwright` Python is installed by `requirements.txt`; browser binaries are **not** downloaded or
bundled — the E2E scripts launch a locally installed Chrome (see `INSTALL.md`).

### 5.2 Transitive closure (49 packages)

| Package | Version | License (metadata signal) |
|---|---|---|
| `annotated-types` | 0.7.0 | MIT License (classifier) |
| `anyio` | 4.13.0 | MIT |
| `certifi` | 2026.4.22 | Mozilla Public License 2.0 (MPL 2.0) (classifier) |
| `click` | 8.4.1 | BSD-3-Clause |
| `colorama` | 0.4.6 | BSD License (classifier) |
| `contourpy` | 1.3.3 | BSD License (classifier) |
| `cycler` | 0.12.1 | BSD License (classifier) |
| `fastapi` | 0.115.6 | MIT License (classifier) |
| `fonttools` | 4.62.1 | MIT |
| `glfw` | 2.11.1 | MIT License (classifier) |
| `greenlet` | 3.5.6 | MIT AND PSF-2.0 |
| `h11` | 0.16.0 | MIT License (classifier) |
| `httpcore` | 1.0.9 | BSD-3-Clause |
| `httptools` | 0.8.0 | MIT |
| `httpx` | 0.28.1 | BSD License (classifier) |
| `idna` | 3.13 | BSD-3-Clause |
| `iniconfig` | 2.3.0 | MIT |
| `kiwisolver` | 1.5.0 | BSD License (classifier) |
| `matplotlib` | 3.10.9 | Python Software Foundation License (classifier) |
| `mujoco` | 4.2.0 | Apache-2.0 |
| `mujoco-core` | 4.2.0 | Apache-2.0 |
| `mujoco-menagerie` | 2026.12.10 | Apache-2.0 |
| `mujoco-studio` | 4.2.0 | Apache-2.0 |
| `mujoco-studio-wasm` | 4.2.0 | Apache-2.0 |
| `numpy` | 2.4.2 | BSD-3-Clause AND 0BSD AND MIT AND Zlib AND CC0-1.0 |
| `opencv-python-headless` | 5.1.0.95 | Apache Software License (classifier) |
| `packaging` | 26.2 | Apache-2.0 OR BSD-2-Clause |
| `pillow` | 12.2.0 | MIT-CMU |
| `playwright` | 1.58.0 | Apache-2.0 |
| `pluggy` | 1.6.0 | MIT License (classifier) |
| `pydantic` | 2.12.5 | MIT |
| `pydantic_core` | 2.41.5 | MIT |
| `pyee` | 13.0.1 | MIT License (classifier) |
| `Pygments` | 2.20.0 | BSD-2-Clause |
| `PyOpenGL` | 4.0.0 | BSD-3-Clause |
| `pyparsing` | 3.3.2 | MIT |
| `pytest` | 9.1.1 | MIT |
| `pytest-asyncio` | 1.4.0 | Apache-2.0 |
| `python-dateutil` | 2.9.0.post0 | BSD License; Apache Software License (classifier) |
| `python-dotenv` | 1.0.1 | BSD License (classifier) |
| `PyYAML` | 6.0.3 | MIT License (classifier) |
| `six` | 1.17.0 | MIT License (classifier) |
| `starlette` | 0.41.3 | BSD License (classifier) |
| `trimesh` | 5.2.6 | MIT License (classifier) |
| `typing-inspection` | 0.4.2 | MIT |
| `typing_extensions` | 4.15.0 | PSF-2.0 |
| `uvicorn` | 0.34.0 | BSD License (classifier) |
| `watchfiles` | 1.2.0 | MIT License (classifier) |
| `websockets` | 16.0 | BSD-3-Clause |

Notes: `requirements.txt` pins direct versions; transitive packages are resolved from PyPI at install
time (and can be newer than the lock). `requirements.lock.txt` pins the exact 49-package closure
observed in the developer environment for reproducible installs. The audit confirms every locked
package is installed at the locked version.

## 6. Node / web dependencies

Source of truth: `web/package.json` + `web/package-lock.json`. `web/node_modules` is not shipped; the
audit run in the source workspace enumerated **82 packages** with license fields (68 MIT, 5 ISC,
4 Apache-2.0, 3 OFL-1.1, 1 BSD-3-Clause, 1 CC-BY-4.0) — full list in `P6_LICENSE_AUDIT.json` →
`node_dependencies`; per-package evidence is `web/node_modules/<pkg>/package.json` at audit time.

### 6.1 Direct dependencies

| Package | Version | License | Shipped in `web/dist`? |
|---|---|---|---|
| `react` | 19.3.1 | MIT | yes — license text at `assets/licenses/npm/react-LICENSE.txt` |
| `react-dom` | 19.3.1 | MIT | yes — `assets/licenses/npm/react-dom-LICENSE.txt` |
| `scheduler` (transitive) | 0.28.0 | MIT | yes — `assets/licenses/npm/scheduler-LICENSE.txt` |
| `three` | 0.188.0 | MIT | yes — `assets/licenses/npm/three-LICENSE.txt` |
| `@fontsource-variable/jetbrains-mono` | 5.3.1 | OFL-1.1 | fonts — `assets/licenses/npm/jetbrains-mono-OFL.txt` |
| `@fontsource-variable/space-grotesk` | 5.3.1 | OFL-1.1 | fonts — `assets/licenses/npm/space-grotesk-OFL.txt` |
| `@fontsource/instrument-serif` | 5.3.1 | OFL-1.1 | fonts — `assets/licenses/npm/instrument-serif-OFL.txt` |
| `@types/react` | 19.3.4 | MIT | no (dev) |
| `@types/react-dom` | 19.3.0 | MIT | no (dev) |
| `@types/three` | 0.188.0 | MIT | no (dev) |
| `@vitejs/plugin-react` | 5.2.0 | MIT | no (build) |
| `playwright-core` | 1.66.1 | Apache-2.0 | no (dev/E2E) |
| `typescript` | 5.9.3 | Apache-2.0 | no (build) |
| `vite` | 7.3.8 | MIT | no (build) |
| `ws` | 8.23.4 | MIT | no (dev) |

`web/dist` bundles React/React DOM/scheduler/Three.js and the three font families. Their license texts
are copied into `assets/licenses/npm/` (with provenance in `assets/licenses/npm/README.md`) so they
travel with the prebuilt bundle. Build-time-only packages remain under their own licenses; they are
not redistributed in the bundle. Running `npm ci` installs all 82 packages locally under their own
licenses; run `scripts/p6_license_audit.py` after `npm ci` for a fresh full inventory.

## 7. Third-party components not bundled

| Component | License (per registry) | Status |
|---|---|---|
| RoboCasa code | MIT | Audited only; **not** downloaded/bundled. License text retained at `assets/licenses/robocasa/robocasa-LICENSE.txt`. |
| RoboCasa assets/datasets | CC BY 4.0 | Not bundled. If ever introduced: credit RoboCasa Team, link CC BY 4.0, indicate changes, and verify asset-level upstream attribution. |
| MuJoCo / `mujoco-menagerie` PyPI packages | Apache-2.0 | Installed from PyPI into the environment; not vendored in the source tree. |
| RoboSuite | (not audited here) | Not bundled. |

## 8. Pinned third-party archives (`third_party/menagerie_archives/`)

Provenance copies of the four Menagerie robot archives (not required at runtime; used to document
exact upstream inputs). SHA-256 values are pinned in `reports/menagerie_fetch.json` and verified by
the license audit; see `P6_LICENSE_AUDIT.json` → `third_party_archives`.

| Archive | Robot | License |
|---|---|---|
| `unitree_g1-b1954d9b3940949d.tar.xz` | Unitree G1 | BSD-3-Clause |
| `unitree_h1-e685b75a5f6333f9.tar.xz` | Unitree H1 | BSD-3-Clause |
| `pal_talos-a90a829a27225daa.tar.xz` | PAL TALOS | Apache-2.0 |
| `booster_t1-7a6f2c731acf043e.tar.xz` | Booster T1 | Apache-2.0 |

## 9. Compliance summary — what a redistributor must keep

1. Keep `assets/licenses/`, `assets/robots/*/LICENSE`, `assets/polyhaven/*/_source.json`,
   `config/license_registry.json`, `config/asset_registry.json`, `third_party/menagerie_archives/`
   and this file together with the distribution.
2. Robots: retain BSD-3-Clause notices (G1/H1) and Apache-2.0 license/notices (TALOS/T1); do not
   imply endorsement by Unitree/PAL/Booster; indicate modifications (e.g. adapter uses, disabled
   collision geoms, derived STL visuals) where applicable.
3. Fonts: keep the three OFL texts (`assets/licenses/npm/*-OFL.txt`); do not sell fonts standalone;
   respect Reserved Font Names if modifying fonts.
4. Bundled JS: keep the MIT/Apache texts for React, React DOM, scheduler, Three.js
   (`assets/licenses/npm/`). Build tools are not redistributed.
5. Python/Node packages: keep this inventory and install from `requirements.txt`/`requirements.lock.txt`
   and `web/package-lock.json`; those packages remain under their own licenses and are not vendored.
6. Do **not** describe project-generated geometry as third-party assets, and do not relicense
   third-party assets under the project license.
7. Keep the root MIT `LICENSE` together with this inventory; re-run `scripts/p6_license_audit.py`
   after any change to assets, dependencies or attributions (it must stay free of high findings).

## 10. Verification & reproduction

```powershell
.venv\Scripts\python.exe scripts\p6_license_audit.py
# -> P6_LICENSE_AUDIT.md / P6_LICENSE_AUDIT.json (verifies license texts, source URLs, authors,
#    per-file SHA-256, archive hashes, bundled license texts, Python/Node metadata, scenario coverage)
```

See `P6_LICENSE_AUDIT.md` for the latest run, findings, and per-asset check results. The audit does
not fetch upstream license pages at run time; evidence is limited to this repository and installed
metadata. Historical P0–P3.1 asset/license reports remain authoritative for their phases
(`ASSET_LICENSES.md`, `P1_ASSET_LICENSES.md`, `P2_ASSET_LICENSES.md`, `P3_ASSET_LICENSES.md`).
