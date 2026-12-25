# ER-Sim Lab P6 RC3.1 — Known Limitations & Research Scope

ER-Sim Lab is a **simulation research platform**. This is a public release candidate prepared for
open-source distribution; it is not a commercial product, a safety-certified controller, or a
general-purpose humanoid autonomy claim. This file summarises the limits a user should understand
before evaluating or extending the project. Detailed internal acceptance reports remain in the
project's release records.

## 1. Platform & deployment

- **Windows 11 x64 + Python 3.14 verified only.** Linux, macOS, WSL and Docker were not tested;
  helper scripts are Windows PowerShell. Python 3.14 (x64) is the only tested version.
- **Local-only server.** FastAPI/Uvicorn binds `127.0.0.1` and has **no authentication**. Do not
  expose it directly to the internet or an untrusted LAN. Remote deployment, TLS, multi-user
  isolation and reverse-proxy WebSocket configuration were not validated.
- **GPU / WebGL.** Interactive use needs a WebGL 2 browser and is intended for a GPU-backed desktop.
  Headless validation uses Chromium SwiftShader (software WebGL), which is very slow: a ~4 s
  simulated contact task can take 1–2 minutes of wall time. No minimum hardware benchmark or
  real-GPU performance claim is made.
- **Not safety-certified / not real hardware.** No real-robot drivers, hardware calibration,
  emergency-stop certification or industrial deployment. All robot motion and contact are simulated.

## 2. P4 — Warehouse Logistics

- **Formal scope:** 14 frozen trials — two-carton s+m variants (F01–F10), 2-carton stack (S01/S02,
  slot A only), 3-carton s+m+l sequence (X01/X02). Result: **13/14 (92.86%)**.
- **F06 reachability boundary:** combined yaw +2.5°, offset (+4,−5) mm, perception noise 0.8 is
  safely rejected at IK pre-check (`IK_FAILED`, no motion); the mirrored F07 and yaw-only/offset+noise
  conditions pass. This is the only formal failure.
- **Slip recovery remains partial:** R02 re-observes and re-plans the dropped medium carton, but the
  re-grasp reaches only 2 pad contacts and drops again → `RECOVERY_FAILED` safe stop. R01 (grasp miss)
  and R03 (timeout) recover. Recovery rate: **2/3**.
- **Stacking only 2-high on slot A**; 3-carton is the s+m+l layout only; larger cartons, other
  layouts, taller stacks and mixed-slot experiments were not validated.
- **Perception:** colour-based HSV segmentation on 640×480 RGB-D, synthetic noise/offsets only;
  slot identities are established at the initial frame and only nearest-associated (≤35 mm) later.
  Not validated for arbitrary lighting, occlusion, texture, same-colour clutter, camera changes or
  yaw estimation from perception (yaw is a planned trial parameter).
- **Contact & collision model:** cartons are rigid boxes; contact forces are uncalibrated MuJoCo
  solver values; soft-pad friction creep (~5 mm/s) contributes to 5–18 mm placement errors; arm-link
  /visual collisions are disabled (pads + cargo + shelf/pallet only). The P4 adapter is a project
  parallel-jaw design, not the native TALOS gripper.
- **Browser E2E** covers two-carton normal ×2, collision, abort, repeat and reload-after-terminal
  (34/34 checks); full formal matrices are offline runs.

## 3. P5 — Multi-Robot Interaction

- **Simulation-only research**, explicitly not a real-world attack/defence or weapon system.
- Two **fixed-base** TALOS arms with spherical tool bodies. **Only tool–tool collisions are enabled**;
  other robot/body collisions are intentionally disabled. No mobile bases, no human–robot physical
  interaction, no whole-body control.
- Contact peak forces are MuJoCo contact-pair magnitudes, not calibrated hardware measurements.
  “Attack/defence” is a controlled push contest; “interrupt” is a controller hold; no learned policy.
- Formal matrix: **16/16 + guard 1/1**; real tool–tool contact in 13/16 trials; avoid behaviour 0 N.
  Browser E2E: **31/31** (contact ×2, interrupt/recovery, abort, reload mid-task). The browser runs
  are slow under SwiftShader but complete; no physics/control semantics are bypassed.

## 4. P0–P3.1 — prior research milestones

- P1 (cup transfer) **20/20** formal trials; uses a project parallel-jaw cup adapter, fixed base and
  calibrated tabletop setup. P2 (adaptive closed loop) **45/45** formal trials and **7/7** faults;
  colour/perception assumptions, cylindrical cup collision, fixed layout/camera, no re-grasp recovery
  after a drop. P3 (generalist) 60 formal trials at 90.0% success with multi-cup/handle/yaw/recovery
  research and disclosed reservations. P3.1 (reliability) is PASS with reservations and retains three
  failure samples (`P31_U_espresso_10` → RECOVERY_FAILED, `P31_H20_mug_09` → IK_FAILED,
  `P31_SLIP_05_espresso` → RECOVERY_FAILED; re-run 3/3 same outcomes).
- These are research pipelines on tabletop setups, not arbitrary-environment manipulation. Detailed
  numbers live in the internal acceptance records; the public README only cites verified summaries.

## 5. Historical integrity incident (disclosed, not hidden)

During an earlier release cycle (RC1), a legacy verifier was re-run and overwrote the historical
`P3.1_INTEGRITY_VERIFY.txt` PASS text with a post-change FAIL output. The original text is
**unrecoverable** and was **not** fabricated or restored. All hashed P3.1 evidence/reports/CSV
(451/451) remained byte-identical; the historical PASS 508/508 is documented in
`P3.1_FINAL_REPORT.md` (internal). The incident record is preserved, history is now read-only
protected, and the status remains **`PASS_WITH_DISCLOSED_INCIDENT`**. RC3.1 continues to disclose this
rather than claiming the original verification text was recovered.

## 6. Licensing boundaries

- Project-owned code/docs/generated assets: **MIT**, `Copyright (c) 2026 Lei Meng`, confirmed by the
  rightsholder and public release approved on 2026-12-25.
- Third-party robots, scene assets, fonts and dependencies remain under their own licenses and are
  **not** relicensed by MIT: TALOS (Apache-2.0), Unitree G1/H1 (BSD-3-Clause), Booster T1 (Apache-2.0),
  Poly Haven (CC0-1.0), React/Three.js (MIT), fonts (OFL 1.1), Python/Node dependencies per audit.
  See `LICENSE`, `NOTICE`, `THIRD_PARTY_LICENSES.md`, `assets/licenses/**`.
- No robot vendor or asset author endorses this project. The third-party audit is engineering
  inventory, not legal advice.

## 7. Public package scope

The public RC3.1 archive is simplified for users: it includes source, assets, tests, docs/screenshots,
license/NOTICE and runtime dependencies, and **excludes** internal P0–P5 acceptance reports, formal
CSV/JSON matrices, root-cause/engineering records, historical evidence, RC1/RC2 archives and internal
release audits. Those remain read-only in the project's internal workspace. The public package is
not a substitute for the full acceptance record when evaluating research claims.

## 8. Not claimed

- Real-robot hardware deployment, hardware force sensing, or safety certification.
- General-purpose autonomy, arbitrary object/environment generalization, or learned policies.
- Production-ready security, multi-user account isolation, internet-facing deployment, or an SLA.
- That a single successful manual demo is equivalent to formal trial evidence.
