# ER-Sim Lab — P6 RC3.1 Release Notes

**Release:** ER-Sim Lab P6 RC3.1 · **Tag:** `v0.6.1` · **Date:** 2026-12-25 (Asia/Shanghai) · **Status:** Public release (`PUBLISHED`)

**Author:** Lei Meng · **Email:** [evangel2022@163.com](mailto:evangel2022@163.com)

A real-physics humanoid robot simulation lab for **Home Service** manipulation, **Warehouse Logistics**,
and **Multi-Robot Interaction** — built on **MuJoCo 4.2.0**, with a React/Three.js Web console, real
contact/friction/collision dynamics, task telemetry and reproducible verification.

> **RC3.1 is a documentation / packaging release.** It carries the same validated runtime code,
> assets, tests and dependency pins as RC3, and rebuilds the public archive with the **corrected
> bilingual README headers** and **RC3.1 version references**. Runtime code, tests and dependencies
> were not changed. RC1, RC2 and RC3 original archives remain frozen and untouched.

---

## 1. What's new in RC3.1

- **README header layout fixed in both languages (EN + 简体中文):**
  - title + `###` subtitle kept compact;
  - **all 7 shields.io badges in one wrapping `<p>` paragraph** (single row on desktop, natural wrap on narrow screens — no per-badge line layout and no `<br>`);
  - **Author Lei Meng + clickable mailto (`evangel2022@163.com`) prominent directly under the badges**;
  - one-sentence positioning + small `Quick Start / Features / Documentation` (中文：`快速开始 / 核心功能 / 使用文档`) links;
  - **hero screenshot immediately follows the positioning intro**, fully visible in the first viewport on desktop and narrow screens;
  - badge order, spacing, section structure (15 sections), 11 real screenshots and commands are identical in both languages.
- **Version references updated to RC3.1:** badge, archive/install paths, release notes links, status/section text, `INSTALL.md`, `NOTICE`, `THIRD_PARTY_LICENSES.md`, known-limitations title.
- **New public archive:** `ER-Sim-Lab-P6-RC3.1.zip` — built from the validated RC3 runtime tree + corrected READMEs; independent CRC/SHA-256/embedded-checksum verification; clean isolated install/build/start/smoke/selected-regression validation.
- **Public repository publication:** initial release commit to `main`, tag `v0.6.1`, GitHub Release with ZIP + SHA-256 + these notes. (See the release page assets.)

## 2. What ER-Sim Lab is — five problems it addresses

1. **Robotics experiments are expensive and hard to repeat.** MuJoCo scenes, reusable robot models and deterministic resets replace a physical robot/camera/prop setup for repeatable manipulation experiments.
2. **Animated demos cannot prove real manipulation.** Joint motion, contact, friction, collisions and settling are computed by MuJoCo; the browser renders authoritative backend poses. Cargo/tool positions are not moved by frontend animation.
3. **Manipulation is hard to debug.** The Web console exposes 3D scene state, task phase, event timeline, contact counts/forces, perception overlays (where applicable), placement/stability metrics and recovery state while the task runs.
4. **Complex tasks lack repeatable verification.** Frozen formal trial matrices, fault injection (`grasp_miss`, `slip`, `collision`, `timeout`, `unreachable`, abort), recovery attempts and explicit terminal states are exercised; failures are retained, not filtered out.
5. **Multi-robot interaction is hard to observe and reproduce.** Two independently controlled fixed-base TALOS arms share one MuJoCo world with real tool–tool contact, dual state machines, event logs, interruption and recovery experiments — explicitly simulation-only research.

## 3. Scenes & capabilities

| Scene / capability | What it does |
|---|---|
| **Home Service** — `01 HOME SERVICE`, `04 HOME GRASP`, `05 HOME ADAPTIVE`, `06 HOME GENERALIST` | P0.1 powered stance / wave / gravity-probe on a Poly Haven dining set; P1 fixed-base TALOS + project parallel-jaw adapter cup transfer; P2 RGB-D adaptive closed-loop transfer; P3/P3.1 mug / espresso / tumbler handling with handle, wrist-yaw alignment, in-hand estimation, placement verification and recovery. |
| **Warehouse Logistics** — `07 WAREHOUSE LOGISTICS` | RGB-D carton recognition, shelf → pallet picking, continuous two-carton transfer, 2-carton stacking, 3-carton sequence, pallet stability checks, injected faults and recovery. |
| **Multi-Robot Interaction** — `08 MULTI-ROBOT ARENA` | Two independent fixed-base TALOS arms: `contact`, `avoid`, `block`, `attack_defence` (controlled push contest) and `interrupt`/recovery. **Simulation-only research**; tool–tool contacts only; no real-world attack/defence capability. |
| **Other research scenes** — `02 WAREHOUSE OPS`, `03 ARENA CLASH` | Gravity/contact carton-stack settling with G1; dual-humanoid G1/TALOS contact test. |
| **MuJoCo real physics** | 1 ms simulation step, 8 substeps per 60 Hz Web frame; articulated joints, rigid-body contact/friction, faults and numeric guards; no scripted-object animation. |
| **Web 3D visualization + task control/telemetry** | React 19 + TypeScript + Three.js; 8 scenes; Start/Abort/Pause/Reset (+ single-step); live task phase, events, contact/force telemetry, placement and stability metrics, recovery state, WebSocket status. |

**Bilingual README & install/use docs:** [README.md](README.md) (English, GitHub default) and
[README.zh-CN.md](README.zh-CN.md) (简体中文) contain matching structure, pain points, capability
tables, real screenshots, architecture, requirements, installation, start/stop, per-scene tutorials,
verification, troubleshooting/FAQ, limitations, license and author contact. [INSTALL.md](INSTALL.md)
is the step-by-step install/deploy/troubleshooting guide.

## 4. Verified environment

- **Windows 11 x64** (verified build 10.0.26300); **Python 3.14.4**; **MuJoCo 4.2.0** (installed from `requirements.lock.txt`); optional **Node.js 26.13.0 / npm 11.20.0**; Chrome 160 used for headless E2E. Linux, macOS, WSL and Docker are **not** tested.
- A hardware GPU + WebGL 2 browser is recommended for interactive use; headless E2E uses Chromium SwiftShader (software WebGL) and is slow.
- The server binds `127.0.0.1` only, has no authentication, and is not intended for direct public/LAN exposure.
- Clean isolated install: fresh venv (`include-system-site-packages=false`), `pip install -r requirements.lock.txt`, `pip check`, frontend build, smoke test, start/stop scripts and selected regression checks validated on the final RC3.1 ZIP.

## 5. Technical acceptance & known limits

Engineering evidence (internal acceptance records) supports these headline results; RC3.1 changes
documentation/packaging only and does not rerun the full physical matrices or browser E2E:

- **P1 Home Grasp:** 20/20 frozen cup-transfer trials; P1 browser E2E 13/13.
- **P2 Home Adaptive:** 45/45 frozen formal trials; 7/7 fault branches; Web E2E 23/23.
- **P3 Home Generalist:** 60 formal generalization trials at 90.0% success; recovery/multi-cup research suite with disclosed reservations.
- **P3.1 Reliability:** PASS with reservations; three retained failure samples (`P31_U_espresso_10`, `P31_H20_mug_09`, `P31_SLIP_05_espresso`); three-failure re-run 3/3 same outcomes. Historical P3.1 integrity-text overwrite incident is disclosed and preserved; original PASS text was not fabricated/recovered.
- **P4 Warehouse Logistics:** formal **13/14 (92.86%)**, F06 safe IK pre-check rejection; stack **2/2**; 3-carton **2/2**; 28/30 cartons; place error mean **10.60 mm** / max **18.42 mm**; faults **6/6**; recovery **2/3** (R02 slip re-grasp safely fails); browser E2E **34/34**.
- **P5 Multi-Robot Interaction:** physical matrix **16/16** + guard **1/1**; P5 browser E2E **31/31**; simulation-only.
- **Home Service browser E2E (RC3 isolated validation):** 12/12; **automated tests:** 46 passed on the RC3 runtime baseline (RC3 isolated env, full suite); RC3.1 release validation repeats install/build/start/smoke and selected regression checks.

**Known limitations (summary; full list in [RC3.1_KNOWN_LIMITATIONS.md](RC3.1_KNOWN_LIMITATIONS.md)):**
simulation-only research — no real-robot hardware deployment, no hardware force sensing, no safety
certification, no general autonomy; P4 retains F06 reachability boundary, R02 slip-recovery failure,
2-high stack / 3-carton s+m+l scope, colour perception and uncalibrated contact; P5 is fixed-base
TALOS with tool–tool contacts only, uncalibrated solver peaks, scripted push, controller-hold
interruption; P0–P3.1 have their own research reservations; Windows-only verified; SwiftShader
browser runs are slow; historical P3.1 integrity incident disclosed.

## 6. License & third-party boundaries

- **Project-owned code, documentation, scripts and project-generated assets:** **MIT License**,
  **`Copyright (c) 2026 Lei Meng`** — see [LICENSE](LICENSE). The rightsholder confirmed MIT for
  project-owned material and approved public release on 2026-12-25. This confirmation does not extend
  to any other contributor, institution or third party.
- **Third-party components are NOT relicensed under MIT** and keep their own licenses:
  MuJoCo 4.2.0 / MuJoCo Menagerie tooling **Apache-2.0**; PAL TALOS **Apache-2.0**; Unitree G1 / H1
  **BSD-3-Clause**; Booster T1 **Apache-2.0** (registered, not used by main scenarios); Poly Haven
  models/textures/HDRIs **CC0-1.0**; React / React DOM / scheduler / Three.js **MIT**; bundled fonts
  **SIL OFL 1.1**; Python/Node dependencies under their respective licenses (audit inventory).
- Attribution/notices retained: [NOTICE](NOTICE), [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md),
  `assets/licenses/**`, `assets/robots/*/LICENSE`, `assets/polyhaven/*/_source.json`,
  `config/asset_registry.json`, UI attribution chips.
- No robot vendor or asset author endorses this project; no third-party content is presented as
  project-owned. Audit/inventory is engineering documentation, not legal advice; keep third-party
  notices and license texts when redistributing.
- RC1/RC2/RC3 original archives remain frozen with their original documents and are not rewritten by RC3.1.

## 7. Install / run (short form)

```powershell
Expand-Archive -Path .\ER-Sim-Lab-P6-RC3.1.zip -DestinationPath .
cd .\ER-Sim-Lab-P6-RC3.1
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.lock.txt
# optional Web rebuild (prebuilt web/dist is included): cd web; npm ci; npm run build; cd ..
.\.venv\Scripts\python.exe scripts\smoke_test.py
powershell -ExecutionPolicy Bypass -File .\scripts\start_er_sim_lab.ps1
# open http://127.0.0.1:8000/ ; stop: stop_er_sim_lab.ps1
```

See [README.md](README.md) for the full tutorial (Home Service, Warehouse Logistics, Multi-Robot
Interaction, Physics Validation), and [INSTALL.md](INSTALL.md) for requirements, port conflicts and
troubleshooting. Source code, prebuilt Web UI, assets, tests, docs/images, license/NOTICE and
requirements are included; internal acceptance reports, historical evidence and RC archives are not.

## 8. Author & contact

**Author:** Lei Meng · **Email:** [evangel2022@163.com](mailto:evangel2022@163.com)

---

## 中文补充（简体中文摘要）

**ER-Sim Lab P6 RC3.1** 是正式公开发行版（标签 `v0.6.1`）。本版本为**文档/打包更新**：运行代码、资产、测试与依赖锁定与已验证的 RC3 完全一致，重新构建公开归档以纳入**修复后的中英双语 README 头部**和 RC3.1 版本引用；RC1/RC2/RC3 原始归档保持冻结不变。

- **解决的核心痛点：** ① 机器人实验成本高、难重复；② 动画演示无法证明真实物理操作；③ 操作过程难调试；④ 复杂任务缺少可重复验证；⑤ 多机器人交互缺少直观实验环境。
- **Home Service：** `01 HOME SERVICE`（G1 站姿/挥手/重力探针）、`04 HOME GRASP`（P1 单杯搬运）、`05 HOME ADAPTIVE`（P2 RGB-D 自适应闭环）、`06 HOME GENERALIST`（P3/P3.1 多杯型/杯柄/Yaw/恢复）。
- **Warehouse Logistics：** `07 WAREHOUSE LOGISTICS` — RGB-D 纸箱识别、货架→托盘搬运、两箱/堆叠/三箱、稳定性检查、故障与恢复。正式 13/14（92.86%）、堆叠 2/2、三箱 2/2、故障 6/6、恢复 2/3；浏览器 E2E 34/34。
- **Multi-Robot Interaction：** `08 MULTI-ROBOT ARENA` — 两台独立固定基座 TALOS，`contact` / `avoid` / `block` / `attack_defence` / `interrupt`；物理矩阵 16/16 + guard 1/1，浏览器 E2E 31/31；**仅仿真研究**，只启用工具–工具接触。
- **MuJoCo 真实物理仿真：** 1 ms 步长、每帧 8 子步；关节、接触、摩擦、碰撞由 MuJoCo 计算；前端只渲染权威后端位姿，不用动画脚本移动物体。
- **双语 README 与安装使用说明：** [README.md](README.md)（英文默认）与 [README.zh-CN.md](README.zh-CN.md)（简体中文）结构对应、命令/截图/指标/限制一致；[INSTALL.md](INSTALL.md) 覆盖环境要求、安装、启停、端口冲突与故障排查。
- **已验证环境：** Windows 11 x64、Python 3.14.4、MuJoCo 4.2.0、可选 Node 26.13.0/npm 11.20.0；Linux/macOS/WSL/Docker 未验证。
- **技术验收与已知限制：** P1 20/20；P2 45/45 + 7/7；P3 60 项正式 90.0%；P3.1 PASS（带保留项，保留三个失败样本）；P4 正式 13/14、F06 安全 IK 拒绝、R02 滑落恢复失败；P5 仅仿真研究；P3.1 历史完整性事故如实披露；Windows 限定、SwiftShader 较慢。完整列表见 [RC3.1_KNOWN_LIMITATIONS.md](RC3.1_KNOWN_LIMITATIONS.md)。
- **许可证边界：** 项目自有代码/文档/程序化资产生成物采用 **MIT**（`Copyright (c) 2026 Lei Meng`，权利人 2026-12-25 确认并批准公开发行）；第三方组件保留各自许可：MuJoCo/Menagerie 工具 Apache-2.0、PAL TALOS Apache-2.0、Unitree G1/H1 BSD-3-Clause、Booster T1 Apache-2.0、Poly Haven CC0-1.0、React/Three.js MIT、字体 OFL 1.1、Python/Node 依赖各自许可；不因项目 MIT 而重新许可。保留 [NOTICE](NOTICE) 与 [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md) 及全部第三方许可文本。
- **作者与联系：** **Lei Meng** · [evangel2022@163.com](mailto:evangel2022@163.com)

*ER-Sim Lab — P6 RC3.1 · 2026-12-25 · 为可重复的机器人操作研究而构建，不作营销夸大。*

---

## 9. Final release record

- **Repository:** https://github.com/evangel2022/E-AI-Lab-ER-Sim-Lab
- **Release page:** https://github.com/evangel2022/E-AI-Lab-ER-Sim-Lab/releases/tag/v0.6.1
- **Tag:** `v0.6.1` (annotated; points to the RC3.1 release commit on `main`)
- **Archive asset:** `ER-Sim-Lab-P6-RC3.1.zip` — **169,836,539 B (169.8 MB)**; **SHA-256 `8f40731820cfc2848130506288c88917a98ca250e2c86130d634a9e441ed3afb`**
- **Archive contents:** 540 files = **539 payload** (245.7 MB) + embedded `SHA256SUMS`; no internal reports/evidence/RC archives.
- **Baseline diff vs RC3:** only documentation/version files changed — `README.md`, `README.zh-CN.md`, `INSTALL.md`, `NOTICE`, `THIRD_PARTY_LICENSES.md`; added `RC3.1_RELEASE_NOTES.md`, `RC3.1_KNOWN_LIMITATIONS.md`; removed `RC3_RELEASE_NOTES.md`, `RC3_KNOWN_LIMITATIONS.md`. **Runtime code, assets, tests and dependency pins are byte-identical to RC3.**
- **RC3.1 validation (final ZIP bytes):** independent archive verify PASS (14/14 checks; CRC/SHA/SHA256SUMS/filelist/manifest; RC1/RC2/RC3 hashes unchanged); ZIP README/docs equal workspace fixed versions; clean isolated extract; fresh isolated venv (`include-system-site-packages=false`); `pip install -r requirements.lock.txt` exit 0; `pip check` exit 0; `smoke_test.py` ok (8 scenarios); `npm ci` + `npm run build` exit 0; selected regression pytest **16 passed** (24.75 s; test_assets, test_http_ws, test_rc2_hardening, test_p1_grasp); packaged start script → `/api/health` ok/8 scenarios, `/` HTTP 200, manifests; packaged stop script → port closed.
- **README validation:** static header/links/anchors/images/parity **PASS**; GitHub Markdown API render in Chromium at 1440×1000, 390×1100 and 375×812 **PASS** (zero console errors; 18/18 images incl. 7/7 badges loaded; badge paragraph 1 row desktop / 3 rows at 390 px / natural 4 rows at 375 px; hero fully in first screen; author in first screen). See internal `RC3.1_INSTALL_VALIDATION.md` / `RC3.1_FINAL_REPORT.md`.
- **Not rerun by design:** full 46-test suite and P4/P5 browser E2E — RC3.1 changes documentation/packaging only; no runtime code, assets, tests or dependencies changed. RC3 baseline results remain applicable.
- **Previous releases frozen:** RC1 `89643324e8c0f1ef7fcb939cb1d8be24486e4726b6f3927904f82bc97da36764`; RC2 `1e60ba72e6ec165c93b6c5d09f14eb85d394164fa8430df04422959ad4932a91`; RC3 `0f3d81d5bd64116e572d7cd0cffc4adb5ba320d4a678f65403903e310d6cae89` — all unchanged.
- **License:** project-owned material MIT, `Copyright (c) 2026 Lei Meng`; third-party components retain their own licenses (`NOTICE`, `THIRD_PARTY_LICENSES.md`, `assets/licenses/**`).
- **Author:** Lei Meng · [evangel2022@163.com](mailto:evangel2022@163.com)
