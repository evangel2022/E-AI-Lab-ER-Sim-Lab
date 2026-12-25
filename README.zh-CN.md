# ER-Sim Lab

### 面向人形机器人的真实物理仿真实验室

<p>
  <img src="https://img.shields.io/badge/license-MIT-2ea44f" alt="MIT 许可证">
  <img src="https://img.shields.io/badge/Python-3.14-blue" alt="Python 3.14">
  <img src="https://img.shields.io/badge/MuJoCo-4.2.0-orange" alt="MuJoCo 4.2.0">
  <img src="https://img.shields.io/badge/Web-React%20%2B%20Three.js-0d9488" alt="React 和 Three.js">
  <img src="https://img.shields.io/badge/Platform-Windows%2011%20已验证-blue" alt="Windows 11 已验证">
  <img src="https://img.shields.io/badge/E2E-P4%20%2B%20P5%20通过-8957e5" alt="P4 和 P5 通过">
  <img src="https://img.shields.io/badge/Release-P6%20RC3.1-f07830" alt="P6 RC3.1">
</p>

**作者：** Lei Meng · **邮箱：** [evangel2022@163.com](mailto:evangel2022@163.com)

**面向人形机器人操作、仓储物流和多机器人交互的真实物理仿真环境。**

[快速开始](#快速开始) · [核心功能](#核心功能) · [使用文档](#使用文档)

![ER-Sim Lab — Web 控制台中的 Warehouse Logistics 任务](docs/images/hero_er_sim_lab.png)

*Warehouse Logistics（P4）：一次经过验证的两箱“货架→托盘”搬运完成后的 TALOS 固定基座工位。任务状态、接触事件、纸箱遥测与最终指标均由 MuJoCo 通过 WebSocket 实时推送。*

---

<a id="使用文档"></a>

## 目录

- [1. 为什么需要 ER-Sim Lab？](#1-为什么需要-er-sim-lab)
- [2. 你可以用它做什么](#2-你可以用它做什么)
- [3. 演示场景与真实截图](#3-演示场景与真实截图)
- [4. 功能与技术特性](#4-功能与技术特性)
- [5. 架构与技术栈](#5-架构与技术栈)
- [6. 环境要求](#6-环境要求)
- [7. 安装](#7-安装)
- [8. 启动、部署与停止](#8-启动部署与停止)
- [9. 使用教程](#9-使用教程)
- [10. 验证与证据](#10-验证与证据)
- [11. 故障排查与常见问题](#11-故障排查与常见问题)
- [12. 已知限制与研究范围](#12-已知限制与研究范围)
- [13. 项目状态与路线图](#13-项目状态与路线图)
- [14. 许可证与第三方声明](#14-许可证与第三方声明)
- [15. 作者与联系方式](#15-作者与联系方式)

---

## 1. 为什么需要 ER-Sim Lab？

人形机器人操作实验在真实硬件上既昂贵又难观察，而在演示视频里又很容易“看起来会做”。ER-Sim Lab 围绕五个具体痛点构建：

1. **机器人实验成本高、难以重复。**
   真实机械臂、相机、杯子、纸箱、货架和安全场地搭建成本高，每次物理运行还会从略微不同的状态开始。ER-Sim Lab 用 MuJoCo 场景、可复用机器人模型和确定性的重置/运行流程替代这套搭建，降低可重复操作实验的门槛。

2. **动画演示无法证明真实物理操作。**
   让一个网格沿脚本曲线移动，说明不了抓取稳定性、摩擦或接触。在这里，关节运动、物体接触、摩擦、碰撞和静置都由 MuJoCo 计算；浏览器渲染后端位姿。货物位置由物理写入，而不是由前端动画移动；接触力、事件轨迹和终态来自仿真后端。

3. **机器人操作过程难以调试。**
   只看最终结果，无法知道抓取为什么失败。Web 控制台在任务运行中展示三维场景、当前任务阶段、事件时间线、接触计数与接触力、感知叠加（适用场景）、闭环误差、放置误差、恢复状态和逐次试验指标。

4. **复杂任务缺少可重复验证。**
   一次成功演示不构成证据。项目执行冻结的正式试验矩阵、故障注入（`grasp_miss`、`slip`、`collision`、`timeout`、`unreachable`、Abort）和恢复尝试，并检查明确的终态。成功和失败都会被记录，失败案例会被保留而不是被过滤掉。

5. **多机器人交互难以直观观察和复现。**
   双机器人接触、接近/避让、阻挡、推挤对抗和中断需要两个机器人同步的状态。ER-Sim Lab 在同一个 MuJoCo 世界提供两台独立控制的固定基座 TALOS 机械臂，具备真实工具–工具接触力、双机器人状态机、事件日志和中断/恢复实验——并明确标注为仅仿真研究。

---

## 2. 你可以用它做什么

| 能力 | 你能得到什么 | 成熟度 / 证据 |
|---|---|---|
| **Home Service 操作** | TALOS 机械臂 + 项目并联夹爪适配器完成水杯抓取与搬运：P1 固定基座单杯搬运、P2 RGB-D 自适应闭环搬运、P3/P3.1 多杯型杯柄抓取、腕部 Yaw 对齐、恢复与遥测。 | 研究性流水线，已通过冻结试验与浏览器 E2E 验证。P1 20/20；P2 45/45 + 7/7 故障；P3/P3.1 泛化套件并披露限制。 |
| **Warehouse Logistics** | RGB-D 纸箱识别、货架→托盘取放、连续两箱搬运、两箱堆叠、三箱序列、托盘稳定性检查、故障注入与恢复。 | 已验证：正式 13/14，堆叠 2/2，三箱 2/2，故障 6/6，恢复 2/3；P4 浏览器 E2E 34/34。 |
| **Multi-Robot Interaction** | 两台独立固定基座 TALOS 机械臂：接触、接近/避让、阻挡、攻防推挤、控制器保持式中断及恢复。 | 仅仿真研究：物理矩阵 16/16 + guard 1/1；浏览器 E2E 31/31。不是真实世界攻防系统。 |
| **物理验证** | 真实 MuJoCo 刚体动力学、接触/摩擦/碰撞、明确终态、事件轨迹与机器可读结果矩阵。 | P0–P5 冻结正式矩阵与故障/恢复套件；证据与 SHA-256 清单保留在项目内部发布记录中。 |
| **Web 三维可视化** | 由权威后端位姿驱动的实时 Three.js 场景：机器人、道具、货架/托盘、相机、灯光与环境资产。 | 一个控制台内 8 个场景；P4/P5 浏览器 E2E 已在干净 RC2/RC3 环境通过（RC3.1 运行时代码未变）。 |
| **任务控制与遥测** | 启动 / 中止 / 重置 / 暂停（适用场景支持单步）、任务阶段时间线、接触/接触力数据、放置与稳定性指标、恢复状态、WebSocket 状态。 | 服务端权威控制与状态；浏览器 E2E 覆盖正常、失败、中止、中断以及刷新/重连路径。 |

**明确范围：** ER-Sim Lab 是一个**仿真研究平台**。它**不**宣称具备真实机器人硬件部署、通用自主人形机器人、任意环境泛化或安全认证能力。详见[已知限制](#12-已知限制与研究范围)。

---

## 3. 演示场景与真实截图

以下全部是**运行中应用的真实截图**，来自已验收的 P0–P5 场景与 RC2/RC3 Web 控制台；没有使用 AI 概念图或伪造的合成结果。较早的截图可能显示较少的标签页（历史里程碑）；当前 RC3.1 控制台包含全部八个场景。

### 3.1 Home Service —— 餐厅实验室与水杯搬运

Home Service 家族包含 `01 HOME SERVICE`（P0.1：有动力站姿、挥手命令、餐桌重力探针）、`04 HOME GRASP`（P1：单杯搬运）、`05 HOME ADAPTIVE`（P2：RGB-D 自适应闭环搬运）和 `06 HOME GENERALIST`（P3/P3.1：马克杯/浓缩杯/高杯，杯柄、Yaw 与恢复）。

![Home Service 场景：G1、餐桌与重力探针](docs/images/scene_home_service.png)

*`01 HOME SERVICE`（P0.1）：Unitree G1 在 Poly Haven 餐厅布景旁保持有动力站姿，一个重力探针落到桌面上，在真实接触物理下沉降并静止。*

| 水杯抓取——抬升与搬运（P1，`04 HOME GRASP`） | 水杯放置——完成（P1，`04 HOME GRASP`） |
|---|---|
| ![水杯抓取与抬升](docs/images/home_service_cup_grasp.png) | ![水杯放置完成](docs/images/home_service_cup_place.png) |
| *真实 TALOS 臂关节 + 项目并联夹爪适配器抬起瓷杯；UI 显示阶段、接触与遥测。本次运行 XY 误差 8.0 mm、任务耗时 20.8 s。* | *水杯被放到目标垫上；显示 `TASK_COMPLETED` / SUCCESS 状态、事件日志与最终指标。P1 正式矩阵完成 20/20。* |

### 3.2 Warehouse Logistics —— P4 货架到托盘搬运

`07 WAREHOUSE LOGISTICS`：TALOS 通过 RGB-D 识别彩色纸箱，规划经 IK 检查的抓取，完成货架→托盘搬运，验证支撑/倾斜/速度并报告每箱放置误差。支持两箱、两箱堆叠和三箱布局，以及故障注入与恢复。

![Warehouse Logistics 任务完成](docs/images/warehouse_logistics_transfer.png)

*浏览器中完成的 P4 两箱运行：TASK_COMPLETED，2/2 箱，均被支撑且稳定，面板 PASS。RC2 P4 浏览器 E2E 34/34 检查通过（正常×2、碰撞、Abort、终态后刷新）。*

![Warehouse Logistics 碰撞故障](docs/images/warehouse_logistics_collision.png)

*碰撞故障分支：偏移接近导致机械臂与货架结构发生真实接触 → `COLLISION`；UI 显示 FAILED 与失败原因，不会出现虚假成功。E03 测得 92.46 N 货架接触。*

### 3.3 Multi-Robot Interaction —— P5 双 TALOS 竞技场

`08 MULTI-ROBOT ARENA`：两台独立固定基座 TALOS 机械臂（A/B）共享一个 MuJoCo 世界。工具–工具接触是真实 MuJoCo 接触；其他机器人碰撞在本研究范围内被有意关闭。行为：`contact`、`avoid`、`block`、`attack_defence`、`interrupt`。

![Multi-Robot Arena 接触完成](docs/images/multi_robot_contact.png)

*P5 contact 行为在浏览器中完成：真实工具–工具接触、任务状态机、峰值力、接触次数、最小距离与 PASS 面板。RC2 P5 浏览器 E2E 31/31 检查通过（接触×2、中断/恢复、Abort、任务中刷新）。*

![Multi-Robot Arena 中断与恢复](docs/images/multi_robot_interrupt_recovered.png)

*中断/恢复：控制器保持一段短窗口，然后恢复接近，产生真实接触并到达正常终态。*

### 3.4 Arena Clash 与辅助物理场景

`03 ARENA CLASH`（P2/P3 研究场景）：两个不同的人形模型（G1 与 TALOS）共享世界；受控根部力脉冲产生真实机器人–机器人接触。`02 WAREHOUSE OPS`（P1 场景）：纸箱堆在 G1 静止站姿旁，通过重力、摩擦与接触在托盘上静置。

| Arena Clash —— 双人形接触 | Warehouse Ops —— 重力/接触沉降 |
|---|---|
| ![Arena Clash 接触](docs/images/arena_dual_humanoid_contact.png) | ![Warehouse Ops 纸箱堆](docs/images/warehouse_ops_overview.png) |
| *`03 ARENA CLASH`：G1 / TALOS 接触事件进行中。* | *`02 WAREHOUSE OPS`：纸箱堆在托盘上静置。* |

### 3.5 Web 控制台、任务状态与遥测

![Home Generalist 遥测与任务完成](docs/images/web_ui_telemetry.png)

*`06 HOME GENERALIST`（P3/P3.1）：感知、抓取、抬升、搬运与放置进度；遥测、感知/估计面板和 SUCCESS 状态——全部由后端会话驱动。*

控制台不只是一个视口：侧栏展示任务阶段、服务端权威控制、事件时间线、接触与接触力遥测、放置/稳定性指标、恢复计数和 WebSocket 状态。各场景的控制方式见[使用教程](#9-使用教程)。

---

<a id="核心功能"></a>

## 4. 功能与技术特性

- **真实物理，而非预录动画。** MuJoCo 4.2.0 以 1 ms 仿真步长计算关节运动、刚体接触、摩擦和碰撞。前端渲染权威后端位姿，绝不写入货物/工具位置。
- **多个经过验证的机器人场景。** Unitree G1（29 DoF）、PAL TALOS（44 DoF）和项目自研并联夹爪水杯适配器；P4/P5 使用 TALOS 固定基座工位。
- **感知在环。** RGB-D 相机采集、HSV 颜色分割/连通域与反投影，用于估计纸箱、水杯、杯柄、目标和障碍物。P4 使用感知到的纸箱/槽位位姿进行控制；真值仅用于离线诊断/评估。
- **闭环控制与明确安全状态。** IK 预检、关节/位姿裕度、用于抓取/滑落检测的接触反馈、数值保护与安全终态（`IK_FAILED`、`GRASP_FAILED`、`OBJECT_DROPPED`、`COLLISION`、`TIMEOUT`、`RECOVERY_FAILED`、`ABORTED` 等）。
- **故障注入与恢复。** `grasp_miss`、`slip`、`collision`、`timeout`、`unreachable` 与 Abort 路径均在正式矩阵中执行；恢复尝试会被记录（包括 P4 R02 滑落重抓这类失败）。
- **浏览器任务级 E2E。** Headless Chromium 驱动真实 UI，覆盖正常、重复、失败、中止、中断、刷新/重连与遥测断言——不只是“场景加载成功”探针。P4：34/34；P5：31/31。
- **可复现的正式矩阵。** 冻结设计、CSV/JSON 结果、SHA-256 清单与只读历史证据保留在内部发布记录中；旧 P0–P3.1 证据受到防覆盖保护（包括一次已披露的历史完整性文本事故，按事故如实保留）。
- **一个控制台，八个场景。** 01 Home Service · 02 Warehouse Ops · 03 Arena Clash · 04 Home Grasp · 05 Home Adaptive · 06 Home Generalist · 07 Warehouse Logistics · 08 Multi-Robot Arena。

---

## 5. 架构与技术栈

```text
┌──────────────────────────────────────────────────────────────────────┐
│  浏览器（Chrome / Edge，WebGL 2）                                     │
│  React 19 + TypeScript + Three.js                                    │
│  • 三维场景：机器人、道具、相机、环境资产                             │
│  • 任务面板：Start / Abort / Pause / Reset、遥测、事件                 │
└───────────────▲───────────────────────────────┬──────────────────────┘
                │ 状态 @ ~60 Hz（WebSocket）      │ 命令（JSON）
                │                               ▼
┌───────────────┴──────────────────────────────────────────────────────┐
│  FastAPI + Uvicorn（127.0.0.1:8000）                                 │
│  • /api/meta、/api/health、/api/scenarios、/api/assets、/api/licenses│
│  • /ws/sim/{scenario_id}：服务端权威状态 + 命令                        │
│  • 静态资源：已构建 Web（web/dist）+ 机器人/资产文件                   │
└───────────────┬──────────────────────────────────────────────────────┘
                ▼
┌──────────────────────────────────────────────────────────────────────┐
│  仿真会话（Python）                                                   │
│  • MuJoCo 4.2.0 世界与步进循环（1 ms 步长，每帧 8 子步）               │
│  • P0.1/P1/P2/P3/P3.1/P4/P5 控制器、IK、感知、恢复                     │
│  • 真实接触、故障、数值保护、终态状态机                               │
│  • RGB-D 渲染 + 感知；逐次试验轨迹/证据                                │
└──────────────────────────────────────────────────────────────────────┘
```

| 层次 | 技术 |
|---|---|
| 物理 | **MuJoCo 4.2.0**（刚体、接触、摩擦、约束） |
| 机器人 | **MuJoCo Menagerie** 模型：Unitree G1（BSD-3-Clause）、PAL TALOS（Apache-2.0）；H1/T1 已登记；项目并联夹爪适配器 |
| 后端 | **Python 3.14**、FastAPI、Uvicorn、websockets、NumPy、OpenCV（headless）、Pillow、trimesh |
| 前端 | **React 19 + TypeScript + Three.js**（Vite 构建，打包到 `web/dist`） |
| 资产 | **Poly Haven** 模型/HDRI（CC0）、Menagerie 机器人网格、项目程序化生成资产 |
| 测试 | pytest（物理、控制、API/WS、浏览器路径回归）、Playwright/Chrome 用于发布 E2E |
| 打包 | 版本化 ZIP 发布包，带 SHA-256 清单与独立校验 |

---

## 6. 环境要求

**已验证平台：** Windows 11 x64（build 10.0.26300）、Python 3.14.4（CPython）、Node.js 26.13.0 / npm 11.20.0、MuJoCo 4.2.0、Chrome 160（可选，浏览器 E2E）、开发机 NVIDIA RTX 5050。**仅 Windows 经过验证**；Linux、macOS、WSL、Docker 未测试。部分辅助脚本为 PowerShell（`.ps1`）。

| 项目 | 要求 / 已验证值 |
|---|---|
| 操作系统 | **Windows 11 x64（已验证）**；辅助脚本需 PowerShell 5.1+。Linux/macOS 没有经过验证的安装说明。 |
| Python | **3.14.x**（实测 3.14.4）。依赖锁定为带 Windows CPython 3.14 wheel 的版本；其他 Python 版本未测试。 |
| Node.js / npm | **可选**——仅需在重建 `web/dist` 或运行 `npm run verify` 时使用。实测 Node 26.13.0 / npm 11.20.0。发行包已包含预构建 `web/dist`。 |
| MuJoCo | 4.2.0，由 `requirements.lock.txt` 自动安装；无需单独安装 MuJoCo。 |
| 浏览器 | 支持 **WebGL 2** 的当前版本 Chrome 或 Edge。Headless E2E 使用 Chrome 160；发行包不附带浏览器。 |
| GPU / WebGL | 推荐可用的硬件 WebGL 2 GPU。Headless E2E 使用 Chromium **SwiftShader**（软件 WebGL），可用但很慢；交互使用请用 GPU 加速浏览器。 |
| 推荐硬件 | Windows 11 x64 PC + 独立 GPU（开发机使用 RTX 5050）。 |
| 最低已验证配置 | 即上述已验证的 Windows 11 x64 环境；更低配置与纯软件渲染预计较慢——没有正式的最低性能基准。 |
| 网络 | 仅本机回环（`127.0.0.1`）。服务器绑定 localhost，无认证，**不**适合直接暴露到公网/局域网。 |

---

<a id="快速开始"></a>

## 7. 安装

发行包 `ER-Sim-Lab-P6-RC3.1.zip` 包含应用源码、资产、预构建 Web UI、依赖清单、测试、文档与真实截图。请解压到你控制的目录。

```powershell
# 1. 解压发行包（把路径改成你的下载位置）
Expand-Archive -Path .\ER-Sim-Lab-P6-RC3.1.zip -DestinationPath .
cd .\ER-Sim-Lab-P6-RC3.1

# 2. 创建项目 Python 虚拟环境
python -m venv .venv
.\.venv\Scripts\python.exe -m pip install --upgrade pip

# 3. 安装精确验证过的 Python 依赖闭包
.\.venv\Scripts\python.exe -m pip install -r requirements.lock.txt

# 4. （可选）重建 Web UI。发行包已包含预构建 web/dist。
cd web
npm ci
npm run build
cd ..

# 5. 检查安装（进程内应用 + 8 个场景清单）
.\.venv\Scripts\python.exe scripts\smoke_test.py
```

说明：

- 在 Windows 上请使用 **Python 3.14 x64**；`requirements.lock.txt` 是精确验证过的闭包，`requirements.txt` 只列直接 pin（在其他环境下需要重新解析依赖时使用——此处未测试）。
- 仅运行 ER-Sim Lab 时，`npm ci` / `npm run build` 是**可选**的；修改 React 源码后才需要。Node.js/npm 必须在 `PATH` 中。
- 安装成功后，`smoke_test.py` 输出 `PASS` 并报告 8 个场景；同时检查预构建 Web UI 可被服务。
- 可选开发者检查：`.\.venv\Scripts\python.exe -X utf8 -m pytest tests -q`。

---

## 8. 启动、部署与停止

### 8.1 推荐：托管脚本（Windows PowerShell）

```powershell
# 后台启动（默认端口 8000）；等待 /api/health 正常后返回
powershell -ExecutionPolicy Bypass -File .\scripts\start_er_sim_lab.ps1

# 打开 http://127.0.0.1:8000/ 使用浏览器 UI
# 停止本项目的 8000 端口服务
powershell -ExecutionPolicy Bypass -File .\scripts\stop_er_sim_lab.ps1
```

- **默认地址：** `http://127.0.0.1:8000/` · **健康检查：** `http://127.0.0.1:8000/api/health`（返回 `status: ok`、8 个场景与 `build_errors`）。
- **换端口：** `start_er_sim_lab.ps1 -Port 8010`，然后打开 `http://127.0.0.1:8010/`，用 `stop_er_sim_lab.ps1 -Port 8010` 停止。脚本把 PID/日志写到 `run/`。
- **自动打开浏览器：** 加 `-OpenBrowser`。若 `web/dist` 缺失，可加 `-BuildWeb`（需要 Node/npm）。
- 脚本只管理本项目自己的 uvicorn 实例；如果端口被无关进程占用，它会拒绝接管。

### 8.2 前台运行（调试最简单）

```powershell
.\.venv\Scripts\python.exe -m uvicorn app.main:app --host 127.0.0.1 --port 8000
# Ctrl+C 停止
```

在另一个终端或浏览器打开 `http://127.0.0.1:8000/api/health`。生产 Web UI 由 FastAPI 从 `web/dist` 提供，不需要单独的前端服务器。

### 8.3 前端开发服务器（可选）

```powershell
# 终端 1：后端监听 8000（前台或 start 脚本）
# 终端 2：Vite 开发服务器，代理到 127.0.0.1:8000
cd web
npm run dev
# 打开 http://127.0.0.1:5173/
```

`npm run preview` 在 `127.0.0.1:4173` 提供构建后的 UI，并使用同样的代理。`npm run verify` 是可选 Playwright Web 冒烟检查（可用 `CHROME_PATH` 指向你的 Chrome 可执行文件）。

### 8.4 端口冲突

如果 8000 已被占用，启动脚本会报告并退出，不会杀掉未知进程。请停止自己的实例（`stop_er_sim_lab.ps1 -Port 8000`），或改用其他后端端口（`start_er_sim_lab.ps1 -Port 8010`）。查看监听：

```powershell
Get-NetTCPConnection -LocalPort 8000 -State Listen -ErrorAction SilentlyContinue
```

Vite 开发服务器使用固定端口 5173（`strictPort`）；启动新实例前请先停止旧的开发服务器。

---

## 9. 使用教程

打开 `http://127.0.0.1:8000/`。顶栏在八个场景间切换；每个场景左侧是概览，中间是三维视口（拖动旋转、滚轮缩放、右键拖动平移），右侧是任务/遥测面板。启动任务前，请等待右上角显示 **LIVE** 且场景处于 **IDLE**。

### 9.1 Home Service —— `01 HOME SERVICE` 与 `04 HOME GRASP`

**`01 HOME SERVICE`（P0.1）**：观察 Unitree G1、餐桌布景与重力探针。使用 **Wave right arm**（服务端权威关节目标）、**Reset**、**Pause** 和相机预设。探针在重力作用下落到桌面，并通过真实接触静置；此标签页**没有水杯抓取任务**。

**`04 HOME GRASP`（P1）——水杯抓取与放置：**

1. 点击 `04 HOME GRASP`；等待 TALOS 工位、桌子和水杯加载完成，状态变为 `IDLE`。
2. 观察机器人、水杯、目标垫和三维面板（水杯、障碍物、阶段时间线）。
3. 点击 **START TASK**。后端规划经 IK 检查的位姿并运行真实 TALOS 机械臂。
4. 观察阶段：`GRASP` → `LIFT` → `TRANSPORT` → `PLACE`；任务面板和事件日志随实时状态更新，运行中可见接触/接触力与遥测数据。
5. 观察 **PLACE** 验证：水杯在目标垫上方释放并静置；面板显示成功/失败、XY 误差、任务耗时与事件轨迹。成功的 P1 运行以 **SUCCESS** 结束。
6. 使用 **PAUSE / RESUME**、**SINGLE STEP**（逐步推进仿真）、**ABORT**（安全停止；UI 报告终态）与 **RESET**（恢复初始布置）。用相机预设观察抓取和目标。

`05 HOME ADAPTIVE`（P2）与 `06 HOME GENERALIST`（P3/P3.1）在同样流程上扩展了 RGB-D 感知、目标选择、闭环自适应、多杯型、Yaw/杯柄对齐与恢复；它们提供额外感知/调试控件与恢复状态；请结合界面提示以研究性功能来看待（见[已知限制](#12-已知限制与研究范围)）。

### 9.2 Warehouse Logistics —— `07 WAREHOUSE LOGISTICS`

1. 打开 `07 WAREHOUSE LOGISTICS`；等待 TALOS、货架、托盘、槽位垫和纸箱道具加载完成（`IDLE`）。
2. 在 **PLAN / CONTROL** 中选择布局（`2 cartons · s+m`、堆叠布局或 `3 cartons · s+m+l`，以界面提供为准）、故障（`none`、`grasp_miss`、`slip`、`collision`、`timeout`、`unreachable`）以及是否启用恢复。第一次运行建议：布局 `2 cartons`、故障 `none`、启用恢复。
3. 点击 **START P4 TASK**。观察 RGB-D 观察 → 规划 → 接近 → 抓取 → 抬升 → 搬运 → 放置 → 释放验证。纸箱由 MuJoCo 移动；面板逐箱列出货架/已放置状态，并显示放置误差、支撑和倾斜。
4. 查看结果：`TASK_COMPLETED` / `PASS`，含 `cargo_moved`、平均/最大放置误差、`pallet_stable`、`all_supported`、`all_tilt_ok`、事件轨迹与最终指标。失败时显示 `FAILED` 与失败原因（例如 `COLLISION`），不会进入成功状态。
5. 运行中可用 **Abort**；**Reset** 还原货架；**Pause** 检查场景；用相机预设查看货架或托盘。任务完成后刷新页面仍显示保留的终态（不会产生虚假的新成功）。

### 9.3 Multi-Robot Interaction —— `08 MULTI-ROBOT ARENA`

1. 打开 `08 MULTI-ROBOT ARENA`；等待两台 TALOS、桌子和工具道具就绪。
2. 阅读 **SIMULATION-ONLY RESEARCH** 提示。在面板中选择行为：`contact`、`avoid`、`block`、`attack_defence` 或 `interrupt`（适用时会出现行为相关控件）。
3. 点击 **START P5 BEHAVIOUR**。观察两台机器人的状态机、接触状态、峰值力、接触次数、最小距离、工具坐标与事件日志。
4. `contact` 会发生真实工具–工具接触；`avoid` 展示接近/退避且无接触；`block` 保持/偏转；`attack_defence` 是受控推挤对抗（仅仿真）；`interrupt` 让控制器保持一段短窗口后恢复。
5. 使用 **Abort**、**Reset**、**Pause** 与相机预设。接触任务进行中刷新页面会重连后端会话；终态由权威后端状态下发（不会出现虚假成功）。在较慢的软件渲染器上，请给任务足够完成时间。

### 9.4 物理验证 —— 如何理解证据

- **真实接触，不是动画：** 每个运动都来自 MuJoCo 刚体动力学；Web UI 渲染后端位姿。货物/工具位置不是由前端脚本移动的。
- **终态明确：** 成功（`TASK_COMPLETED`）、安全失败（`IK_FAILED`、`GRASP_FAILED`、`OBJECT_DROPPED`、`COLLISION`、`TIMEOUT`、`RECOVERY_FAILED`）和 `ABORTED` 在 API/UI 中区分；失败绝不会标为 PASS。
- **遥测：** 接触计数、实测法向力峰值、任务阶段、事件轨迹、放置误差、倾斜/支撑、最小距离与恢复计数均由仿真会话推送。
- **正式试验 vs. 手动演示：** 点击 Start 是实时演示。正式结论来自带固定种子、扰动和验收阈值的冻结矩阵（例如 P4 14 项正式试验；P5 16 项正式 + guard）。演示运行可能因实时交互/重置状态不同而不同，且不会覆盖正式结果。
- **历史保留：** 历史 P0–P3.1 证据只读保护；三个 P3.1 失败样本保留；一次历史 P3.1 完整性文本覆盖事故已披露并保留（见[已知限制](#12-已知限制与研究范围)）。

---

## 10. 验证与证据

发布工程证据保留在项目的内部验收记录中（除摘要外不在公开包内）。以下为关键结果，均有试验/检查记录支撑：

| 领域 | 已验证结果 |
|---|---|
| **自动化测试** | 在 RC2/RC3 代码库中 **46 passed**（`pytest tests -q`，183.06 s），覆盖物理、API/WS、P4/P5 及 RC2 加固回归。RC3 隔离环境完整套件 46 项通过；RC3.1 仅修改 README/发布文档（运行代码与依赖未变），其发布验证记录于 `RC3.1_RELEASE_NOTES.md`。 |
| **P1 — Home Grasp** | 冻结水杯搬运试验 **20/20** 完成；P1 浏览器 E2E 13/13。 |
| **P2 — Home Adaptive** | 冻结正式试验 **45/45**；**7/7** 故障分支；Web E2E 23/23。 |
| **P3 — Home Generalist** | 60 项正式泛化试验，成功率 90.0%；恢复与多杯型研究套件（保留项已披露）。 |
| **P3.1 — 可靠性专项** | PASS（带保留项）；保留三个失败样本（`P31_U_espresso_10`、`P31_H20_mug_09`、`P31_SLIP_05_espresso`），三失败样本复跑结果一致 **3/3**。 |
| **P4 — Warehouse Logistics** | 正式 **13/14（92.86%）** —— F06 组合 Yaw+偏移+噪声在 IK 预检被安全拒绝；堆叠 **2/2**；三箱 **2/2**；移动 28/30 箱；放置误差均值 **10.60 mm**、最大 **18.42 mm**；故障 **6/6**；恢复 **2/3**（R02 滑落重抓安全失败）；P4 浏览器 E2E **34/34**。 |
| **P5 — Multi-Robot Interaction** | 物理正式矩阵 **16/16** + guard **1/1**；16 项中 13 项产生真实工具–工具接触（avoid 0 N）；P5 浏览器 E2E **31/31**；仅仿真研究。 |
| **历史保护** | 4,531 个 RC3 前/RC2 文件设为只读并有 SHA 清单与负向覆盖测试（含 RC1/RC2 归档、RC2 解压验证副本、P0–P5 报告/CSV/证据、事故副本）；旧验证器写入被阻止；RC1/RC2 哈希未变。 |
| **RC3.1 归档** | 以已验证的 RC3 运行代码树 + 修复后的 README 头部构建独立精简公开包；对最终 ZIP 字节完成独立 `--verify`、干净隔离环境安装/构建/启动/smoke 与选定回归——见 `RC3.1_RELEASE_NOTES.md` 与内部 `RC3.1_INSTALL_VALIDATION.md`。 |

**从公开包复现测试：**

```powershell
.\.venv\Scripts\python.exe -X utf8 -m pytest tests -q
```

浏览器 E2E 脚本属于内部发布工程工具（不随公开归档发布）；它们用 headless Chromium 驱动真实 UI，验证终态、遥测、失败、Abort、中断/恢复与刷新/重连。

---

## 11. 故障排查与常见问题

| 现象 | 检查 / 处理（已验证路径） |
|---|---|
| **`pip install` 失败** | 使用 **Windows x64 的 Python 3.14** 与精确的 `requirements.lock.txt`；升级 pip 后重试；检查到 PyPI 的网络/代理。如果缺 wheel，请确认没有使用未受支持的 Python/OS（仅 Windows 3.14 经过验证）。完成后运行 `.\.venv\Scripts\python.exe -m pip check`。 |
| **`npm ci` 失败** | 使用 Node 26 / npm 11；删除 `web\node_modules` 后重试 `npm ci`。如果只想运行应用，可以跳过重建——发行包已包含预构建 `web/dist`。`npm run build` 必须在 `web\` 内执行。 |
| **MuJoCo 初始化错误** | 确认项目 `.venv` 已完成 `pip install -r requirements.lock.txt`，并运行 `.\.venv\Scripts\python.exe scripts\smoke_test.py` 查看失败导入。仅支持经过验证的 Windows 11 / Python 3.14.4 组合；请显式使用 `.venv\Scripts\python.exe`，不要用全局 Python。 |
| **三维视图黑屏/空白或 WebGL 错误** | 使用支持 WebGL 2 且开启硬件加速的当前 Chrome/Edge。Headless/软件渲染（SwiftShader）可用但慢得多。检查浏览器控制台/WebGL 上下文消息；GPU 上下文丢失后可刷新页面。 |
| **WebSocket 无法连接 / `LIVE` 不亮** | 通过 `http://127.0.0.1:8000/` 打开应用（与 API 同源）；确认 `http://127.0.0.1:8000/api/health` 返回 `ok`。如果前面有反向代理，必须转发 `/ws` 升级、`/api`、`/assets` 与 `/app`；本版本没有预先验证这类部署。查看后端日志（启动脚本在 `run\`）或浏览器控制台。 |
| **后端启动失败** | 用前台命令查看错误；确认 `.venv` 存在且依赖已安装，并确认 8000 端口空闲。启动脚本不会接管无关进程。 |
| **8000 端口被占用** | 停止自己的服务：`powershell -ExecutionPolicy Bypass -File .\scripts\stop_er_sim_lab.ps1 -Port 8000`。或换端口启动：`start_er_sim_lab.ps1 -Port 8010`，打开 `http://127.0.0.1:8010/`。用 `Get-NetTCPConnection -LocalPort 8000 -State Listen` 查看监听；不要杀不属于你的进程。 |
| **Headless/软件渲染下任务很慢** | SwiftShader 远慢于实时；约 4 s 仿真的接触任务可能需要 1–2 分钟实际时间。交互使用请用硬件 GPU 浏览器；任务运行中不要过早关闭页面。 |
| **任务中/任务后刷新页面** | 后端保留会话状态；页面通过 WebSocket 重连。P4 终态后刷新与 P5 任务中刷新已在 RC2 E2E 中验证（下发终态、真实接触被记录、UI PASS；无虚假成功）。刷新后请等待 `LIVE` 与恢复的任务状态；如果连接丢失，客户端会自动重试。 |
| **自定义主机出现 `CORS` / WebSocket `HTTP 403`** | 应用面向 localhost。请使用默认 URL；如通过其他主机名/反向代理提供服务，需要配置 WebSocket 升级与同源路径代理。未宣称任何远程部署经验证。 |
| **可以暴露到公网吗？** | 不可以。默认绑定 `127.0.0.1`，没有认证，是研究工具。不要直接暴露；如需远程使用，请自行增加认证/反向代理并先审阅许可证与安全状况。 |
| **能控制真实机器人吗？** | 不能。这是仅仿真研究平台，没有硬件接口或安全认证控制器。 |

---

## 12. 已知限制与研究范围

- **仅仿真，无真实硬件部署。** 没有真实机器人驱动、硬件标定、安全认证或真实世界攻防能力。P5 为仅仿真研究。
- **仅验证 Windows 11 x64 + Python 3.14。** Linux/macOS/WSL/Docker 与其他 Python 版本未测试；部分辅助脚本为 Windows PowerShell。
- **固定基座操作范围。** P1–P4 使用固定基座 TALOS 机械臂 + 项目并联夹爪适配器；没有移动底盘、双臂协同、人机协作、传送带或可变形物体。
- **P4 边界：** 组合 Yaw +2.5°、偏移 (+4,−5) mm、噪声 0.8（F06）在 IK 预检被安全拒绝；滑落恢复 R02（`RECOVERY_FAILED`）仍未解决；堆叠仅 2 层且只在槽位 A；三箱仅 s+m+l 布局；感知基于颜色（HSV + 合成噪声/偏移），槽位身份依赖初始帧；接触力未标定，夹爪软接触蠕滑导致约 5–18 mm 放置误差；机械臂连杆/外观碰撞被禁用（仅夹爪垫、货物、货架/托盘参与碰撞）。
- **P5 研究限制：** 两台固定基座 TALOS + 球形工具；**仅工具–工具碰撞**；接触力为求解器峰值而非标定值；“攻防”是受控推挤对抗；中断是控制器保持；没有学习型策略；没有全身/人机物理交互。
- **P0–P3 研究限制：** P1/P2/P3/P3.1 是各有保留项的研究里程碑（颜色/感知假设、固定布局/相机、标定重置、有限泛化、使用项目适配器而非原装夹爪等）。P3.1 保留三个失败样本——`RECOVERY_FAILED`、`IK_FAILED`、`RECOVERY_FAILED`——结论为带保留项通过，不是无条件成功。
- **历史 P3.1 完整性事故：** 在更早的发布周期中，重新运行旧验证器覆盖了 `P3.1_INTEGRITY_VERIFY.txt`；原始 PASS 文本已不可恢复。事故被保留并披露（`PASS_WITH_DISCLOSED_INCIDENT`），原始带哈希证据/CSV/报告仍然完整（451/451），没有伪造或恢复 PASS 文本；历史文件现已只读保护。RC3 不声称恢复了原始验证文本。
- **资产与依赖：** 第三方模型/资产保留各自许可证（TALOS Apache-2.0；Unitree G1/H1 BSD-3-Clause；Poly Haven CC0；内置字体 OFL 1.1；依赖按审计清单）。并非所有第三方组件都是本项目创作的，其许可证不因项目 MIT 许可而改变。这是仿真研究工具，**不是安全认证产品，也不是商业产品承诺**。

---

## 13. 项目状态与路线图

**当前版本：P6 RC3.1（正式公开发行），2026-12-25。** 工程状态：P4/P5 浏览器任务级 E2E 通过；历史证据只读保护并复核；RC3.1 使用修复后的 README 头部与更新后的版本引用重建公开归档。运行代码、依赖与测试相较已验证的 RC3 基线未变。

**可能的未来工作（未实现、不作承诺）：**

- 更丰富的 P4 桌面布局、纸箱尺寸与堆叠高度；更稳健的滑落重抓与 IK 回退策略。
- P5 的更多机器人形态以及全身/人机交互研究。
- 超越当前经典感知/控制管线的相机/光照鲁棒性与学习型感知/策略。
- Linux/macOS 支持与 GPU 加速浏览器采集；带认证的远程多用户部署。
- 更丰富的教程 notebook 与可复现基准脚本。

这些仅是研究方向；不承诺任何时间表或能力。

---

## 14. 许可证与第三方声明

- **项目自有代码、文档、脚本与程序化生成资产：** **MIT License**，`Copyright (c) 2026 Lei Meng`。见 [LICENSE](LICENSE)。权利人已于 2026-12-25 确认 MIT 许可证与本发布候选的公开发布。
- **第三方组件不因 MIT 重新许可**，仍遵循各自许可证：
  - MuJoCo 4.2.0 与 MuJoCo Menagerie 工具 — Apache-2.0；
  - PAL TALOS — Apache-2.0；Unitree G1 / H1 — BSD-3-Clause；Booster T1 — Apache-2.0（已登记；主场景未使用）；
  - Poly Haven 模型、纹理与 HDRI — CC0-1.0；
  - React / React DOM / scheduler / Three.js — MIT；内置字体（Space Grotesk、JetBrains Mono、Instrument Serif）— SIL Open Font License 1.1；
  - Python 与 Node 依赖 — 各自许可证（见依赖清单与审计清单）。
- **随包提供的署名与声明文件：** [NOTICE](NOTICE)、[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)、`assets/licenses/**`、`assets/robots/*/LICENSE`、`assets/polyhaven/*/_source.json`、`config/asset_registry.json`。
- 任何机器人厂商或资产作者均未为本项目背书。第三方内容不会被表述为项目自有。审计清单是工程文档，不构成法律意见；再分发时请保留第三方声明与许可证文本并遵守各许可证。
- 更早的 RC1/RC2/RC3 归档保持冻结、不变；RC3.1 **不**重写它们。权利人确认记录在内部许可证审查与本 README 中；公开署名/声明文件为 [NOTICE](NOTICE) 与 [THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md)。

---

## 15. 作者与联系方式

**作者：** Lei Meng

**邮箱：** [evangel2022@163.com](mailto:evangel2022@163.com)

项目：**ER-Sim Lab — 面向人形机器人的真实物理仿真实验室**

如有问题、缺陷报告、研究合作或许可咨询，请发送邮件至作者邮箱。本项目不声称任何雇主、机构、学术头衔或组织隶属关系。报告问题时请附上场景名称、复现步骤、截图和日志。

**致谢：** MuJoCo（Google DeepMind）、MuJoCo Menagerie 与机器人模型作者（PAL Robotics、Unitree Robotics、Booster Robotics）、Poly Haven 资产作者，以及使本实验室得以运行的开源 Python/JavaScript 依赖维护者。其许可证如上所列；其名称不构成背书。

*ER-Sim Lab — P6 RC3.1 · 2026-12-25 · 为可重复的机器人操作研究而构建，不作营销夸大。*
