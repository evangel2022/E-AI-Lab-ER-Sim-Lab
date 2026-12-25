"""P5.0 Multi-Robot Interaction (two TALOS arms in one MuJoCo world).

Simulation-only research: independent controllers/state machines for robots A and B, real
tool-tool contact forces, approach / avoid / block / attack-defence behaviours, control
interruption + recovery, numeric divergence guard and repeatable trials.  No real-world attack
capability is represented or claimed.
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

import mujoco
import numpy as np

from .paths import ROOT
from .p3 import _rot_err, _slerp_R, _smooth, _yaw_R, _mat_from_quat
from .robot_adapter import mj_quat_to_browser, mj_vec_to_browser
from .scenarios import get_scenario_config, make_adapters
from .sim import SimSession

P5_CFG_PATH = ROOT / "config" / "p5_scene.json"
P5_SCENARIO_ID = "multi_robot"


class P5Env:
    def __init__(self, save_observations: bool = False, evidence_dir: str | None = None) -> None:
        self.cfg = json.loads(P5_CFG_PATH.read_text(encoding="utf-8"))
        self.evidence_dir = (ROOT / evidence_dir) if evidence_dir else None
        self.save_observations = bool(save_observations and self.evidence_dir)
        self.dt = float(self.cfg["control"]["timestep"])
        self.substeps = int(self.cfg["control"]["substeps"])
        self.rate_hz = float(self.cfg["control"]["rate_hz"])
        self.center0 = np.array(self.cfg["center"], dtype=float)
        self.tool_r = float(self.cfg["tool"]["radius"])
        self.build()
        self.data = mujoco.MjData(self.model)
        self._ik_data = mujoco.MjData(self.model)
        self.history: list[dict[str, Any]] = []
        self.debug = False
        self._init_state()
        self.reset()

    # ------------------------------------------------------------------ build
    def build(self) -> None:
        cfg = self.cfg
        spec = mujoco.MjSpec()
        spec.option.timestep = self.dt
        spec.option.gravity = [0.0, 0.0, -9.81]
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.worldbody.add_geom(name="p5_floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                                rgba=[0.13, 0.14, 0.16, 1], contype=0, conaffinity=0)
        tb = cfg["table"]
        spec.worldbody.add_geom(name="p5_table", type=mujoco.mjtGeom.mjGEOM_BOX, pos=tb["center"], size=tb["half"],
                                rgba=[0.30, 0.26, 0.22, 1], contype=0, conaffinity=0)
        spec.worldbody.add_light(name="p5_key", type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
                                 pos=[1.0, -1.2, 2.4], dir=[-0.4, 0.5, -0.8], diffuse=[1.0, 0.96, 0.9], specular=[0.2, 0.2, 0.2])
        spec.worldbody.add_light(name="p5_fill", type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
                                 pos=[-1.0, 1.0, 2.0], dir=[0.4, -0.4, -0.8], diffuse=[0.45, 0.5, 0.6], specular=[0.1, 0.1, 0.1])
        spec.copy_during_attach = True
        self._prefixes = {"A": cfg["robots"]["A"]["prefix"], "B": cfg["robots"]["B"]["prefix"]}
        for key in ("A", "B"):
            child = mujoco.MjSpec.from_file(str(ROOT / cfg["robots"][key]["model"]))
            fr = spec.worldbody.add_frame(pos=[0.0, 0.0, 0.0])
            spec.attach(child, prefix=self._prefixes[key], frame=fr)
        for key in ("A", "B"):
            pf = self._prefixes[key]
            a7 = spec.body(pf + "arm_right_7_link")
            tool = a7.add_body(name=pf + "tool", pos=[float(cfg["tool"]["offset_x"]), 0.0, 0.0])
            tool.add_geom(name=pf + "tool_geom", type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[self.tool_r, 0, 0],
                          mass=float(cfg["tool"]["mass"]), rgba=[0.92, 0.30, 0.12, 1] if key == "A" else [0.16, 0.55, 0.95, 1],
                          friction=[float(cfg["tool"]["friction"]), 0.02, 0.02], condim=3,
                          solref=[float(v) for v in cfg["tool"]["solref"]], priority=2, contype=1, conaffinity=1)
        m = spec.compile()
        m.opt.timestep = self.dt
        for g in range(m.ngeom):
            nm = m.geom(g).name or ""
            if nm.endswith("tool_geom"):
                continue
            m.geom_contype[g] = 0
            m.geom_conaffinity[g] = 0
        m.opt.impratio = 8.0
        m.opt.noslip_iterations = 8
        m.opt.noslip_tolerance = 1e-6
        m.vis.headlight.active = 1
        try:
            m.vis.global_.offwidth = 960; m.vis.global_.offheight = 640
        except Exception:
            pass
        self.model = m
        m0 = mujoco.MjModel.from_xml_path(str(ROOT / cfg["robots"]["A"]["model"]))
        kq = m0.key_qpos[0]; kc = m0.key_ctrl[0]
        home_q = np.zeros(m.nq); home_c = np.zeros(m.nu)
        for j in range(m0.njnt):
            jn = m0.joint(j).name
            if int(m0.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE):
                continue
            try:
                oj = m.joint(jn)
            except Exception:
                continue
            width = {0: 7, 1: 4, 2: 1, 3: 1}[int(m0.jnt_type[j])]
            nq = int(m0.jnt_qposadr[j])
            home_q[int(m.jnt_qposadr[oj.id]):int(m.jnt_qposadr[oj.id]) + width] = kq[nq:nq + width]
        act_by_name = {m.actuator(i).name: i for i in range(m.nu)}
        for a in range(m0.nu):
            an = m0.actuator(a).name
            for pf in self._prefixes.values():
                if pf + an in act_by_name:
                    home_c[act_by_name[pf + an]] = kc[a]
        self.HOME_QPOS = home_q; self.HOME_CTRL = home_c
        self.R: dict[str, dict[str, Any]] = {}
        for key in ("A", "B"):
            pf = self._prefixes[key]
            rc = cfg["robots"][key]
            acts = []
            for i in range(1, 8):
                nm = pf + f"arm_right_{i}_joint_position"
                if nm not in act_by_name:
                    raise KeyError(f"missing actuator {nm}")
                acts.append(act_by_name[nm])
            jids = [int(m.actuator_trnid[a, 0]) for a in acts]
            for a in acts:
                m.actuator_gainprm[a, 0] = float(cfg["control"]["arm_kp"])
                m.actuator_biasprm[a, 1] = -float(cfg["control"]["arm_kp"])
                m.actuator_biasprm[a, 2] = -float(cfg["control"]["arm_kv"])
            fj = [j for j in range(m.njnt) if m.joint(j).name == pf + "reference"]
            if not fj:
                raise KeyError(f"missing root for {key}")
            self.R[key] = {
                "id": rc["id"], "prefix": pf, "acts": acts, "jids": jids,
                "qadr": np.array([m.jnt_qposadr[j] for j in jids]), "dadr": np.array([m.jnt_dofadr[j] for j in jids]),
                "root_q": int(m.jnt_qposadr[fj[0]]), "root_d": int(m.jnt_dofadr[fj[0]]),
                "base": np.array(rc["base"], dtype=float), "yaw": math.radians(float(rc["yaw_deg"])),
                "tool": int(m.body(pf + "tool").id), "tool_geom": int(m.geom(pf + "tool_geom").id),
                "home_arm": home_q[np.array([m.jnt_qposadr[j] for j in jids])].copy(),
                "Rgoal": _yaw_R(math.radians(float(rc["yaw_deg"]))) if key == "B" else np.eye(3),
            }
        self.A = self.R["A"]; self.B = self.R["B"]
        self._tool_geoms = {self.A["tool_geom"], self.B["tool_geom"]}

    # ------------------------------------------------------------------ low-level
    def _pin_roots(self, d) -> None:
        for r in self.R.values():
            q = r["root_q"]; h = math.radians(0.0) if r["yaw"] == 0 else r["yaw"]
            d.qpos[q:q + 7] = [r["base"][0], r["base"][1], r["base"][2], math.cos(h / 2.0), 0.0, 0.0, math.sin(h / 2.0)]
            d.qvel[r["root_d"]:r["root_d"] + 6] = 0.0

    def _gcomp(self) -> None:
        d = self.data
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[:] = d.qfrc_bias

    def _fk_tool(self, d, key: str) -> np.ndarray:
        return d.xpos[self.R[key]["tool"]].copy()

    def _ik(self, key: str, target: np.ndarray, Rgoal: np.ndarray | None = None, q0: np.ndarray | None = None, iters: int = 350) -> tuple[np.ndarray, float, float]:
        m, d = self.model, self._ik_data
        r = self.R[key]
        Rgoal = r["Rgoal"] if Rgoal is None else Rgoal
        d.qpos[:] = self.data.qpos if hasattr(self, "data") else self.HOME_QPOS
        self._pin_roots(d)
        q = (r["home_arm"] if q0 is None else q0).copy()
        d.qpos[r["qadr"]] = q
        lo, hi = m.jnt_range[r["jids"], 0], m.jnt_range[r["jids"], 1]
        best = (1e9, 1e9, q.copy())
        for _ in range(iters):
            mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
            p = d.xpos[r["tool"]]; Rcur = d.xmat[r["tool"]].reshape(3, 3)
            ep = target - p; er = _rot_err(Rcur, Rgoal)
            pe = float(np.linalg.norm(ep)); re = float(np.degrees(np.linalg.norm(er)))
            if pe * 1000 + re < best[0] * 1000 + best[1]:
                best = (pe, re, q.copy())
            if pe < 5e-4 and re < 0.1:
                break
            jacp = np.zeros((3, m.nv)); jacr = np.zeros((3, m.nv))
            mujoco.mj_jac(m, d, jacp, jacr, p, r["tool"])
            w = 0.35
            J = np.vstack([jacp[:, r["dadr"]], w * jacr[:, r["dadr"]]])
            e = np.concatenate([1.4 * ep, w * 1.2 * er])
            lam = 0.05
            dq = J.T @ np.linalg.solve(J @ J.T + (lam * lam) * np.eye(6), e)
            nrm = float(np.linalg.norm(dq))
            if nrm > 0.25:
                dq *= 0.25 / nrm
            q = np.clip(q + dq, lo, hi)
            d.qpos[r["qadr"]] = q
        return best[2], best[0], best[1]

    def _tool_speed(self, key: str) -> float:
        r = self.R[key]; d = self.data
        # finite-difference tool body velocity from qvel via jacobian
        jacp = np.zeros((3, self.model.nv)); jacr = np.zeros((3, self.model.nv))
        mujoco.mj_jac(self.model, d, jacp, jacr, d.xpos[r["tool"]], r["tool"])
        return float(np.linalg.norm(jacp @ d.qvel))

    def _contact_force(self) -> dict[str, Any]:
        m, d = self.model, self.data
        out = {"force_N": 0.0, "raw_force_N": 0.0, "pairs": 0, "pos": None}
        for i in range(d.ncon):
            c = d.contact[i]
            if not ({int(c.geom1), int(c.geom2)} == self._tool_geoms):
                continue
            F = np.zeros(6); mujoco.mj_contactForce(m, d, i, F)
            f = float(np.linalg.norm(F[:3]))
            out["raw_force_N"] += f
            out["force_N"] = max(out["force_N"], f)
            out["pairs"] += 1
            out["pos"] = [round(float(v), 4) for v in c.pos]
        out["raw_force_N"] = round(out["raw_force_N"], 3)
        out["force_N"] = round(out["force_N"], 3)
        return out

    def _tool_distance(self) -> float:
        return float(np.linalg.norm(self.data.xpos[self.A["tool"]] - self.data.xpos[self.B["tool"]]))

    # ------------------------------------------------------------------ state
    def _init_state(self) -> None:
        self._task: dict[str, Any] = {"active": False, "done": False, "success": False, "failed": False, "fail_reason": None,
                                      "phase": "IDLE", "trial_id": 0, "behavior": "contact", "events": [], "interrupted": False,
                                      "max_force_N": 0.0, "contact_events": 0, "min_distance_m": 9.0, "first_contact_t": None}
        self._phase = "IDLE"; self._phase_t0 = 0.0; self._task_t0 = 0.0
        self._behavior = "contact"; self._y_off = 0.0; self._x_off = 0.0; self._push_mm = 8.0; self._interrupt_enabled = False
        self._events: list[dict[str, Any]] = []
        self._holds: dict[str, np.ndarray] = {}
        self._schedules: dict[str, list[tuple[float, float, np.ndarray]]] = {"A": [], "B": []}
        self._hold_q: dict[str, np.ndarray] = {}
        self._q_prev: dict[str, np.ndarray] = {}
        self._robot_state = {"A": "IDLE", "B": "IDLE"}
        self._contact_state = "NO_CONTACT"
        self._contact_once = False
        self._min_dist_ever = 9.0
        self._max_force = 0.0
        self._first_contact_t = None
        self._trial_serial = 0
        self._endpoint_trace: list[dict[str, Any]] = []
        self._trace_t = -1.0
        self._metrics_final: dict[str, Any] = {}

    def _ev(self, kind: str, robot: str | None = None, extra: dict[str, Any] | None = None) -> None:
        rec = {"event": kind, "robot": robot, "t_sim": round(float(self.data.time), 3), "t_task": round(float(self.data.time - self._task_t0), 3)}
        if extra:
            rec.update(extra)
        self._events.append(rec)
        self._task["events"] = self._events[-100:]

    def _set_robot(self, key: str, state: str, extra: dict[str, Any] | None = None) -> None:
        if self._robot_state.get(key) != state:
            self._robot_state[key] = state
            self._ev("STATE", key, {"state": state, **(extra or {})})

    def reset(self, behavior: str = "contact", y_offset: float = 0.0, x_offset: float = 0.0, push_mm: float = 8.0,
              seed: int = 0, interrupt: bool | None = None, **kw) -> dict[str, Any]:
        self._behavior = behavior if behavior in self.cfg["behaviors"] else "contact"
        self._y_off = float(y_offset); self._x_off = float(x_offset); self._push_mm = float(push_mm)
        self._interrupt_enabled = bool(interrupt if interrupt is not None else (behavior == "interrupt"))
        _beh, _yo, _xo, _push, _intr = self._behavior, self._y_off, self._x_off, self._push_mm, self._interrupt_enabled
        self._seed = int(seed)
        d = self.data; m = self.model
        d.qpos[:] = self.HOME_QPOS; d.qvel[:] = 0.0; d.ctrl[:] = self.HOME_CTRL; d.qacc_warmstart[:] = 0.0
        self._pin_roots(d)
        self._task_t0 = 0.0
        # defender B is prepositioned at the interaction centre for avoid/block resets
        if self._behavior in ("avoid", "block"):
            C = self.center0 + np.array([self._x_off, self._y_off, 0.0])
            qb, pe, re = self._ik("B", C, q0=self.B["home_arm"])
            if pe < 0.02 and re < 5.0:
                d.qpos[self.B["qadr"]] = qb
        d.ctrl[self.A["acts"]] = self.HOME_QPOS[self.A["qadr"]]
        d.ctrl[self.B["acts"]] = d.qpos[self.B["qadr"]]
        mujoco.mj_forward(m, d)
        for _ in range(350):
            self._pin_roots(d); self._gcomp(); mujoco.mj_step(m, d)
            d.qpos[self.B["qadr"]] = self.HOME_QPOS[self.B["qadr"]]
            d.qpos[self.A["qadr"]] = self.HOME_QPOS[self.A["qadr"]]
            self._pin_roots(d)
        d.qpos[self.B["qadr"]] = self.HOME_QPOS[self.B["qadr"]]
        if self._behavior in ("avoid", "block"):
            C = self.center0 + np.array([self._x_off, self._y_off, 0.0])
            qb, pe, re = self._ik("B", C, q0=self.B["home_arm"])
            if pe < 0.02 and re < 5.0:
                d.qpos[self.B["qadr"]] = qb
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)
        # advance time base so reset transients are excluded from task timing
        self._reset_time = float(d.time)
        self._init_state()
        self._behavior, self._y_off, self._x_off, self._push_mm, self._interrupt_enabled = _beh, _yo, _xo, _push, _intr
        self._q_prev = {"A": d.qpos[self.A["qadr"]].copy(), "B": d.qpos[self.B["qadr"]].copy()}
        self._reset_info = {"home_tool_A": [round(float(v), 4) for v in d.xpos[self.A["tool"]]],
                            "home_tool_B": [round(float(v), 4) for v in d.xpos[self.B["tool"]]],
                            "defender_prepositioned": self._behavior in ("avoid", "block")}
        return self._reset_info

    def start_task(self, behavior: str | None = None, y_offset: float | None = None, x_offset: float | None = None,
                   push_mm: float | None = None, seed: int | None = None, interrupt: bool | None = None, **kw) -> dict[str, Any]:
        if self._task.get("active"):
            return {"ok": False, "error": "task already running"}
        if behavior is not None and behavior != self._behavior:
            self.reset(behavior=behavior, y_offset=0.0 if y_offset is None else y_offset,
                       x_offset=0.0 if x_offset is None else x_offset,
                       push_mm=self._push_mm if push_mm is None else push_mm,
                       seed=self._seed if seed is None else seed, interrupt=interrupt)
        else:
            if y_offset is not None: self._y_off = float(y_offset)
            if x_offset is not None: self._x_off = float(x_offset)
            if push_mm is not None: self._push_mm = float(push_mm)
            if seed is not None: self._seed = int(seed)
            if interrupt is not None: self._interrupt_enabled = bool(interrupt)
        C = self.center0 + np.array([self._x_off, self._y_off, 0.0])
        homeA = self._ik_home_tool("A"); homeB = self._ik_home_tool("B")
        b = self._behavior
        schedA: list[tuple[float, float, np.ndarray]] = []
        schedB: list[tuple[float, float, np.ndarray]] = []
        holdA: dict[str, Any] = {}
        expected: dict[str, Any] = {}
        qa0 = self.data.qpos[self.A["qadr"]].copy(); qb0 = self.data.qpos[self.B["qadr"]].copy()

        def ikgoal(key: str, p: np.ndarray, q0: np.ndarray | None = None) -> np.ndarray | None:
            q, pe, re = self._ik(key, p, q0=(self.data.qpos[self.R[key]["qadr"]].copy() if q0 is None else q0))
            if pe > 0.015 or re > 6.0:
                return None
            return q

        if b in ("contact", "interrupt"):
            pa = C + np.array([-0.028, 0.0, 0.0]); pb = C + np.array([0.028, 0.0, 0.0])
            qa = ikgoal("A", pa); qb = ikgoal("B", pb)
            schedA = [(0.0, 2.2, qa)]; schedB = [(0.0, 2.2, qb)]
            expected = {"contact": True, "min_force_N": 2.0}
            if self._interrupt_enabled:
                holdA = {"start": 0.55, "end": 1.15}
        elif b == "avoid":
            pa = C + np.array([0.11, 0.0, 0.0]); pb = C + np.array([0.0, 0.13, 0.0])
            qa = ikgoal("A", pa); qb = ikgoal("B", pb)
            schedA = [(0.0, 2.8, qa)]
            schedB = [(0.55, 1.65, qb)]
            expected = {"contact": False, "goal_A_mm": 35.0, "min_clearance_mm": 4.0}
        elif b == "block":
            pa = C + np.array([-0.050, 0.0, 0.0]); pa_ret = C + np.array([-0.12, 0.0, 0.0])
            qa = ikgoal("A", pa); qa_ret = ikgoal("A", pa_ret, q0=qa)
            qb = self.data.qpos[self.B["qadr"]].copy()
            schedA = [(0.0, 2.2, qa), (2.9, 4.1, qa_ret)]
            schedB = [(0.0, 4.1, qb)]
            expected = {"contact": True, "min_force_N": 2.0, "defender_hold_mm": 35.0, "attacker_retreat": True}
        elif b == "attack_defense":
            push = self._push_mm / 1000.0
            pa = C + np.array([-0.028 + push, 0.0, 0.0]); pb = C + np.array([0.028, 0.0, 0.0])
            qa = ikgoal("A", pa); qb = ikgoal("B", pb)
            schedA = [(0.0, 2.4, qa)]; schedB = [(0.0, 2.4, qb)]
            expected = {"contact": True, "min_force_N": 2.0, "attack_sim_only": True}
        else:
            return {"ok": False, "error": f"unknown behaviour {b}"}
        if any(q is None for q in ([qa, qb] if b != "block" else [qa, qa_ret])):
            return {"ok": False, "error": "IK_FAILED"}
        self._trial_serial += 1
        self._task_t0 = float(self.data.time)
        self._events = []; self._endpoint_trace = []; self._trace_t = -1.0
        self._robot_state = {"A": "IDLE", "B": "IDLE"}
        self._contact_once = False; self._min_dist_ever = 9.0; self._max_force = 0.0; self._first_contact_t = None
        self._contact_state = "NO_CONTACT"
        self._schedules = {"A": schedA, "B": schedB}
        self._holdA = holdA
        self._expected = expected
        self._start_poses = {"A": self.data.xpos[self.A["tool"]].copy(), "B": self.data.xpos[self.B["tool"]].copy()}
        self._goal_poses = {"A": (pa if b != "block" else pa_ret), "B": (pb if b in ("avoid", "attack_defense", "contact", "interrupt") else C)}
        self._q_prev = {"A": qa0, "B": qb0}
        self._hold_q = {}
        self._interrupt_fired = False; self._resume_fired = False; self._interrupt_start_t = None; self._interrupt_end_t = None
        self._task.update({"active": True, "done": False, "success": False, "failed": False, "fail_reason": None, "trial_id": self._trial_serial,
                           "behavior": b, "events": [], "max_force_N": 0.0, "contact_events": 0, "min_distance_m": 9.0,
                           "first_contact_t": None, "interrupted": False, "expected": expected})
        self._phase = "RUNNING"; self._task["phase"] = "RUNNING"
        self._ev("TASK_START", None, {"behavior": b, "y_offset": self._y_off, "x_offset": self._x_off, "push_mm": self._push_mm,
                                      "interrupt": self._interrupt_enabled, "trial_id": self._trial_serial})
        return {"ok": True, "trial_id": self._trial_serial, "behavior": b}

    def _ik_home_tool(self, key: str) -> np.ndarray:
        d = self._ik_data
        d.qpos[:] = self.data.qpos
        self._pin_roots(d)
        d.qpos[self.R[key]["qadr"]] = self.HOME_QPOS[self.R[key]["qadr"]]
        mujoco.mj_kinematics(self.model, d); mujoco.mj_comPos(self.model, d)
        return d.xpos[self.R[key]["tool"]].copy()

    def abort_task(self) -> dict[str, Any]:
        if not self._task.get("active"):
            return {"ok": False, "error": "no active task"}
        self._terminal("ABORTED", "ABORTED")
        return {"ok": True, "phase": "ABORTED"}

    def _qref_at(self, key: str, t: float) -> np.ndarray:
        sched = self._schedules[key]
        q = self.R[key]["home_arm"].copy() if not sched else self._q_prev[key].copy()
        if not sched:
            return q
        prev_end_t = 0.0
        prev_q = self._q_prev[key].copy()
        for (t0, t1, qg) in sched:
            if t <= t0:
                return prev_q
            if t < t1:
                s = _smooth((t - t0) / max(1e-6, t1 - t0))
                return prev_q + (qg - prev_q) * s
            prev_q = qg; prev_end_t = t1
        return prev_q

    def _terminal(self, phase: str, reason: str | None) -> None:
        self._task.update({"active": False, "done": True, "success": phase == "TASK_COMPLETED", "failed": phase != "TASK_COMPLETED",
                           "fail_reason": reason if phase != "TASK_COMPLETED" else None})
        self._phase = phase; self._task["phase"] = phase
        self._ev(phase, None, {"reason": reason})
        self._finalize()

    def _finalize(self) -> None:
        d = self.data; exp = getattr(self, "_expected", {})
        da = float(np.linalg.norm(d.xpos[self.A["tool"]] - self._goal_poses["A"])); db = float(np.linalg.norm(d.xpos[self.B["tool"]] - self._goal_poses["B"]))
        bdisp = float(np.linalg.norm(d.xpos[self.B["tool"]] - self._start_poses["B"]))
        dispA = float(np.linalg.norm(d.xpos[self.A["tool"]] - self._start_poses["A"]))
        self._metrics_final = {
            "phase": self._phase, "behavior": self._behavior, "success": self._task.get("success", False),
            "fail_reason": self._task.get("fail_reason"), "task_time_s": round(float(d.time - self._task_t0), 3),
            "max_contact_force_N": round(float(self._max_force), 3), "contact_events": int(self._task.get("contact_events", 0)),
            "first_contact_t": self._first_contact_t, "min_tool_distance_mm": round(float(self._min_dist_ever * 1000.0), 2),
            "goal_err_A_mm": round(da * 1000.0, 2), "goal_err_B_mm": round(db * 1000.0, 2),
            "displacement_A_mm": round(dispA * 1000.0, 2), "displacement_B_mm": round(bdisp * 1000.0, 2),
            "interrupted": bool(self._task.get("interrupted", False)), "interrupt_start_t": self._interrupt_start_t,
            "resume_t": self._interrupt_end_t, "tool_A": [round(float(v), 4) for v in d.xpos[self.A["tool"]]],
            "tool_B": [round(float(v), 4) for v in d.xpos[self.B["tool"]]],
            "expected": exp, "events": len(self._events), "guard": False,
        }

    def _eval_success(self) -> bool:
        d = self.data; b = self._behavior; exp = self._expected
        if self._max_force < float(self.cfg["control"]["contact_force_threshold_N"]) and exp.get("contact"):
            return False
        if b in ("contact", "interrupt"):
            if self._first_contact_t is None or self._max_force < exp.get("min_force_N", 2.0):
                return False
            if b == "interrupt" and not (self._interrupt_fired and self._resume_fired):
                return False
            return True
        if b == "avoid":
            return (self._max_force < 1.0 and self._min_dist_ever >= float(self.cfg["control"]["min_clearance_mm"]) / 1000.0
                    and float(np.linalg.norm(d.xpos[self.A["tool"]] - self._goal_poses["A"])) <= 0.035
                    and float(np.linalg.norm(d.xpos[self.B["tool"]] - self._goal_poses["B"])) <= 0.04)
        if b == "block":
            held = float(np.linalg.norm(d.xpos[self.B["tool"]] - self._goal_poses["B"])) <= 0.035
            A = d.xpos[self.A["tool"]]
            retreated = float(A[0]) <= float(self.center0[0] + self._x_off - 0.075)
            return bool(self._first_contact_t is not None and self._max_force >= 2.0 and held and retreated)
        if b == "attack_defense":
            return bool(self._first_contact_t is not None and self._max_force >= 2.0)
        return False

    def tick(self) -> None:
        d = self.data
        if not self._task.get("active"):
            self._pin_roots(d); self._gcomp(); mujoco.mj_step(self.model, d); return
        t_prev = float(d.time)
        t = float(d.time - self._task_t0)
        # interruption window (A only): hold the joints where they were when interrupted
        interrupted_now = False
        if self._interrupt_enabled and self._behavior in ("contact", "interrupt"):
            hs = float(self._holdA.get("start", 0.55)); he = float(self._holdA.get("end", 1.15))
            if hs <= t < he:
                interrupted_now = True
                if not self._interrupt_fired:
                    self._interrupt_fired = True; self._interrupt_start_t = round(t, 3)
                    self._hold_q["A"] = d.qpos[self.A["qadr"]].copy()
                    self._task["interrupted"] = True
                    self._set_robot("A", "INTERRUPTED", {"t": round(t, 3)})
            elif t >= he and self._interrupt_fired and not self._resume_fired:
                self._resume_fired = True; self._interrupt_end_t = round(t, 3)
                self._set_robot("A", "RECOVERY", {"t": round(t, 3)})
        for key in ("A", "B"):
            r = self.R[key]
            if key == "A" and interrupted_now:
                qref = self._hold_q.get("A", d.qpos[r["qadr"]].copy())
            else:
                qref = self._qref_at(key, t)
            d.ctrl[r["acts"]] = qref
        # non-arm actuators hold home targets
        other = [i for i in range(self.model.nu) if i not in set(self.A["acts"] + self.B["acts"])]
        d.ctrl[other] = self.HOME_CTRL[other]
        self._pin_roots(d)
        self._gcomp()
        mujoco.mj_step(self.model, d)
        self._pin_roots(d)
        # numeric guard
        if float(d.time) < t_prev - 1e-6 or not np.all(np.isfinite(d.qpos)) or not np.all(np.isfinite(d.qvel)):
            self._metrics_final = {"phase": "CONTROL_UNSTABLE", "behavior": self._behavior, "fail_reason": "CONTROL_UNSTABLE", "guard": True}
            self._terminal("CONTROL_UNSTABLE", "CONTROL_UNSTABLE"); return
        sp = max(self._tool_speed("A"), self._tool_speed("B"))
        if sp > float(self.cfg["control"]["unstable_speed_mps"]):
            self._metrics_final = {"phase": "CONTROL_UNSTABLE", "behavior": self._behavior, "fail_reason": "CONTROL_UNSTABLE", "guard": True}
            self._terminal("CONTROL_UNSTABLE", "CONTROL_UNSTABLE"); return
        # contact / distance observations
        dist = self._tool_distance()
        self._min_dist_ever = min(self._min_dist_ever, dist)
        cf = self._contact_force()
        if cf["force_N"] > self._max_force:
            self._max_force = cf["force_N"]
        if cf["pairs"] > 0:
            self._contact_state = "CONTACT"
            if not self._contact_once:
                self._contact_once = True
                self._first_contact_t = round(t, 3)
                self._task["first_contact_t"] = self._first_contact_t
                self._task["contact_events"] = int(self._task.get("contact_events", 0)) + 1
                self._ev("CONTACT_START", None, {"force_N": cf["force_N"], "distance_mm": round(dist * 1000, 2), "pos": cf["pos"]})
        else:
            self._contact_state = "NO_CONTACT"
        self._task["max_force_N"] = round(self._max_force, 3)
        self._task["min_distance_m"] = round(self._min_dist_ever, 5)
        # robot states derived from behaviour/time
        C = self.center0 + np.array([self._x_off, self._y_off, 0.0])
        contact_hold = cf["pairs"] > 0 or (self._first_contact_t is not None and t < self._first_contact_t + 0.8)
        if not interrupted_now:
            if self._behavior in ("contact", "attack_defense", "interrupt"):
                if contact_hold:
                    self._set_robot("A", "CONTACT_HOLD" if self._behavior != "attack_defense" else "ATTACK_PUSH")
                    self._set_robot("B", "CONTACT_HOLD" if self._behavior != "attack_defense" else "DEFEND_HOLD")
                else:
                    if self._robot_state.get("A") not in ("RECOVERY",):
                        self._set_robot("A", "APPROACH")
                    self._set_robot("B", "APPROACH")
            elif self._behavior == "avoid":
                self._set_robot("B", "EVADE" if t >= 0.55 else "BLOCK_HOLD")
                self._set_robot("A", "APPROACH_THROUGH" if t < 2.8 else "GOAL_REACHED")
            elif self._behavior == "block":
                self._set_robot("B", "BLOCK_HOLD")
                self._set_robot("A", "RETREAT" if t >= 2.9 else ("BLOCKED" if contact_hold else "APPROACH"))
        self._trace(t)
        dur = float(self.cfg["behaviors"][self._behavior].get("duration", 4.2))
        if t >= dur:
            ok = self._eval_success()
            if ok:
                self._set_robot("A", "DONE"); self._set_robot("B", "DONE")
                self._terminal("TASK_COMPLETED", None)
            else:
                self._terminal("TASK_FAILED", "EXPECTATION_NOT_MET")
        elif t > dur + 12.0:
            self._terminal("TASK_FAILED", "TIMEOUT")

    def _trace(self, t: float) -> None:
        if t - self._trace_t < 0.02:
            return
        self._trace_t = t
        d = self.data
        self._endpoint_trace.append({"t": round(t, 3), "A": [round(float(v), 4) for v in d.xpos[self.A["tool"]]],
                                     "B": [round(float(v), 4) for v in d.xpos[self.B["tool"]]],
                                     "force_N": self._contact_force()["force_N"], "dist_mm": round(self._tool_distance() * 1000, 2),
                                     "state_A": self._robot_state.get("A"), "state_B": self._robot_state.get("B")})

    # ------------------------------------------------------------------ snapshot
    def task_state(self) -> dict[str, Any]:
        d = self.data
        return {"active": bool(self._task.get("active")), "done": bool(self._task.get("done")), "success": bool(self._task.get("success")),
                "failed": bool(self._task.get("failed")), "phase": self._phase, "fail_reason": self._task.get("fail_reason"),
                "trial_id": self._task.get("trial_id"), "behavior": self._behavior, "interrupted": bool(self._task.get("interrupted", False)),
                "task_time_s": round(float(d.time - self._task_t0), 3), "robot_state": dict(self._robot_state),
                "contact_state": self._contact_state, "max_force_N": round(float(self._max_force), 3),
                "contact_events": int(self._task.get("contact_events", 0)), "min_distance_mm": round(float(self._min_dist_ever * 1000), 2),
                "first_contact_t": self._first_contact_t, "expected": getattr(self, "_expected", {}),
                "events": [dict(e) for e in self._events][-40:], "metrics": dict(self._metrics_final), "seed": self._seed,
                "y_offset": self._y_off, "x_offset": self._x_off, "push_mm": self._push_mm}

    def snapshot_p5(self) -> dict[str, Any]:
        d = self.data
        tools = {}
        for key in ("A", "B"):
            p = d.xpos[self.R[key]["tool"]]; q = d.xquat[self.R[key]["tool"]]
            tools[key] = {"position": [round(float(p[0]), 5), round(float(p[2]), 5), round(float(-p[1]), 5)],
                          "quaternion": [round(float(q[0]), 5), round(float(q[1]), 5), round(float(q[3]), 5), round(float(-q[2]), 5)],
                          "world_mj": [round(float(v), 4) for v in p]}
        return {"behavior": self._behavior, "phase": self._phase, "active": bool(self._task.get("active")),
                "center": [round(float(v), 4) for v in (self.center0 + np.array([self._x_off, self._y_off, 0.0]))],
                "tool_radius": self.tool_r, "tools": tools, "robot_state": dict(self._robot_state),
                "contact_state": self._contact_state, "max_force_N": round(float(self._max_force), 3),
                "contact_events": int(self._task.get("contact_events", 0)), "min_distance_mm": round(float(self._min_dist_ever * 1000), 2),
                "interrupted": bool(self._task.get("interrupted", False)), "first_contact_t": self._first_contact_t,
                "expected": getattr(self, "_expected", {}), "events": [dict(e) for e in self._events][-30:],
                "metrics": dict(self._metrics_final), "trace_points": len(self._endpoint_trace),
                "y_offset": self._y_off, "x_offset": self._x_off, "push_mm": self._push_mm, "seed": self._seed,
                "debug": bool(self.debug)}


class P5SimSession(SimSession):
    """WebSocket-facing P5 session (independent of the P0 SimSession build)."""

    def __init__(self, scenario_id: str = P5_SCENARIO_ID) -> None:
        self.scenario_id = scenario_id
        self.cfg = get_scenario_config(scenario_id)
        self.defaults = json.loads((ROOT / "config" / "scenarios.json").read_text(encoding="utf-8"))["defaults"]
        self.rate_hz = 60.0; self.dt = 0.001; self.substeps = 8
        self.adapters = make_adapters(scenario_id)
        self._lock = threading.RLock()
        self.clients = 0; self.paused = False; self._running = True; self.seq = 0
        self._fps = 60.0; self._last_fps_time = time.perf_counter(); self._fps_frames = 0
        self.env = P5Env(save_observations=False)
        self.model = self.env.model; self.data = self.env.data
        self._primary_adapter = self.adapters[0]
        self._thread = threading.Thread(target=self._loop, name=f"ersim-{scenario_id}", daemon=True)
        self._thread.start()

    def _reset_locked(self, reset_seq: bool = True) -> None:
        self.env.reset(behavior="contact", y_offset=0.0)
        self.paused = False; self._last_fps_time = time.perf_counter(); self._fps_frames = 0; self._fps = self.rate_hz
        if reset_seq:
            self.seq = 0

    def _step_tick_locked(self) -> None:
        for _ in range(self.substeps):
            self.env.tick()
        self.seq += 1; self._fps_frames += 1
        now = time.perf_counter()
        if now - self._last_fps_time >= 0.5:
            self._fps = self._fps_frames / (now - self._last_fps_time); self._fps_frames = 0; self._last_fps_time = now

    def command(self, payload: dict[str, Any]) -> dict[str, Any]:
        action = str(payload.get("action", ""))
        with self._lock:
            if action == "reset":
                self._reset_locked(True); return {"type": "ack", "action": "reset", "ok": True}
            if action == "pause":
                self.paused = True; return {"type": "ack", "action": "pause", "ok": True}
            if action == "resume":
                self.paused = False; self._last_fps_time = time.perf_counter(); self._fps_frames = 0
                return {"type": "ack", "action": "resume", "ok": True}
            if action == "start_task":
                res = self.env.start_task(behavior=payload.get("behavior", "contact"),
                                          y_offset=payload.get("y_offset"), x_offset=payload.get("x_offset"),
                                          push_mm=payload.get("push_mm"), seed=payload.get("seed"),
                                          interrupt=payload.get("interrupt"))
                if not res.get("ok"):
                    return {"type": "error", "message": res.get("error", "cannot start task")}
                if self.paused:
                    self.paused = False
                return {"type": "ack", "action": "start_task", "ok": True, **res}
            if action == "abort_task":
                res = self.env.abort_task()
                if not res.get("ok"):
                    return {"type": "error", "message": res.get("error", "no active task")}
                return {"type": "ack", "action": "abort_task", "ok": True, **res}
            if action == "set_debug":
                self.env.debug = bool(payload.get("on", True)); return {"type": "ack", "action": "set_debug", "ok": True}
            if action == "step":
                if not self.paused:
                    return {"type": "error", "message": "pause the simulation before single-step"}
                for _ in range(self.substeps):
                    self.env.tick()
                self.seq += 1
                return {"type": "ack", "action": "step", "ok": True, "seq": int(self.seq)}
            return {"type": "error", "message": f"unknown action: {action}"}

    def observation_png(self, kind: str = "overlay") -> bytes | None:
        return None

    def snapshot_state(self) -> dict[str, Any]:
        with self._lock:
            m, d = self.model, self.data; env = self.env
            robots = {}
            for a in self.adapters:
                try:
                    vs = a.visual_state(m, d)
                    robots[a.id] = {"bodies": vs["bodies"]}
                except Exception:
                    robots[a.id] = {"bodies": {}}
            p5 = env.snapshot_p5()
            props = {}
            for k, v in p5["tools"].items():
                p = v["position"]; q = v["quaternion"]
                props[f"tool_{k}"] = [round(float(p[0]), 5), round(float(p[1]), 5), round(float(p[2]), 5),
                                      round(float(q[0]), 5), round(float(q[1]), 5), round(float(q[2]), 5), round(float(q[3]), 5)]
            pairs = []
            ts = env.task_state()
            state = {"type": "state", "scenario": self.scenario_id, "seq": int(self.seq), "sim_time": round(float(d.time), 4),
                     "paused": bool(self.paused), "mode": "interaction" if ts["active"] else ("completed" if ts["success"] else "idle"),
                     "robots": robots, "props": props, "controls": {}, "targets": {},
                     "contacts": {"count": int(d.ncon), "robot_robot": int(env._contact_force()["pairs"]),
                                  "pairs": ([{"a": "talos_a/tool", "b": "talos_b/tool", "force_N": env._contact_force()["force_N"]}] if env._contact_force()["pairs"] else [])},
                     "task": ts, "p5": p5, "p2": None, "p3": None,
                     "telemetry": {"fps": round(float(self._fps), 1), "steps": int(self.seq), "gravity": 9.81,
                                   "robot_heights": {}, "fixed_base": True}}
            return state

    def stats(self) -> dict[str, Any]:
        with self._lock:
            return {"scenario": self.scenario_id, "clients": self.clients, "paused": self.paused, "seq": self.seq,
                    "sim_time": round(float(self.data.time), 4), "mode": self.env.task_state()["phase"]}

    # copied lightweight loop (P3/P4 sessions use their own; kept identical semantics)
    def _loop(self) -> None:
        interval = 1.0 / self.rate_hz
        target = time.perf_counter()
        while self._running:
            with self._lock:
                should = self.clients > 0 and not self.paused and self._running
                if should:
                    self._step_tick_locked()
            now = time.perf_counter(); target += interval; delay = target - now
            if delay > 0:
                time.sleep(min(delay, interval))
            elif delay < -0.25:
                target = time.perf_counter()

    def add_client(self) -> None:
        with self._lock:
            self.clients += 1
            self._last_fps_time = time.perf_counter(); self._fps_frames = 0

    def remove_client(self) -> None:
        with self._lock:
            self.clients = max(0, self.clients - 1)
