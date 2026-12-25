"""P1 Home Service grasp task: TALOS + project parallel-jaw cup adapter + single cup.

This module owns both the physics model (`GraspEnv`) and the WebSocket-facing
session (`GraspSimSession`).  It is deliberately separate from the P0 scenario
builder so the three P0 scenes and their evidence stay untouched.

Important, explicit P1 design choices (see P1_FINAL_REPORT.md):
  * The pelvis is held at the keyframe stand pose (fixed-base tabletop task).
    Legs remain position-controlled; gravity compensation is applied to the
    right arm joints only.  This is a documented P1 simplification.
  * The native TALOS gripper was measured and found unable to reliably hold the
    porcelain cup (open surface gap too narrow; cup is pushed out while the
    fingers close).  A project-developed parallel-jaw cupping adapter is
    mounted on the right wrist; native right-gripper collisions are disabled,
    its visual is hidden in the P1 scene, and the adapter is clearly labelled
    as project hardware, not TALOS original structure.
  * Every phase is driven by real position actuators, real MuJoCo contacts and
    a state machine; no object pose is written after reset and no weld binds
    the cup or the hand.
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
from .robot_adapter import browser_vec_to_mj, mj_quat_to_browser, mj_vec_to_browser
from .scenarios import build_manifest, get_scenario_config
from .sim import SimSession, _f, _round

P1_CONFIG_PATH = ROOT / "config" / "p1_grasp.json"
P1_SCENARIO_ID = "home_grasp"
TASK_PHASES = [
    "IDLE", "INITIALIZE", "APPROACH", "PRE_GRASP", "GRIPPER_CLOSE", "GRASP_VERIFY",
    "LIFT", "TRANSPORT", "PLACE", "GRIPPER_OPEN", "RETREAT", "PLACE_VERIFY",
    "COMPLETED", "GRASP_FAILED", "OBJECT_DROPPED", "COLLISION", "UNSTABLE", "TIMEOUT",
    "ABORTED", "PLACE_FAILED",
]
ACTIVE_PHASES = {"INITIALIZE", "APPROACH", "PRE_GRASP", "GRIPPER_CLOSE", "GRASP_VERIFY", "LIFT",
                 "TRANSPORT", "PLACE", "GRIPPER_OPEN", "RETREAT", "PLACE_VERIFY"}
FAIL_PHASES = {"GRASP_FAILED", "OBJECT_DROPPED", "COLLISION", "UNSTABLE", "TIMEOUT", "ABORTED", "PLACE_FAILED"}


def _smooth(s: float) -> float:
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)


def _quat_from_mat(R: np.ndarray) -> list[float]:
    """Rotation matrix -> MuJoCo quaternion [w,x,y,z]."""
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    if w > 1e-6:
        x = (R[2, 1] - R[1, 2]) / (4 * w)
        y = (R[0, 2] - R[2, 0]) / (4 * w)
        z = (R[1, 0] - R[0, 1]) / (4 * w)
    else:
        x = math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0
        y = math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0
        z = math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0
        x = math.copysign(x, R[2, 1] - R[1, 2])
        y = math.copysign(y, R[0, 2] - R[2, 0])
        z = math.copysign(z, R[1, 0] - R[0, 1])
    return [w, x, y, z]


class GraspEnv:
    """Owns the P1 MuJoCo model/data and the deterministic task controller."""

    def __init__(self) -> None:
        self.cfg = json.loads(P1_CONFIG_PATH.read_text(encoding="utf-8"))
        self.dt = float(self.cfg.get("timestep", 0.001))
        self.build()
        self.data = mujoco.MjData(self.model)
        self._trial_serial = 0
        self.reset()

    # ------------------------------------------------------------------ model
    def build(self) -> None:
        cfg = self.cfg
        table = cfg["table"]
        cup = cfg["cup"]
        ad = cfg["adapter"]
        spec = mujoco.MjSpec.from_file(str(ROOT / "assets" / "robots" / "pal_talos" / "scene_position.xml"))
        for g in list(spec.worldbody.geoms):
            if int(g.type) == int(mujoco.mjtGeom.mjGEOM_PLANE) or g.name == "floor":
                spec.delete(g)
        for light in list(spec.worldbody.lights):
            spec.delete(light)
        spec.option.timestep = self.dt
        spec.option.gravity = [0.0, 0.0, -9.81]
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                                rgba=[0.15, 0.16, 0.18, 1], friction=[0.9, 0.02, 0.001], condim=3)
        top = float(table["top_z"])
        cx, cy = [float(v) for v in table["center_mj"]]
        hx, hy = [float(v) for v in table["half_mj"]]
        spec.worldbody.add_geom(name="p1_table_top", type=mujoco.mjtGeom.mjGEOM_BOX,
                                pos=[cx, cy, top - 0.02], size=[hx, hy, 0.02],
                                friction=[0.85, 0.02, 0.001], condim=3, rgba=[0.35, 0.30, 0.25, 1])
        tx, ty, tz = [float(v) for v in cup["target_mj"]]
        pad_h = max(0.004, float(cup["target_top_z"]) - top)
        spec.worldbody.add_geom(name="p1_target_pad", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                                pos=[tx, ty, float(cup["target_top_z"]) - pad_h / 2.0],
                                size=[float(cup["pad_radius"]), pad_h / 2.0],
                                friction=[0.95, 0.02, 0.001], condim=3, rgba=[0.08, 0.32, 0.30, 1])
        coaster = cup.get("coaster")
        if coaster:
            cr = float(coaster["radius"])
            ch = float(coaster["height"])
            cxy = [float(v) for v in coaster["xy_mj"]]
            spec.worldbody.add_geom(name="p1_start_coaster", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                                    pos=[cxy[0], cxy[1], top + ch / 2.0], size=[cr, ch / 2.0],
                                    friction=[0.95, 0.02, 0.001], condim=3, rgba=[0.20, 0.16, 0.12, 1])

        # project parallel-jaw cupping adapter mounted on the right wrist
        a7 = spec.body("arm_right_7_link")
        base = a7.add_body(name="cup_adapter_base", pos=ad["mount_pos"], quat=ad["mount_quat"])
        base.add_geom(name="adapter_bridge", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.105, 0.0, 0.012],
                      size=[0.018, 0.075, 0.020], rgba=[0.12, 0.13, 0.15, 1], contype=0, conaffinity=0)
        base.add_geom(name="adapter_mount", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.08, 0.0, 0.0],
                      size=[0.030, 0.035, 0.028], rgba=[0.12, 0.13, 0.15, 1], contype=0, conaffinity=0)
        pad_size = [float(v) for v in ad["pad_size_mj"]]
        for sign, nm in [(1.0, "pos"), (-1.0, "neg")]:
            jbody = base.add_body(name=f"adapter_jaw_{nm}", pos=[0, 0, 0])
            jbody.add_joint(name=f"adapter_jaw_{nm}_joint", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0],
                            range=sorted([sign * 0.035, sign * 0.092]), limited=True, damping=2.0, armature=0.01)
            jbody.add_geom(name=f"adapter_pad_{nm}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, 0, 0], size=pad_size,
                           mass=0.10, friction=[float(v) for v in ad["pad_friction"]],
                           rgba=[0.95, 0.36, 0.06, 1], condim=6, solref=[0.012, 1.0], priority=2)
            jbody.add_geom(name=f"adapter_arm_{nm}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.07, 0.0, 0.008],
                           size=[0.032, 0.009, 0.011], rgba=[0.16, 0.17, 0.19, 1], contype=0, conaffinity=0)
        for nm in ("pos", "neg"):
            spec.add_actuator(name=f"adapter_jaw_{nm}_pos", target=f"adapter_jaw_{nm}_joint",
                              trntype=mujoco.mjtTrn.mjTRN_JOINT, gaintype=mujoco.mjtGain.mjGAIN_FIXED,
                              gainprm=[float(ad["kp"]), 0, 0, 0, 0, 0, 0, 0, 0, 0],
                              biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                              biasprm=[0, -float(ad["kp"]), -float(ad["kv"]), 0, 0, 0, 0, 0, 0, 0],
                              ctrllimited=1, ctrlrange=(-0.092, 0.092), forcelimited=1, forcerange=(-80, 80))

        # the single cup: real free body; collision proxy is independent of the visual glTF
        start = np.array([float(v) for v in cup["start_mj"]], dtype=float)
        self._cup_start_mj = start.copy()
        self._cup_target_mj = np.array([float(v) for v in cup["target_mj"]], dtype=float)
        cup_body = spec.worldbody.add_body(name="cup_single", pos=start.tolist())
        cup_body.add_freejoint(name="cup_free")
        cup_body.add_geom(name="cup_collision", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                          size=[float(cup["radius"]), float(cup["half_height"])],
                          mass=float(cup["mass"]), friction=[float(v) for v in cup["friction"]],
                          rgba=[0.92, 0.9, 0.85, 1], condim=6, solref=[0.012, 1.0], priority=1)

        m = spec.compile()
        # adapter replaces the native right gripper as the grasp interface
        for g in range(m.ngeom):
            if m.body(int(m.geom_bodyid[g])).name.startswith("gripper_right"):
                m.geom_contype[g] = 0
                m.geom_conaffinity[g] = 0
        # stiffen right-arm position servos (upstream TALOS kp=100 is too compliant for tool-tip poses)
        self.act = {m.actuator(i).name: i for i in range(m.nu)}
        self.RA = [self.act[f"arm_right_{i}_joint_position"] for i in range(1, 8)]
        self.RJ = [int(m.actuator_trnid[a, 0]) for a in self.RA]
        self.QADR = np.array([m.jnt_qposadr[j] for j in self.RJ])
        self.DADR = np.array([m.jnt_dofadr[j] for j in self.RJ])
        for a in self.RA:
            m.actuator_gainprm[a, 0] = float(ad["arm_kp"])
            m.actuator_biasprm[a, 1] = -float(ad["arm_kp"])
            m.actuator_biasprm[a, 2] = -float(ad["arm_kv"])
        # robust cup-holding contact solve (project-selected solver settings, not a physics outcome override)
        m.opt.impratio = 10.0
        m.opt.noslip_iterations = 10
        m.opt.noslip_tolerance = 1e-6

        self.model = m
        self.JAW_ACT = {"pos": self.act["adapter_jaw_pos_pos"], "neg": self.act["adapter_jaw_neg_pos"]}
        self.JAW_Q = {nm: int(m.jnt_qposadr[m.joint(f"adapter_jaw_{nm}_joint").id]) for nm in ("pos", "neg")}
        self.BASE = int(m.body("cup_adapter_base").id)
        self.CUP_BID = int(m.body("cup_single").id)
        cup_j = m.joint("cup_free")
        self.CUP_Q = int(m.jnt_qposadr[cup_j.id])
        self.CUP_D = int(m.jnt_dofadr[cup_j.id])
        self.JAW_BODY = {nm: int(m.body(f"adapter_jaw_{nm}").id) for nm in ("pos", "neg")}
        self.ARM_BODY = int(m.body("arm_right_7_link").id)
        # root joint (TALOS floating base) - clamped to the keyframe stand pose each tick
        free_j = [j for j in range(m.njnt) if int(m.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE)]
        assert len(free_j) == 2, free_j  # TALOS base + cup
        self.ROOT_Q = int(m.jnt_qposadr[free_j[0]])
        self.ROOT_D = int(m.jnt_dofadr[free_j[0]])
        # Map the TALOS keyframe by joint/actuator NAME.  New adapter joints are inserted
        # inside arm_right_7_link, so raw keyframe indices would be shifted for later joints.
        m0 = mujoco.MjModel.from_xml_path(str(ROOT / "assets" / "robots" / "pal_talos" / "scene_position.xml"))
        kq = m0.key_qpos[0]
        kc = m0.key_ctrl[0]
        home_q = np.zeros(m.nq)
        home_c = np.zeros(m.nu)
        for j in range(m0.njnt):
            jn = m0.joint(j).name
            try:
                oj = m.joint(jn)
            except Exception:
                continue
            nq = int(m0.jnt_qposadr[j])
            width = {0: 7, 1: 4, 2: 1, 3: 1}[int(m0.jnt_type[j])]
            home_q[int(m.jnt_qposadr[oj.id]):int(m.jnt_qposadr[oj.id]) + width] = kq[nq:nq + width]
        for a in range(m0.nu):
            an = m0.actuator(a).name
            if an in self.act:
                home_c[self.act[an]] = kc[a]
        self.HOME_QPOS = home_q
        self.HOME_CTRL = home_c
        self.ROOT_HOME = self.HOME_QPOS[self.ROOT_Q:self.ROOT_Q + 7].copy()
        self.q_pre = np.array(self.cfg["waypoints"]["pre"], dtype=float)
        self.q_goals = {k: np.array(v, dtype=float) for k, v in self.cfg["waypoints"].items()}

    # ------------------------------------------------------------------ helpers
    def _arm_dofs(self) -> np.ndarray:
        return self.DADR

    def _gcomp(self) -> None:
        d = self.data
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[self.DADR] = d.qfrc_bias[self.DADR]

    def _jaw_cmd(self, q: float) -> None:
        d = self.data
        d.ctrl[self.JAW_ACT["pos"]] = q
        d.ctrl[self.JAW_ACT["neg"]] = -q

    def _phys_step(self) -> None:
        self._gcomp()
        mujoco.mj_step(self.model, self.data)
        d = self.data
        d.qpos[self.ROOT_Q:self.ROOT_Q + 7] = self.ROOT_HOME
        d.qvel[self.ROOT_D:self.ROOT_D + 6] = 0.0

    def _cup_contacts(self, kind: str | None = None) -> list[dict[str, Any]]:
        """Real MuJoCo contacts involving the cup. kind='adapter' | 'target' | 'table'."""
        m, d = self.model, self.data
        out: list[dict[str, Any]] = []
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            b1 = m.body(int(m.geom_bodyid[g1])).name
            b2 = m.body(int(m.geom_bodyid[g2])).name
            if "cup_single" not in b1 + b2:
                continue
            other_body = b1 if "cup_single" in b2 else b2
            gname = m.geom(g1).name if "cup_single" in b2 else m.geom(g2).name
            if kind == "adapter" and "adapter" not in other_body:
                continue
            if kind == "target" and gname != "p1_target_pad":
                continue
            if kind == "table" and gname != "p1_table_top":
                continue
            F = np.zeros(6)
            mujoco.mj_contactForce(m, d, i, F)
            out.append({"body": other_body, "geom": gname, "dist": float(c.dist), "normal": float(F[0]),
                        "pos": _round(mj_vec_to_browser(c.pos), 4)})
        return out

    def _cup_resting_contacts(self) -> list[str]:
        return [c["geom"] for c in self._cup_contacts() if c["geom"] in ("p1_target_pad", "p1_table_top")]

    def _metrics_base(self) -> dict[str, Any]:
        return {
            "task_time_s": 0.0, "phase": "IDLE", "cup_start_browser": [], "cup_final_browser": [],
            "grasp_contacts": 0, "lift_contacts": 0, "transport_contacts": 0, "place_contacts": 0,
            "max_cup_z": 0.0, "cup_z_grasp": 0.0, "cup_z_lift": 0.0, "cup_z_transport": 0.0,
            "cup_z_place": 0.0, "cup_xy_err_mm": None, "cup_z_err_mm": None,
            "cup_speed_final": None, "cup_on_target_pad": False, "cup_supported": False,
            "grasp_displacement_mm": None, "max_drop_m": 0.0, "phase_timeline": [],
            "adapter_contacts_final": 0, "retreat_contacts": 0, "fault": None,
        }

    # ------------------------------------------------------------------ reset
    def reset(self, cup_offset_mj: tuple[float, float] | list[float] | None = None) -> None:
        m, d = self.model, self.data
        # NOTE: P1 deliberately starts from MuJoCo's TALOS walk_pose keyframe exactly as the validated
        # scratch closed-loop did (the arm base/root and all right-arm joints are explicitly set below).
        mujoco.mj_resetDataKeyframe(m, d, 0)
        d.ctrl[:] = m.key_ctrl[0]
        d.qfrc_applied[:] = 0.0
        d.xfrc_applied[:] = 0.0
        d.qvel[:] = 0.0
        d.qpos[self.QADR] = self.q_pre
        d.ctrl[self.RA] = self.q_pre
        jaw_open = float(self.cfg["adapter"]["jaw_open"])
        d.qpos[self.JAW_Q["pos"]] = jaw_open
        d.qpos[self.JAW_Q["neg"]] = -jaw_open
        self._jaw_cmd(jaw_open)
        off = np.zeros(2) if cup_offset_mj is None else np.array(cup_offset_mj, dtype=float)
        cup_pos = self._cup_start_mj + np.array([off[0], off[1], 0.0])
        d.qpos[self.CUP_Q:self.CUP_Q + 7] = [*cup_pos, 1.0, 0.0, 0.0, 0.0]
        mujoco.mj_forward(m, d)
        # settle the fixed arm at the pre-grasp pose and let the cup rest on the table
        # Long deterministic settle so the start state is independent of how long the UI idles
        # before Start is pressed (arm reaches its pre-grasp equilibrium; cup rests on the table).
        for _ in range(8000):
            self._phys_step()
        self.cup_start = d.xpos[self.CUP_BID].copy()
        self._task: dict[str, Any] = {
            "phase": "IDLE", "active": False, "done": False, "success": False, "failed": False,
            "fail_reason": None, "flags": {"grasp": False, "lift": False, "transport": False, "place": False},
            "trial_id": None, "events": [], "fault": None,
        }
        self._metrics = self._metrics_base()
        self._metrics["cup_start_browser"] = _round(mj_vec_to_browser(self.cup_start), 4)
        self._metrics["cup_final_browser"] = _round(mj_vec_to_browser(self.cup_start), 4)
        self._metrics["max_cup_z"] = float(self.cup_start[2])
        self._phase = "IDLE"
        self._task_t0 = float(d.time)
        self._phase_t0 = float(d.time)
        self._arm_from = d.ctrl[self.RA].copy()
        self._arm_to = d.ctrl[self.RA].copy()
        self._move_t0 = float(d.time)
        self._move_ms = 0.0
        self._jaw_from = jaw_open
        self._jaw_to = jaw_open
        self._jaw_t0 = float(d.time)
        self._jaw_ms = 0.0
        self._manual_jaw = jaw_open
        self._fault = None
        self._fault_fired = False
        self._lifted_once = False
        self._event_log: list[dict[str, Any]] = []
        self._grasp_contacts_logged = 0

    # -------------------------------------------------------------- task control
    def start_task(self, fault: str | None = None) -> dict[str, Any]:
        if self._task["active"]:
            return {"ok": False, "error": "task already running"}
        if self._phase not in ("IDLE",):
            return {"ok": False, "error": f"reset required before starting (phase={self._phase})"}
        self._trial_serial += 1
        d = self.data
        self._fault = fault
        self._fault_fired = False
        self._lifted_once = False
        self._task_t0 = float(d.time)
        self._phase_t0 = float(d.time)
        self._task.update({"active": True, "done": False, "success": False, "failed": False,
                           "fail_reason": None, "trial_id": self._trial_serial, "fault": fault,
                           "flags": {"grasp": False, "lift": False, "transport": False, "place": False}})
        self._metrics = self._metrics_base()
        self._metrics["fault"] = fault
        self._metrics["cup_start_browser"] = _round(mj_vec_to_browser(self.cup_start), 4)
        self._metrics["max_cup_z"] = float(self.cup_start[2])
        self._event_log = []
        self._grasp_contacts_logged = 0
        self._start_move(self.q_pre, 0.0)
        self._start_jaw(float(self.cfg["adapter"]["jaw_open"]), 0.0)
        self._enter_phase("INITIALIZE")
        return {"ok": True, "phase": self._phase, "trial_id": self._trial_serial}

    def abort_task(self) -> dict[str, Any]:
        if not self._task["active"]:
            return {"ok": False, "error": "no active task"}
        self._fail("ABORTED")
        return {"ok": True, "phase": self._phase}

    def manual_jaw(self, open_: bool) -> dict[str, Any]:
        if self._task["active"]:
            return {"ok": False, "error": "gripper test is only available while idle"}
        self._manual_jaw = float(self.cfg["adapter"]["jaw_open"]) if open_ else float(self.cfg["adapter"]["jaw_close"])
        self._jaw_cmd(self._manual_jaw)
        return {"ok": True, "jaw_target": self._manual_jaw}

    def _start_move(self, q_to: np.ndarray, ms: float) -> None:
        self._arm_from = self.data.ctrl[self.RA].copy()
        self._arm_to = np.array(q_to, dtype=float)
        self._move_t0 = float(self.data.time)
        self._move_ms = float(ms)

    def _start_jaw(self, target: float, ms: float) -> None:
        self._jaw_from = float(self.data.ctrl[self.JAW_ACT["pos"]])
        self._jaw_to = float(target)
        self._jaw_t0 = float(self.data.time)
        self._jaw_ms = float(ms)

    def _event(self, phase: str, extra: dict[str, Any] | None = None) -> None:
        d = self.data
        rec = {"phase": phase, "t_sim": round(float(d.time), 3), "t_task": round(float(d.time - self._task_t0), 3),
               "cup_xy": [round(float(d.xpos[self.CUP_BID][0]), 4), round(float(d.xpos[self.CUP_BID][1]), 4)],
               "cup_z": round(float(d.xpos[self.CUP_BID][2]), 4),
               "adapter_contacts": len(self._cup_contacts("adapter")),
               "cup_supported": bool(self._cup_resting_contacts())}
        if extra:
            rec.update(extra)
        self._event_log.append(rec)
        self._metrics["phase_timeline"] = [dict(e) for e in self._event_log]
        self._task["events"] = [dict(e) for e in self._event_log][-40:]

    def _enter_phase(self, phase: str) -> None:
        self._phase = phase
        self._task["phase"] = phase
        self._phase_t0 = float(self.data.time)
        self._event(phase)

    def _fail(self, reason: str) -> None:
        self._phase = reason
        self._task.update({"phase": reason, "active": False, "done": True, "success": False,
                           "failed": True, "fail_reason": reason})
        self._metrics["phase"] = reason
        self._event(reason, {"fail_reason": reason})

    def _complete(self) -> None:
        self._phase = "COMPLETED"
        self._task.update({"phase": "COMPLETED", "active": False, "done": True, "success": True,
                           "failed": False, "fail_reason": None})
        self._metrics["phase"] = "COMPLETED"
        self._event("COMPLETED")

    def _final_metrics(self) -> None:
        d = self.data
        m = self.model
        cup = d.xpos[self.CUP_BID].copy()
        target = self._cup_target_mj
        self._metrics["cup_final_browser"] = _round(mj_vec_to_browser(cup), 4)
        self._metrics["cup_xy_err_mm"] = round(float(np.linalg.norm(cup[:2] - target[:2]) * 1000.0), 2)
        self._metrics["cup_z_err_mm"] = round(float((cup[2] - target[2]) * 1000.0), 2)
        vel = d.qvel[self.CUP_D:self.CUP_D + 3]
        self._metrics["cup_speed_final"] = round(float(np.linalg.norm(vel)), 5)
        self._metrics["cup_on_target_pad"] = any(c["geom"] == "p1_target_pad" for c in self._cup_contacts())
        self._metrics["adapter_contacts_final"] = len(self._cup_contacts("adapter"))
        self._metrics["cup_supported"] = bool(self._metrics["cup_on_target_pad"] and abs(cup[2] - target[2]) < 0.012)
        self._metrics["task_time_s"] = round(float(d.time - self._task_t0), 3)
        self._metrics["max_drop_m"] = round(float(max(0.0, self._metrics["max_cup_z"] - cup[2])), 4)

    def _after_step(self) -> None:
        d = self.data
        if not self._task["active"]:
            return
        now = float(d.time)
        elapsed_ms = (now - self._phase_t0) * 1000.0
        total_s = now - self._task_t0
        cup_z = float(d.xpos[self.CUP_BID][2])
        adapter_z = float(d.xpos[self.BASE][2])
        self._metrics["max_cup_z"] = max(float(self._metrics["max_cup_z"]), cup_z)
        self._metrics["cup_z_grasp"] = round(float(self._metrics["cup_z_grasp"] or 0.0), 4)
        timings = self.cfg["phases_ms"]

        # --- global failure guards -------------------------------------------------
        if total_s > float(timings["timeout"]) / 1000.0:
            self._fail("TIMEOUT")
            return
        # fixed-base UNSTABLE guard (tilt would indicate the clamp/integrator failed)
        base_R = d.xmat[int(self.model.body("base_link").id)].reshape(3, 3)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(base_R[2, 2])))))
        if tilt > 15.0:
            self._fail("UNSTABLE")
            return
        # early-release fault: open jaws while carrying
        if self._fault == "early_release" and self._phase in ("LIFT", "TRANSPORT") and elapsed_ms > 900.0 and not self._fault_fired:
            self._fault_fired = True
            self._start_jaw(float(self.cfg["adapter"]["jaw_open"]), 120.0)
            self._event("FAULT_EARLY_RELEASE", {"t_sim": round(now, 3)})
        # dropped-object guard: once lifted, lost contact while the adapter is still high means the cup fell.
        if self._lifted_once and self._phase in ("LIFT", "TRANSPORT"):
            if len(self._cup_contacts("adapter")) == 0 and adapter_z > self.cup_start[2] + 0.08 and cup_z < self.cup_start[2] + 0.06:
                self._fail("OBJECT_DROPPED")
                return

        phase = self._phase
        done_by_time = elapsed_ms >= float(timings.get(phase.lower(), 1000))

        if phase == "INITIALIZE":
            if done_by_time:
                self._start_move(self.q_goals["approach"], 900.0)
                self._enter_phase("APPROACH")
        elif phase == "APPROACH":
            if done_by_time:
                self._start_move(self.q_goals["grasp"], 800.0)
                self._enter_phase("PRE_GRASP")
        elif phase == "PRE_GRASP":
            if done_by_time:
                close_t = float(self.cfg["adapter"]["jaw_close"])
                if self._fault == "weak_grip":
                    close_t = 0.056  # deliberately too open: no real contact should be established
                self._start_jaw(close_t, 500.0)
                self._enter_phase("GRIPPER_CLOSE")
        elif phase == "GRIPPER_CLOSE":
            if done_by_time:
                self._enter_phase("GRASP_VERIFY")
        elif phase == "GRASP_VERIFY":
            if done_by_time:
                cs = self._cup_contacts("adapter")
                cg = len(cs)
                self._metrics["grasp_contacts"] = cg
                disp = float(np.linalg.norm(d.xpos[self.CUP_BID][:2] - self.cup_start[:2]) * 1000.0)
                self._metrics["grasp_displacement_mm"] = round(disp, 2)
                self._metrics["cup_z_grasp"] = round(cup_z, 4)
                if cg >= 2 and abs(cup_z - self.cup_start[2]) < 0.025 and disp < 90.0:
                    self._task["flags"]["grasp"] = True
                    self._start_move(self.q_goals["lift"], 2000.0)
                    self._enter_phase("LIFT")
                else:
                    self._fail("GRASP_FAILED")
        elif phase == "LIFT":
            if done_by_time:
                cs = self._cup_contacts("adapter")
                cg = len(cs)
                self._metrics["lift_contacts"] = cg
                self._metrics["cup_z_lift"] = round(cup_z, 4)
                if cg >= 1 and cup_z > self.cup_start[2] + 0.08:
                    self._task["flags"]["lift"] = True
                    self._lifted_once = True
                    self._start_move(self.q_goals["transport"], 2400.0)
                    self._enter_phase("TRANSPORT")
                else:
                    self._fail("OBJECT_DROPPED" if self._lifted_once or cup_z < self.cup_start[2] + 0.04 else "GRASP_FAILED")
        elif phase == "TRANSPORT":
            if done_by_time:
                cs = self._cup_contacts("adapter")
                cg = len(cs)
                self._metrics["transport_contacts"] = cg
                self._metrics["cup_z_transport"] = round(cup_z, 4)
                if cg >= 1 and cup_z > self.cup_start[2] + 0.06 and adapter_z > self.cup_start[2] + 0.08:
                    self._task["flags"]["transport"] = True
                    self._start_move(self.q_goals["place"], 1600.0)
                    self._enter_phase("PLACE")
                else:
                    self._fail("OBJECT_DROPPED")
        elif phase == "PLACE":
            if done_by_time:
                cs = self._cup_contacts("adapter")
                cg = len(cs)
                self._metrics["place_contacts"] = cg
                self._metrics["cup_z_place"] = round(cup_z, 4)
                if cg >= 1 and cup_z > self.cup_start[2] + 0.002:
                    self._start_jaw(float(self.cfg["adapter"]["jaw_open"]), 900.0)
                    self._enter_phase("GRIPPER_OPEN")
                else:
                    self._fail("OBJECT_DROPPED")
        elif phase == "GRIPPER_OPEN":
            if done_by_time:
                self._start_move(self.q_goals["retreat"], 1200.0)
                self._enter_phase("RETREAT")
        elif phase == "RETREAT":
            if done_by_time:
                self._enter_phase("PLACE_VERIFY")
        elif phase == "PLACE_VERIFY":
            if done_by_time:
                self._final_metrics()
                self._metrics["retreat_contacts"] = len(self._cup_contacts("adapter"))
                cup = d.xpos[self.CUP_BID]
                target = self._cup_target_mj
                vel = float(np.linalg.norm(d.qvel[self.CUP_D:self.CUP_D + 3]))
                ok = (
                    len(self._cup_contacts("adapter")) == 0
                    and self._metrics["cup_xy_err_mm"] is not None
                    and self._metrics["cup_xy_err_mm"] <= 35.0
                    and abs(cup[2] - target[2]) <= 0.012
                    and vel < 0.05
                    and self._metrics["cup_supported"]
                )
                if ok:
                    self._task["flags"]["place"] = True
                    self._complete()
                else:
                    self._fail("PLACE_FAILED")

    def _before_step(self) -> None:
        d = self.data
        now = float(d.time)
        if not self._task["active"]:
            self._jaw_cmd(self._manual_jaw)
            return
        # arm trajectory interpolation
        if self._move_ms > 0.0:
            s = _smooth((now - self._move_t0) * 1000.0 / self._move_ms)
            d.ctrl[self.RA] = self._arm_from + (self._arm_to - self._arm_from) * s
        # jaw interpolation
        if self._jaw_ms > 0.0:
            s = _smooth((now - self._jaw_t0) * 1000.0 / self._jaw_ms)
            self._jaw_cmd(self._jaw_from + (self._jaw_to - self._jaw_from) * s)
        else:
            self._jaw_cmd(self._jaw_to)

    def tick(self) -> None:
        self._before_step()
        self._phys_step()
        self._after_step()

    def step_ms(self, ms: int = 8) -> None:
        for _ in range(max(1, int(ms))):
            self.tick()

    # ------------------------------------------------------------------ snapshot
    def task_state(self) -> dict[str, Any]:
        d = self.data
        cup = d.xpos[self.CUP_BID]
        target = self._cup_target_mj
        active = bool(self._task["active"])
        phase = self._task["phase"]
        return {
            "phase": phase,
            "active": active,
            "done": bool(self._task["done"]),
            "success": bool(self._task["success"]),
            "failed": bool(self._task["failed"]),
            "fail_reason": self._task["fail_reason"],
            "trial_id": self._task["trial_id"],
            "fault": self._task["fault"],
            "flags": dict(self._task["flags"]),
            "task_time_s": round(float(d.time - self._task_t0), 3) if self._task_t0 is not None else 0.0,
            "phase_elapsed_s": round(float(d.time - self._phase_t0), 3) if self._phase_t0 is not None else 0.0,
            "cup_height": round(float(cup[2]), 4),
            "cup_xy_error_mm": round(float(np.linalg.norm(cup[:2] - target[:2]) * 1000.0), 2),
            "adapter_gap": round(float(np.linalg.norm(d.xpos[self.JAW_BODY["pos"]] - d.xpos[self.JAW_BODY["neg"]])), 4),
            "adapter_contacts": len(self._cup_contacts("adapter")),
            "cup_resting_contacts": self._cup_resting_contacts(),
            "grasp_contacts": int(self._metrics.get("grasp_contacts", 0)),
            "target_xy": _round(mj_vec_to_browser([*target[:2], float(self.cfg["cup"]["target_top_z"])]), 4),
            "events": self._task.get("events", []),
            "trial_serial": self._trial_serial,
            "metrics": dict(self._metrics),
        }

    def snapshot_extras(self) -> dict[str, Any]:
        d = self.data
        cup = d.xpos[self.CUP_BID]
        return {
            "cup_pose_browser": _round([*mj_vec_to_browser(cup), *mj_quat_to_browser(d.xquat[self.CUP_BID])], 5),
            "extra_bodies": {
                "cup_adapter_base": _round([*mj_vec_to_browser(d.xpos[self.BASE]), *mj_quat_to_browser(d.xquat[self.BASE])], 5),
                "adapter_jaw_pos": _round([*mj_vec_to_browser(d.xpos[self.JAW_BODY["pos"]]), *mj_quat_to_browser(d.xquat[self.JAW_BODY["pos"]])], 5),
                "adapter_jaw_neg": _round([*mj_vec_to_browser(d.xpos[self.JAW_BODY["neg"]]), *mj_quat_to_browser(d.xquat[self.JAW_BODY["neg"]])], 5),
            },
        }


class GraspSimSession(SimSession):
    """WebSocket/session wrapper around GraspEnv; keeps the P0 SimSession protocol."""

    def __init__(self, scenario_id: str = P1_SCENARIO_ID) -> None:
        self.scenario_id = scenario_id
        self.cfg = get_scenario_config(scenario_id)
        self.defaults = json.loads((ROOT / "config" / "scenarios.json").read_text(encoding="utf-8"))["defaults"]
        self.p1cfg = json.loads(P1_CONFIG_PATH.read_text(encoding="utf-8"))
        self.rate_hz = float(self.p1cfg.get("rate_hz", 60))
        self.dt = float(self.p1cfg.get("timestep", 0.001))
        self.substeps = int(self.p1cfg.get("substeps", 8))
        # RobotAdapter is only used for the visual manifest / body names; physics is built by GraspEnv.
        from .scenarios import make_adapters
        self.adapters = make_adapters(scenario_id)
        self._lock = threading.RLock()
        self.clients = 0
        self.paused = False
        self._running = True
        self.seq = 0
        self._fps = 60.0
        self._last_fps_time = time.perf_counter()
        self._fps_frames = 0
        self._wave_start = None
        self._lunge_start = None
        self._wave_shoulder = None
        self._wave_elbow = None
        self._lunge_cfg = None
        self._lunge_forces = []
        self.env = GraspEnv()
        self.model = self.env.model
        self.data = self.env.data
        self._primary = "talos"
        self._primary_adapter = self.adapters[0]
        self._native_right_hidden = True
        self._thread = threading.Thread(target=self._loop, name=f"ersim-{scenario_id}", daemon=True)
        self._thread.start()

    def _build(self) -> None:  # never called: GraspEnv owns the model
        return

    def _reset_locked(self, reset_seq: bool = True) -> None:
        self.env.reset()
        self.paused = False
        self._last_fps_time = time.perf_counter()
        self._fps_frames = 0
        self._fps = float(self.rate_hz)
        if reset_seq:
            self.seq = 0

    def _apply_actuation_locked(self, now: float) -> None:
        return

    def _step_tick_locked(self) -> None:
        for _ in range(self.substeps):
            self.env.tick()
        self.seq += 1
        self._fps_frames += 1
        now_p = time.perf_counter()
        if now_p - self._last_fps_time >= 0.5:
            self._fps = self._fps_frames / (now_p - self._last_fps_time)
            self._fps_frames = 0
            self._last_fps_time = now_p

    def command(self, payload: dict[str, Any]) -> dict[str, Any]:
        action = str(payload.get("action", ""))
        with self._lock:
            if action == "reset":
                self._reset_locked(reset_seq=True)
                self._last_fps_time = time.perf_counter()
                self._fps_frames = 0
                return {"type": "ack", "action": "reset", "ok": True}
            if action == "pause":
                self.paused = True
                return {"type": "ack", "action": "pause", "ok": True}
            if action == "resume":
                self.paused = False
                self._last_fps_time = time.perf_counter()
                self._fps_frames = 0
                return {"type": "ack", "action": "resume", "ok": True}
            if action == "start_task":
                fault = payload.get("fault")
                if fault is not None:
                    fault = str(fault)
                res = self.env.start_task(fault=fault)
                if not res.get("ok"):
                    return {"type": "error", "message": res.get("error", "cannot start task")}
                if self.paused:
                    self.paused = False
                return {"type": "ack", "action": "start_task", "ok": True, "trial_id": res.get("trial_id")}
            if action == "abort_task":
                res = self.env.abort_task()
                if not res.get("ok"):
                    return {"type": "error", "message": res.get("error", "no active task")}
                return {"type": "ack", "action": "abort_task", "ok": True, "phase": res.get("phase")}
            if action in ("gripper_open", "gripper_close", "gripper_test"):
                want_open = action == "gripper_open" or (action == "gripper_test" and self.env.data.ctrl[self.env.JAW_ACT["pos"]] < 0.05)
                res = self.env.manual_jaw(want_open)
                if not res.get("ok"):
                    return {"type": "error", "message": res.get("error", "gripper test unavailable")}
                return {"type": "ack", "action": action, "ok": True, "jaw_target": res.get("jaw_target")}
            if action == "step":
                if not self.paused:
                    return {"type": "error", "message": "pause the simulation before single-step"}
                for _ in range(self.substeps):
                    self.env.tick()
                self.seq += 1
                return {"type": "ack", "action": "step", "ok": True, "sim_time": _f(self.env.data.time, 4), "seq": int(self.seq)}
            if action in ("set_control",):
                return {"type": "error", "message": "manual joint controls are not used in the P1 grasp task"}
            return {"type": "error", "message": f"unknown action: {action}"}

    def snapshot_state(self) -> dict[str, Any]:
        with self._lock:
            m, d = self.model, self.data
            env = self.env
            ts = env.task_state()
            extras = env.snapshot_extras()
            # TALOS visual bodies from RobotAdapter, minus the hidden native right gripper
            rv = self._primary_adapter.visual_state(m, d)
            bodies = {k: v for k, v in rv["bodies"].items() if not k.startswith("gripper_right")}
            bodies.update(extras["extra_bodies"])
            robots = {"talos": {"bodies": bodies}}
            props = {"cup": extras["cup_pose_browser"]}
            # real contact summary (all pairs, unique bodies)
            rr = 0
            pairs: list[dict[str, Any]] = []
            seen: set[tuple[str, str]] = set()
            for ci in range(d.ncon):
                con = d.contact[ci]
                g1, g2 = int(con.geom1), int(con.geom2)
                b1 = m.body(int(m.geom_bodyid[g1])).name
                b2 = m.body(int(m.geom_bodyid[g2])).name
                key = (b1, b2)
                if key in seen:
                    continue
                seen.add(key)
                if len(pairs) < 16:
                    pairs.append({"a": b1, "b": b2, "geom_a": m.geom(g1).name or "", "geom_b": m.geom(g2).name or "",
                                  "point": _round(mj_vec_to_browser(con.pos), 3)})
            root_body = int(m.body("base_link").id)
            root_pose = [*mj_vec_to_browser(d.xpos[root_body]), *mj_quat_to_browser(d.xquat[root_body])]
            state = {
                "type": "state",
                "scenario": self.scenario_id,
                "seq": int(self.seq),
                "sim_time": _f(d.time, 4),
                "paused": bool(self.paused),
                "mode": "grasp_task" if ts["active"] else ("completed" if ts["success"] else "idle"),
                "robots": robots,
                "props": props,
                "controls": {},
                "targets": {},
                "contacts": {"count": int(d.ncon), "robot_robot": int(rr), "pairs": pairs},
                "task": ts,
                "telemetry": {
                    "fps": round(float(self._fps), 1), "steps": int(self.seq),
                    "root_height": round(float(d.xpos[root_body][2]), 4),
                    "robot_heights": {"talos": round(float(d.xpos[root_body][2]), 4)},
                    "gravity": 9.81,
                    "cup_height": ts["cup_height"],
                    "grasp_phase": ts["phase"],
                    "fixed_base": True,
                },
            }
            return state

    def stats(self) -> dict[str, Any]:
        with self._lock:
            return {"scenario": self.scenario_id, "clients": self.clients, "paused": self.paused, "seq": self.seq,
                    "sim_time": _f(self.data.time, 4), "mode": self.env.task_state()["phase"]}
