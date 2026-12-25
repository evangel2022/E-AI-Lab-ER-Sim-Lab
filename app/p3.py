"""P2 adaptive Home Service: visual perception + closed-loop end-effector + contact feedback.

Builds on P1's TALOS + project parallel-jaw cup adapter + single CC0 cup, but:
  * cup position / yaw / target position / gripper initial state / cup friction & mass vary;
  * a MuJoCo camera renders real RGB + depth; perception estimates cup, target and obstacle
    from pixels only (GT is used for evaluation/debug, never by the controller);
  * the right arm tracks Cartesian end-effector references with a damped Jacobian servo;
  * grasp/lift/carry/place use contact force, duration, contact count and slip checks;
  * reset ends on a physical stability criterion rather than a fixed 8 s wait;
  * target position is perceived and (optionally) re-estimated before placement.
"""
from __future__ import annotations

import json
import math
import threading
import time
from typing import Any

import cv2
import mujoco
import numpy as np

from .paths import ROOT
from .p3_perception import estimate as p3_estimate
from .p2_util import wrap_angle
from .robot_adapter import mj_quat_to_browser, mj_vec_to_browser
from .scenarios import build_manifest, get_scenario_config, make_adapters
from .sim import SimSession, _f, _round

P3_CONFIG_PATH = ROOT / "config" / "p3_scene.json"
P1_CONFIG_PATH = ROOT / "config" / "p1_grasp.json"
P3_SCENARIO_ID = "home_generalist"

RECOVERABLE_FAILURES = {"COLLISION", "GRASP_FAILED", "OBJECT_DROPPED", "SLIPPING", "CONTACT_ABNORMAL", "TIMEOUT", "PLACE_FAILED", "PERCEPTION_FAILED"}


def _smooth(s: float) -> float:
    s = max(0.0, min(1.0, s))
    return s * s * (3.0 - 2.0 * s)


def _quat_from_R(R: np.ndarray) -> np.ndarray:
    w = math.sqrt(max(0.0, 1.0 + R[0, 0] + R[1, 1] + R[2, 2])) / 2.0
    if w > 1e-6:
        return np.array([w, (R[2, 1] - R[1, 2]) / (4 * w), (R[0, 2] - R[2, 0]) / (4 * w), (R[1, 0] - R[0, 1]) / (4 * w)])
    x = math.sqrt(max(0.0, 1.0 + R[0, 0] - R[1, 1] - R[2, 2])) / 2.0
    y = math.sqrt(max(0.0, 1.0 - R[0, 0] + R[1, 1] - R[2, 2])) / 2.0
    z = math.sqrt(max(0.0, 1.0 - R[0, 0] - R[1, 1] + R[2, 2])) / 2.0
    return np.array([0.0, math.copysign(x, R[2, 1] - R[1, 2]), math.copysign(y, R[0, 2] - R[2, 0]), math.copysign(z, R[1, 0] - R[0, 1])])


def _mat_from_quat(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def _rot_err(R: np.ndarray, Rt: np.ndarray) -> np.ndarray:
    Re = Rt @ R.T
    ang = math.acos(max(-1.0, min(1.0, (float(np.trace(Re)) - 1.0) / 2.0)))
    if ang < 1e-8:
        return np.zeros(3)
    return ang / (2.0 * math.sin(ang)) * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])


def _yaw_R(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _slerp_R(R0: np.ndarray, R1: np.ndarray, s: float) -> np.ndarray:
    q0 = _quat_from_R(R0)
    q1 = _quat_from_R(R1)
    if float(np.dot(q0, q1)) < 0:
        q1 = -q1
    dot = float(np.clip(np.dot(q0, q1), -1.0, 1.0))
    if dot > 0.9995:
        q = q0 + (q1 - q0) * s
    else:
        th = math.acos(dot)
        q = (math.sin((1 - s) * th) * q0 + math.sin(s * th) * q1) / math.sin(th)
    q = q / np.linalg.norm(q)
    return _mat_from_quat(q)


class P3Env:
    def __init__(self, save_observations: bool = False, evidence_dir: str | None = None) -> None:
        self.cfg = json.loads(P3_CONFIG_PATH.read_text(encoding="utf-8"))
        self.p1 = json.loads(P1_CONFIG_PATH.read_text(encoding="utf-8"))
        self.evidence_dir = (ROOT / evidence_dir) if evidence_dir else None
        self.save_observations = bool(save_observations and self.evidence_dir)
        self.dt = float(self.cfg.get("timestep", 0.001))
        self.table_z = float(self.cfg["table_top_z"])
        self.q_pre = np.array(self.p1["waypoints"]["pre"], dtype=float)
        self.cup_types = self.cfg["cup_types"]
        self.cup_type = self.cfg.get("default_cup", "mug")
        self.cup_meta = self.cup_types[self.cup_type]
        self._renderer = None
        self._obs_seq = 0
        self.latest_rgb_png: bytes | None = None
        self.latest_overlay_png: bytes | None = None
        self.build()
        self.data = mujoco.MjData(self.model)
        self._ik_data = mujoco.MjData(self.model)
        self.data.qpos[:] = self.HOME_QPOS
        # Safe observation/home arm pose: raised and retracted to the left of the cup.  Used for the
        # stability-based reset so the reset transient never sweeps through the cup (P1's q_pre reset
        # transient could launch a cup placed at some P2 positions).
        self.q_safe, self.safe_perr_m, self.safe_rerr_deg = self._ik_pose(
            np.array([0.320, -0.340, 1.070]), np.eye(3), self.q_pre, iters=500)
        self._safe_pos = self._fk_at(self.q_safe)
        self._trial_serial = 0
        self.history: list[dict[str, Any]] = []
        self.debug = False
        self.reset()

    def rebuild_for_cup(self, cup_type: str) -> None:
        """Rebuild the MuJoCo model for another cup class (same camera/table/adapter/TALOS)."""
        if cup_type == self.cup_type and hasattr(self, "model"):
            return
        if cup_type not in self.cup_types:
            raise KeyError(cup_type)
        self.cup_type = cup_type
        self.cup_meta = self.cup_types[cup_type]
        self.build()
        self.data = mujoco.MjData(self.model)
        self._ik_data = mujoco.MjData(self.model)
        self.data.qpos[:] = self.HOME_QPOS
        self._renderer = None
        self.q_safe, self.safe_perr_m, self.safe_rerr_deg = self._ik_pose(
            np.array([0.320, -0.340, 1.070]), np.eye(3), self.q_pre, iters=500)
        self._safe_pos = self._fk_at(self.q_safe)

    def _fk_at(self, q_arm: np.ndarray) -> np.ndarray:
        m, d = self.model, self._ik_data
        d.qpos[:] = self.data.qpos if hasattr(self, "data") else self.HOME_QPOS
        d.qpos[self.QADR] = q_arm
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        return d.xpos[self.BASE].copy()

    # ------------------------------------------------------------------ model
    def build(self) -> None:
        p2 = self.cfg
        p1 = self.p1
        cupc = self.cup_meta
        ad = p1["adapter"]
        p31 = self.cfg.get("p3_1", {})
        pad_solref = [float(p31.get("pad_solref_s", 0.003)), 1.0]
        cup_solref = [float(p31.get("cup_solref_s", 0.003)), 1.0]
        handle_solref = [float(p31.get("handle_solref_s", 0.006)), 1.0]
        support_sr = [float(p31.get("support_solref_s", 0.012)), 1.0]
        support_pri = int(p31.get("support_priority", 3))
        proxy_sr = [float(p31.get("cup_table_proxy_solref_s", 0.012)), 1.0]
        # Target pad / obstacle contacts are always soft & high priority so a cup dropped or placed
        # onto them cannot generate a stiff impact (which caused numeric instability in P3.0 R14).
        # The table itself keeps support_priority=0 so its contact does not perturb the safe-pose
        # arm residual during reset (P3.1 reset-stability finding).
        pad_support_sr = [float(p31.get("target_solref_s", 0.012)), 1.0]
        pad_support_pri = int(p31.get("target_priority", 3))
        spec = mujoco.MjSpec.from_file(str(ROOT / "assets" / "robots" / "pal_talos" / "scene_position.xml"))
        for g in list(spec.worldbody.geoms):
            if int(g.type) == int(mujoco.mjtGeom.mjGEOM_PLANE) or g.name == "floor":
                spec.delete(g)
        for light in list(spec.worldbody.lights):
            spec.delete(light)
        spec.option.timestep = self.dt
        spec.option.gravity = [0.0, 0.0, -9.81]
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        top = self.table_z
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                                rgba=[0.15, 0.16, 0.18, 1], friction=[0.9, 0.02, 0.001], condim=3,
                                solref=support_sr, priority=support_pri, contype=2, conaffinity=2)
        spec.worldbody.add_geom(name="p2_table_top", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0.40, -0.895, top - 0.02],
                                size=[1.128, 0.695, 0.02], friction=[0.85, 0.02, 0.001], condim=3, rgba=[0.34, 0.28, 0.22, 1],
                                solref=support_sr, priority=support_pri, contype=2, conaffinity=2)
        # camera (top-down, identity orientation -> looks along -z)
        cam = p2["camera"]
        spec.worldbody.add_camera(name=cam["name"], pos=cam["pos_mj"], fovy=float(cam["fovy"]), quat=[1, 0, 0, 0])
        # cup visual mesh for the camera (visual only; CC0 P1 cup derivative)
        spec.add_mesh(name="p3_cup_visual", file=str(ROOT / cupc["visual_stl"]))
        # project parallel-jaw adapter (same as P1)
        a7 = spec.body("arm_right_7_link")
        base = a7.add_body(name="cup_adapter_base", pos=ad["mount_pos"], quat=ad["mount_quat"])
        base.add_geom(name="adapter_bridge", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.105, 0.0, 0.012],
                      size=[0.018, 0.075, 0.020], rgba=[0.12, 0.13, 0.15, 1], contype=0, conaffinity=0)
        base.add_geom(name="adapter_mount", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.08, 0.0, 0.0],
                      size=[0.030, 0.035, 0.028], rgba=[0.12, 0.13, 0.15, 1], contype=0, conaffinity=0)
        # P3: slightly shorter pads (104 mm) than P1/P2 (140 mm) to give yaw-rotated jaws clearance from
        # the cup body/handle corners during approach, while still spanning the cup diameter.
        pad_size = [0.060, float(ad["pad_size_mj"][1]), float(ad["pad_size_mj"][2])]
        for sign, nm in [(1.0, "pos"), (-1.0, "neg")]:
            jbody = base.add_body(name=f"adapter_jaw_{nm}", pos=[0, 0, 0])
            jbody.add_joint(name=f"adapter_jaw_{nm}_joint", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0],
                            range=sorted([sign * 0.035, sign * 0.092]), limited=True, damping=2.0, armature=0.01)
            jbody.add_geom(name=f"adapter_pad_{nm}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, 0, 0], size=pad_size,
                           mass=0.10, friction=[float(v) for v in ad["pad_friction"]],
                           rgba=[0.95, 0.36, 0.06, 1], condim=6, solref=pad_solref, priority=2)
            jbody.add_geom(name=f"adapter_arm_{nm}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.07, 0.0, 0.008],
                           size=[0.032, 0.009, 0.011], rgba=[0.16, 0.17, 0.19, 1], contype=0, conaffinity=0)
        for nm in ("pos", "neg"):
            spec.add_actuator(name=f"adapter_jaw_{nm}_pos", target=f"adapter_jaw_{nm}_joint",
                              trntype=mujoco.mjtTrn.mjTRN_JOINT, gaintype=mujoco.mjtGain.mjGAIN_FIXED,
                              gainprm=[float(ad["kp"]), 0, 0, 0, 0, 0, 0, 0, 0, 0],
                              biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                              biasprm=[0, -float(ad["kp"]), -float(ad["kv"]), 0, 0, 0, 0, 0, 0, 0],
                              ctrllimited=1, ctrlrange=(-0.092, 0.092), forcelimited=1, forcerange=(-80, 80))
        # cup: free body + body collision cylinder + visual-only mesh + REAL handle collision boxes
        start = p2["positions_mj"]["S0"]
        cup_body = spec.worldbody.add_body(name="cup_single", pos=[start[0], start[1], top + float(cupc["half_height"])])
        cup_body.add_freejoint(name="cup_free")
        cup_body.add_geom(name="cup_collision", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                          size=[float(cupc["radius"]), float(cupc["half_height"])],
                          mass=float(cupc["mass"]), friction=[float(cupc["friction"]), 0.02, 0.02],
                          rgba=[0.92, 0.9, 0.85, 1], condim=6, solref=cup_solref, priority=1, contype=1, conaffinity=1)
        # P3.1: separate soft cup-table contact geom (bit 2).  Stiff pad/cup contact (bit 1) gives
        # creep-free grasping; a dropped / off-pad cup lands through this soft contact instead of a
        # stiff impact (which caused the P3.0 R14 / P3.1 contact-abnormal numerical instability).
        cup_body.add_geom(name="cup_table_proxy", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                          size=[float(cupc["radius"]), float(cupc["half_height"])],
                          mass=0.0, friction=[float(cupc["friction"]), 0.02, 0.02],
                          rgba=[0.92, 0.9, 0.85, 0.0], condim=6, solref=proxy_sr, priority=1,
                          contype=2, conaffinity=2, group=3)
        cup_body.add_geom(name="cup_visual", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="p3_cup_visual",
                          pos=[0.0, 0.0, -float(cupc["half_height"])], rgba=[0.93, 0.91, 0.87, 1],
                          contype=0, conaffinity=0, group=2)
        for hb_i, hb in enumerate(cupc.get("handle_boxes", [])):
            cup_body.add_geom(name=f"cup_handle_{hb_i}", type=mujoco.mjtGeom.mjGEOM_BOX,
                              pos=[hb[0], hb[1], hb[2]], size=[hb[3], hb[4], hb[5]],
                              friction=[1.0, 0.02, 0.02], condim=6, solref=handle_solref, priority=3,
                              rgba=[0.88, 0.85, 0.80, 1], mass=0.0, contype=3, conaffinity=3)
        # target pad: mocap body (static but repositionable), teal, collision + visible
        tx, ty, trigger = p2["targets_mj"]["T0"]
        tb = spec.worldbody.add_body(name="p2_target_pad", pos=[tx, ty, top])
        tb.mocap = True
        tb.add_geom(name="p2_target_pad_geom", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[0, 0, 0.002],
                    size=[0.070, 0.002], friction=[0.95, 0.02, 0.001], condim=3, rgba=[0.05, 0.58, 0.52, 1.0],
                    solref=pad_support_sr, priority=pad_support_pri)
        # obstacle: project box, dark red, on the table
        ob = p2["obstacle"]
        spec.worldbody.add_geom(name="p2_obstacle", type=mujoco.mjtGeom.mjGEOM_BOX,
                                pos=[ob["pos_mj"][0], ob["pos_mj"][1], top + ob["half_mj"][2]],
                                size=ob["half_mj"], rgba=ob["color"], friction=[0.8, 0.02, 0.001], condim=3,
                                solref=pad_support_sr, priority=pad_support_pri)
        # fault-injection blocker (normally parked below the scene; moved into the jaws by the
        # gripper_blocked fault; removed again for the recovery attempt)
        spec.worldbody.add_geom(name="p3_blocker", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0.0, 0.0, -2.0],
                                size=[0.018, 0.048, 0.018], rgba=[0.38, 0.38, 0.42, 1], friction=[0.8, 0.02, 0.001],
                                contype=0, conaffinity=0, condim=3)
        m = spec.compile()
        for g in range(m.ngeom):
            if m.body(int(m.geom_bodyid[g])).name.startswith("gripper_right"):
                m.geom_contype[g] = 0
                m.geom_conaffinity[g] = 0
        self.act = {m.actuator(i).name: i for i in range(m.nu)}
        self.RA = [self.act[f"arm_right_{i}_joint_position"] for i in range(1, 8)]
        self.RJ = [int(m.actuator_trnid[a, 0]) for a in self.RA]
        self.QADR = np.array([m.jnt_qposadr[j] for j in self.RJ])
        self.DADR = np.array([m.jnt_dofadr[j] for j in self.RJ])
        ctrl = p2["control"]
        for a in self.RA:
            m.actuator_gainprm[a, 0] = float(ctrl["arm_kp"])
            m.actuator_biasprm[a, 1] = -float(ctrl["arm_kp"])
            m.actuator_biasprm[a, 2] = -float(ctrl["arm_kv"])
        m.opt.impratio = 10.0
        m.opt.noslip_iterations = 10
        m.opt.noslip_tolerance = 1e-6
        m.vis.headlight.active = 1
        try:
            m.vis.global_.offwidth = int(cam["width"]); m.vis.global_.offheight = int(cam["height"])
        except Exception:
            pass
        self.model = m
        self.JAW_ACT = {"pos": self.act["adapter_jaw_pos_pos"], "neg": self.act["adapter_jaw_neg_pos"]}
        self.JAW_Q = {nm: int(m.jnt_qposadr[m.joint(f"adapter_jaw_{nm}_joint").id]) for nm in ("pos", "neg")}
        self.BASE = int(m.body("cup_adapter_base").id)
        self.CUP_BID = int(m.body("cup_single").id)
        cup_j = m.joint("cup_free")
        self.CUP_Q = int(m.jnt_qposadr[cup_j.id]); self.CUP_D = int(m.jnt_dofadr[cup_j.id])
        self.JAW_BODY = {nm: int(m.body(f"adapter_jaw_{nm}").id) for nm in ("pos", "neg")}
        self.TORSO_D = np.array([int(m.jnt_dofadr[m.joint(n).id]) for n in ("torso_1_joint", "torso_2_joint")])
        self.TARGET_MOCAP = int(m.body("p2_target_pad").mocapid[0])
        self.CAM_ID = int(m.camera(cam["name"]).id)
        self.CUP_GEOM = int(m.geom("cup_collision").id)
        self.CUP_TABLE_GEOM = int(m.geom("cup_table_proxy").id)
        self.HANDLE_GEOMS = [int(m.geom(f"cup_handle_{i}").id) for i in range(len(cupc.get("handle_boxes", [])))]
        self.BLOCKER_GEOM = int(m.geom("p3_blocker").id)
        self.JAW_JIDS = {"pos": int(m.joint("adapter_jaw_pos_joint").id), "neg": int(m.joint("adapter_jaw_neg_joint").id)}
        self.JAW_RANGE0 = {k: m.jnt_range[j].copy() for k, j in self.JAW_JIDS.items()}
        free_j = [j for j in range(m.njnt) if int(m.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE)]
        self.ROOT_Q = int(m.jnt_qposadr[free_j[0]])
        self.ROOT_D = int(m.jnt_dofadr[free_j[0]])
        m0 = mujoco.MjModel.from_xml_path(str(ROOT / "assets" / "robots" / "pal_talos" / "scene_position.xml"))
        # Map the TALOS keyframe by joint / actuator NAME.  Adapter joints inserted in
        # arm_right_7_link shift raw keyframe indices for everything after them (right gripper,
        # legs), so raw m.key_qpos/key_ctrl leaves torso/legs inconsistent and breaks the
        # kinematic calibration between IK and the actual arm chain.
        kq = m0.key_qpos[0]; kc = m0.key_ctrl[0]
        home_q = np.zeros(m.nq); home_c = np.zeros(m.nu)
        for j in range(m0.njnt):
            jn = m0.joint(j).name
            try:
                oj = m.joint(jn)
            except Exception:
                continue
            width = {0: 7, 1: 4, 2: 1, 3: 1}[int(m0.jnt_type[j])]
            nq = int(m0.jnt_qposadr[j])
            home_q[int(m.jnt_qposadr[oj.id]):int(m.jnt_qposadr[oj.id]) + width] = kq[nq:nq + width]
        for a in range(m0.nu):
            an = m0.actuator(a).name
            if an in self.act:
                home_c[self.act[an]] = kc[a]
        self.HOME_QPOS = home_q
        self.HOME_CTRL = home_c
        self.ROOT_HOME = self.HOME_QPOS[self.ROOT_Q:self.ROOT_Q + 7].copy()
        self._cup_mass0 = float(m.body_mass[self.CUP_BID])
        self._cup_inertia0 = m.body_inertia[self.CUP_BID].copy()
        self._cup_friction0 = m.geom_friction[self.CUP_GEOM].copy()
        self._obstacle_data = {"x": float(ob["pos_mj"][0]), "y": float(ob["pos_mj"][1]),
                               "top_z": top + 2 * float(ob["half_mj"][2])}
        self._cam_params = cam

    # ------------------------------------------------------------------ helpers
    def _gcomp(self) -> None:
        d = self.data
        d.qfrc_applied[:] = 0.0
        d.qfrc_applied[self.DADR] = d.qfrc_bias[self.DADR]

    def _jaw_cmd(self, q: float) -> None:
        d = self.data
        # gripper_blocked fault: jaw travel is mechanically obstructed at 60 mm opening; the jaws cannot
        # close onto the cup -> zero grasp contacts -> GRASP_FAILED (recovery retries with the block removed).
        if (self._fault == "gripper_blocked" and self._recovery_attempts == 0 and self._task.get("active", False)
                and self._phase in ("GRASP_VERIFY", "LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT")):
            q = max(float(q), 0.060)
        d.ctrl[self.JAW_ACT["pos"]] = q
        d.ctrl[self.JAW_ACT["neg"]] = -q

    def _phys_step(self) -> None:
        self._gcomp()
        mujoco.mj_step(self.model, self.data)
        d = self.data
        d.qpos[self.ROOT_Q:self.ROOT_Q + 7] = self.ROOT_HOME
        d.qvel[self.ROOT_D:self.ROOT_D + 6] = 0.0

    def _cup_contacts(self) -> list[dict[str, Any]]:
        m, d = self.model, self.data
        out = []
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            b1 = m.body(int(m.geom_bodyid[g1])).name
            b2 = m.body(int(m.geom_bodyid[g2])).name
            if "cup_single" not in b1 + b2:
                continue
            other = b1 if "cup_single" in b2 else b2
            gname = m.geom(g1).name if "cup_single" in b2 else m.geom(g2).name
            cup_geom = m.geom(g2).name if "cup_single" in b2 else m.geom(g1).name
            F = np.zeros(6)
            mujoco.mj_contactForce(m, d, i, F)
            out.append({"body": other, "geom": gname, "normal": float(F[0]), "dist": float(c.dist),
                        "pos": c.pos.copy(), "cup_geom": cup_geom})
        return out

    def _adapter_contacts(self) -> list[dict[str, Any]]:
        # body-only contacts (cup_collision) — handle contacts are tracked separately and never count
        # toward a stable grasp.
        return [c for c in self._cup_contacts() if c.get("cup_geom") == "cup_collision" and (c["body"].startswith("adapter") or "adapter_" in c["geom"])]

    def _handle_contacts(self) -> list[dict[str, Any]]:
        return [c for c in self._cup_contacts() if str(c.get("cup_geom", "")).startswith("cup_handle_")]

    def _blocker_contacts(self) -> list[dict[str, Any]]:
        m, d = self.model, self.data
        out = []
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            names = {m.geom(g1).name, m.geom(g2).name}
            if "p3_blocker" not in names:
                continue
            b1 = m.body(int(m.geom_bodyid[g1])).name
            b2 = m.body(int(m.geom_bodyid[g2])).name
            other = b2 if b1 == "world" else b1
            F = np.zeros(6)
            mujoco.mj_contactForce(m, d, i, F)
            out.append({"body": other, "geom": "p3_blocker", "normal": float(F[0]), "dist": float(c.dist)})
        return out

    def _cup_speed(self) -> float:
        d = self.data
        return float(np.linalg.norm(d.qvel[self.CUP_D:self.CUP_D + 3]))

    def _arm_vel_max(self) -> float:
        d = self.data
        return float(np.max(np.abs(d.qvel[self.DADR]))) if len(self.DADR) else 0.0

    def _adapter_pose(self) -> tuple[np.ndarray, np.ndarray]:
        d = self.data
        return d.xpos[self.BASE].copy(), d.xmat[self.BASE].reshape(3, 3).copy()

    def _gt(self) -> dict[str, Any]:
        d = self.data
        q = d.xquat[self.CUP_BID].copy()
        R = _mat_from_quat(q)
        yaw = math.atan2(R[1, 0], R[0, 0])
        handle_applicable = bool(self.cup_meta.get("handle", False))
        handle_dir = wrap_angle(yaw - math.pi / 2.0)  # visual handle is local -y
        tp = d.mocap_pos[self.TARGET_MOCAP].copy()
        return {"cup": {"x": float(d.xpos[self.CUP_BID][0]), "y": float(d.xpos[self.CUP_BID][1]),
                        "z": float(d.xpos[self.CUP_BID][2]), "yaw_deg": math.degrees(handle_dir) if handle_applicable else None,
                        "body_yaw_deg": math.degrees(yaw), "handle_angle_deg": math.degrees(handle_dir) if handle_applicable else None,
                        "handle_applicable": handle_applicable, "cup_type": self.cup_type},
                "target": {"x": float(tp[0]), "y": float(tp[1])},
                "obstacle": {"x": self._obstacle_data["x"], "y": self._obstacle_data["y"], "top_z": self._obstacle_data["top_z"]}}

    # ------------------------------------------------------------------ rendering/perception
    def _ensure_renderer(self) -> None:
        if self._renderer is None:
            cam = self._cam_params
            self._renderer = mujoco.Renderer(self.model, height=int(cam["height"]), width=int(cam["width"]))

    def _render_rgb_depth(self) -> tuple[np.ndarray, np.ndarray, float]:
        self._ensure_renderer()
        r = self._renderer
        r.update_scene(self.data, camera=self.CAM_ID)
        rgb = r.render().copy()
        r.enable_depth_rendering()
        depth = r.render().copy()
        r.disable_depth_rendering()
        return rgb, depth, 0.0

    def _observe(self, stage: str) -> dict[str, Any]:
        t0 = time.perf_counter()
        mujoco.mj_forward(self.model, self.data)
        rgb, depth, _ = self._render_rgb_depth()
        t_render = time.perf_counter()
        # perception_brief fault: the first observation is a black/uninformative frame (sensor dropout),
        # the retry (after FAILURE_CLASSIFICATION / ROBOT_SAFE_STATE) sees the normal scene again.
        if self._fault == "perception_brief" and not self._fault_fired and self._recovery_attempts == 0:
            self._fault_fired = True
            rgb = np.zeros_like(rgb)
            depth = np.full_like(depth, 3.0)
        # deterministic visual noise (optional, seeded per trial)
        if self._noise_level > 0.0:
            rgb = np.clip(rgb.astype(np.float32) + self._noise_rng.normal(0, 5.0 * self._noise_level, rgb.shape), 0, 255).astype(np.uint8)
            depth = np.maximum(0.15, depth + self._noise_rng.normal(0, 0.0012 * self._noise_level, depth.shape).astype(np.float32))
        cam_pos = self.data.cam_xpos[self.CAM_ID].copy()
        cam_R = self.data.cam_xmat[self.CAM_ID].reshape(3, 3).copy()
        pcfg = dict(self.cfg["perception"])
        inhand_hint = None
        if stage == "reestimate" and self._plan_data is not None:
            hv = self._plan_data["hover"]
            inhand_hint = {"xy": [float(hv[0]), float(hv[1])], "adapter_z": float(self.data.xpos[self.BASE][2]),
                           "handle_dir_rad": float(self._plan_data.get("yaw", 0.0)),
                           "adapter_xy": [float(self.data.xpos[self.BASE][0]), float(self.data.xpos[self.BASE][1])],
                           "grasp_z_offset": float(self.cup_meta.get("grasp_z_offset", 0.0206))}
        cup_hint = None
        if stage in ("verify", "recovery") and self._target_est is not None:
            cup_hint = [float(self._target_est[0]), float(self._target_est[1])]
        # table/GT passed only for validation; estimate() uses images + camera + nominal table plane config
        res, overlay, masks = p3_estimate(rgb, depth, cam_pos, cam_R, float(self._cam_params["fovy"]), pcfg, self.table_z,
                                         self.cup_meta, expect_cup=(stage != "reestimate"), stage=stage, inhand_hint=inhand_hint,
                                         cup_hint_xy=cup_hint)
        t_est = time.perf_counter()
        self._obs_seq += 1
        gt = self._gt()
        # evaluate perception against GT (NEVER used by controller)
        ev = {"cup_xy_err_mm": None, "cup_yaw_err_deg": None, "cup_z_err_mm": None,
              "target_xy_err_mm": None, "obstacle_xy_err_mm": None, "obstacle_top_err_mm": None,
              "cup_inhand_xy_err_mm": None, "cup_inhand_z_err_mm": None}
        if res.cup:
            ev["cup_xy_err_mm"] = round(float(math.hypot(res.cup["x"] - gt["cup"]["x"], res.cup["y"] - gt["cup"]["y"]) * 1000.0), 2)
            ev["cup_z_err_mm"] = round(float((res.cup["z_center"] - gt["cup"]["z"]) * 1000.0), 2)
            if res.cup["yaw_deg"] is not None and gt["cup"]["handle_angle_deg"] is not None:
                ev["cup_yaw_err_deg"] = round(float(math.degrees(wrap_angle(math.radians(res.cup["yaw_deg"] - gt["cup"]["handle_angle_deg"])))), 2)
        if res.cup_inhand:
            ev["cup_inhand_xy_err_mm"] = round(float(math.hypot(res.cup_inhand["x"] - gt["cup"]["x"], res.cup_inhand["y"] - gt["cup"]["y"]) * 1000.0), 2)
            ev["cup_inhand_z_err_mm"] = round(float((res.cup_inhand["z_center"] - gt["cup"]["z"]) * 1000.0), 2)
        if res.target:
            ev["target_xy_err_mm"] = round(float(math.hypot(res.target["x"] - gt["target"]["x"], res.target["y"] - gt["target"]["y"]) * 1000.0), 2)
        if res.obstacle:
            ev["obstacle_xy_err_mm"] = round(float(math.hypot(res.obstacle["x"] - gt["obstacle"]["x"], res.obstacle["y"] - gt["obstacle"]["y"]) * 1000.0), 2)
            ev["obstacle_top_err_mm"] = round(float((res.obstacle["z_top"] - gt["obstacle"]["top_z"]) * 1000.0), 2)
        d = {"stage": stage, "ok": res.ok, "cup": res.cup, "target": res.target, "obstacle": res.obstacle, "cup_inhand": res.cup_inhand,
             "table": res.table, "errors": res.errors, "eval": ev,
             "timing_ms": {"render": round((t_render - t0) * 1000.0, 2), "estimate": round((t_est - t_render) * 1000.0, 2),
                           "handle": round(float(res.timing_ms.get("handle_ms", 0.0)), 2), "total": round((t_est - t0) * 1000.0, 2)},
             "seq": self._obs_seq, "gt": gt}
        # encode images
        ok_rgb, buf_rgb = cv2.imencode(".png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        ok_ov, buf_ov = cv2.imencode(".png", cv2.cvtColor(overlay, cv2.COLOR_RGB2BGR))
        if ok_rgb:
            self.latest_rgb_png = buf_rgb.tobytes()
        if ok_ov:
            self.latest_overlay_png = buf_ov.tobytes()
        if self.save_observations and self.evidence_dir is not None:
            self.evidence_dir.mkdir(parents=True, exist_ok=True)
            tag = f"trial{self._trial_serial:02d}_{stage}"
            (self.evidence_dir / f"{tag}_rgb.png").write_bytes(self.latest_rgb_png or b"")
            (self.evidence_dir / f"{tag}_overlay.png").write_bytes(self.latest_overlay_png or b"")
            (self.evidence_dir / f"{tag}_perception.json").write_text(json.dumps(d, indent=2), encoding="utf-8")
        self.last_observation = d
        self._perception[stage] = d
        return d

    # ------------------------------------------------------------------ reset
    def reset(self, cup_key: str = "S0", target_key: str = "T0", yaw_deg: float | None = None,
              gripper_init: float | None = None, cup_friction: float | None = None, cup_mass: float | None = None,
              cup_xy: list[float] | None = None, target_xy: list[float] | None = None,
              fault: str | None = None, obstacle: bool = True, settle: bool = True,
              cup_type: str | None = None, noise_level: float = 0.0, recovery: bool = False) -> dict[str, Any]:
        if cup_type is not None and cup_type != self.cup_type:
            self.rebuild_for_cup(cup_type)
        m, d = self.model, self.data
        p2 = self.cfg
        ctrl = p2["control"]
        cupc = self.cup_meta
        if yaw_deg is None:
            yaw_deg = 0.0
        if gripper_init is None:
            gripper_init = float(ctrl["jaw_open"])
        self._fault = fault
        handle_ok = bool(cupc.get("handle", False))
        self._trial_setup = {"cup_key": cup_key, "target_key": target_key, "cup_type": self.cup_type,
                             "yaw_deg": float(yaw_deg), "handle_dir_deg": float(yaw_deg) if handle_ok else None,
                             "noise_level": float(noise_level), "recovery": bool(recovery),
                             "gripper_init": float(gripper_init),
                             "cup_friction": float(cupc["friction"] if cup_friction is None else cup_friction),
                             "cup_mass": float(cupc["mass"] if cup_mass is None else cup_mass),
                             "fault": fault}
        for jk, jid in self.JAW_JIDS.items():
            m.jnt_range[jid] = self.JAW_RANGE0[jk]
        xy = list(cup_xy) if cup_xy is not None else list(p2["positions_mj"].get(cup_key, p2["positions_mj"]["S0"]))
        if fault == "perception_no_cup":
            xy = [1.35, -0.55]
        txy = list(target_xy) if target_xy is not None else list(p2["targets_mj"].get(target_key, p2["targets_mj"]["T0"]))
        if fault == "perception_no_target":
            txy = [1.35, -0.55]
        if fault == "unreachable_target" and target_xy is None:
            txy = [0.95, -0.42]
        self.cup_start = np.array([xy[0], xy[1], self.table_z + float(cupc["half_height"])])
        self._trial_setup["cup_gt_xy"] = [float(xy[0]), float(xy[1])]
        # The visual handle is local -y.  We command the adapter yaw to the *handle direction*;
        # at reset the cup body is rotated so its handle points along yaw_deg (handle_dir + 90 deg body yaw).
        self.handle_dir = math.radians(float(yaw_deg)) if handle_ok else 0.0
        self.cup_yaw = (self.handle_dir + math.pi / 2.0) if handle_ok else 0.0
        self._noise_level = float(noise_level)
        self._noise_rng = np.random.default_rng(20261223 + (int(cup_key[1:]) if cup_key[1:].isdigit() else 0) * 17 + int(round(float(yaw_deg) * 10)) + (0 if self.cup_type == "mug" else (100 if self.cup_type == "espresso" else 200)))
        self.target_xy = np.array([txy[0], txy[1]], dtype=float)
        self.target_id = target_key if target_xy is None else "custom"
        self.obstacle_present = bool(obstacle)
        d.qpos[:] = self.HOME_QPOS
        d.ctrl[:] = self.HOME_CTRL
        d.qfrc_applied[:] = 0.0
        d.xfrc_applied[:] = 0.0
        d.qvel[:] = 0.0
        d.time = 0.0
        d.qpos[self.QADR] = self.q_safe
        d.ctrl[self.RA] = self.q_safe
        d.qpos[self.JAW_Q["pos"]] = float(gripper_init)
        d.qpos[self.JAW_Q["neg"]] = -float(gripper_init)
        self._jaw_cmd(float(gripper_init))
        # cup pose/yaw
        Rz = _yaw_R(self.cup_yaw)
        q = _quat_from_R(Rz)
        d.qpos[self.CUP_Q:self.CUP_Q + 7] = [*self.cup_start, *q]
        # target mocap
        d.mocap_pos[self.TARGET_MOCAP] = [txy[0], txy[1], self.table_z]
        d.mocap_quat[self.TARGET_MOCAP] = [1, 0, 0, 0]
        # obstacle collision/visual toggle (keep geom; for no-obstacle variant disable collision by moving far below)
        ob_geom = int(m.geom("p2_obstacle").id)
        if self.obstacle_present:
            m.geom_pos[ob_geom] = [p2["obstacle"]["pos_mj"][0], p2["obstacle"]["pos_mj"][1], self.table_z + p2["obstacle"]["half_mj"][2]]
            m.geom_contype[ob_geom] = 1; m.geom_conaffinity[ob_geom] = 1
        else:
            m.geom_pos[ob_geom] = [0.0, 0.0, -2.0]
            m.geom_contype[ob_geom] = 0; m.geom_conaffinity[ob_geom] = 0
        # cup physical variants
        m.body_mass[self.CUP_BID] = float(self._trial_setup["cup_mass"])
        m.body_inertia[self.CUP_BID] = self._cup_inertia0 * (float(self._trial_setup["cup_mass"]) / self._cup_mass0)
        m.geom_friction[self.CUP_GEOM] = [float(self._trial_setup["cup_friction"]), 0.02, 0.02]
        m.geom_friction[self.CUP_TABLE_GEOM] = [float(self._trial_setup["cup_friction"]), 0.02, 0.02]
        for g in self.HANDLE_GEOMS:
            m.geom_friction[g] = [min(1.0, float(self._trial_setup["cup_friction"])), 0.02, 0.02]
        # fault-injection blocker starts parked/disconnected; contact_abnormal disturbance cleared
        m.geom_pos[self.BLOCKER_GEOM] = [0.0, 0.0, -2.0]
        m.geom_contype[self.BLOCKER_GEOM] = 0
        m.geom_conaffinity[self.BLOCKER_GEOM] = 0
        d.xfrc_applied[:] = 0.0
        mujoco.mj_forward(m, d)
        # P3.1: independent-trial reset — clear the solver warm-start so a trial's contact dynamics
        # cannot depend on the previous trial's solver history (observed as sequence-dependent
        # espresso T2 release instability; standalone trials were stable).
        d.qacc_warmstart[:] = 0.0
        # ---- physics-state stability check (no fixed wait) ----
        st = p2["stability"]
        prev_p = d.xpos[self.BASE].copy()
        stable_n = 0
        need = max(1, int(float(st["hold_s"]) / self.dt))
        maxsteps = int(float(st["timeout_s"]) / self.dt)
        settle_t = 0.0
        stable = False
        if settle:
            for i in range(maxsteps):
                self._jaw_cmd(float(gripper_init))
                self._phys_step()
                if i % 4 == 3:
                    p = d.xpos[self.BASE].copy()
                    ad_speed = float(np.linalg.norm(p - prev_p) / (4 * self.dt))
                    prev_p = p
                    all_qvel = float(np.max(np.abs(d.qvel[np.concatenate([self.DADR, self.TORSO_D])])))
                    if (all_qvel < float(st["arm_vel_tol"]) and ad_speed < float(st["adapter_speed_tol"])
                            and self._cup_speed() < float(st["cup_speed_tol"])):
                        stable_n += 4
                    else:
                        stable_n = 0
                    if stable_n >= need:
                        stable = True
                        settle_t = (i + 1) * self.dt
                        break
            else:
                settle_t = maxsteps * self.dt
        self.cup_start = d.xpos[self.CUP_BID].copy()
        self._trial_setup["cup_gt_xy"] = [round(float(self.cup_start[0]), 5), round(float(self.cup_start[1]), 5)]
        self.reset_info = {"settle_s": round(settle_t, 3), "stable": bool(stable), "steps": int(round(settle_t / self.dt)),
                           "hold_s": float(st["hold_s"]), "arm_vel_tol": float(st["arm_vel_tol"]),
                           "adapter_speed_tol": float(st["adapter_speed_tol"]), "cup_speed_tol": float(st["cup_speed_tol"]),
                           "final_arm_vel": round(self._arm_vel_max(), 5), "final_cup_speed": round(self._cup_speed(), 5)}
        # task/controller state
        self.debug = False
        self._phase = "IDLE"
        self._task: dict[str, Any] = {"phase": "IDLE", "active": False, "done": False, "success": False, "failed": False,
                                      "fail_reason": None, "flags": {"perception": False, "grasp": False, "lift": False,
                                                                     "transport": False, "place": False, "recovery": False},
                                      "trial_id": None, "events": [], "fault": fault}
        self._task_t0 = float(d.time)
        self._phase_t0 = float(d.time)
        self._events: list[dict[str, Any]] = []
        self._manual_jaw = float(gripper_init)
        self._q_cmd = self.q_safe.copy()
        self._jaw_target = float(gripper_init)
        self._jaw_from = float(gripper_init)
        self._jaw_t0 = float(d.time)
        self._jaw_ms = 0.0
        self._path: list[tuple[np.ndarray, float]] = []
        self._path_q: list[np.ndarray] = []
        self._path_from_q = self.q_safe.copy()
        self._reest_fail_reason = "PERCEPTION_FAILED"
        self._path_t0 = float(d.time)
        self._path_from_pos = d.xpos[self.BASE].copy()
        self._path_from_R = d.xmat[self.BASE].reshape(3, 3).copy()
        self._path_R = np.eye(3)
        self._move_to: np.ndarray | None = None
        self._last_q_cmd = self._q_cmd.copy()
        self._contact_state = "NO_CONTACT"
        self._contact_first_t: float | None = None
        self._stable_since: float | None = None
        self._slip_events = 0
        self._drop_events = 0
        self._fault_fired = False
        self._lifted_once = False
        self._grasp_ref_offset: np.ndarray | None = None
        self._slip_since: float | None = None
        self._slip_active = False
        self._tighten_attempts = 0
        self._last_tighten_t = -1.0
        self._slip_since: float | None = None
        self._slip_active = False
        self._tighten_attempts = 0
        self._jaw_close_cmd = float(cupc.get("jaw_close", ctrl["jaw_close"]))
        self._perception: dict[str, Any] = {"initial": None, "reestimate": None, "verify": None, "recovery": None}
        self._perception_eval: dict[str, Any] = {}
        self._recovery_attempts = 0
        self._recovery_enabled = bool(recovery)
        self._recovery: dict[str, Any] | None = None
        self._recovery_verify_pending = False
        self._wrong_yaw = False
        self._inhand_offset: np.ndarray | None = None
        self._place_adjustments = 0
        self._place_lower_steps = 0
        self._place_relief_started = False
        self._allow_adjust = True
        self._verify_obs_done = False
        self._disturb_until = -1.0
        self._disturb_force = np.zeros(3)
        self._blocker_active = False
        self._fault_triggered = False
        self._recovery_plan_error = None
        self._place_extra_offset = np.array([float(self.cfg.get("p3_1", {}).get("place_failed_offset_m", 0.07)), 0.0]) if (self._fault == "place_failed" and self._recovery_attempts == 0) else np.zeros(2)
        self._metrics = {
            "perception_ok": False, "perception_errors": [], "perception_ms": 0.0,
            "cup_xy_err_mm": None, "cup_yaw_err_deg": None, "cup_z_err_mm": None,
            "target_xy_err_mm": None, "target_xy_err_final_mm": None, "target_reestimated": False,
            "obstacle_xy_err_mm": None, "obstacle_top_err_mm": None, "obstacle_detected": False,
            "obstacle_near_path": False, "obstacle_clearance_m": None, "transport_z": None,
            "reset_settle_s": round(settle_t, 3), "reset_stable": bool(stable),
            "max_pos_err_mm": 0.0, "mean_pos_err_mm": 0.0, "max_rot_err_deg": 0.0,
            "pos_err_sum_mm": 0.0, "pos_err_n": 0,
            "max_joint_step_rad": 0.0, "max_joint_speed": 0.0, "joint_limit_hits": 0,
            "grasp_contacts": 0, "lift_contacts": 0, "transport_contacts": 0, "place_contacts": 0,
            "min_carry_contacts": 0, "max_contact_force_N": 0.0, "slip_events": 0, "drop_events": 0,
            "contact_states": [], "contact_state_final": "NO_CONTACT",
            "cup_xy_err_mm_final": None, "cup_z_err_mm_final": None, "cup_speed_final": None,
            "cup_on_target_pad": False, "cup_supported": False, "grasp_displacement_mm": None,
            "cup_z_lift": None, "cup_z_transport": None, "cup_z_place": None, "max_cup_z": float(self.cup_start[2]),
            "task_time_s": 0.0, "phase_timeline": [], "gt_debug": None, "perception_stage": None,
            "fault_events": [],
            "cup_type": self.cup_type, "handle_applicable": bool(cupc.get("handle", False)),
            "handle_dir_deg_gt": float(self._trial_setup["handle_dir_deg"]) if cupc.get("handle", False) else None,
            "handle_pixels": None, "yaw_cmd_deg": None, "yaw_actual_deg": None, "yaw_err_deg": None,
            "yaw_response_deg": None,
            "initial_yaw_cmd_deg": None, "initial_yaw_actual_deg": None, "initial_yaw_err_deg": None,
            "initial_yaw_response_deg": None,
            "ik_precheck_ok": None, "ik_precheck_attempts": 0, "fallback_used": False, "fallback_label": None,
            "ik_unreachable": False, "ik_alt_realigned_yaw": False, "ik_attempts": [],
            "safe_state_ok": None, "control_stable": None, "reachability_ok": None,
            "recovery_flow": None, "slip_detected_t": None, "numeric_guard_triggered": False,
            "grip_drift_max_mm": 0.0, "grip_stability_tighten": 0, "grip_stability_checks": 0,
            "place_accept_used": False, "place_verify_tol_mm": None, "place_accept_mm": None,
            "inhand_fallback": False, "recovery_reobserved_pixels": None, "recovery_reachability_attempts": None,
            "cup_inhand_xy_err_mm": None, "cup_inhand_used": False, "inhand_offset_mm": None,
            "place_error_verify_mm": None, "place_adjustments": 0, "place_mode": "inhand_feedback",
            "recovery_enabled": bool(recovery), "recovery_attempts": 0, "recovered": False,
            "recovery_success": None, "recovery_failure_reason": None, "recovery_steps": [], "recovery_ms": 0.0,
            "fault_triggered": False, "collision_count": 0, "contact_abnormal_count": 0,
            "handle_contacts": 0, "blocker_contacts": 0, "final_handle_contacts": 0,
        }
        self._endpoint_trace: list[dict[str, Any]] = []
        self._trace_last_t = -1.0
        self._obs_initial_done = False
        self._plan_data = None
        self._target_est = None
        return self.reset_info

    # ------------------------------------------------------------------ task / commands
    def start_task(self, fault: str | None = None, recovery: bool | None = None, allow_adjust: bool = True) -> dict[str, Any]:
        if self._task["active"]:
            return {"ok": False, "error": "task already running"}
        if self._phase != "IDLE":
            return {"ok": False, "error": f"reset required (phase={self._phase})"}
        self._trial_serial += 1
        if fault is not None:
            self._fault = fault
            self._trial_setup["fault"] = fault
        if recovery is not None:
            self._recovery_enabled = bool(recovery)
            self._trial_setup["recovery"] = bool(recovery)
        self._allow_adjust = bool(allow_adjust)
        self._task_t0 = float(self.data.time)
        self._phase_t0 = float(self.data.time)
        self._task.update({"active": True, "done": False, "success": False, "failed": False, "fail_reason": None,
                           "trial_id": self._trial_serial, "fault": self._fault,
                           "flags": {"perception": False, "grasp": False, "lift": False, "transport": False, "place": False, "recovery": False}})
        self._jaw_close_cmd = float(self.cup_meta.get("jaw_close", self.cfg["control"]["jaw_close"]))
        self._obs_initial_done = False
        self._plan_data = None
        self._target_est = None
        self._prev_adapter = None
        self._fault_fired = False
        self._fault_triggered = False
        self._wrong_yaw = self._fault == "collision"
        if self._wrong_yaw or (self._fault == "place_failed" and self._recovery_attempts == 0):
            self._fault_triggered = True
            self._metrics["fault_triggered"] = True
        self._inhand_offset = None
        # P3.1: actually inject the place_failed fault when it is requested at start (P3.0 only set
        # this offset in reset(); with start-time injection it silently relied on natural >14 mm
        # errors, which P3.1's more accurate placement no longer produces).
        self._place_extra_offset = np.array([float(self.cfg.get("p3_1", {}).get("place_failed_offset_m", 0.07)), 0.0]) if (self._fault == "place_failed" and self._recovery_attempts == 0) else np.zeros(2)
        self._place_adjustments = 0
        self._place_lower_steps = 0
        self._place_relief_started = False
        self._verify_obs_done = False
        self._disturb_until = -1.0
        self._disturb_force = np.zeros(3)
        self._blocker_active = False
        self._recovery = None
        self._recovery_verify_pending = False
        self._verify_obs_done = False
        self._perception = {"initial": None, "reestimate": None, "verify": None, "recovery": None}
        self._start_jaw(float(self.cfg["control"]["jaw_open"]), 0.0)
        self._q_cmd = self.data.qpos[self.QADR].copy()
        self._enter_phase("SCENE_OBSERVATION")
        return {"ok": True, "phase": self._phase, "trial_id": self._trial_serial}

    def abort_task(self) -> dict[str, Any]:
        if not self._task["active"]:
            return {"ok": False, "error": "no active task"}
        self._fail("ABORTED")
        return {"ok": True, "phase": self._phase}

    def set_debug(self, on: bool) -> dict[str, Any]:
        self.debug = bool(on)
        return {"ok": True, "debug": self.debug}

    def set_target(self, x: float | None = None, y: float | None = None, target_key: str | None = None) -> dict[str, Any]:
        if self._task["active"]:
            return {"ok": False, "error": "target can only be changed while idle"}
        if target_key is not None and target_key in self.cfg["targets_mj"]:
            txy = self.cfg["targets_mj"][target_key][:2]
            self.target_id = target_key
        elif x is not None and y is not None:
            if not (-0.2 <= x <= 1.45 and -1.4 <= y <= 0.2):
                return {"ok": False, "error": "target outside table"}
            txy = [float(x), float(y)]
            self.target_id = "custom"
        else:
            return {"ok": False, "error": "target_key or x,y required"}
        self.target_xy = np.array(txy, dtype=float)
        self.data.mocap_pos[self.TARGET_MOCAP] = [txy[0], txy[1], self.table_z]
        mujoco.mj_forward(self.model, self.data)
        return {"ok": True, "target_xy": [float(txy[0]), float(txy[1])], "target_id": self.target_id}

    def manual_jaw(self, open_: bool) -> dict[str, Any]:
        if self._task["active"]:
            return {"ok": False, "error": "gripper test is only available while idle"}
        self._manual_jaw = float(self.cfg["control"]["jaw_open"]) if open_ else float(self.cfg["control"]["jaw_close"])
        self._jaw_cmd(self._manual_jaw)
        return {"ok": True, "jaw_target": self._manual_jaw}

    # ------------------------------------------------------------------ state machine helpers
    def _event(self, phase: str, extra: dict[str, Any] | None = None) -> None:
        d = self.data
        rec = {"phase": phase, "t_sim": round(float(d.time), 3), "t_task": round(float(d.time - self._task_t0), 3),
               "cup_xy": [round(float(d.xpos[self.CUP_BID][0]), 4), round(float(d.xpos[self.CUP_BID][1]), 4)],
               "cup_z": round(float(d.xpos[self.CUP_BID][2]), 4), "contact_state": self._contact_state,
               "adapter_contacts": len(self._adapter_contacts()),
               "target": [round(float(self.target_xy[0]), 4), round(float(self.target_xy[1]), 4)]}
        if extra:
            rec.update(extra)
        if phase.startswith("FAULT"):
            self._metrics.setdefault("fault_events", []).append(dict(rec))
        self._events.append(rec)
        self._metrics["phase_timeline"] = [dict(e) for e in self._events]
        self._task["events"] = [dict(e) for e in self._events][-50:]

    def _enter_phase(self, phase: str) -> None:
        self._phase = phase
        self._task["phase"] = phase
        self._phase_t0 = float(self.data.time)
        self._event(phase)

    def _begin_recovery(self, reason: str, kind: str = "recovery", count_attempt: bool = True) -> None:
        """Failure -> classification -> safe state -> re-observe -> replan -> regrasp -> verify."""
        d = self.data
        cls = {"COLLISION": "HANDLE_COLLISION", "GRASP_FAILED": "GRASP_FAILURE", "OBJECT_DROPPED": "OBJECT_LOST",
               "SLIPPING": "SLIP", "CONTACT_ABNORMAL": "CONTACT_ABNORMAL", "TIMEOUT": "CONTROL_TIMEOUT",
               "PLACE_FAILED": "PLACEMENT_ERROR", "PERCEPTION_FAILED": "PERCEPTION_LOSS"}.get(reason, reason)
        prev = self._recovery
        if count_attempt:
            self._recovery_attempts += 1
        self._fault_triggered = True
        self._verify_obs_done = False
        self._place_lower_steps = 0
        self._place_relief_started = False
        self._metrics["fault_triggered"] = True
        orig_failure = reason if (prev is None or count_attempt) else prev.get("original_failure", reason)
        orig_cls = cls if (prev is None or count_attempt) else prev.get("classification", cls)
        prev_exec = [] if (prev is None or count_attempt) else list(prev.get("executed", []))
        self._recovery = {"attempt": self._recovery_attempts, "kind": kind, "original_failure": orig_failure,
                          "classification": orig_cls, "fault": self._fault, "started_s": round(float(d.time), 3) if (prev is None or count_attempt) else prev.get("started_s", round(float(d.time), 3)),
                          "steps": ["FAILURE_CLASSIFICATION", "ROBOT_SAFE_STATE", "OBJECT_STATE_REESTIMATION",
                                    "RECOVERY_PLANNING", "REGRASP_OR_REPLAN", "RECOVERY_VERIFY", "RESUME_OR_ABORT"],
                          "executed": prev_exec + ["FAILURE_CLASSIFICATION"], "success": None, "failure_reason": None,
                          "cup_type": self.cup_type, "flow": "generic_v1", "safe_state_ok": None, "control_stable": None,
                          "reachability_ok": None, "reobserved_cup": None}
        self._metrics["recovery_flow"] = "generic_v1"
        is_adjust = (kind == "place_adjustment") or (not count_attempt)
        if is_adjust:
            self._place_adjustments += 1
            self._metrics["place_adjustments"] = self._place_adjustments
        if reason == "PLACE_FAILED":
            v = self._perception.get("verify") or {}
            cup_v = v.get("cup"); tgt_est = self._target_est
            if cup_v is not None and tgt_est is not None:
                corr = np.array([float(tgt_est[0]) - float(cup_v["x"]), float(tgt_est[1]) - float(cup_v["y"])])
                self._place_extra_offset = self._place_extra_offset + corr
                self._recovery["place_correction_mm"] = [round(corr[0] * 1000, 2), round(corr[1] * 1000, 2)]
        if not is_adjust:
            self._metrics["recovery_attempts"] = self._recovery_attempts
        # disable further fault injection for the retry; return the arm to a safe, jaws-open state
        self._wrong_yaw = False
        self._disturb_until = -1.0
        d.xfrc_applied[:] = 0.0
        self._contact_state = "NO_CONTACT"
        self._contact_first_t = None
        self._stable_since = None
        self._grasp_ref_offset = None
        self._lifted_once = False
        self._slip_since = None
        self._slip_since = None
        if self._fault == "gripper_blocked":
            m = self.model
            m.geom_pos[self.BLOCKER_GEOM] = [0.0, 0.0, -2.0]
            m.geom_contype[self.BLOCKER_GEOM] = 0
            m.geom_conaffinity[self.BLOCKER_GEOM] = 0
            self._blocker_active = False
            for jk, jid in self.JAW_JIDS.items():
                m.jnt_range[jid] = self.JAW_RANGE0[jk]
        self._task.update({"active": True, "done": False, "success": False, "failed": False, "fail_reason": None,
                           "recovery": self._recovery, "recovered": False, "flags": {"perception": False, "grasp": False,
                           "lift": False, "transport": False, "place": False, "recovery": True}})
        self._start_path([(self._safe_pos, 1.2)], np.eye(3), [self.q_safe])
        self._start_jaw(float(self.cfg["control"]["jaw_open"]), 250.0)
        self._enter_phase("FAILURE_CLASSIFICATION")
        self._event("RECOVERY_START", {"original_failure": reason, "classification": cls, "kind": kind, "attempt": self._recovery_attempts})

    def _finite_state(self) -> tuple[bool, str]:
        d = self.data
        for nm, arr in (("qpos", d.qpos), ("qvel", d.qvel), ("qacc", d.qacc)):
            if not np.all(np.isfinite(arr)):
                return False, f"non-finite {nm}"
        q = d.qpos[self.QADR]
        lo, hi = self.model.jnt_range[self.RJ, 0], self.model.jnt_range[self.RJ, 1]
        if np.any(q < lo - 0.02) or np.any(q > hi + 0.02):
            return False, "arm joint outside limit"
        jv = float(np.max(np.abs(d.qvel[self.DADR]))) if len(self.DADR) else 0.0
        if jv > 6.0:
            return False, f"arm joint speed {jv:.2f} rad/s too high"
        return True, "ok"

    def _grip_stability_check(self) -> bool:
        """P3.1: post-grasp stability check (contact count + drift from grasp reference).  If the cup
        starts creeping in the pads, tighten in small steps; if drift is large, declare slip and let
        the slip-safe recovery flow handle it.  Returns True if a failure was raised."""
        if self._grasp_ref_offset is None or not self._lifted_once:
            return False
        d = self.data
        cs = self._adapter_contacts()
        self._metrics["grip_stability_checks"] = int(self._metrics.get("grip_stability_checks", 0)) + 1
        off = d.xpos[self.CUP_BID] - d.xpos[self.BASE]
        drift = float(np.linalg.norm(off - self._grasp_ref_offset))
        self._metrics["grip_drift_max_mm"] = round(max(float(self._metrics.get("grip_drift_max_mm", 0.0)), drift * 1000.0), 2)
        if len(cs) < 2:
            return False
        if drift > float(self.cfg.get("p3_1", {}).get("grip_drift_fail_mm", 24.0)) / 1000.0:
            self._event("GRIP_DRIFT_FAIL", {"drift_mm": round(drift * 1000, 1)})
            self._fail("SLIPPING")
            return True
        if drift > float(self.cfg.get("p3_1", {}).get("grip_drift_tighten_mm", 12.0)) / 1000.0 and self._tighten_attempts < 2:
            jaw_min = float(self.cup_meta.get("jaw_min", self.cfg["control"]["jaw_min"]))
            if self._jaw_close_cmd > jaw_min + 1e-6:
                self._tighten_attempts += 1
                self._jaw_close_cmd = max(jaw_min, self._jaw_close_cmd - 0.002)
                self._start_jaw(self._jaw_close_cmd, 160.0)
                self._metrics["grip_stability_tighten"] = int(self._metrics.get("grip_stability_tighten", 0)) + 1
                self._event("GRIP_STABILITY_TIGHTEN", {"drift_mm": round(drift * 1000, 1), "jaw_close": round(self._jaw_close_cmd, 4)})
        return False

    def _begin_slip_recovery(self, reason: str) -> None:
        """P3.1 slip-safe recovery:
        SLIP_DETECTED → STOP_ACTIVE_MANIPULATION → SAFE_STATE_CHECK → CONTROL_STABILIZATION →
        OBJECT_REOBSERVATION → REACHABILITY_CHECK → RECOVERY_PLANNING → REGRASP →
        RECOVERY_VERIFICATION → RESUME_OR_ABORT.
        On slip: hold the arm where it is, open jaws, let the cup fall clear, then move to the safe
        pose slowly (2.4-2.6 s) in joint space — never continue the transport trajectory."""
        d = self.data
        self._recovery_attempts += 1
        self._fault_triggered = True
        self._verify_obs_done = False
        self._place_lower_steps = 0
        self._place_relief_started = False
        self._metrics["fault_triggered"] = True
        cls = "SLIP" if reason == "SLIPPING" else ("CONTACT_ABNORMAL" if reason == "CONTACT_ABNORMAL" else "OBJECT_LOST")
        self._recovery = {"attempt": self._recovery_attempts, "kind": "recovery", "flow": "slip_safe_v2",
                          "original_failure": reason, "classification": cls, "fault": self._fault,
                          "started_s": round(float(d.time), 3), "cup_type": self.cup_type,
                          "steps": ["SLIP_DETECTED", "STOP_ACTIVE_MANIPULATION", "SAFE_STATE_CHECK", "CONTROL_STABILIZATION",
                                    "OBJECT_REOBSERVATION", "REACHABILITY_CHECK", "RECOVERY_PLANNING", "REGRASP",
                                    "RECOVERY_VERIFICATION", "RESUME_OR_ABORT"],
                          "executed": ["SLIP_DETECTED", "STOP_ACTIVE_MANIPULATION"], "success": None, "failure_reason": None,
                          "safe_state_ok": None, "control_stable": None, "reachability_ok": None, "reobserved_cup": None}
        self._metrics["recovery_attempts"] = self._recovery_attempts
        self._metrics["recovery_flow"] = "slip_safe_v2"
        self._metrics["slip_detected_t"] = round(float(d.time - self._task_t0), 3)
        # STOP ACTIVE MANIPULATION: stop the transport trajectory.  Open the jaws and withdraw the
        # pads straight UP by 14 cm (same orientation, 0.65 s) so the falling cup cannot re-contact a
        # pad / handle while it drops.  This is a safety withdrawal, not continuing the transport.
        cur_pos = d.xpos[self.BASE].copy(); cur_R = d.xmat[self.BASE].reshape(3, 3).copy()
        cur_q = d.qpos[self.QADR].copy()
        up_pos = cur_pos + np.array([0.0, 0.0, 0.14])
        q_up, pe_up, re_up = self._ik_pose(up_pos, cur_R, cur_q, iters=280)
        lo_r, hi_r = self.model.jnt_range[self.RJ, 0], self.model.jnt_range[self.RJ, 1]
        up_ok = bool(np.all(np.isfinite(q_up)) and pe_up < 0.022 and re_up < 8.0
                     and float(min(np.min(q_up - lo_r), np.min(hi_r - q_up))) >= 0.005)
        self._path = [(up_pos if up_ok else cur_pos, 0.65 if up_ok else 0.12)]
        self._path_q = [q_up.copy() if up_ok else cur_q.copy()]
        self._path_from_q = cur_q.copy()
        self._path_R = cur_R.copy(); self._path_from_R = cur_R.copy()
        self._path_t0 = float(d.time); self._path_dur = 0.65 if up_ok else 0.12
        self._path_from_pos = cur_pos.copy()
        self._recovery["safe_retract_up"] = {"ok": up_ok, "delta_z_m": 0.14 if up_ok else 0.0,
                                             "ik_pos_err_mm": round(pe_up * 1000.0, 1), "ik_rot_err_deg": round(re_up, 2),
                                             "duration_s": 0.65 if up_ok else 0.12}
        self._start_jaw(float(self.cfg["control"]["jaw_open"]), 320.0)
        self._wrong_yaw = False
        self._disturb_until = -1.0
        d.xfrc_applied[:] = 0.0
        self._contact_state = "NO_CONTACT"
        self._contact_first_t = None; self._stable_since = None
        self._grasp_ref_offset = None; self._slip_since = None
        self._task.update({"active": True, "done": False, "success": False, "failed": False, "fail_reason": None,
                           "recovery": self._recovery, "recovered": False,
                           "flags": {"perception": False, "grasp": False, "lift": False, "transport": False, "place": False, "recovery": True}})
        self._enter_phase("SLIP_DETECTED")
        self._event("SLIP_DETECTED", {"original_failure": reason, "stop_adapter": [round(float(v), 4) for v in cur_pos]})

    def _after_step_slip_recovery(self, ph: str, elapsed: float, t: float, total: float) -> None:
        d = self.data
        rec = self._recovery or {}
        if total > 85.0:
            self._fail("TIMEOUT"); return
        if ph == "SLIP_DETECTED":
            if elapsed >= max(float(self.cfg.get("p3_1", {}).get("slip_hold_s", 0.25)), self._path_dur + 0.15):
                self._enter_phase("STOP_ACTIVE_MANIPULATION")
            return
        if ph == "STOP_ACTIVE_MANIPULATION":
            # wait for the cup to separate and fall/settle; catch any numeric divergence explicitly
            fin, why = self._finite_state()
            if not fin:
                self._metrics["numeric_guard_triggered"] = True
                self._fail("CONTROL_UNSTABLE"); return
            cup_speed = self._cup_speed()
            cup_z = float(d.xpos[self.CUP_BID][2])
            cup_clear = (len(self._cup_contacts()) == 0)
            settled = cup_speed < 0.035 or cup_z < self.table_z + float(self.cup_meta["half_height"]) + 0.015
            if (elapsed >= 0.35 and cup_clear and settled) or elapsed >= 1.15:
                rec["executed"].append("SAFE_STATE_CHECK")
                self._enter_phase("SAFE_STATE_CHECK")
            return
        if ph == "SAFE_STATE_CHECK":
            fin, why = self._finite_state()
            rec["safe_state_check"] = {"finite": bool(fin), "reason": why,
                                       "arm_joint_speed_max": round(self._arm_vel_max(), 4),
                                       "cup_speed": round(self._cup_speed(), 4),
                                       "cup_contacts": len(self._cup_contacts()), "t": round(float(d.time - self._task_t0), 3)}
            self._metrics["safe_state_ok"] = bool(fin)
            rec["safe_state_ok"] = bool(fin)
            if not fin:
                self._metrics["numeric_guard_triggered"] = True
                self._fail("CONTROL_UNSTABLE"); return
            # CONTROL_STABILIZATION: slow safe move from the stopped pose to the safe observation pose.
            rec["executed"].append("CONTROL_STABILIZATION")
            self._start_path([(self._safe_pos, float(self.cfg.get("p3_1", {}).get("safe_move_s", 2.6)))], np.eye(3), [self.q_safe])
            self._start_jaw(float(self.cfg["control"]["jaw_open"]), 120.0)
            self._enter_phase("CONTROL_STABILIZATION")
            return
        if ph == "CONTROL_STABILIZATION":
            fin, why = self._finite_state()
            if not fin:
                self._metrics["numeric_guard_triggered"] = True
                self._fail("CONTROL_UNSTABLE"); return
            if self._path_done() and elapsed >= self._path_dur + 0.35:
                rec["control_stable"] = True
                rec["stabilization"] = {"arm_joint_speed_max": round(self._arm_vel_max(), 4), "cup_speed": round(self._cup_speed(), 4),
                                        "adapter_speed": round(float(np.linalg.norm(d.qvel[self.BASE_D:self.BASE_D + 3])) if hasattr(self, "BASE_D") else 0.0, 4)}
                self._metrics["control_stable"] = True
                rec["executed"].append("OBJECT_REOBSERVATION")
                self._enter_phase("OBJECT_REOBSERVATION")
            return
        if ph == "OBJECT_REOBSERVATION":
            if not rec.get("reobserved_attempted") and elapsed >= 0.08:
                rec["reobserved_attempted"] = True
                obs = self._observe("recovery")
                cup_o = obs.get("cup"); tgt_o = obs.get("target")
                ws = self.cfg["control"]["recovery_workspace"]
                in_ws = bool(cup_o is not None and ws["x"][0] <= float(cup_o["x"]) <= ws["x"][1] and ws["y"][0] <= float(cup_o["y"]) <= ws["y"][1])
                table_ok_r = bool((obs.get("table") or {}).get("ok", False))
                ok = cup_o is not None and in_ws and table_ok_r
                rec["reobserved"] = {"ok": ok, "cup": cup_o, "target": tgt_o, "errors": obs.get("errors", []), "eval": obs.get("eval", {})}
                rec["reobserved_cup"] = None if cup_o is None else [round(float(cup_o["x"]), 4), round(float(cup_o["y"]), 4), round(float(cup_o["z_center"]), 4)]
                self._metrics["recovery_observed_cup"] = cup_o
                self._metrics["recovery_reobserved_pixels"] = None if cup_o is None else cup_o.get("pixels")
                if not ok:
                    rec["reobserve_ok"] = False
                    self._fail("RECOVERY_OBJECT_NOT_FOUND" if cup_o is None else "RECOVERY_OUT_OF_WORKSPACE")
                    return
                rec["reobserve_ok"] = True
                self.cup_start = np.array([float(cup_o["x"]), float(cup_o["y"]), float(cup_o["z_center"])])
                self._perception["initial"] = obs
                self._perception_eval = dict(obs.get("eval", {}))
                if tgt_o is not None:
                    self._target_est = np.array([float(tgt_o["x"]), float(tgt_o["y"])])
                self._task["flags"]["perception"] = True
                self._metrics.update({"perception_ok": True, "cup_xy_err_mm": obs["eval"].get("cup_xy_err_mm"),
                                      "cup_yaw_err_deg": obs["eval"].get("cup_yaw_err_deg"), "cup_z_err_mm": obs["eval"].get("cup_z_err_mm"),
                                      "target_xy_err_mm": obs["eval"].get("target_xy_err_mm")})
            if elapsed >= 0.22 and rec.get("reobserved_attempted"):
                rec["executed"].append("REACHABILITY_CHECK")
                self._enter_phase("REACHABILITY_CHECK")
            return
        if ph == "REACHABILITY_CHECK":
            if elapsed >= 0.08 and not rec.get("reachability_checked"):
                rec["reachability_checked"] = True
                ok, why = self._plan()
                rec["reachability_ok"] = bool(ok)
                rec["reachability_msg"] = why
                rec["ik_precheck_attempts"] = self._metrics.get("ik_precheck_attempts")
                rec["fallback_used"] = self._metrics.get("fallback_used")
                rec["fallback_label"] = self._metrics.get("fallback_label")
                self._metrics["reachability_ok"] = bool(ok)
                self._metrics["recovery_reachability_attempts"] = self._metrics.get("ik_precheck_attempts")
                if not ok:
                    self._fail("IK_FAILED")
                    return
                rec["executed"].append("RECOVERY_PLANNING")
                rec["executed"].append("REGRASP")
                rec["planned_cup"] = [round(float(self._plan_data["cup_est"][0]), 4), round(float(self._plan_data["cup_est"][1]), 4)]
                rec["yaw_cmd_deg"] = self._plan_data.get("yaw_cmd_deg")
                self._start_path([(self._plan_data["pre"], 2.6)], self._plan_data["R"], [self._plan_data["ikq"]["pre"]])
                self._enter_phase("RECOVERY_PLANNING")
            return
        if ph == "RECOVERY_PLANNING":
            if elapsed >= 0.10:
                self._enter_phase("REGRASP")
            return
        if ph == "REGRASP":
            if elapsed >= 0.05:
                self._enter_phase("PRE_GRASP")
            return

    def _fail(self, reason: str) -> None:
        if self._phase in ("TASK_COMPLETED",) or self._task.get("done"):
            return
        p31 = self.cfg.get("p3_1", {})
        max_corr = int(p31.get("max_place_corrections", 2))
        # PLACE_FAILED on a normal trial may get limited small closed-loop re-place corrections.
        if self._recovery is None and reason == "PLACE_FAILED" and self._allow_adjust and self._place_adjustments < max_corr and not (self._recovery_enabled and self._fault == "place_failed"):
            self._begin_recovery("PLACE_FAILED", kind="place_adjustment")
            return
        # Slip / dropped-object recovery uses the dedicated slip-safe flow (stop, stabilise, re-observe).
        if self._recovery is None and self._recovery_enabled and self._recovery_attempts < int(self.cfg["control"].get("max_recovery_attempts", 1)) and reason in ("SLIPPING", "OBJECT_DROPPED", "CONTACT_ABNORMAL"):
            self._begin_slip_recovery(reason)
            return
        if self._recovery is None and self._recovery_enabled and self._recovery_attempts < int(self.cfg["control"].get("max_recovery_attempts", 1)) and reason in RECOVERABLE_FAILURES:
            self._begin_recovery(reason, kind="recovery")
            return
        # limited closed-loop placement corrections are also allowed inside an ongoing recovery attempt
        if self._recovery is not None and reason == "PLACE_FAILED" and self._allow_adjust and self._place_adjustments < max_corr:
            self._begin_recovery("PLACE_FAILED", kind="recovery", count_attempt=False)
            return
        terminal = reason
        if self._recovery is not None:
            self._recovery["success"] = False
            self._recovery["failure_reason"] = reason
            self._recovery["ended_s"] = round(float(self.data.time), 3)
            self._metrics["recovery_success"] = False
            self._metrics["recovery_failure_reason"] = reason
            self._metrics["recovered"] = False
            self._metrics["recovery_attempts"] = self._recovery_attempts
            self._metrics["recovery_steps"] = list(self._recovery.get("executed", []))
            self._metrics["recovery_ms"] = round((float(self.data.time) - float(self._recovery.get("started_s", self.data.time))) * 1000.0, 1)
            self._task["recovery"] = self._recovery
            if self._recovery.get("kind") == "place_adjustment":
                terminal = "PLACE_FAILED" if reason == "PLACE_FAILED" else reason
            else:
                terminal = "RECOVERY_FAILED"
        self._phase = terminal
        self._task.update({"phase": terminal, "active": False, "done": True, "success": False, "failed": True,
                           "fail_reason": terminal, "recovery": self._recovery})
        self._metrics["phase"] = terminal
        self._metrics["original_failure"] = reason
        self._event(terminal, {"fail_reason": terminal, "original_failure": reason})
        self._finalize_metrics()
        self._record_history(terminal, False)

    def _complete(self) -> None:
        if self._recovery is not None:
            rc = self._recovery
            rc.setdefault("executed", []).append("RECOVERY_VERIFICATION" if rc.get("flow") == "slip_safe_v2" else "RECOVERY_VERIFY")
            rc.setdefault("executed", []).append("RESUME_OR_ABORT")
            rc["success"] = True
            rc["ended_s"] = round(float(self.data.time), 3)
            rc["verified"] = True
            self._metrics["recovery_success"] = True
            self._metrics["recovery_attempts"] = self._recovery_attempts
            self._metrics["recovery_steps"] = list(rc.get("executed", []))
            self._metrics["recovery_ms"] = round((float(self.data.time) - float(rc.get("started_s", self.data.time))) * 1000.0, 1)
            if rc.get("kind") == "place_adjustment":
                self._metrics["place_adjusted"] = True
            else:
                self._metrics["recovered"] = True
            self._task["recovery"] = rc
            self._task["recovered"] = bool(rc.get("kind") == "recovery")
        self._phase = "TASK_COMPLETED"
        self._task.update({"phase": "TASK_COMPLETED", "active": False, "done": True, "success": True, "failed": False,
                           "fail_reason": None})
        self._metrics["phase"] = "TASK_COMPLETED"
        self._event("TASK_COMPLETED")
        self._finalize_metrics()
        self._record_history("TASK_COMPLETED", True)

    def _finalize_metrics(self) -> None:
        d = self.data
        cup = d.xpos[self.CUP_BID].copy()
        tp = d.mocap_pos[self.TARGET_MOCAP].copy()
        target_rest_z = self.table_z + 0.004 + float(self.cup_meta["half_height"])
        self._metrics["cup_xy_err_mm_final"] = round(float(math.hypot(cup[0] - tp[0], cup[1] - tp[1]) * 1000.0), 2)
        self._metrics["cup_z_err_mm_final"] = round(float((cup[2] - target_rest_z) * 1000.0), 2)
        self._metrics["cup_speed_final"] = round(self._cup_speed(), 5)
        cc = self._cup_contacts()
        self._metrics["cup_on_target_pad"] = any(c["geom"] == "p2_target_pad_geom" for c in cc)
        self._metrics["adapter_contacts_final"] = len(self._adapter_contacts())
        self._metrics["final_handle_contacts"] = len(self._handle_contacts())
        self._metrics["cup_supported"] = bool(self._metrics["cup_on_target_pad"] and abs(cup[2] - target_rest_z) < 0.012)
        self._metrics["task_time_s"] = round(float(d.time - self._task_t0), 3)
        self._metrics["contact_state_final"] = self._contact_state
        if int(self._metrics.get("pos_err_n", 0)) > 0:
            self._metrics["mean_pos_err_mm"] = round(float(self._metrics["pos_err_sum_mm"]) / int(self._metrics["pos_err_n"]), 2)
        self._metrics["slip_events"] = int(self._slip_events)
        self._metrics["drop_events"] = int(self._drop_events)

    def _record_history(self, phase: str, success: bool) -> None:
        row = {"trial_id": self._task.get("trial_id"), "phase": phase, "success": success,
               "cup_key": self._trial_setup["cup_key"], "target_id": self.target_id,
               "cup_type": self.cup_type, "recovered": bool(self._metrics.get("recovered", False)),
               "recovery_attempts": int(self._metrics.get("recovery_attempts", 0)),
               "place_adjustments": int(self._metrics.get("place_adjustments", 0)),
               "cup_xy": self._trial_setup.get("cup_gt_xy"), "yaw_deg": self._trial_setup["yaw_deg"],
               "target_xy": [round(float(self.target_xy[0]), 4), round(float(self.target_xy[1]), 4)],
               "cup_xy_err_mm_final": self._metrics.get("cup_xy_err_mm_final"),
               "grasp_contacts": self._metrics.get("grasp_contacts"),
               "slip_events": self._metrics.get("slip_events", 0),
               "task_time_s": self._metrics.get("task_time_s"),
               "fail_reason": self._task.get("fail_reason")}
        self.history.append(row)
        self.history = self.history[-12:]

    # ------------------------------------------------------------------ path / servo
    def _start_path(self, waypoints: list[tuple[np.ndarray, float]], R: np.ndarray, qtargets: list[Any] | None = None,
                    t0: float | None = None) -> None:
        d = self.data
        self._path = [(np.array(p, dtype=float), float(dur)) for p, dur in waypoints]
        self._path_q = [np.array(q, dtype=float) for q in (qtargets or [])]
        self._path_from_q = d.qpos[self.QADR].copy()
        self._path_R = np.array(R, dtype=float)
        self._path_t0 = float(d.time if t0 is None else t0)
        self._path_from_pos = d.xpos[self.BASE].copy()
        self._path_from_R = d.xmat[self.BASE].reshape(3, 3).copy()
        self._path_dur = sum(w[1] for w in self._path)

    def _ref_pose(self) -> tuple[np.ndarray, np.ndarray]:
        d = self.data
        if not self._path:
            return d.xpos[self.BASE].copy(), self._path_R
        el = float(d.time - self._path_t0)
        pos = self._path_from_pos
        for i, (wp, dur) in enumerate(self._path):
            if el <= dur or i == len(self._path) - 1:
                s = _smooth(el / max(dur, 1e-6))
                pos = pos + (wp - pos) * s
                break
            el -= dur
            pos = wp
        R = _slerp_R(self._path_from_R, self._path_R, _smooth(min(1.0, max(0.0, (d.time - self._path_t0) / max(self._path_dur, 1e-6)))))
        return pos, R

    def _path_done(self) -> bool:
        return bool(self._path) and float(self.data.time - self._path_t0) >= self._path_dur

    def _servo_tick(self) -> None:
        m, d = self.model, self.data
        p, R = self.data.xpos[self.BASE].copy(), self.data.xmat[self.BASE].reshape(3, 3)
        p_ref, R_ref = self._ref_pose()
        ep = p_ref - p
        er = _rot_err(R, R_ref)
        # --- IK-based joint reference (planned, continuous branch) with closed-loop endpoint correction ---
        el = float(d.time - self._path_t0)
        q_interp = self._path_from_q
        for i, (wp, dur) in enumerate(self._path):
            if el <= dur or i == len(self._path) - 1:
                s = _smooth(min(1.0, max(0.0, el / max(dur, 1e-6))))
                qa = self._path_from_q if i == 0 else self._path_q[i - 1]
                qb = self._path_q[i] if i < len(self._path_q) else qa
                q_interp = qa + (qb - qa) * s
                break
            el -= dur
        jacp = np.zeros((3, m.nv)); jacr = np.zeros((3, m.nv))
        mujoco.mj_jac(m, d, jacp, jacr, p, self.BASE)
        ctrl = self.cfg["control"]
        w_rot = 0.4
        J = np.vstack([jacp[:, self.DADR], w_rot * jacr[:, self.DADR]])
        # Endpoint feedback: a bounded joint offset added on top of the IK reference.  The actual
        # adapter pose is compared with the Cartesian reference every 1 ms; position/orientation
        # error is mapped through the damped Jacobian and corrects the joint targets (no runaway
        # integration: the offset is bounded and always relative to the planned IK reference).
        e = np.concatenate([float(ctrl["servo_kp_pos"]) * ep, w_rot * float(ctrl["servo_kp_rot"]) * er])
        lam = float(ctrl["servo_lambda"])
        fb = J.T @ np.linalg.solve(J @ J.T + (lam * lam) * np.eye(6), e)
        fb_max = float(ctrl.get("servo_fb_max_rad", 0.30))
        fbn = float(np.linalg.norm(fb))
        if fbn > fb_max:
            fb = fb * (fb_max / fbn)
        self._last_q_cmd = self._q_cmd.copy()
        self._q_cmd = np.clip(q_interp + fb, m.jnt_range[self.RJ, 0], m.jnt_range[self.RJ, 1])
        d.ctrl[self.RA] = self._q_cmd
        # endpoint metrics
        perr = float(np.linalg.norm(ep) * 1000.0)
        rerr = float(np.degrees(np.linalg.norm(er)))
        step = float(np.max(np.abs(self._q_cmd - self._last_q_cmd)))
        self._metrics["max_pos_err_mm"] = round(max(float(self._metrics["max_pos_err_mm"]), perr), 2)
        self._metrics["pos_err_sum_mm"] = float(self._metrics.get("pos_err_sum_mm", 0.0)) + perr
        self._metrics["pos_err_n"] = int(self._metrics.get("pos_err_n", 0)) + 1
        self._metrics["max_rot_err_deg"] = round(max(float(self._metrics["max_rot_err_deg"]), rerr), 2)
        self._metrics["max_joint_step_rad"] = round(max(float(self._metrics["max_joint_step_rad"]), step), 5)
        jv = float(np.max(np.abs(d.qvel[self.DADR])))
        self._metrics["max_joint_speed"] = round(max(float(self._metrics["max_joint_speed"]), jv), 3)
        if np.any(self._q_cmd <= m.jnt_range[self.RJ, 0] + 1e-4) or np.any(self._q_cmd >= m.jnt_range[self.RJ, 1] - 1e-4):
            self._metrics["joint_limit_hits"] += 1
        # trace at ~50 Hz
        if d.time - self._trace_last_t >= 0.02:
            self._trace_last_t = float(d.time)
            self._endpoint_trace.append({"t": round(float(d.time - self._task_t0), 4), "phase": self._phase,
                                         "ref": [round(float(v), 5) for v in p_ref], "act": [round(float(v), 5) for v in p],
                                         "err_mm": round(perr, 2), "rot_err_deg": round(rerr, 2),
                                         "cup_z": round(float(d.xpos[self.CUP_BID][2]), 4),
                                         "contacts": len(self._adapter_contacts()), "contact_state": self._contact_state,
                                         "jaw_q": round(float(d.qpos[self.JAW_Q["pos"]]), 4)})
        if len(self._endpoint_trace) > 2500:
            self._endpoint_trace = self._endpoint_trace[-2500:]
        # stability safety
        if not np.all(np.isfinite(self._q_cmd)) or jv > float(ctrl["max_joint_speed_rad_s"]):
            self._fail("CONTROL_UNSTABLE")

    def _start_jaw(self, target: float, ms: float) -> None:
        self._jaw_from = float(self.data.ctrl[self.JAW_ACT["pos"]])
        self._jaw_target = float(target)
        self._jaw_t0 = float(self.data.time)
        self._jaw_ms = float(ms)

    def _creep_tighten(self) -> None:
        """Proactive grip adjustment: if the cup creeps in the pads (drift growing, contacts
        still present), close the jaws a little more instead of waiting for a full slip."""
        if self._grasp_ref_offset is None or not self._lifted_once:
            return
        if self._fault in ("early_release",) and self._fault_fired:
            return
        d = self.data
        jaw_min = float(self.cup_meta.get("jaw_min", self.cfg["control"]["jaw_min"]))
        if self._tighten_attempts >= 1 or self._jaw_close_cmd <= jaw_min + 1e-6:
            return
        if float(d.time) - self._last_tighten_t < 0.45:
            return
        off = d.xpos[self.CUP_BID] - d.xpos[self.BASE]
        drift = float(np.linalg.norm(off - self._grasp_ref_offset))
        if drift > 0.030:
            self._tighten_attempts += 1
            self._last_tighten_t = float(d.time)
            self._jaw_close_cmd = max(jaw_min, self._jaw_close_cmd - 0.004)
            self._start_jaw(self._jaw_close_cmd, 220.0)
            self._event("ADJUST_GRIP_CREEP", {"jaw_close": round(self._jaw_close_cmd, 4), "drift_mm": round(drift * 1000, 1)})

    def _servo_yaw_record(self) -> None:
        """Record commanded vs actual adapter yaw (yaw adaptation is real wrist motion)."""
        if self._plan_data is None:
            return
        d = self.data
        R = d.xmat[self.BASE].reshape(3, 3)
        actual = math.degrees(math.atan2(R[1, 0], R[0, 0]))
        cmd = float(self._plan_data.get("yaw_cmd_deg", 0.0))
        self._metrics["yaw_cmd_deg"] = round(cmd, 2)
        self._metrics["yaw_actual_deg"] = round(actual, 2)
        self._metrics["yaw_err_deg"] = round(((actual - cmd + 180.0) % 360.0) - 180.0, 2)
        self._metrics["yaw_response_deg"] = round(actual, 2)
        if self._recovery is None and self._metrics.get("initial_yaw_actual_deg") is None:
            self._metrics["initial_yaw_cmd_deg"] = round(cmd, 2)
            self._metrics["initial_yaw_actual_deg"] = round(actual, 2)
            self._metrics["initial_yaw_err_deg"] = self._metrics["yaw_err_deg"]
            self._metrics["initial_yaw_response_deg"] = round(actual, 2)

    def _jaw_tick(self) -> None:
        d = self.data
        if self._jaw_ms > 0:
            s = _smooth((float(d.time) - self._jaw_t0) * 1000.0 / self._jaw_ms)
            self._jaw_cmd(self._jaw_from + (self._jaw_target - self._jaw_from) * s)
            if (float(d.time) - self._jaw_t0) * 1000.0 >= self._jaw_ms:
                self._jaw_ms = 0.0
        else:
            self._jaw_cmd(self._jaw_target)

    # ------------------------------------------------------------------ contact feedback
    def _classify_contact(self) -> tuple[str, dict[str, Any]]:
        d = self.data
        cs = self._adapter_contacts()
        n = len(cs)
        fn = sum(c["normal"] for c in cs)
        mx = max([c["normal"] for c in cs], default=0.0)
        hcs = self._handle_contacts()
        bcs = self._blocker_contacts()
        hfn = sum(c["normal"] for c in hcs)
        bfn = sum(c["normal"] for c in bcs)
        self._metrics["handle_contacts"] = max(int(self._metrics.get("handle_contacts", 0)), len(hcs))
        self._metrics["blocker_contacts"] = max(int(self._metrics.get("blocker_contacts", 0)), len(bcs))
        cup = d.xpos[self.CUP_BID].copy()
        adapter = d.xpos[self.BASE].copy()
        cup_v = d.qvel[self.CUP_D:self.CUP_D + 3]
        ad_speed = 0.0
        if getattr(self, "_prev_adapter", None) is not None:
            ad_vel = (adapter - self._prev_adapter) / max(self.dt, 1e-6)
            ad_speed = float(np.linalg.norm(ad_vel))
        else:
            ad_vel = np.zeros(3)
        rel_speed = float(np.linalg.norm(cup_v - ad_vel))
        self._prev_adapter = adapter.copy()
        self._last_contact_count = n
        self._last_contact_force = mx
        # dropped?
        dropped = (self._lifted_once and n == 0 and (adapter[2] - cup[2] > 0.075 or cup[2] < self.cup_start[2] + 0.045)
                   and self._phase in ("LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT", "TARGET_REESTIMATION", "PLACE"))
        # handle collision: the handle collided with a pad (real handle collision geoms) -> COLLISION
        if hcs and self._phase in ("CONTACT_APPROACH", "GRASP_VERIFY", "LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT", "TARGET_REESTIMATION", "PLACE"):
            return "COLLISION", {"n": n, "handle_n": len(hcs), "handle_force": hfn, "force_sum": fn, "force_max": mx, "slip_speed": 0.0, "drift": 0.0}
        # abnormal force / blocker contact / external disturbance / unexpected table contact while carried
        table_contact = any(c["geom"] == "p2_table_top" for c in self._cup_contacts())
        disturb = float(d.time) < self._disturb_until
        abnormal = (mx > 250.0) or bool(bcs) or disturb or (self._lifted_once and table_contact and adapter[2] > self.cup_start[2] + 0.09
                                     and self._phase in ("LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT", "TARGET_REESTIMATION"))
        # slip: relative offset drift vs grasp reference + speed mismatch
        slip_speed = 0.0
        drift = 0.0
        if self._grasp_ref_offset is not None:
            off = cup - adapter
            drift = float(np.linalg.norm(off - self._grasp_ref_offset))
            slip_speed = float(np.linalg.norm(cup_v))
        if dropped:
            return "OBJECT_DROPPED", {"n": n, "force_sum": fn, "force_max": mx, "slip_speed": slip_speed, "drift": drift}
        if abnormal:
            return "CONTACT_ABNORMAL", {"n": n, "force_sum": fn, "force_max": mx, "slip_speed": slip_speed, "drift": drift}
        if n == 0:
            return "NO_CONTACT", {"n": n, "force_sum": fn, "force_max": mx, "slip_speed": slip_speed, "drift": drift}
        if self._contact_first_t is None:
            self._contact_first_t = float(d.time)
        dur = float(d.time) - self._contact_first_t
        # Slow creep of the cup in the compliant pads (~5 mm/s, 4 contacts, total drift < 40 mm) is
        # normal settling, not slipping.  SLIPPING = losing contacts, fast relative motion, or large drift.
        # Creep of the cup down/inside the soft pads is observed and logged (drift_mm), but with all
        # contacts present and low relative speed it is slow settling rather than a slip event.
        if self._lifted_once and ((n <= 1 and dur > 0.15) or drift > 0.065 or rel_speed > 0.10):
            return "SLIPPING", {"n": n, "force_sum": fn, "force_max": mx, "slip_speed": rel_speed, "drift": drift, "duration": dur}
        if n >= 2 and fn >= 6.0 and dur >= 0.22:
            return "STABLE_GRASP", {"n": n, "force_sum": fn, "force_max": mx, "slip_speed": slip_speed, "drift": drift, "duration": dur}
        return "INITIAL_CONTACT", {"n": n, "force_sum": fn, "force_max": mx, "slip_speed": slip_speed, "drift": drift, "duration": dur}

    def _update_contact(self) -> None:
        d = self.data
        cs = self._adapter_contacts()
        st, info = self._classify_contact()
        if st == "NO_CONTACT":
            self._contact_first_t = None
            self._stable_since = None
        if st != "SLIPPING":
            self._slip_since = None
        if st != self._contact_state:
            if st == "STABLE_GRASP":
                self._stable_since = float(d.time)
            if st == "SLIPPING":
                self._slip_events += 1
                if self._slip_since is None:
                    self._slip_since = float(d.time)
                self._slip_active = True
            if st == "OBJECT_DROPPED":
                self._drop_events += 1
            if st == "COLLISION":
                self._metrics["collision_count"] = int(self._metrics.get("collision_count", 0)) + 1
            if st == "CONTACT_ABNORMAL":
                self._metrics["contact_abnormal_count"] = int(self._metrics.get("contact_abnormal_count", 0)) + 1
            self._metrics["contact_states"].append({"t": round(float(d.time - self._task_t0), 3), "state": st, "phase": self._phase, "n": info.get("n", 0), "force": round(float(info.get("force_max", 0.0)), 1)})
            self._event(f"CONTACT_{st}", {"n": info.get("n"), "force_max": round(float(info.get("force_max", 0.0)), 2), "drift_mm": round(float(info.get("drift", 0.0)) * 1000, 1)})
            self._contact_state = st
        self._metrics["contact_state"] = st
        self._metrics["contact_count"] = int(info.get("n", 0))
        self._metrics["contact_force_sum_N"] = round(float(info.get("force_sum", 0.0)), 2)
        self._metrics["max_contact_force_N"] = round(max(float(self._metrics["max_contact_force_N"]), float(info.get("force_max", 0.0))), 2)
        self._metrics["slip_events"] = int(self._slip_events)
        self._metrics["drop_events"] = int(self._drop_events)
        self._contact_info = info

    # ------------------------------------------------------------------ planning / IK
    def _ik_pose(self, target_pos: np.ndarray, target_R: np.ndarray, q_init: np.ndarray | None = None,
                 iters: int = 200, w_rot: float = 0.5) -> tuple[np.ndarray, float, float]:
        m, d = self.model, self._ik_data
        q = (self.q_pre if q_init is None else q_init).copy()
        d.qpos[:] = self.data.qpos
        d.qpos[self.QADR] = q
        lo, hi = m.jnt_range[self.RJ, 0], m.jnt_range[self.RJ, 1]
        jacp = np.zeros((3, m.nv)); jacr = np.zeros((3, m.nv))
        for _ in range(iters):
            d.qpos[self.QADR] = q
            mujoco.mj_kinematics(m, d)
            mujoco.mj_comPos(m, d)
            p = d.xpos[self.BASE]; R = d.xmat[self.BASE].reshape(3, 3)
            mujoco.mj_jac(m, d, jacp, jacr, p, self.BASE)
            J = np.vstack([jacp[:, self.DADR], w_rot * jacr[:, self.DADR]])
            e = np.concatenate([target_pos - p, w_rot * _rot_err(R, target_R)])
            A = J.T @ J + 0.03 * np.eye(7)
            dq = np.linalg.solve(A, J.T @ e)
            q = np.clip(q + np.clip(dq, -0.2, 0.2), lo, hi)
        d.qpos[self.QADR] = q
        mujoco.mj_kinematics(m, d); mujoco.mj_comPos(m, d)
        p = d.xpos[self.BASE]; R = d.xmat[self.BASE].reshape(3, 3)
        perr = float(np.linalg.norm(target_pos - p))
        rerr = float(np.degrees(np.arccos(np.clip((np.trace(target_R @ R.T) - 1) / 2.0, -1, 1))))
        return q, perr, rerr

    def _plan_waypoints(self, plan: dict[str, Any]) -> tuple[bool, str]:
        # Damped IK seeded from the proven P1 waypoint branches (close to a dynamically easy pose;
        # seeding sequentially from a far branch can land in a high-wrist-torque IK solution).
        seeds = {"pre": "pre", "approach": "approach", "grasp": "grasp", "lift": "lift",
                 "hover": "transport", "place": "place", "retreat": "lift"}
        order = ["pre", "approach", "grasp", "lift", "hover", "place", "retreat"]
        plan["ik"] = {}
        plan["ikq"] = {}
        p31 = self.cfg.get("p3_1", {})
        jm_req = float(p31.get("ik_joint_margin_rad", 0.01))
        worst_margin = 1e9
        for name in order:
            qseed = np.array(self.p1["waypoints"][seeds[name]], dtype=float)
            q, pe, re = self._ik_pose(plan[name], plan["R"], qseed, iters=300)
            if not np.all(np.isfinite(q)):
                return False, f"IK {name} non-finite solution"
            lo, hi = self.model.jnt_range[self.RJ, 0], self.model.jnt_range[self.RJ, 1]
            jm = float(min(np.min(q - lo), np.min(hi - q)))
            worst_margin = min(worst_margin, jm)
            plan["ik"][name] = {"pos_err_mm": round(pe * 1000.0, 1), "rot_err_deg": round(re, 2),
                                "joint_margin_rad": round(jm, 4), "q": [round(float(v), 4) for v in q]}
            plan["ikq"][name] = q
            if pe > 0.018 or re > 8.0:
                return False, f"IK {name} unreachable: perr={pe*1000:.1f}mm rerr={re:.1f}deg"
            if jm < jm_req:
                return False, f"IK {name} joint-limit margin {jm:.3f} rad < {jm_req:.3f} rad"
        plan["ik_min_joint_margin_rad"] = round(float(worst_margin), 4)
        return True, "ok"

    def _handle_pad_clear(self, adapter_yaw: float, gx: float, gy: float, handle_dir: float | None) -> bool:
        """P3.1 geometric clearance precheck: predict whether the real handle collision boxes would
        intersect a pad during closing for a candidate adapter yaw.  Samples handle box corners and
        tests against the two pad boxes at several jaw openings.  Conservative (margin +5 mm)."""
        if handle_dir is None or not self.cup_meta.get("handle", False):
            return True
        hb = self.cup_meta.get("handle_boxes", [])
        if not hb:
            return True
        # cup local -> adapter frame: cup body yaw = handle_dir + 90 deg
        rel = (handle_dir + math.pi / 2.0) - adapter_yaw
        c, s = math.cos(rel), math.sin(rel)
        ox, oy = gx - 0.5, gy + 0.345  # default cup at S0; only relative offset matters (grasp offset)
        # use grasp offset relative to cup centre directly
        cup_off_x = float(self.cfg["control"].get("goal_grasp_offset_xy_mj", [-0.004, 0.0])[0])
        cup_off_y = float(self.cfg["control"].get("goal_grasp_offset_xy_mj", [-0.004, 0.0])[1])
        # candidate grasp target may be shifted (gx,gy contain cup+offset); recover offset from cup xy
        init = self._perception.get("initial") or {}
        cup = init.get("cup") or {}
        if cup:
            cup_off_x = gx - float(cup["x"]); cup_off_y = gy - float(cup["y"])
        pts = []
        for h in hb:
            hx, hy, hz, hw, hd, hh2 = h[0], h[1], h[2], h[3], h[4], h[5]
            for dx in (-hw, 0.0, hw):
                for dy in (-hd, 0.0, hd):
                    px, py = hx + dx, hy + dy
                    pts.append((c * px - s * py + cup_off_x, s * px + c * py + cup_off_y))
        margins = []
        jaw_open = float(self.cfg["control"].get("jaw_open", 0.092))
        for q in (float(self.cup_meta.get("jaw_close", 0.035)), 0.042, 0.050, jaw_open):
            for sign in (1.0, -1.0):
                yc = sign * q
                for (px, py) in pts:
                    if abs(px) <= 0.060 + 0.006 and abs(py - yc) <= 0.006 + 0.006:
                        return False
                    # approx clearance to pad box (2D)
                    dxp = max(abs(px) - (0.060 + 0.006), 0.0)
                    dyp = max(abs(py - yc) - (0.006 + 0.006), 0.0)
                    margins.append(math.hypot(dxp, dyp))
        return (min(margins) if margins else 0.0) >= 0.002

    # ------------------------------------------------------------------ main tick
    def tick(self) -> None:
        if not self._task["active"]:
            self._jaw_cmd(self._manual_jaw)
            self._phys_step()
            return
        t_prev = float(self.data.time)
        self._before_step()
        self._phys_step()
        # explicit numeric-divergence guard: MuJoCo auto-resets on NaN (time jumps back to ~0).  Never
        # interpret the reset state as a recovery; terminate explicitly as CONTROL_UNSTABLE.
        if self._task["active"] and float(self.data.time) < t_prev - 1e-6:
            self._metrics["numeric_guard_triggered"] = True
            self._metrics["numeric_guard_detail"] = {"t_prev": t_prev, "t_after": float(self.data.time)}
            self._fail("CONTROL_UNSTABLE")
            return
        if self._task["active"] and (not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel))):
            self._metrics["numeric_guard_triggered"] = True
            self._fail("CONTROL_UNSTABLE")
            return
        if self._task["active"]:
            # P3.1 finite-divergence guard: a cup speed of >20 m/s, a cup below the table plane, or a
            # cup more than 2.5 m from the origin is non-physical.  Treat it as CONTROL_UNSTABLE
            # explicitly (RECOVERY_FAILED if a recovery is active) instead of letting a later
            # observation fail with RECOVERY_OBJECT_NOT_FOUND while the state is already divergent.
            cp = self.data.xpos[self.CUP_BID]
            cv = float(np.linalg.norm(self.data.qvel[self.CUP_D:self.CUP_D + 3]))
            if cv > 20.0 or float(cp[2]) < -0.05 or float(np.max(np.abs(cp))) > 2.5:
                self._metrics["numeric_guard_triggered"] = True
                self._metrics["numeric_guard_detail"] = {"cup_speed": round(cv, 3), "cup_pos": [round(float(v), 4) for v in cp]}
                self._fail("CONTROL_UNSTABLE")
                return
        self._after_step()

    def step_ms(self, ms: int = 8) -> None:
        for _ in range(max(1, int(ms))):
            self.tick()

    def _before_step(self) -> None:
        ph = self._phase
        d = self.data
        if self._task["active"] and float(d.time) < self._disturb_until:
            d.xfrc_applied[self.CUP_BID][:3] = self._disturb_force
        else:
            d.xfrc_applied[self.CUP_BID][:3] = 0.0
        if ph == "SCENE_OBSERVATION" and not self._obs_initial_done:
            self._obs_initial_done = True
            ok = self._do_initial_observation()
            if not ok:
                self._fail("PERCEPTION_FAILED")
                return
        if ph in ("SCENE_OBSERVATION", "OBJECT_ESTIMATION", "TARGET_SELECTION", "MOTION_PLANNING", "TARGET_REESTIMATION", "RELEASE_VERIFY"):
            # these phases mostly hold the current joint targets; servo still tracks the current reference
            pass
        # jaw
        self._jaw_tick()
        # servo for motion phases
        if ph in ("FAILURE_CLASSIFICATION", "ROBOT_SAFE_STATE", "REGRASP_OR_REPLAN", "SLIP_DETECTED", "STOP_ACTIVE_MANIPULATION", "SAFE_STATE_CHECK",
                  "CONTROL_STABILIZATION", "OBJECT_REOBSERVATION", "REACHABILITY_CHECK", "RECOVERY_PLANNING", "REGRASP", "PRE_GRASP",
                  "CONTACT_APPROACH", "GRASP_VERIFY", "LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT", "PLACE", "RELEASE_VERIFY"):
            # slip handling: slow reference by pausing progress
            self._servo_tick()

    # ------------------------------------------------------------------ after step / state machine
    def _after_step(self) -> None:
        d = self.data
        if not self._task["active"]:
            return
        self._update_contact()
        t = float(d.time)
        elapsed = (t - self._phase_t0)
        total = t - self._task_t0
        cup = d.xpos[self.CUP_BID].copy()
        ad = d.xpos[self.BASE].copy()
        self._metrics["max_cup_z"] = round(max(float(self._metrics["max_cup_z"]), float(cup[2])), 4)
        ph = self._phase
        rec = self._recovery
        if rec is not None and rec.get("flow") == "slip_safe_v2" and ph in (
                "SLIP_DETECTED", "STOP_ACTIVE_MANIPULATION", "SAFE_STATE_CHECK", "CONTROL_STABILIZATION",
                "OBJECT_REOBSERVATION", "REACHABILITY_CHECK", "RECOVERY_PLANNING", "REGRASP"):
            self._after_step_slip_recovery(ph, elapsed, t, total)
            return

        # ------------------------- recovery / place-adjustment flow -------------------------
        if ph == "FAILURE_CLASSIFICATION":
            if rec is not None and elapsed >= 0.08:
                rec["executed"].append("ROBOT_SAFE_STATE")
                self._enter_phase("ROBOT_SAFE_STATE")
            return
        if ph == "ROBOT_SAFE_STATE":
            safe_done = (not self._path) or self._path_done()
            if safe_done and elapsed >= 1.0 and (self._cup_speed() < 0.02 or elapsed >= 2.4):
                if rec is not None:
                    rec["executed"].append("OBJECT_STATE_REESTIMATION")
                    rec["safe_state_done_s"] = round(float(d.time - self._task_t0), 3)
                    fin, why = self._finite_state()
                    rec["safe_state_check"] = {"finite": bool(fin), "reason": why,
                                               "arm_joint_speed_max": round(self._arm_vel_max(), 4),
                                               "cup_speed": round(self._cup_speed(), 4), "t": round(float(d.time - self._task_t0), 3)}
                    rec["safe_state_ok"] = bool(fin); rec["control_stable"] = bool(fin)
                    self._metrics["safe_state_ok"] = bool(fin); self._metrics["control_stable"] = bool(fin)
                self._enter_phase("OBJECT_STATE_REESTIMATION")
            return
        if ph == "OBJECT_STATE_REESTIMATION":
            if elapsed >= 0.08 and rec is not None and not rec.get("reobserved_attempted"):
                rec["reobserved_attempted"] = True
                obs = self._observe("recovery")
                cup_o = obs.get("cup"); tgt_o = obs.get("target")
                ws = self.cfg["control"]["recovery_workspace"]
                in_ws = bool(cup_o is not None and ws["x"][0] <= float(cup_o["x"]) <= ws["x"][1] and ws["y"][0] <= float(cup_o["y"]) <= ws["y"][1])
                # The cup sitting on the target pad can occlude the teal pad; the target estimate from
                # TARGET_REESTIMATION stays the controller reference.  Recovery re-observation only
                # needs the cup (and table); target is optional here.
                table_ok_r = bool((obs.get("table") or {}).get("ok", False))
                ok = cup_o is not None and in_ws and table_ok_r
                rec["reobserved"] = {"ok": ok, "cup": cup_o, "target": tgt_o, "errors": obs.get("errors", []), "eval": obs.get("eval", {})}
                self._metrics["recovery_observed_cup"] = cup_o
                self._metrics["recovery_observed_errors"] = obs.get("errors", [])
                if not ok:
                    rec["reobserve_ok"] = False
                    self._fail("RECOVERY_OBJECT_NOT_FOUND" if cup_o is None else "RECOVERY_OUT_OF_WORKSPACE")
                    return
                rec["reobserve_ok"] = True
                rec["reobserved_cup"] = [round(float(cup_o["x"]), 4), round(float(cup_o["y"]), 4), round(float(cup_o["z_center"]), 4)]
                self._metrics["recovery_reobserved_pixels"] = None if cup_o is None else cup_o.get("pixels")
                rec["reobserved_target"] = None if tgt_o is None else [round(float(tgt_o["x"]), 4), round(float(tgt_o["y"]), 4)]
                self.cup_start = np.array([float(cup_o["x"]), float(cup_o["y"]), float(cup_o["z_center"])])
                self._perception["initial"] = obs
                self._perception_eval = dict(obs.get("eval", {}))
                # do NOT overwrite the target reference with a possibly cup-occluded pad estimate
                self._task["flags"]["perception"] = True
                self._metrics.update({"perception_ok": True, "cup_xy_err_mm": obs["eval"].get("cup_xy_err_mm"),
                                      "cup_yaw_err_deg": obs["eval"].get("cup_yaw_err_deg"), "cup_z_err_mm": obs["eval"].get("cup_z_err_mm"),
                                      "target_xy_err_mm": obs["eval"].get("target_xy_err_mm"), "target_xy_err_final_mm": obs["eval"].get("target_xy_err_mm")})
            if elapsed >= 0.20 and rec is not None and rec.get("reobserved_attempted"):
                rec["executed"].append("RECOVERY_PLANNING")
                self._enter_phase("RECOVERY_PLANNING")
            return
        if ph == "RECOVERY_PLANNING":
            if elapsed >= 0.08 and rec is not None and not rec.get("planned"):
                ok, why = self._plan()
                rec["planned"] = True
                rec["plan_msg"] = why
                rec["reachability_ok"] = bool(ok)
                rec["ik_precheck_attempts"] = self._metrics.get("ik_precheck_attempts")
                rec["fallback_used"] = self._metrics.get("fallback_used")
                rec["fallback_label"] = self._metrics.get("fallback_label")
                self._metrics["reachability_ok"] = bool(ok)
                self._metrics["recovery_reachability_attempts"] = self._metrics.get("ik_precheck_attempts")
                if not ok:
                    self._fail("IK_FAILED")
                    return
                rec["executed"].append("REGRASP_OR_REPLAN")
                rec["planned_cup"] = [round(float(self._plan_data["cup_est"][0]), 4), round(float(self._plan_data["cup_est"][1]), 4)]
                rec["yaw_cmd_deg"] = self._plan_data.get("yaw_cmd_deg")
                self._start_path([(self._plan_data["pre"], 2.6)], self._plan_data["R"], [self._plan_data["ikq"]["pre"]])
                self._enter_phase("REGRASP_OR_REPLAN")
            return
        if ph == "REGRASP_OR_REPLAN":
            if elapsed >= 0.05:
                self._enter_phase("PRE_GRASP")
            return

        # ------------------------- contact-based failure detection -------------------------
        if self._contact_state == "COLLISION" and ph in ("CONTACT_APPROACH", "GRASP_VERIFY", "LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT", "TARGET_REESTIMATION", "PLACE"):
            self._fail("COLLISION")
            return
        if self._contact_state == "CONTACT_ABNORMAL" and ph in ("GRASP_VERIFY", "LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT", "TARGET_REESTIMATION", "PLACE"):
            self._fail("CONTACT_ABNORMAL")
            return
        if total > (80.0 if rec is not None else 34.0):
            self._fail("TIMEOUT")
            return

        if ph == "SCENE_OBSERVATION":
            if elapsed >= 0.05:
                self._enter_phase("OBJECT_ESTIMATION")
        elif ph == "OBJECT_ESTIMATION":
            init = self._perception.get("initial")
            if init is None or not init.get("ok", False):
                self._fail("PERCEPTION_FAILED"); return
            self._task["flags"]["perception"] = True
            if elapsed >= 0.05:
                self._enter_phase("TARGET_SELECTION")
        elif ph == "TARGET_SELECTION":
            tgt = (self._perception.get("initial") or {}).get("target")
            if tgt is None or not (0.35 <= float(tgt["x"]) <= 1.05 and -0.58 <= float(tgt["y"]) <= -0.18):
                self._fail("PERCEPTION_FAILED"); return
            self._target_est = np.array([float(tgt["x"]), float(tgt["y"])])
            if elapsed >= 0.05:
                self._enter_phase("MOTION_PLANNING")
        elif ph == "MOTION_PLANNING":
            if elapsed >= 0.05:
                ok, why = self._plan()
                if not ok:
                    self._metrics["plan_error"] = why
                    self._fail("IK_FAILED"); return
                self._start_path([(self._plan_data["pre"], 2.6)], self._plan_data["R"], [self._plan_data["ikq"]["pre"]])
                self._enter_phase("PRE_GRASP")
        elif ph == "PRE_GRASP":
            # TIMEOUT fault: freeze the pre-grasp progress; the controller detects no progress and times out.
            if self._fault == "timeout" and self._recovery_attempts == 0 and self._recovery is None:
                if elapsed >= 0.6 and not self._fault_fired:
                    self._fault_fired = True
                    self._fault_triggered = True
                    self._metrics["fault_triggered"] = True
                    self._event("FAULT_TIMEOUT_STALL", {"phase": "PRE_GRASP", "t_task": round(float(d.time - self._task_t0), 2)})
                if self._fault_fired:
                    self._path_t0 += self.dt  # freeze the motion reference -> no progress
                    if elapsed >= 2.3:
                        self._fail("TIMEOUT")
                        return
            self._check_phase_motion("CONTACT_APPROACH", 0.35, 1.4)
        elif ph == "CONTACT_APPROACH":
            self._check_phase_motion("GRASP_VERIFY", 0.35, 1.6)
        elif ph == "GRASP_VERIFY":
            self._grasp_verify_after(elapsed)
        elif ph == "LIFT_VERIFY":
            self._lift_after(elapsed)
        elif ph == "CLOSED_LOOP_TRANSPORT":
            self._transport_after(elapsed)
        elif ph == "TARGET_REESTIMATION":
            if elapsed >= 0.10:
                self._start_path([(self._plan_data["place"], 1.8)], self._plan_data["R"], [self._plan_data["ikq"]["place"]])
                self._enter_phase("PLACE")
        elif ph == "PLACE":
            self._place_after(elapsed)
        elif ph in ("GRIPPER_OPEN_PLACE", "RELEASE_VERIFY"):
            self._release_after(elapsed)

    # phase entry actions ------------------------------------------------------
    def _start_move_to_phase(self, phase: str) -> None:
        self._enter_phase("PRE_GRASP") if phase == "PRE_GRASP" else None

    # ---- perception / planning actions invoked in _before_step via hooks ----
    def _do_initial_observation(self) -> bool:
        obs = self._observe("initial")
        self._perception["initial"] = obs
        self._perception_eval = dict(obs.get("eval", {}))
        self._metrics["perception_stage"] = "initial"
        self._metrics["perception_ms"] = float(obs["timing_ms"]["total"])
        self._metrics.update({"perception_ok": bool(obs["ok"]), "cup_xy_err_mm": obs["eval"].get("cup_xy_err_mm"),
                              "cup_yaw_err_deg": obs["eval"].get("cup_yaw_err_deg"), "cup_z_err_mm": obs["eval"].get("cup_z_err_mm"),
                              "target_xy_err_mm": obs["eval"].get("target_xy_err_mm"),
                              "obstacle_xy_err_mm": obs["eval"].get("obstacle_xy_err_mm"),
                              "obstacle_top_err_mm": obs["eval"].get("obstacle_top_err_mm"),
                              "handle_pixels": (obs.get("cup") or {}).get("handle_pixels"),
                              "handle_confidence": (obs.get("cup") or {}).get("handle_confidence")})
        if not obs["ok"]:
            self._metrics["perception_errors"] = list(obs["errors"])
            return False
        self._task["flags"]["perception"] = True
        return True

    def _plan(self) -> tuple[bool, str]:
        init = self._perception["initial"]
        cup = init["cup"]; tgt = init["target"]; obs = init.get("obstacle")
        if cup is None or tgt is None:
            return False, "missing perception result"
        ctrl = self.cfg["control"]
        # P3-B: the estimated handle direction (cup yaw) drives the gripper target orientation.
        # Handled cups: adapter yaw = handle direction (handle lies along adapter +x, between the jaws).
        # Tumbler: axisymmetric, yaw is not applicable -> 0.
        yaw = 0.0
        if bool(self.cup_meta.get("handle", False)) and cup.get("yaw_deg") is not None:
            yaw = math.radians(float(cup["yaw_deg"]))
        if self._wrong_yaw:
            # fault injection: deliberately misalign by -45 deg so a pad hits the real handle collision boxes
            yaw = wrap_angle(yaw - math.radians(45.0))
        R = _yaw_R(yaw)
        gx = float(cup["x"]) + float(ctrl["goal_grasp_offset_xy_mj"][0])
        gy = float(cup["y"]) + float(ctrl["goal_grasp_offset_xy_mj"][1])
        gz = float(cup["z_center"]) + float(self.cup_meta.get("grasp_z_offset", 0.0206))
        pre = np.array([float(cup["x"]) + float(ctrl["pre_offset_mj"][0]), float(cup["y"]) + float(ctrl["pre_offset_mj"][1]), gz + float(ctrl["pre_offset_mj"][2])])
        approach = np.array([float(cup["x"]) + float(ctrl["approach_offset_mj"][0]), float(cup["y"]) + float(ctrl["approach_offset_mj"][1]), gz + float(ctrl["approach_offset_mj"][2])])
        grasp = np.array([gx, gy, gz])
        # obstacle-aware transport height: check straight-line horizontal distance from obstacle to cup->target path
        lift_z = float(ctrl["lift_z"])
        near = False
        clearance = None
        txy = np.array([float(tgt["x"]), float(tgt["y"])])
        cxy = np.array([float(cup["x"]), float(cup["y"])])
        if obs is not None and self.obstacle_present:
            o = np.array([float(obs["x"]), float(obs["y"])])
            ab = txy - cxy
            denom = float(np.dot(ab, ab))
            s = 0.0 if denom < 1e-9 else float(np.clip(np.dot(o - cxy, ab) / denom, 0.0, 1.0))
            closest = cxy + s * ab
            dist = float(np.linalg.norm(o - closest))
            near = dist < 0.16
            if near:
                lift_z = max(lift_z, float(ctrl["lift_z_obstacle"]))
            hh = float(self.cup_meta["half_height"])
            clearance = round(float((lift_z - 0.030 - hh) - float(obs["z_top"])), 4)
            self._metrics["obstacle_detected"] = True
            self._metrics["obstacle_near_path"] = bool(near)
            self._metrics["obstacle_clearance_m"] = clearance
        self._metrics["transport_z"] = round(lift_z, 4)
        # P3-C: NO fixed place offset.  Initial plan aims the adapter at the target; the actual cup-in-hand
        # offset is measured from RGB-D at TARGET_REESTIMATION and used to update the place target.
        ex, ey = float(self._place_extra_offset[0]), float(self._place_extra_offset[1])
        place_arm_x = float(tgt["x"]) + ex
        place_arm_y = float(tgt["y"]) + ey
        target_rest_z = self.table_z + 0.004 + float(self.cup_meta["half_height"])
        place_arm_z = target_rest_z + 0.030  # provisional; updated after in-hand measurement
        hover = np.array([place_arm_x - 0.12, place_arm_y, lift_z])
        place = np.array([place_arm_x, place_arm_y, place_arm_z])
        retreat = np.array([place_arm_x - 0.16, place_arm_y, lift_z])
        p31 = self.cfg.get("p3_1", {})
        handle_ok = bool(self.cup_meta.get("handle", False))
        hd = math.radians(float(cup["yaw_deg"])) if (handle_ok and cup.get("yaw_deg") is not None) else None
        if hd is not None:
            hd_deg = math.degrees(wrap_angle(hd))
            if abs(hd_deg) > float(p31.get("handle_design_limit_deg", 30.0)):
                msg = f"HANDLE_YAW_OUT_OF_DESIGN: perceived handle yaw {hd_deg:.1f} deg outside designed +-30 deg grasp range"
                self._plan_data = {"ik_ok": False, "ik_msg": msg, "ik_unreachable": True, "handle_outside_design": True}
                self._metrics["ik_precheck_ok"] = False
                self._metrics["ik_unreachable"] = True
                self._metrics["handle_outside_design"] = True
                self._metrics["ik_precheck_attempts"] = 0
                self._metrics["plan_error"] = msg
                return False, msg
        base_yaw = yaw
        common = {"lift_z": lift_z, "hover": hover, "place": place, "retreat": retreat,
                  "target_est": [float(tgt["x"]), float(tgt["y"])],
                  "obstacle_near": near, "obstacle_clearance": clearance,
                  "cup_est": [float(cup["x"]), float(cup["y"]), float(cup["z_center"])],
                  "yaw_deg_est": float(cup["yaw_deg"]) if cup.get("yaw_deg") is not None else None,
                  "handle_dir_deg": cup.get("yaw_deg"),
                  "jaw_close": float(self.cup_meta.get("jaw_close", ctrl["jaw_close"])),
                  "jaw_min": float(self.cup_meta.get("jaw_min", ctrl["jaw_min"])),
                  "target_rest_z": target_rest_z, "cup_half_height": float(self.cup_meta["half_height"]),
                  "place_extra": [ex, ey], "inhand_used": False, "inhand_offset": None}
        cands: list[dict[str, Any]] = []

        def add_cand(label: str, yaw_c: float, gx_c: float, gy_c: float, pre_c: list[float], app_c: list[float],
                     check_handle: bool = True) -> None:
            if check_handle and label != "base" and handle_ok and hd is not None:
                if not self._handle_pad_clear(yaw_c, gx_c, gy_c, hd):
                    return
            cands.append({"label": label, "yaw": yaw_c, "gx": gx_c, "gy": gy_c,
                          "pre": np.array([float(gx_c) + pre_c[0], float(gy_c) + pre_c[1], float(gz) + pre_c[2]]),
                          "approach": np.array([float(gx_c) + app_c[0], float(gy_c) + app_c[1], float(gz) + app_c[2]]),
                          "grasp": np.array([float(gx_c), float(gy_c), float(gz)])})

        pre0 = [float(ctrl["pre_offset_mj"][0]), float(ctrl["pre_offset_mj"][1]), float(ctrl["pre_offset_mj"][2])]
        app0 = [float(ctrl["approach_offset_mj"][0]), float(ctrl["approach_offset_mj"][1]), float(ctrl["approach_offset_mj"][2])]
        gx0, gy0 = gx, gy
        add_cand("base", base_yaw, gx0, gy0, pre0, app0, check_handle=False)
        # alternative approach clearances (same yaw / grasp)
        add_cand("approach_wide", base_yaw, gx0, gy0, [-0.17, 0.0, 0.048], [-0.09, 0.0, 0.014])
        add_cand("approach_high", base_yaw, gx0, gy0, [-0.14, 0.0, 0.058], [-0.06, 0.0, 0.020])
        add_cand("approach_low", base_yaw, gx0, gy0, [-0.14, 0.0, 0.036], [-0.06, 0.0, 0.002])
        # alternative grasp centre micro-offsets (y / x / z)
        for lab, ddx, ddy, dgz in [("grasp_y+", 0.0, 0.004, 0.0), ("grasp_y-", 0.0, -0.004, 0.0),
                                   ("grasp_x0", 0.004, 0.0, 0.0), ("grasp_low", 0.0, 0.0, -0.003),
                                   ("grasp_high", 0.0, 0.0, 0.003)]:
            # shift gz is applied by temporarily changing the z used in add_cand via a closure-free helper
            old_gz = gz
            gz_old = float(self.cup_meta.get("grasp_z_offset", 0.0206))
            gz = float(cup["z_center"]) + gz_old + dgz
            add_cand(lab, base_yaw, gx0 + ddx, gy0 + ddy, pre0, app0)
            gz = old_gz
        # alternative yaw candidates: re-align to handle direction / small yaw offsets
        if handle_ok and hd is not None:
            yaw_alts = [hd, hd + math.radians(10), hd - math.radians(10), hd + math.radians(20),
                        hd - math.radians(20), 0.0, hd + math.radians(30), hd - math.radians(30)]
        else:
            yaw_alts = [math.radians(8), math.radians(-8), math.radians(15), math.radians(-15)]
        seen_yaw = {round(base_yaw, 4)}
        for ya in yaw_alts:
            ya = wrap_angle(ya)
            if round(ya, 4) in seen_yaw:
                continue
            seen_yaw.add(round(ya, 4))
            lab = "yaw_align" if (self._wrong_yaw and hd is not None and abs(wrap_angle(ya - hd)) < 1e-6) else "yaw_alt"
            add_cand(f"{lab}_{round(math.degrees(ya), 1)}", ya, gx0, gy0, pre0, app0)
            add_cand(f"{lab}_wide_{round(math.degrees(ya), 1)}", ya, gx0, gy0, [-0.17, 0.0, 0.048], [-0.09, 0.0, 0.014])
        attempts: list[dict[str, Any]] = []
        chosen = None; chosen_plan = None; chosen_ok = False; chosen_why = "IK_UNREACHABLE"
        for ci, cand in enumerate(cands):
            yaw_c = cand["yaw"]
            plan_c = dict(common)
            plan_c.update({"R": _yaw_R(yaw_c), "yaw": yaw_c, "pre": cand["pre"], "approach": cand["approach"], "grasp": cand["grasp"],
                           "lift": np.array([cand["grasp"][0], cand["grasp"][1], lift_z]),
                           "yaw_cmd_deg": round(math.degrees(yaw_c), 2)})
            ok_c, why_c = self._plan_waypoints(plan_c)
            attempts.append({"label": cand["label"], "yaw_cmd_deg": round(math.degrees(yaw_c), 2), "ok": bool(ok_c), "msg": why_c})
            if ok_c:
                chosen = cand; chosen_plan = plan_c; chosen_ok = True; chosen_why = "ok"
                break
            chosen_plan = plan_c; chosen_why = why_c
        plan = chosen_plan if chosen_plan is not None else dict(common)
        plan["ik_ok"] = bool(chosen_ok); plan["ik_msg"] = chosen_why
        plan["fallback_used"] = bool(chosen is not None and chosen["label"] != "base")
        plan["fallback_label"] = None if chosen is None else chosen["label"]
        plan["ik_precheck_attempts"] = len(attempts)
        plan["ik_precheck"] = attempts
        plan["ik_unreachable"] = not chosen_ok
        if chosen_ok and self._wrong_yaw and plan["fallback_used"] and chosen["label"].startswith("yaw_align"):
            # extreme misalignment was IK-unreachable; the alternative plan re-aligns the wrist to the
            # perceived handle direction instead of forcing the unreachable pose.
            self._wrong_yaw = False
            self._metrics["ik_alt_realigned_yaw"] = True
        self._plan_data = plan
        self._metrics["yaw_cmd_deg"] = plan.get("yaw_cmd_deg")
        self._metrics["ik_precheck_ok"] = bool(chosen_ok)
        self._metrics["ik_precheck_attempts"] = len(attempts)
        self._metrics["fallback_used"] = bool(plan["fallback_used"])
        self._metrics["fallback_label"] = plan["fallback_label"]
        self._metrics["ik_unreachable"] = bool(not chosen_ok)
        self._metrics["ik_attempts"] = attempts[-12:]
        self._metrics["handle_dir_deg_gt"] = None if not handle_ok else float(self._trial_setup["handle_dir_deg"] or 0.0)
        self._metrics["plan"] = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in plan.items() if k in ("pre", "approach", "grasp", "lift", "hover", "place", "retreat", "yaw_deg_est", "obstacle_near", "obstacle_clearance", "fallback_used", "fallback_label")}
        if not chosen_ok:
            return False, f"IK_UNREACHABLE (precheck {len(attempts)} candidates): {chosen_why}"
        return True, "ok"

    def _do_target_reestimation(self) -> bool:
        obs = self._observe("reestimate")
        self._perception["reestimate"] = obs
        tgt = obs.get("target")
        inhand = obs.get("cup_inhand")
        # The cup is expected in the gripper during re-estimation; target + table + optional in-hand cup.
        if tgt is None or not obs.get("table", {}).get("ok", False):
            self._metrics["perception_errors"] = ["target reestimation failed"] + list(obs.get("errors", []))
            return False
        if tgt is not None:
            self._metrics["target_reestimated"] = True
            self._metrics["target_xy_err_final_mm"] = obs["eval"].get("target_xy_err_mm")
            self._target_est = np.array([float(tgt["x"]), float(tgt["y"])])
            plan = self._plan_data
            ctrl = self.cfg["control"]
            ad = self.data.xpos[self.BASE].copy()
            hh = float(self.cup_meta["half_height"])
            rest_z = self.table_z + 0.004 + hh
            # P3-C closed-loop placement: measure the actual cup offset in the gripper from RGB-D and
            # aim the adapter so the CUP (not the adapter) lands on the re-estimated target.  No fixed +18 mm.
            if inhand is not None:
                off_xy = np.array([float(inhand["x"]) - float(ad[0]), float(inhand["y"]) - float(ad[1])])
                off_z = float(inhand["z_center"]) - float(ad[2])
                self._metrics["cup_inhand_used"] = True
                self._metrics["cup_inhand_xy_err_mm"] = obs["eval"].get("cup_inhand_xy_err_mm")
                self._metrics["inhand_offset_mm"] = [round(off_xy[0] * 1000, 2), round(off_xy[1] * 1000, 2), round(off_z * 1000, 2)]
            else:
                # Fallback if the in-hand camera blob is not found: use the class grasp geometry
                # (parallel jaws centre the cup in xy; the cup hangs ~grasp offset + 2.5 mm below the
                # adapter).  Post-release verification and corrections handle any residual error.
                # This is NOT a fixed +18 mm x bias and is per cup class.
                off_xy = np.array([0.0, 0.0]); off_z = -(float(self.cup_meta.get("grasp_z_offset", 0.0206)) + 0.0025)
                self._metrics["cup_inhand_used"] = False
                self._metrics["cup_inhand_xy_err_mm"] = None
                self._metrics["inhand_offset_mm"] = [0.0, 0.0, round(off_z * 1000.0, 2)]
            self._inhand_offset = np.array([off_xy[0], off_xy[1], off_z])
            ex, ey = plan["place_extra"]
            place_arm_x = float(self._target_est[0]) + ex - float(off_xy[0])
            place_arm_y = float(self._target_est[1]) + ey - float(off_xy[1])
            place_arm_z = rest_z - float(off_z) + float(ctrl.get("place_z_extra", 0.003))
            plan["target_rest_z"] = rest_z
            plan["inhand_used"] = bool(inhand is not None)
            plan["inhand_offset"] = [float(off_xy[0]), float(off_xy[1]), float(off_z)]
            plan["place_arm"] = [place_arm_x, place_arm_y, place_arm_z]
            plan["target_est"] = [float(self._target_est[0]), float(self._target_est[1])]
            plan["hover"] = np.array([place_arm_x - 0.12, place_arm_y, plan["lift_z"]])
            plan["place"] = np.array([place_arm_x, place_arm_y, place_arm_z])
            plan["retreat"] = np.array([place_arm_x - 0.16, place_arm_y, plan["lift_z"]])
            # re-plan the final waypoints (IK) for the re-estimated target
            seeds = {"hover": "transport", "place": "place", "retreat": "lift"}
            for name in ("hover", "place", "retreat"):
                qseed = np.array(self.p1["waypoints"][seeds[name]], dtype=float)
                q, pe, re = self._ik_pose(plan[name], plan["R"], qseed, iters=300)
                plan["ik"][name] = {"pos_err_mm": round(pe * 1000.0, 1), "rot_err_deg": round(re, 2),
                                    "q": [round(float(v), 4) for v in q]}
                plan["ikq"][name] = q
                if pe > 0.018 or re > 8.0:
                    self._reest_fail_reason = "IK_FAILED"
                    return False
        return True

    # ---- phase end conditions ------------------------------------------------
    def _pose_errors(self, pose: np.ndarray, R: np.ndarray) -> tuple[float, float]:
        d = self.data
        p = d.xpos[self.BASE]; Ract = d.xmat[self.BASE].reshape(3, 3)
        return float(np.linalg.norm(pose - p) * 1000.0), float(np.degrees(np.linalg.norm(_rot_err(Ract, R))))

    def _check_phase_motion(self, next_phase: str, hold: float, extra_slack: float) -> None:
        d = self.data
        if not self._path_done():
            return
        elapsed_after = float(d.time - self._path_t0) - self._path_dur
        if elapsed_after < hold:
            return
        plan = getattr(self, "_plan_data", None)
        if plan is None:
            self._fail("IK_FAILED")
            return
        if next_phase == "CONTACT_APPROACH":
            pe, re = self._pose_errors(plan["pre"], plan["R"])
            self._metrics["pre_pos_err_mm"] = round(pe, 2); self._metrics["pre_rot_err_deg"] = round(re, 2)
            if (pe > 25.0 or re > 9.0) and elapsed_after < hold + extra_slack:
                return
            if pe > 35.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            # ensure cup not disturbed while approaching
            disp = float(np.linalg.norm(d.xpos[self.CUP_BID][:2] - self.cup_start[:2]) * 1000.0)
            if disp > 35.0 or len(self._adapter_contacts()) > 0 or len(self._handle_contacts()) > 0:
                self._fail("COLLISION"); return
            self._start_path([(plan["approach"], 1.0), (plan["grasp"], 1.1)], plan["R"],
                             [plan["ikq"]["approach"], plan["ikq"]["grasp"]])
            self._enter_phase("CONTACT_APPROACH")
        elif next_phase == "GRASP_VERIFY":
            pe, re = self._pose_errors(plan["grasp"], plan["R"])
            self._metrics["grasp_pos_err_mm"] = round(pe, 2); self._metrics["grasp_rot_err_deg"] = round(re, 2)
            if (pe > 16.0 or re > 8.0) and elapsed_after < hold + extra_slack:
                return
            if pe > 30.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            disp = float(np.linalg.norm(d.xpos[self.CUP_BID][:2] - self.cup_start[:2]) * 1000.0)
            self._metrics["grasp_displacement_mm"] = round(disp, 2)
            if disp > 80.0:
                self._fail("COLLISION"); return
            self._tighten_attempts = 0
            self._jaw_close_cmd = float(plan.get("jaw_close", self.cup_meta.get("jaw_close", self.cfg["control"]["jaw_close"])))
            if self._fault == "weak_grip" and self._recovery_attempts == 0:
                self._jaw_close_cmd = 0.056  # deliberately too loose: cup only grazed, <2 contacts
            if self._fault == "gripper_blocked" and self._recovery_attempts == 0 and not self._blocker_active:
                # fault injection: a mechanical obstruction limits jaw travel to 58 mm opening; the jaws
                # cannot close around the cup (needs ~49 mm) -> no grasp contact -> GRASP_FAILED.
                m = self.model
                m.jnt_range[self.JAW_JIDS["pos"]] = [0.035, 0.058]
                m.jnt_range[self.JAW_JIDS["neg"]] = [-0.058, -0.035]
                self._blocker_active = True
                self._fault_triggered = True
                self._metrics["fault_triggered"] = True
                self._event("FAULT_GRIPPER_BLOCKED", {"jaw_range_max": 0.058, "reason": "mechanical jaw travel obstruction"})
            self._start_jaw(self._jaw_close_cmd, 500.0)
            self._servo_yaw_record()
            self._enter_phase("GRASP_VERIFY")

    def _grasp_verify_after(self, elapsed: float) -> None:
        d = self.data
        cs = self._adapter_contacts()
        n = len(cs)
        self._metrics["grasp_contacts"] = max(int(self._metrics["grasp_contacts"]), n)
        if self._contact_state == "CONTACT_ABNORMAL":
            self._fail("CONTACT_ABNORMAL"); return
        # wait for jaw ramp + contact duration
        if elapsed < 0.75:
            return
        if self._contact_state == "STABLE_GRASP" and n >= int(self.cfg["accept"]["min_contacts_grasp"]):
            disp = float(np.linalg.norm(d.xpos[self.CUP_BID][:2] - self.cup_start[:2]) * 1000.0)
            self._metrics["grasp_displacement_mm"] = round(disp, 2)
            if disp <= 85.0:
                self._grasp_ref_offset = d.xpos[self.CUP_BID] - d.xpos[self.BASE]
                self._task["flags"]["grasp"] = True
                plan = self._plan_data
                self._start_path([(plan["lift"], 2.2)], plan["R"], [plan["ikq"]["lift"]])
                self._enter_phase("LIFT_VERIFY")
                return
            self._fail("GRASP_FAILED"); return
        # insufficient contact -> tighten jaws (fault 'weak_grip' keeps closure bounded so it still fails)
        if self._fault == "weak_grip" and self._recovery_attempts == 0:
            if elapsed > 0.9:
                self._fail("GRASP_FAILED")
            return
        if elapsed >= 0.9 and self._tighten_attempts < 3:
            self._tighten_attempts += 1
            self._jaw_close_cmd = max(float(self.cup_meta.get("jaw_min", self.cfg["control"]["jaw_min"])), self._jaw_close_cmd - float(self.cfg["control"]["jaw_tight_step"]))
            self._start_jaw(self._jaw_close_cmd, 260.0)
            self._task["events"].append({"phase": "ADJUST_GRIP", "t_sim": round(float(d.time), 3), "jaw_close": round(self._jaw_close_cmd, 4), "contacts": n})
            return
        if elapsed >= 2.8:
            self._fail("GRASP_FAILED" if n < 2 else "SLIPPING")

    def _lift_after(self, elapsed: float) -> None:
        d = self.data
        self._creep_tighten()
        if self._grip_stability_check():
            return
        cs = self._adapter_contacts(); n = len(cs)
        self._metrics["lift_contacts"] = max(int(self._metrics["lift_contacts"]), n)
        if self._contact_state == "OBJECT_DROPPED":
            self._fail("OBJECT_DROPPED"); return
        if self._contact_state == "CONTACT_ABNORMAL":
            self._fail("CONTACT_ABNORMAL"); return
        if self._contact_state == "SLIPPING":
            # P3.1: never keep following the old lift trajectory while the cup is slipping.
            self._fail("SLIPPING")
            return
        if not self._path_done():
            return
        if elapsed < self._path_dur + 0.55:
            return
        cupz = float(d.xpos[self.CUP_BID][2])
        self._metrics["cup_z_lift"] = round(cupz, 4)
        pe, re = self._pose_errors(self._plan_data["lift"], self._plan_data["R"])
        if self._contact_state == "STABLE_GRASP" and cupz > self.cup_start[2] + 0.075 and n >= 1:
            if pe > 30.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            self._task["flags"]["lift"] = True
            self._lifted_once = True
            self._start_path([(self._plan_data["hover"], 2.6)], self._plan_data["R"], [self._plan_data["ikq"]["hover"]])
            self._enter_phase("CLOSED_LOOP_TRANSPORT")
        else:
            if n == 0:
                self._fail("OBJECT_DROPPED")
            elif elapsed > self._path_dur + 1.8:
                self._fail("GRASP_FAILED")

    def _transport_after(self, elapsed: float) -> None:
        d = self.data
        if not self._fault_fired and elapsed >= 0.65 and self._recovery_attempts == 0 and self._fault in ("early_release", "object_dropped", "contact_abnormal"):
            self._fault_fired = True
            self._fault_triggered = True
            self._metrics["fault_triggered"] = True
            if self._fault in ("early_release", "object_dropped"):
                self._start_jaw(float(self.cfg["control"]["jaw_open"]), 120.0)
                self._event("FAULT_EARLY_RELEASE", {"phase": "transport"})
            elif self._fault == "slip":
                self._start_jaw(0.054, 180.0)
                self._event("FAULT_SLIP_TRIGGER", {"jaw_target": 0.054})
            else:
                # physical external disturbance on the cup during transport (simulated bump / snag)
                self._disturb_force = np.array([10.0, 0.0, 0.0])
                self._disturb_until = float(d.time) + 0.14
                self._event("FAULT_CONTACT_ABNORMAL", {"force_N": [10.0, 0.0, 0.0], "until": round(self._disturb_until, 3)})
        self._creep_tighten()
        if self._grip_stability_check():
            return
        cs = self._adapter_contacts(); n = len(cs)
        self._metrics["transport_contacts"] = max(int(self._metrics["transport_contacts"]), n)
        self._metrics["min_carry_contacts"] = n if not self._metrics.get("min_carry_contacts") else min(int(self._metrics["min_carry_contacts"]), n)
        if self._contact_state == "OBJECT_DROPPED":
            self._fail("OBJECT_DROPPED"); return
        if self._contact_state == "CONTACT_ABNORMAL":
            self._fail("CONTACT_ABNORMAL"); return
        if self._contact_state == "SLIPPING":
            # P3.1: stop active manipulation immediately; the slip-safe recovery flow takes over.
            self._fail("SLIPPING")
            return
        self._slip_since = None
        if not self._path_done():
            return
        if elapsed < self._path_dur + 0.55:
            return
        cupz = float(d.xpos[self.CUP_BID][2])
        self._metrics["cup_z_transport"] = round(cupz, 4)
        pe, re = self._pose_errors(self._plan_data["hover"], self._plan_data["R"])
        if self._contact_state == "STABLE_GRASP" and n >= 1 and cupz > self.cup_start[2] + 0.06:
            if pe > 30.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            self._task["flags"]["transport"] = True
            # target re-estimation while hovering 12 cm before the target (target not occluded)
            self._reest_fail_reason = "PERCEPTION_FAILED"
            ok = self._do_target_reestimation()
            if not ok:
                self._fail(getattr(self, "_reest_fail_reason", "PERCEPTION_FAILED")); return
            self._enter_phase("TARGET_REESTIMATION")
        elif n == 0:
            self._fail("OBJECT_DROPPED")
        elif elapsed > self._path_dur + 1.8:
            self._fail("SLIPPING" if n <= 1 else "IK_FAILED")

    def _place_after(self, elapsed: float) -> None:
        d = self.data
        self._creep_tighten()
        # P3.1 slip fault: loss of grip during the final lowering, a few cm above the target (a
        # physically reproducible slip that does not require dropping the cup from transport height).
        p31 = self.cfg.get("p3_1", {})
        if (self._fault == "slip" and not self._fault_fired and self._recovery_attempts == 0
                and elapsed >= float(p31.get("slip_place_frac", 0.80)) * self._path_dur):
            self._fault_fired = True
            self._fault_triggered = True
            self._metrics["fault_triggered"] = True
            self._metrics["slip_trigger_phase"] = "PLACE"
            self._start_jaw(0.056, 160.0)
            self._event("FAULT_SLIP_TRIGGER", {"phase": "PLACE", "jaw_target": 0.056,
                                               "adapter_z": round(float(d.xpos[self.BASE][2]), 4),
                                               "cup_z": round(float(d.xpos[self.CUP_BID][2]), 4)})
        if self._fault == "slip" and self._fault_fired and self._recovery_attempts == 0 and self._contact_state in ("SLIPPING", "OBJECT_DROPPED"):
            self._fail("SLIPPING")
            return
        cup = d.xpos[self.CUP_BID]
        cs = self._adapter_contacts(); n = len(cs)
        pad_c = any(c["geom"] == "p2_target_pad_geom" for c in self._cup_contacts())
        self._metrics["place_contacts"] = max(int(self._metrics["place_contacts"]), n)
        if self._contact_state == "OBJECT_DROPPED" and not pad_c:
            self._fail("OBJECT_DROPPED"); return
        if self._contact_state == "CONTACT_ABNORMAL" and not pad_c:
            self._fail("CONTACT_ABNORMAL"); return
        if self._contact_state == "SLIPPING" and self._path_done() and not pad_c:
            self._fail("SLIPPING"); return
        if not self._path_done():
            return
        # near pad / contact check
        if elapsed < self._path_dur + 0.28:
            return
        rest_cup_z = self.table_z + 0.004 + float(self.cup_meta["half_height"])
        if pad_c and (n >= 1 or float(cup[2]) <= rest_cup_z + 0.014):
            # P3.1 v3: relieve the pad/target-pad pinch before opening.  With stiff pads and the cup
            # already touching the target pad, opening directly could eject the cup (espresso at T2,
            # +-20 deg; CONTROL_UNSTABLE at ~0.24 s after jaw opening).  Lift the still-closed gripper
            # by a few mm first, then open in the air and let the cup settle the last few mm onto the
            # soft target pad.
            relief_z = float(self.cfg.get("p3_1", {}).get("place_relief_z_m", 0.0))
            if (not self._place_relief_started) and n >= 1 and relief_z > 0.0:
                self._place_relief_started = True
                rp = np.array(self._plan_data["place"], dtype=float) + np.array([0.0, 0.0, relief_z])
                q, pe, re = self._ik_pose(rp, self._plan_data["R"], self._plan_data["ikq"]["place"], iters=180)
                if np.all(np.isfinite(q)) and pe < 0.020 and re < 8.0:
                    self._plan_data["place_relief"] = rp
                    self._metrics["place_relief_mm"] = round(relief_z * 1000.0, 1)
                    self._start_path([(rp, float(self.cfg.get("p3_1", {}).get("place_relief_s", 0.35)))], self._plan_data["R"], [q])
                    self._event("PLACE_RELIEF", {"dz_mm": round(relief_z * 1000.0, 1), "adapter_z": round(float(d.xpos[self.BASE][2]), 4)})
                    return
            if not self._path_done():
                return
            self._metrics["cup_z_place"] = round(float(cup[2]), 4)
            self._start_jaw(float(self.cfg["control"]["jaw_open"]), 900.0)
            self._enter_phase("GRIPPER_OPEN_PLACE")
        elif n == 0:
            self._fail("OBJECT_DROPPED")
        elif elapsed >= self._path_dur + 0.55 and self._place_lower_steps < 2:
            # contact-based lowering: if the cup is not yet touching the target pad, lower the
            # adapative place reference in small 6 mm steps (never open in mid-air).
            self._place_lower_steps += 1
            self._metrics["place_lower_steps"] = self._place_lower_steps
            self._plan_data["place"][2] -= 0.006
            q, pe, re = self._ik_pose(self._plan_data["place"], self._plan_data["R"], self._plan_data["ikq"]["place"], iters=200)
            self._plan_data["ikq"]["place"] = q
            self._start_path([(self._plan_data["place"], 0.5)], self._plan_data["R"], [q])
            self._event("PLACE_LOWER", {"step": self._place_lower_steps, "z": round(float(self._plan_data["place"][2]), 4)})
        elif elapsed > self._path_dur + 2.0:
            self._fail("PLACE_FAILED")

    # For the required flow name list we keep PLACE -> RELEASE_VERIFY; GRIPPER_OPEN_PLACE is a short hidden
    # sub-phase that transfers into RELEASE_VERIFY after opening+retreat.
    def _release_after(self, elapsed: float) -> None:
        d = self.data
        if self._phase == "GRIPPER_OPEN_PLACE":
            # open jaws; then retreat in RELEASE_VERIFY
            if elapsed >= 0.95:
                self._start_path([(self._plan_data["retreat"], 1.2)], self._plan_data["R"], [self._plan_data["ikq"]["retreat"]])
                self._enter_phase("RELEASE_VERIFY")
            return
        cs = self._adapter_contacts()
        if not self._path_done() or elapsed < self._path_dur + 0.75:
            return
        if not getattr(self, "_verify_obs_done", False):
            self._verify_obs_done = True
            obs = self._observe("verify")
            self._perception["verify"] = obs
        obs = self._perception.get("verify") or {}
        cup_o = obs.get("cup"); tgt_o = obs.get("target")
        cup = d.xpos[self.CUP_BID]
        tp = d.mocap_pos[self.TARGET_MOCAP]
        hh = float(self.cup_meta["half_height"])
        target_rest_z = self.table_z + 0.004 + hh
        xy_err_phys = float(math.hypot(cup[0] - tp[0], cup[1] - tp[1]) * 1000.0)
        z_err = float((cup[2] - target_rest_z) * 1000.0)
        vel = self._cup_speed()
        cc = self._cup_contacts()
        on_pad = any(c["geom"] == "p2_target_pad_geom" for c in cc)
        acc = self.cfg["accept"]
        # Target reference is the unoccluded estimate from TARGET_REESTIMATION.  Once the cup sits on
        # the target pad, the teal marker is largely occluded and a fresh centroid would be biased.
        ref = self._target_est
        xy_est = float(math.hypot(float(cup_o["x"]) - float(ref[0]), float(cup_o["y"]) - float(ref[1])) * 1000.0) if (cup_o is not None and ref is not None) else None
        # P3.1 post-release verification: RGB-D cup vs re-estimated target + real pad support + speed.
        p31 = self.cfg.get("p3_1", {})
        tol = float(p31.get("place_verify_tol_mm", 8.0))
        accept_xy = float(p31.get("place_accept_mm", 20.0))
        max_corr = int(p31.get("max_place_corrections", 2))
        base_ok = (cup_o is not None and xy_est is not None
                   and abs(z_err) <= float(acc["z_tol_mm"]) and vel < float(acc["speed_tol_mps"])
                   and len(cs) == 0 and on_pad
                   and self._task["flags"]["lift"] and self._task["flags"]["transport"])
        within_tol = bool(base_ok and xy_est <= tol)
        # If the allowed corrections are exhausted, accept only if BOTH the RGB-D verify and the
        # physical final position are within the P3.1 acceptance limit (20 mm, not widened).
        accepted_at_limit = bool(base_ok and self._place_adjustments >= max_corr
                                 and xy_est <= accept_xy and xy_err_phys <= accept_xy)
        ok = within_tol or accepted_at_limit
        self._metrics["place_error_verify_mm"] = None if xy_est is None else round(xy_est, 2)
        self._metrics["place_accept_used"] = bool(accepted_at_limit and not within_tol)
        self._metrics["place_verify_tol_mm"] = tol
        self._metrics["place_accept_mm"] = accept_xy
        self._metrics["verify_on_pad"] = bool(on_pad)
        self._metrics["verify_adapter_contacts"] = len(cs)
        self._metrics["verify_cup_z_err_mm"] = round(z_err, 2)
        self._metrics["verify_cup_speed"] = round(vel, 4)
        self._metrics["verify_flags"] = [self._task["flags"].get("lift"), self._task["flags"].get("transport")]
        self._metrics["verify_cup_est"] = None if cup_o is None else [cup_o.get("x"), cup_o.get("y")]
        self._metrics["verify_target_est"] = None if tgt_o is None else [tgt_o.get("x"), tgt_o.get("y")]
        self._metrics["cup_xy_err_mm_final"] = round(xy_err_phys, 2)
        self._metrics["cup_z_err_mm_final"] = round(z_err, 2)
        self._metrics["cup_speed_final"] = round(vel, 5)
        self._metrics["cup_on_target_pad"] = bool(on_pad)
        self._metrics["cup_supported"] = bool(on_pad and abs(z_err) <= float(acc["z_tol_mm"]))
        if ok:
            self._task["flags"]["place"] = True
            self._complete()
        elif elapsed > self._path_dur + 1.7:
            self._fail("PLACE_FAILED")

    # ------------------------------------------------------------------ snapshot
    def task_state(self) -> dict[str, Any]:
        d = self.data
        cup = d.xpos[self.CUP_BID]
        tp = d.mocap_pos[self.TARGET_MOCAP]
        return {
            "phase": self._phase, "active": bool(self._task["active"]), "done": bool(self._task["done"]),
            "success": bool(self._task["success"]), "failed": bool(self._task["failed"]),
            "fail_reason": self._task["fail_reason"], "trial_id": self._task.get("trial_id"),
            "fault": self._task.get("fault"), "flags": dict(self._task["flags"]),
            "recovered": bool(self._task.get("recovered", False)),
            "recovery": self._task.get("recovery"),
            "task_time_s": round(float(d.time - self._task_t0), 3),
            "phase_elapsed_s": round(float(d.time - self._phase_t0), 3),
            "cup_height": round(float(cup[2]), 4),
            "cup_xy_error_mm": round(float(math.hypot(cup[0] - tp[0], cup[1] - tp[1]) * 1000.0), 2),
            "adapter_gap": round(float(np.linalg.norm(d.xpos[self.JAW_BODY["pos"]] - d.xpos[self.JAW_BODY["neg"]])), 4),
            "adapter_contacts": len(self._adapter_contacts()),
            "contact_state": self._contact_state,
            "slip_events": int(self._slip_events), "drop_events": int(self._drop_events),
            "target_xy": [round(float(tp[0]), 5), round(float(tp[1]), 5)],
            "cup_resting_contacts": [c["geom"] for c in self._cup_contacts() if c["geom"] in ("p2_target_pad_geom", "p2_table_top")],
            "events": [dict(e) for e in self._events][-40:],
            "trial_serial": self._trial_serial,
            "history": [dict(h) for h in self.history[-8:]],
            "metrics": {k: v for k, v in self._metrics.items() if k not in ("phase_timeline",)},
        }

    def snapshot_p2(self) -> dict[str, Any]:
        d = self.data
        tp = d.mocap_pos[self.TARGET_MOCAP]
        ad = d.xpos[self.BASE]
        cup = d.xpos[self.CUP_BID]
        plan = getattr(self, "_plan_data", None)
        ref = None
        if self._task["active"] and self._path:
            rp, rr = self._ref_pose()
            ref = [round(float(v), 5) for v in rp]
        per = self._perception.get("initial")
        reest = self._perception.get("reestimate")
        obs_seq = self._obs_seq
        verify = self._perception.get("verify")
        recov = self._perception.get("recovery")
        p_out = None
        if per is not None:
            p_out = {"ok": per["ok"], "cup": per["cup"], "target": per["target"], "obstacle": per["obstacle"],
                     "table": per["table"], "errors": per["errors"], "timing_ms": per["timing_ms"],
                     "eval": per["eval"], "stage": "initial",
                     "reestimate": None if reest is None else {"ok": reest["ok"], "target": reest["target"], "obstacle": reest["obstacle"], "cup_inhand": reest.get("cup_inhand"), "errors": reest["errors"], "eval": reest["eval"], "timing_ms": reest["timing_ms"]},
                     "verify": None if verify is None else {"ok": verify["ok"], "cup": verify.get("cup"), "target": verify.get("target"), "errors": verify["errors"], "eval": verify["eval"], "timing_ms": verify["timing_ms"]},
                     "recovery": None if recov is None else {"ok": recov["ok"], "cup": recov.get("cup"), "target": recov.get("target"), "errors": recov["errors"], "eval": recov["eval"], "timing_ms": recov["timing_ms"]},
                     "image_rgb": f"/api/p2/observation/{P3_SCENARIO_ID}?kind=rgb&seq={obs_seq}",
                     "image_overlay": f"/api/p2/observation/{P3_SCENARIO_ID}?kind=overlay&seq={obs_seq}"}
        return {
            "cup_type": self.cup_type,
            "cup_label": self.cup_meta.get("label"),
            "handle_applicable": bool(self.cup_meta.get("handle", False)),
            "handle_dir_requested_deg": self._trial_setup.get("handle_dir_deg"),
            "recovery_state": self._recovery,
            "p3_1": {
                "ik_precheck_ok": self._metrics.get("ik_precheck_ok"),
                "ik_precheck_attempts": self._metrics.get("ik_precheck_attempts", 0),
                "fallback_used": self._metrics.get("fallback_used"),
                "fallback_label": self._metrics.get("fallback_label"),
                "ik_alt_realigned_yaw": self._metrics.get("ik_alt_realigned_yaw"),
                "ik_unreachable": self._metrics.get("ik_unreachable"),
                "handle_outside_design": self._metrics.get("handle_outside_design"),
                "safe_state_ok": self._metrics.get("safe_state_ok"),
                "control_stable": self._metrics.get("control_stable"),
                "reachability_ok": self._metrics.get("reachability_ok"),
                "recovery_flow": self._metrics.get("recovery_flow"),
                "grip_drift_max_mm": self._metrics.get("grip_drift_max_mm", 0.0),
                "grip_stability_tighten": self._metrics.get("grip_stability_tighten", 0),
                "place_verify_tol_mm": self._metrics.get("place_verify_tol_mm"),
                "place_accept_mm": self._metrics.get("place_accept_mm"),
                "place_accept_used": self._metrics.get("place_accept_used"),
                "numeric_guard_triggered": self._metrics.get("numeric_guard_triggered"),
                "cup_inhand_xy_err_mm": self._metrics.get("cup_inhand_xy_err_mm"),
                "cup_xy_err_mm_final": self._metrics.get("cup_xy_err_mm_final"),
                "cup_supported": self._metrics.get("cup_supported"),
                "cup_on_target_pad": self._metrics.get("cup_on_target_pad"),
                "cup_speed_final": self._metrics.get("cup_speed_final"),
                "cup_resting_contacts": self._metrics.get("cup_resting_contacts", []),
            },
            "perception": p_out,
            "debug": bool(self.debug),
            "gt_debug": self._gt() if self.debug else None,
            "control": {"target": ref, "actual": [round(float(v), 5) for v in ad],
                        "cup": [round(float(v), 5) for v in cup],
                        "pos_err_mm": (None if ref is None else round(float(np.linalg.norm(np.array(ref) - ad) * 1000.0), 2)),
                        "rot_err_deg": None, "max_pos_err_mm": self._metrics.get("max_pos_err_mm"),
                        "max_rot_err_deg": self._metrics.get("max_rot_err_deg"),
                        "max_joint_step_rad": self._metrics.get("max_joint_step_rad"),
                        "max_joint_speed": self._metrics.get("max_joint_speed"),
                        "joint_limit_hits": self._metrics.get("joint_limit_hits"),
                        "mean_pos_err_mm": self._metrics.get("mean_pos_err_mm"),
                        "yaw_cmd_deg": self._metrics.get("yaw_cmd_deg"), "yaw_actual_deg": self._metrics.get("yaw_actual_deg"),
                        "yaw_err_deg": self._metrics.get("yaw_err_deg"), "yaw_response_deg": self._metrics.get("yaw_response_deg"),
                        "inhand_used": self._metrics.get("cup_inhand_used"), "inhand_offset_mm": self._metrics.get("inhand_offset_mm"),
                        "place_error_verify_mm": self._metrics.get("place_error_verify_mm"),
                        "place_adjustments": self._metrics.get("place_adjustments", 0),
                        "place_accept_used": self._metrics.get("place_accept_used"),
                        "place_verify_tol_mm": self._metrics.get("place_verify_tol_mm"),
                        "place_accept_mm": self._metrics.get("place_accept_mm"),
                        "cup_inhand_xy_err_mm": self._metrics.get("cup_inhand_xy_err_mm"),
                        "cup_xy_err_mm_final": self._metrics.get("cup_xy_err_mm_final"),
                        "cup_inhand": None if reest is None else reest.get("cup_inhand")},
            "contact": {"state": self._contact_state, "count": self._metrics.get("contact_count", 0),
                        "force_sum_N": self._metrics.get("contact_force_sum_N", 0.0),
                        "force_max_N": self._metrics.get("max_contact_force_N", 0.0),
                        "slip_events": int(self._slip_events), "drop_events": int(self._drop_events),
                        "handle_contacts": int(self._metrics.get("handle_contacts", 0)),
                        "blocker_contacts": int(self._metrics.get("blocker_contacts", 0)),
                        "collision_count": int(self._metrics.get("collision_count", 0)),
                        "contact_abnormal_count": int(self._metrics.get("contact_abnormal_count", 0)),
                        "grip_drift_max_mm": self._metrics.get("grip_drift_max_mm", 0.0),
                        "grip_stability_tighten": int(self._metrics.get("grip_stability_tighten", 0)),
                        "contact_states": self._metrics.get("contact_states", [])[-20:]},
            "reset": self.reset_info,
            "target": {"x": round(float(tp[0]), 5), "y": round(float(tp[1]), 5), "id": self.target_id},
            "target_pose_browser": [round(float(tp[0]), 5), round(self.table_z + 0.0012, 5), round(float(-tp[1]), 5), 1, 0, 0, 0],
            "observation_seq": int(obs_seq),
            "plan": None if plan is None else {"ik_ok": plan.get("ik_ok"), "ik_msg": plan.get("ik_msg"), "ik": plan.get("ik"),
                                                "yaw_deg_est": plan.get("yaw_deg_est"), "obstacle_near": plan.get("obstacle_near"),
                                                "obstacle_clearance": plan.get("obstacle_clearance"), "lift_z": plan.get("lift_z"),
                                                "yaw_cmd_deg": plan.get("yaw_cmd_deg"), "handle_dir_deg": plan.get("handle_dir_deg"),
                                                "inhand_used": plan.get("inhand_used"), "inhand_offset": plan.get("inhand_offset"),
                                                "place_arm": plan.get("place_arm"), "jaw_close": plan.get("jaw_close"),
                                                "fallback_used": plan.get("fallback_used"), "fallback_label": plan.get("fallback_label"),
                                                "ik_unreachable": plan.get("ik_unreachable"), "ik_min_joint_margin_rad": plan.get("ik_min_joint_margin_rad"),
                                                "ik_precheck_attempts": plan.get("ik_precheck_attempts")},
        }


class P3SimSession(SimSession):
    """WebSocket session wrapper for the P2 adaptive scenario."""

    def __init__(self, scenario_id: str = P3_SCENARIO_ID) -> None:
        self.scenario_id = scenario_id
        self.cfg = get_scenario_config(scenario_id)
        self.defaults = json.loads((ROOT / "config" / "scenarios.json").read_text(encoding="utf-8"))["defaults"]
        self.p2cfg = json.loads(P3_CONFIG_PATH.read_text(encoding="utf-8"))
        self.rate_hz = float(self.p2cfg.get("rate_hz", 60))
        self.dt = float(self.p2cfg.get("timestep", 0.001))
        self.substeps = int(self.p2cfg.get("substeps", 8))
        self.adapters = make_adapters(scenario_id)
        self._lock = threading.RLock()
        self.clients = 0
        self.paused = False
        self._running = True
        self.seq = 0
        self._fps = 60.0
        self._last_fps_time = time.perf_counter()
        self._fps_frames = 0
        self.env = P3Env(save_observations=False)
        self._pending_observe = True
        self._pending_cup: str | None = None
        self._pending_yaw: float | None = None
        self.model = self.env.model
        self.data = self.env.data
        self._primary = "talos"
        self._primary_adapter = self.adapters[0]
        self._thread = threading.Thread(target=self._loop, name=f"ersim-{scenario_id}", daemon=True)
        self._thread.start()

    def _reset_locked(self, reset_seq: bool = True) -> None:
        self.env.reset(recovery=True)
        # GL renderer must be used from one thread only; the sim thread renders the idle observation.
        self._pending_observe = True
        self.paused = False
        self._last_fps_time = time.perf_counter()
        self._fps_frames = 0
        self._fps = float(self.rate_hz)
        if reset_seq:
            self.seq = 0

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
                self._last_fps_time = time.perf_counter(); self._fps_frames = 0
                return {"type": "ack", "action": "reset", "ok": True}
            if action == "pause":
                self.paused = True
                return {"type": "ack", "action": "pause", "ok": True}
            if action == "resume":
                self.paused = False
                self._last_fps_time = time.perf_counter(); self._fps_frames = 0
                return {"type": "ack", "action": "resume", "ok": True}
            if action == "start_task":
                res = self.env.start_task(fault=(payload.get("fault") or None), recovery=payload.get("recovery", True),
                                          allow_adjust=payload.get("allow_adjust", True))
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
            if action == "select_target":
                tk = payload.get("target_key")
                res = self.env.set_target(target_key=str(tk) if tk is not None else None,
                                          x=payload.get("x"), y=payload.get("y"))
                if not res.get("ok"):
                    return {"type": "error", "message": res.get("error", "invalid target")}
                self._pending_observe = True
                return {"type": "ack", "action": "select_target", "ok": True, **res}
            if action == "set_debug":
                res = self.env.set_debug(bool(payload.get("on", True)))
                return {"type": "ack", "action": "set_debug", "ok": True, **res}
            if action == "select_cup":
                ct = str(payload.get("cup_type", ""))
                if ct not in self.env.cup_types:
                    return {"type": "error", "message": f"unknown cup type: {ct}"}
                if self.env._task["active"]:
                    return {"type": "error", "message": "cannot change cup type while a task is active"}
                # The model rebuild + GL renderer recreation must run on the sim thread (thread-affine
                # MuJoCo GL context); the command only queues it.
                self._pending_cup = ct
                return {"type": "ack", "action": "select_cup", "ok": True, "cup_type": ct, "queued": True}
            if action == "set_yaw":
                if self.env._task["active"]:
                    return {"type": "error", "message": "cannot change handle direction while a task is active"}
                try:
                    val = float(payload.get("yaw_deg", 0.0))
                except Exception:
                    return {"type": "error", "message": "invalid yaw_deg"}
                val = max(-20.0, min(20.0, val))
                # Reset runs on the sim thread (same as select_cup) so the WS event loop never blocks.
                self._pending_yaw = val
                return {"type": "ack", "action": "set_yaw", "ok": True, "yaw_deg": val, "cup_type": self.env.cup_type, "queued": True}
            if action in ("gripper_open", "gripper_close", "gripper_test"):
                want_open = action == "gripper_open" or (action == "gripper_test" and self.env.data.ctrl[self.env.JAW_ACT["pos"]] < 0.05)
                res = self.env.manual_jaw(want_open)
                if not res.get("ok"):
                    return {"type": "error", "message": res.get("error", "gripper test unavailable")}
                return {"type": "ack", "action": action, "ok": True, **res}
            if action == "step":
                if not self.paused:
                    return {"type": "error", "message": "pause the simulation before single-step"}
                for _ in range(self.substeps):
                    self.env.tick()
                self.seq += 1
                return {"type": "ack", "action": "step", "ok": True, "sim_time": _f(self.env.data.time, 4), "seq": int(self.seq)}
            return {"type": "error", "message": f"unknown action: {action}"}

    def observation_png(self, kind: str = "overlay") -> bytes | None:
        with self._lock:
            return self.env.latest_overlay_png if kind == "overlay" else self.env.latest_rgb_png

    def _loop(self) -> None:
        """Sim thread entry; close the thread-affine MuJoCo GL renderer on its OWN thread on exit."""
        try:
            self._loop_inner()
        finally:
            env = getattr(self, "env", None)
            r = getattr(env, "_renderer", None)
            if r is not None:
                try:
                    r.close()
                except Exception:
                    pass
                env._renderer = None

    def _loop_inner(self) -> None:
        """Sim thread loop: (re)render the idle observation here because the MuJoCo GL renderer's
        context is thread-affine.  All other observations (task start / target re-estimate) also
        run inside this thread via env.tick()."""
        interval = 1.0 / self.rate_hz
        target = time.perf_counter()
        with self._lock:
            self._apply_pending_cup_locked()
            try:
                self.env._do_initial_observation()
            except Exception:
                pass
            self._pending_observe = False
        while self._running:
            with self._lock:
                if self._pending_cup is not None:
                    self._apply_pending_cup_locked()
                if self._pending_yaw is not None:
                    self._apply_pending_yaw_locked()
                if self._pending_observe and self.clients > 0 and not self.env._task["active"]:
                    try:
                        self.env._do_initial_observation()
                    except Exception:
                        pass
                    self._pending_observe = False
                should_step = self.clients > 0 and not self.paused and self._running
                if should_step:
                    self._step_tick_locked()
            now = time.perf_counter()
            target += interval
            delay = target - now
            if delay > 0:
                time.sleep(min(delay, interval))
            elif delay < -0.25:
                target = time.perf_counter()

    def _apply_pending_cup_locked(self) -> None:
        ct = self._pending_cup
        if ct is None:
            return
        self._pending_cup = None
        try:
            old_r = getattr(self.env, "_renderer", None)
            if old_r is not None:
                try:
                    old_r.close()
                except Exception:
                    pass
                self.env._renderer = None
            prev = dict(self.env._trial_setup)
            tk = prev.get("target_key", "T0")
            if self.env.target_id in self.p2cfg["targets_mj"]:
                tk = self.env.target_id
            self.env.rebuild_for_cup(ct)
            self.env.reset(cup_type=ct, cup_key=prev.get("cup_key", "S0"),
                           target_key=tk if tk in self.p2cfg["targets_mj"] else "T0",
                           yaw_deg=prev.get("handle_dir_deg") or 0.0,
                           gripper_init=prev.get("gripper_init", self.env.cfg["control"]["jaw_open"]),
                           cup_friction=prev.get("cup_friction"), cup_mass=prev.get("cup_mass"),
                           recovery=True)
            self.env.set_target(target_key=tk if tk in self.p2cfg["targets_mj"] else "T0")
            self.paused = False
            self.seq = 0
            self._pending_observe = True
            self._last_fps_time = time.perf_counter(); self._fps_frames = 0
        except Exception as e:
            print(f"[P3SimSession] select_cup failed: {type(e).__name__}: {e}", flush=True)

    def _apply_pending_yaw_locked(self) -> None:
        val = self._pending_yaw
        if val is None:
            return
        self._pending_yaw = None
        try:
            prev = dict(self.env._trial_setup)
            tk = prev.get("target_key", "T0")
            if self.env.target_id in self.p2cfg["targets_mj"]:
                tk = self.env.target_id
            self.env.reset(cup_type=self.env.cup_type, cup_key=prev.get("cup_key", "S0"),
                           target_key=tk if tk in self.p2cfg["targets_mj"] else "T0",
                           yaw_deg=val if self.env.cup_meta.get("handle", False) else 0.0,
                           gripper_init=prev.get("gripper_init"), cup_friction=prev.get("cup_friction"),
                           cup_mass=prev.get("cup_mass"), recovery=True)
            self.env.set_target(target_key=tk if tk in self.p2cfg["targets_mj"] else "T0")
            self.paused = False
            self.seq = 0
            self._pending_observe = True
            self._last_fps_time = time.perf_counter(); self._fps_frames = 0
        except Exception as e:
            print(f"[P3SimSession] set_yaw failed: {type(e).__name__}: {e}", flush=True)

    def snapshot_state(self) -> dict[str, Any]:
        with self._lock:
            m, d = self.model, self.data
            env = self.env
            ts = env.task_state()
            p2 = env.snapshot_p2()
            rv = self._primary_adapter.visual_state(m, d)
            bodies = {k: v for k, v in rv["bodies"].items() if not k.startswith("gripper_right")}
            for key, bid in [("cup_adapter_base", env.BASE), ("adapter_jaw_pos", env.JAW_BODY["pos"]), ("adapter_jaw_neg", env.JAW_BODY["neg"])]:
                bodies[key] = _round([*mj_vec_to_browser(d.xpos[bid]), *mj_quat_to_browser(d.xquat[bid])], 5)
            cup_b = d.xpos[env.CUP_BID]
            props = {f"cup_{env.cup_type}": _round([*mj_vec_to_browser(cup_b), *mj_quat_to_browser(d.xquat[env.CUP_BID])], 5)}
            pairs = []
            for i in range(min(d.ncon, 12)):
                c = d.contact[i]
                b1 = m.body(int(m.geom_bodyid[int(c.geom1)])).name
                b2 = m.body(int(m.geom_bodyid[int(c.geom2)])).name
                pairs.append({"a": b1, "b": b2, "geom_a": m.geom(int(c.geom1)).name or "", "geom_b": m.geom(int(c.geom2)).name or "",
                              "point": _round(mj_vec_to_browser(c.pos), 3)})
            root_body = int(m.body("base_link").id)
            state = {
                "type": "state", "scenario": self.scenario_id, "seq": int(self.seq), "sim_time": _f(d.time, 4),
                "paused": bool(self.paused), "mode": "adaptive_task" if ts["active"] else ("completed" if ts["success"] else "idle"),
                "robots": {"talos": {"bodies": bodies}}, "props": props, "controls": {}, "targets": {},
                "contacts": {"count": int(d.ncon), "robot_robot": 0, "pairs": pairs},
                "task": ts, "p2": p2, "p3": p2, "target_pose": p2["target_pose_browser"],
                "telemetry": {"fps": round(float(self._fps), 1), "steps": int(self.seq),
                              "root_height": round(float(d.xpos[root_body][2]), 4),
                              "robot_heights": {"talos": round(float(d.xpos[root_body][2]), 4)}, "gravity": 9.81,
                              "cup_height": ts["cup_height"], "grasp_phase": ts["phase"], "fixed_base": True,
                              "contact_state": ts["contact_state"]},
            }
            return state

    def stats(self) -> dict[str, Any]:
        with self._lock:
            return {"scenario": self.scenario_id, "clients": self.clients, "paused": self.paused, "seq": self.seq,
                    "sim_time": _f(self.data.time, 4), "mode": self.env.task_state()["phase"]}
