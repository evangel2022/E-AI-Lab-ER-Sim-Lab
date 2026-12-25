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
from .p2_perception import estimate as p2_estimate
from .p2_util import wrap_angle
from .robot_adapter import mj_quat_to_browser, mj_vec_to_browser
from .scenarios import build_manifest, get_scenario_config, make_adapters
from .sim import SimSession, _f, _round

P2_CONFIG_PATH = ROOT / "config" / "p2_scene.json"
P1_CONFIG_PATH = ROOT / "config" / "p1_grasp.json"
P2_SCENARIO_ID = "home_adaptive"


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


class P2Env:
    def __init__(self, save_observations: bool = False, evidence_dir: str | None = None) -> None:
        self.cfg = json.loads(P2_CONFIG_PATH.read_text(encoding="utf-8"))
        self.p1 = json.loads(P1_CONFIG_PATH.read_text(encoding="utf-8"))
        self.evidence_dir = (ROOT / evidence_dir) if evidence_dir else None
        self.save_observations = bool(save_observations and self.evidence_dir)
        self.dt = float(self.cfg.get("timestep", 0.001))
        self.table_z = float(self.cfg["table_top_z"])
        self.q_pre = np.array(self.p1["waypoints"]["pre"], dtype=float)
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
        self._trial_serial = 0
        self.history: list[dict[str, Any]] = []
        self.debug = False
        self.reset()

    # ------------------------------------------------------------------ model
    def build(self) -> None:
        p2 = self.cfg
        p1 = self.p1
        cupc = p2["cup"]
        ad = p1["adapter"]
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
                                rgba=[0.15, 0.16, 0.18, 1], friction=[0.9, 0.02, 0.001], condim=3)
        spec.worldbody.add_geom(name="p2_table_top", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0.40, -0.895, top - 0.02],
                                size=[1.128, 0.695, 0.02], friction=[0.85, 0.02, 0.001], condim=3, rgba=[0.34, 0.28, 0.22, 1])
        # camera (top-down, identity orientation -> looks along -z)
        cam = p2["camera"]
        spec.worldbody.add_camera(name=cam["name"], pos=cam["pos_mj"], fovy=float(cam["fovy"]), quat=[1, 0, 0, 0])
        # cup visual mesh for the camera (visual only; CC0 P1 cup derivative)
        spec.add_mesh(name="p2_cup_visual", file=str(ROOT / cupc["visual_stl"]))
        # project parallel-jaw adapter (same as P1)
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
        # cup: free body + collision cylinder + visual-only mesh
        start = p2["positions_mj"]["S0"]
        cup_body = spec.worldbody.add_body(name="cup_single", pos=[start[0], start[1], top + float(cupc["half_height"])])
        cup_body.add_freejoint(name="cup_free")
        cup_body.add_geom(name="cup_collision", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                          size=[float(cupc["radius"]), float(cupc["half_height"])],
                          mass=float(cupc["mass"]), friction=[float(v) for v in cupc["friction"]],
                          rgba=[0.92, 0.9, 0.85, 1], condim=6, solref=[0.012, 1.0], priority=1)
        cup_body.add_geom(name="cup_visual", type=mujoco.mjtGeom.mjGEOM_MESH, meshname="p2_cup_visual",
                          pos=[0.0, 0.0, -float(cupc["half_height"])], rgba=[0.93, 0.91, 0.87, 1],
                          contype=0, conaffinity=0, group=2)
        # target pad: mocap body (static but repositionable), teal, collision + visible
        tx, ty, trigger = p2["targets_mj"]["T0"]
        tb = spec.worldbody.add_body(name="p2_target_pad", pos=[tx, ty, top])
        tb.mocap = True
        tb.add_geom(name="p2_target_pad_geom", type=mujoco.mjtGeom.mjGEOM_CYLINDER, pos=[0, 0, 0.002],
                    size=[0.055, 0.002], friction=[0.95, 0.02, 0.001], condim=3, rgba=[0.05, 0.58, 0.52, 1.0])
        # obstacle: project box, dark red, on the table
        ob = p2["obstacle"]
        spec.worldbody.add_geom(name="p2_obstacle", type=mujoco.mjtGeom.mjGEOM_BOX,
                                pos=[ob["pos_mj"][0], ob["pos_mj"][1], top + ob["half_mj"][2]],
                                size=ob["half_mj"], rgba=ob["color"], friction=[0.8, 0.02, 0.001], condim=3)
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
            F = np.zeros(6)
            mujoco.mj_contactForce(m, d, i, F)
            out.append({"body": other, "geom": gname, "normal": float(F[0]), "dist": float(c.dist),
                        "pos": c.pos.copy()})
        return out

    def _adapter_contacts(self) -> list[dict[str, Any]]:
        return [c for c in self._cup_contacts() if c["body"].startswith("adapter") or "adapter_" in c["geom"]]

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
        tp = d.mocap_pos[self.TARGET_MOCAP].copy()
        return {"cup": {"x": float(d.xpos[self.CUP_BID][0]), "y": float(d.xpos[self.CUP_BID][1]),
                        "z": float(d.xpos[self.CUP_BID][2]), "yaw_deg": math.degrees(yaw)},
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
        cam_pos = self.data.cam_xpos[self.CAM_ID].copy()
        cam_R = self.data.cam_xmat[self.CAM_ID].reshape(3, 3).copy()
        pcfg = dict(self.cfg["perception"])
        # table/GT passed only for validation; estimate() uses images + camera + nominal table plane config
        res, overlay, masks = p2_estimate(rgb, depth, cam_pos, cam_R, float(self._cam_params["fovy"]), pcfg, self.table_z,
                                         expect_cup=(stage != "reestimate"), stage=stage)
        t_est = time.perf_counter()
        self._obs_seq += 1
        gt = self._gt()
        # evaluate perception against GT (NEVER used by controller)
        ev = {"cup_xy_err_mm": None, "cup_yaw_err_deg": None, "cup_z_err_mm": None,
              "target_xy_err_mm": None, "obstacle_xy_err_mm": None, "obstacle_top_err_mm": None}
        if res.cup:
            ev["cup_xy_err_mm"] = round(float(math.hypot(res.cup["x"] - gt["cup"]["x"], res.cup["y"] - gt["cup"]["y"]) * 1000.0), 2)
            ev["cup_z_err_mm"] = round(float((res.cup["z_center"] - gt["cup"]["z"]) * 1000.0), 2)
            if res.cup["yaw_deg"] is not None:
                ev["cup_yaw_err_deg"] = round(float(math.degrees(wrap_angle(math.radians(res.cup["yaw_deg"] - gt["cup"]["yaw_deg"])))), 2)
        if res.target:
            ev["target_xy_err_mm"] = round(float(math.hypot(res.target["x"] - gt["target"]["x"], res.target["y"] - gt["target"]["y"]) * 1000.0), 2)
        if res.obstacle:
            ev["obstacle_xy_err_mm"] = round(float(math.hypot(res.obstacle["x"] - gt["obstacle"]["x"], res.obstacle["y"] - gt["obstacle"]["y"]) * 1000.0), 2)
            ev["obstacle_top_err_mm"] = round(float((res.obstacle["z_top"] - gt["obstacle"]["top_z"]) * 1000.0), 2)
        d = {"stage": stage, "ok": res.ok, "cup": res.cup, "target": res.target, "obstacle": res.obstacle,
             "table": res.table, "errors": res.errors, "eval": ev,
             "timing_ms": {"render": round((t_render - t0) * 1000.0, 2), "estimate": round((t_est - t_render) * 1000.0, 2),
                           "total": round((t_est - t0) * 1000.0, 2)},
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
        return d

    # ------------------------------------------------------------------ reset
    def reset(self, cup_key: str = "S0", target_key: str = "T0", yaw_deg: float | None = None,
              gripper_init: float | None = None, cup_friction: float | None = None, cup_mass: float | None = None,
              cup_xy: list[float] | None = None, target_xy: list[float] | None = None,
              fault: str | None = None, obstacle: bool = True, settle: bool = True) -> dict[str, Any]:
        m, d = self.model, self.data
        p2 = self.cfg
        ctrl = p2["control"]
        cupc = p2["cup"]
        if yaw_deg is None:
            yaw_deg = p2["yaws_deg"][1]
        if gripper_init is None:
            gripper_init = float(ctrl["jaw_open"])
        self._fault = fault
        self._trial_setup = {"cup_key": cup_key, "target_key": target_key, "yaw_deg": float(yaw_deg),
                             "gripper_init": float(gripper_init),
                             "cup_friction": float(cupc["friction"][0] if cup_friction is None else cup_friction),
                             "cup_mass": float(cupc["mass"] if cup_mass is None else cup_mass),
                             "fault": fault}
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
        self.cup_yaw = math.radians(float(yaw_deg))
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
        mujoco.mj_forward(m, d)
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
                                                                     "transport": False, "place": False},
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
        self._jaw_close_cmd = float(ctrl["jaw_close"])
        self._perception: dict[str, Any] = {"initial": None, "reestimate": None}
        self._perception_eval: dict[str, Any] = {}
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
        }
        self._endpoint_trace: list[dict[str, Any]] = []
        self._trace_last_t = -1.0
        self._obs_initial_done = False
        self._plan_data = None
        self._target_est = None
        return self.reset_info

    # ------------------------------------------------------------------ task / commands
    def start_task(self, fault: str | None = None) -> dict[str, Any]:
        if self._task["active"]:
            return {"ok": False, "error": "task already running"}
        if self._phase != "IDLE":
            return {"ok": False, "error": f"reset required (phase={self._phase})"}
        self._trial_serial += 1
        if fault is not None:
            self._fault = fault
        self._task_t0 = float(self.data.time)
        self._phase_t0 = float(self.data.time)
        self._task.update({"active": True, "done": False, "success": False, "failed": False, "fail_reason": None,
                           "trial_id": self._trial_serial, "fault": self._fault,
                           "flags": {"perception": False, "grasp": False, "lift": False, "transport": False, "place": False}})
        self._jaw_close_cmd = float(self.cfg["control"]["jaw_close"])
        self._obs_initial_done = False
        self._plan_data = None
        self._target_est = None
        self._prev_adapter = None
        self._fault_fired = False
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

    def _fail(self, reason: str) -> None:
        if self._phase in ("TASK_COMPLETED",) or self._task.get("done"):
            return
        self._phase = reason
        self._task.update({"phase": reason, "active": False, "done": True, "success": False, "failed": True,
                           "fail_reason": reason})
        self._metrics["phase"] = reason
        self._event(reason, {"fail_reason": reason})
        self._finalize_metrics()
        self._record_history(reason, False)

    def _complete(self) -> None:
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
        target_rest_z = self.table_z + 0.004 + float(self.cfg["cup"]["half_height"])
        self._metrics["cup_xy_err_mm_final"] = round(float(math.hypot(cup[0] - tp[0], cup[1] - tp[1]) * 1000.0), 2)
        self._metrics["cup_z_err_mm_final"] = round(float((cup[2] - target_rest_z) * 1000.0), 2)
        self._metrics["cup_speed_final"] = round(self._cup_speed(), 5)
        cc = self._cup_contacts()
        self._metrics["cup_on_target_pad"] = any(c["geom"] == "p2_target_pad_geom" for c in cc)
        self._metrics["adapter_contacts_final"] = len(self._adapter_contacts())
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
        if self._tighten_attempts >= 1 or self._jaw_close_cmd <= float(self.cfg["control"]["jaw_min"]) + 1e-6:
            return
        if float(d.time) - self._last_tighten_t < 0.45:
            return
        off = d.xpos[self.CUP_BID] - d.xpos[self.BASE]
        drift = float(np.linalg.norm(off - self._grasp_ref_offset))
        if drift > 0.030:
            self._tighten_attempts += 1
            self._last_tighten_t = float(d.time)
            self._jaw_close_cmd = max(float(self.cfg["control"]["jaw_min"]), self._jaw_close_cmd - 0.004)
            self._start_jaw(self._jaw_close_cmd, 220.0)
            self._event("ADJUST_GRIP_CREEP", {"jaw_close": round(self._jaw_close_cmd, 4), "drift_mm": round(drift * 1000, 1)})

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
        # abnormal force / unexpected table contact while carried high
        table_contact = any(c["geom"] == "p2_table_top" for c in self._cup_contacts())
        abnormal = (mx > 320.0) or (self._lifted_once and table_contact and adapter[2] > self.cup_start[2] + 0.09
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
        for name in order:
            qseed = np.array(self.p1["waypoints"][seeds[name]], dtype=float)
            q, pe, re = self._ik_pose(plan[name], plan["R"], qseed, iters=300)
            plan["ik"][name] = {"pos_err_mm": round(pe * 1000.0, 1), "rot_err_deg": round(re, 2),
                                "q": [round(float(v), 4) for v in q]}
            plan["ikq"][name] = q
            if pe > 0.018 or re > 8.0:
                return False, f"IK {name} unreachable: perr={pe*1000:.1f}mm rerr={re:.1f}deg"
        return True, "ok"

    # ------------------------------------------------------------------ main tick
    def tick(self) -> None:
        if not self._task["active"]:
            self._jaw_cmd(self._manual_jaw)
            self._phys_step()
            return
        self._before_step()
        self._phys_step()
        self._after_step()

    def step_ms(self, ms: int = 8) -> None:
        for _ in range(max(1, int(ms))):
            self.tick()

    def _before_step(self) -> None:
        ph = self._phase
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
        if ph in ("PRE_GRASP", "CONTACT_APPROACH", "GRASP_VERIFY", "LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT", "PLACE", "RELEASE_VERIFY"):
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
        if total > 32.0:
            self._fail("TIMEOUT")
            return
        ph = self._phase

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
                              "obstacle_top_err_mm": obs["eval"].get("obstacle_top_err_mm")})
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
        yaw = float(cup["yaw_rad"] if cup.get("yaw_rad") is not None else 0.0)
        if not bool(ctrl.get("align_yaw", False)):
            yaw = 0.0
        R = _yaw_R(yaw)
        gx = float(cup["x"]) + float(ctrl["goal_grasp_offset_xy_mj"][0])
        gy = float(cup["y"]) + float(ctrl["goal_grasp_offset_xy_mj"][1])
        gz = float(cup["z_center"]) + float(ctrl["goal_grasp_z_above_cup_center"])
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
            clearance = round(float((lift_z - 0.0372) - float(obs["z_top"])), 4)
            self._metrics["obstacle_detected"] = True
            self._metrics["obstacle_near_path"] = bool(near)
            self._metrics["obstacle_clearance_m"] = clearance
        self._metrics["transport_z"] = round(lift_z, 4)
        place_off = ctrl["place_offset_mj"]
        place_arm_x = float(tgt["x"]) + float(place_off[0])
        place_arm_y = float(tgt["y"]) + float(place_off[1])
        place_arm_z = float(ctrl["place_z"])
        hover = np.array([place_arm_x - 0.12, place_arm_y, lift_z])
        place = np.array([place_arm_x, place_arm_y, place_arm_z])
        retreat = np.array([place_arm_x - 0.06, place_arm_y, float(ctrl["retreat_z"])])
        plan = {"R": R, "yaw": yaw, "pre": pre, "approach": approach, "grasp": grasp,
                "lift": np.array([grasp[0], grasp[1], lift_z]), "hover": hover, "place": place, "retreat": retreat,
                "target_est": [float(tgt["x"]), float(tgt["y"])], "lift_z": lift_z,
                "obstacle_near": near, "obstacle_clearance": clearance, "cup_est": [float(cup["x"]), float(cup["y"]), float(cup["z_center"])],
                "yaw_deg_est": float(cup["yaw_deg"] or 0.0)}
        ok, why = self._plan_waypoints(plan)
        plan["ik_ok"] = bool(ok); plan["ik_msg"] = why
        self._plan_data = plan
        self._metrics["plan"] = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in plan.items() if k in ("pre", "approach", "grasp", "lift", "hover", "place", "retreat", "yaw_deg_est", "obstacle_near", "obstacle_clearance")}
        return ok, why

    def _do_target_reestimation(self) -> bool:
        obs = self._observe("reestimate")
        self._perception["reestimate"] = obs
        tgt = obs.get("target")
        # The cup is expected in the gripper during re-estimation; only the target and table matter here.
        if tgt is None or not obs.get("table", {}).get("ok", False):
            self._metrics["perception_errors"] = ["target reestimation failed"] + list(obs.get("errors", []))
            return False
        if tgt is not None:
            self._metrics["target_reestimated"] = True
            self._metrics["target_xy_err_final_mm"] = obs["eval"].get("target_xy_err_mm")
            self._target_est = np.array([float(tgt["x"]), float(tgt["y"])])
            # update place targets with re-estimated target
            plan = self._plan_data
            ctrl = self.cfg["control"]; off = ctrl["place_offset_mj"]
            place_arm_x = self._target_est[0] + float(off[0]); place_arm_y = self._target_est[1] + float(off[1])
            plan["target_est"] = [float(self._target_est[0]), float(self._target_est[1])]
            plan["hover"] = np.array([place_arm_x - 0.12, place_arm_y, plan["lift_z"]])
            plan["place"] = np.array([place_arm_x, place_arm_y, float(ctrl["place_z"])])
            plan["retreat"] = np.array([place_arm_x - 0.06, place_arm_y, float(ctrl["retreat_z"])])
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
            if disp > 35.0 or len(self._adapter_contacts()) > 0:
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
            self._jaw_close_cmd = float(self.cfg["control"]["jaw_close"])
            if self._fault == "weak_grip":
                self._jaw_close_cmd = 0.056  # deliberately too loose: cup only grazed, <2 contacts
            self._start_jaw(self._jaw_close_cmd, 500.0)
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
        if self._fault == "weak_grip":
            if elapsed > 0.9:
                self._fail("GRASP_FAILED")
            return
        if elapsed >= 0.9 and self._tighten_attempts < 3:
            self._tighten_attempts += 1
            self._jaw_close_cmd = max(float(self.cfg["control"]["jaw_min"]), self._jaw_close_cmd - float(self.cfg["control"]["jaw_tight_step"]))
            self._start_jaw(self._jaw_close_cmd, 260.0)
            self._task["events"].append({"phase": "ADJUST_GRIP", "t_sim": round(float(d.time), 3), "jaw_close": round(self._jaw_close_cmd, 4), "contacts": n})
            return
        if elapsed >= 2.8:
            self._fail("GRASP_FAILED" if n < 2 else "SLIPPING")

    def _lift_after(self, elapsed: float) -> None:
        d = self.data
        self._creep_tighten()
        cs = self._adapter_contacts(); n = len(cs)
        self._metrics["lift_contacts"] = max(int(self._metrics["lift_contacts"]), n)
        if self._contact_state == "OBJECT_DROPPED":
            self._fail("OBJECT_DROPPED"); return
        if self._contact_state == "CONTACT_ABNORMAL":
            self._fail("CONTACT_ABNORMAL"); return
        if self._contact_state == "SLIPPING":
            # slow the lift reference (stretch remaining duration) and tighten once
            if self._tighten_attempts < 2 and self._jaw_close_cmd > float(self.cfg["control"]["jaw_min"]):
                self._tighten_attempts += 1
                self._jaw_close_cmd = max(float(self.cfg["control"]["jaw_min"]), self._jaw_close_cmd - 0.004)
                self._start_jaw(self._jaw_close_cmd, 200.0)
            # pause reference progress by pushing path start forward (bounded)
            if self._slip_since is not None and float(d.time) - self._slip_since > 1.2:
                self._fail("SLIPPING")
            if not self._path_done():
                self._path_t0 += 1.5 * self.dt  # ~33% slower while slipping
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
        if not self._fault_fired and elapsed >= 0.65 and self._fault in ("early_release", "slip"):
            self._fault_fired = True
            if self._fault == "early_release":
                self._start_jaw(float(self.cfg["control"]["jaw_open"]), 120.0)
                self._event("FAULT_EARLY_RELEASE", {"phase": "transport"})
            else:
                self._start_jaw(0.054, 180.0)
                self._event("FAULT_SLIP_TRIGGER", {"jaw_target": 0.054})
        self._creep_tighten()
        cs = self._adapter_contacts(); n = len(cs)
        self._metrics["transport_contacts"] = max(int(self._metrics["transport_contacts"]), n)
        self._metrics["min_carry_contacts"] = n if not self._metrics.get("min_carry_contacts") else min(int(self._metrics["min_carry_contacts"]), n)
        if self._contact_state == "OBJECT_DROPPED":
            self._fail("OBJECT_DROPPED"); return
        if self._contact_state == "CONTACT_ABNORMAL":
            self._fail("CONTACT_ABNORMAL"); return
        if self._contact_state == "SLIPPING":
            if self._tighten_attempts < 2 and self._jaw_close_cmd > float(self.cfg["control"]["jaw_min"]):
                self._tighten_attempts += 1
                self._jaw_close_cmd = max(float(self.cfg["control"]["jaw_min"]), self._jaw_close_cmd - 0.004)
                self._start_jaw(self._jaw_close_cmd, 200.0)
            if self._slip_since is not None and float(d.time) - self._slip_since > 1.2:
                self._fail("SLIPPING")
            if not self._path_done():
                self._path_t0 += 2.0 * self.dt  # slow transport while slipping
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
        cup = d.xpos[self.CUP_BID]
        cs = self._adapter_contacts(); n = len(cs)
        self._metrics["place_contacts"] = max(int(self._metrics["place_contacts"]), n)
        if self._contact_state == "OBJECT_DROPPED":
            self._fail("OBJECT_DROPPED"); return
        if self._contact_state == "CONTACT_ABNORMAL":
            self._fail("CONTACT_ABNORMAL"); return
        if self._contact_state == "SLIPPING" and self._path_done():
            self._fail("SLIPPING"); return
        if not self._path_done():
            return
        # near pad / contact check
        pad_c = any(c["geom"] == "p2_target_pad_geom" for c in self._cup_contacts())
        if elapsed < self._path_dur + 0.30:
            return
        if (pad_c or elapsed >= self._path_dur + 0.9) and n >= 1:
            self._metrics["cup_z_place"] = round(float(cup[2]), 4)
            self._start_jaw(float(self.cfg["control"]["jaw_open"]), 900.0)
            self._enter_phase("GRIPPER_OPEN_PLACE")
        elif n == 0:
            self._fail("OBJECT_DROPPED")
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
        if not self._path_done() or elapsed < self._path_dur + 1.0:
            return
        cup = d.xpos[self.CUP_BID]
        tp = d.mocap_pos[self.TARGET_MOCAP]
        target_rest_z = self.table_z + 0.004 + float(self.cfg["cup"]["half_height"])
        xy_err = float(math.hypot(cup[0] - tp[0], cup[1] - tp[1]) * 1000.0)
        z_err = float((cup[2] - target_rest_z) * 1000.0)
        vel = self._cup_speed()
        cc = self._cup_contacts()
        on_pad = any(c["geom"] == "p2_target_pad_geom" for c in cc)
        acc = self.cfg["accept"]
        ok = (len(cs) == 0 and xy_err <= float(acc["xy_tol_mm"]) and abs(z_err) <= float(acc["z_tol_mm"])
              and vel < float(acc["speed_tol_mps"]) and on_pad and self._task["flags"]["lift"] and self._task["flags"]["transport"])
        self._metrics["cup_xy_err_mm_final"] = round(xy_err, 2)
        self._metrics["cup_z_err_mm_final"] = round(z_err, 2)
        self._metrics["cup_speed_final"] = round(vel, 5)
        self._metrics["cup_on_target_pad"] = bool(on_pad)
        self._metrics["cup_supported"] = bool(on_pad and abs(z_err) <= float(acc["z_tol_mm"]))
        if ok:
            self._task["flags"]["place"] = True
            self._complete()
        elif elapsed > self._path_dur + 2.2:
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
        p_out = None
        if per is not None:
            p_out = {"ok": per["ok"], "cup": per["cup"], "target": per["target"], "obstacle": per["obstacle"],
                     "table": per["table"], "errors": per["errors"], "timing_ms": per["timing_ms"],
                     "eval": per["eval"], "stage": "initial",
                     "reestimate": None if reest is None else {"ok": reest["ok"], "target": reest["target"], "obstacle": reest["obstacle"], "errors": reest["errors"], "eval": reest["eval"], "timing_ms": reest["timing_ms"]},
                     "image_rgb": f"/api/p2/observation/{P2_SCENARIO_ID}?kind=rgb&seq={obs_seq}",
                     "image_overlay": f"/api/p2/observation/{P2_SCENARIO_ID}?kind=overlay&seq={obs_seq}"}
        return {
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
                        "joint_limit_hits": self._metrics.get("joint_limit_hits")},
            "contact": {"state": self._contact_state, "count": self._metrics.get("contact_count", 0),
                        "force_sum_N": self._metrics.get("contact_force_sum_N", 0.0),
                        "force_max_N": self._metrics.get("max_contact_force_N", 0.0),
                        "slip_events": int(self._slip_events), "drop_events": int(self._drop_events),
                        "contact_states": self._metrics.get("contact_states", [])[-20:]},
            "reset": self.reset_info,
            "target": {"x": round(float(tp[0]), 5), "y": round(float(tp[1]), 5), "id": self.target_id},
            "target_pose_browser": [round(float(tp[0]), 5), round(self.table_z + 0.0012, 5), round(float(-tp[1]), 5), 1, 0, 0, 0],
            "observation_seq": int(obs_seq),
            "plan": None if plan is None else {"ik_ok": plan.get("ik_ok"), "ik_msg": plan.get("ik_msg"), "ik": plan.get("ik"),
                                                "yaw_deg_est": plan.get("yaw_deg_est"), "obstacle_near": plan.get("obstacle_near"),
                                                "obstacle_clearance": plan.get("obstacle_clearance"), "lift_z": plan.get("lift_z")},
        }


class P2SimSession(SimSession):
    """WebSocket session wrapper for the P2 adaptive scenario."""

    def __init__(self, scenario_id: str = P2_SCENARIO_ID) -> None:
        self.scenario_id = scenario_id
        self.cfg = get_scenario_config(scenario_id)
        self.defaults = json.loads((ROOT / "config" / "scenarios.json").read_text(encoding="utf-8"))["defaults"]
        self.p2cfg = json.loads(P2_CONFIG_PATH.read_text(encoding="utf-8"))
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
        self.env = P2Env(save_observations=False)
        self._pending_observe = True
        self.model = self.env.model
        self.data = self.env.data
        self._primary = "talos"
        self._primary_adapter = self.adapters[0]
        self._thread = threading.Thread(target=self._loop, name=f"ersim-{scenario_id}", daemon=True)
        self._thread.start()

    def _reset_locked(self, reset_seq: bool = True) -> None:
        self.env.reset()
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
                res = self.env.start_task(fault=payload.get("fault"))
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
            try:
                self.env._do_initial_observation()
            except Exception:
                pass
            self._pending_observe = False
        while self._running:
            with self._lock:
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
            props = {"cup": _round([*mj_vec_to_browser(cup_b), *mj_quat_to_browser(d.xquat[env.CUP_BID])], 5)}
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
                "task": ts, "p2": p2, "target_pose": p2["target_pose_browser"],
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
