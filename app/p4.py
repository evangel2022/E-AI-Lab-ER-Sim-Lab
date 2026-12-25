"""P4.0 Warehouse Logistics environment (real MuJoCo physics, TALOS fixed base).

Shelf-to-pallet multi-cargo handling: RGB-D colour perception of cartons and pallet slot markers,
IK-checked plans, parallel-jaw grasp, multi-item sequential transport, pallet/stack placement,
support/tilt/stability checks, fault injection and one-attempt recovery.

The low-level TALOS model/adapter/IK/servo/path helpers are reused from P3Env (P4Env subclasses it);
the P4 state machine, perception and layout are implemented here.  No cargo or robot coordinate is
written while a task is running.
"""
from __future__ import annotations

import json
import math
import pathlib
import threading
import time
from typing import Any

import cv2
import mujoco
import numpy as np

from .paths import ROOT
from .p3 import P3Env, _smooth, _yaw_R
from .p3_perception import unproject
from .robot_adapter import mj_quat_to_browser, mj_vec_to_browser
from .scenarios import get_scenario_config, make_adapters
from .sim import SimSession

P3_CFG_PATH = ROOT / "config" / "p3_scene.json"
P4_CFG_PATH = ROOT / "config" / "p4_scene.json"
P4_SCENARIO_ID = "warehouse_logistics"


class P4Env(P3Env):
    def __init__(self, save_observations: bool = False, evidence_dir: str | None = None) -> None:
        self.cfg = json.loads(P3_CFG_PATH.read_text(encoding="utf-8"))
        self.p4cfg = json.loads(P4_CFG_PATH.read_text(encoding="utf-8"))
        self.p1 = json.loads((ROOT / "config" / "p1_grasp.json").read_text(encoding="utf-8"))
        self.evidence_dir = (ROOT / evidence_dir) if evidence_dir else None
        self.save_observations = bool(save_observations and self.evidence_dir)
        self.dt = float(self.cfg.get("timestep", 0.001))
        self.table_z = float(self.p4cfg["table_top_z"])
        self.p4c = self.p4cfg["control"]
        self.percfg = self.p4cfg["perception"]
        self.q_pre = np.array(self.p1["waypoints"]["pre"], dtype=float)
        self.cup_meta = {"half_height": 0.05, "radius": 0.04, "handle": False}
        self.cup_type = "cargo"
        self._renderer = None
        self._obs_seq = 0
        self.latest_rgb_png = None
        self.latest_overlay_png = None
        self.build()
        self.data = mujoco.MjData(self.model)
        self._ik_data = mujoco.MjData(self.model)
        self.data.qpos[:] = self.HOME_QPOS
        self.q_safe, _, _ = self._ik_pose(np.array([0.320, -0.340, 1.070]), np.eye(3), self.q_pre, iters=500)
        self._safe_pos = self._fk_at(self.q_safe)
        self._trial_serial = 0
        self.history = []
        self.debug = False
        self._init_state()
        self.reset(fault=None, recovery=True)

    # ------------------------------------------------------------------ model
    def build(self) -> None:
        p2 = self.cfg
        p1 = self.p1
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
        p4 = self.p4cfg
        soft = [0.012, 1.0]
        # floor & table: bit 2 support group (cargo proxy contacts only; robot arms do not collide table)
        spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
                                rgba=[0.15, 0.16, 0.18, 1], friction=[0.9, 0.02, 0.001], condim=3,
                                solref=soft, contype=2, conaffinity=2)
        spec.worldbody.add_geom(name="p4_table_top", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0.40, -0.895, top - 0.02],
                                size=[1.128, 0.695, 0.02], friction=[0.85, 0.02, 0.001], condim=3,
                                rgba=[0.34, 0.28, 0.22, 1], solref=soft, contype=2, conaffinity=2)
        cam = self.percfg["camera"]
        spec.worldbody.add_camera(name=cam["name"], pos=cam["pos_mj"], fovy=float(cam["fovy"]), quat=[1, 0, 0, 0])
        # adapter (same geometry/params as P3)
        ad = p1["adapter"]
        a7 = spec.body("arm_right_7_link")
        base = a7.add_body(name="cup_adapter_base", pos=ad["mount_pos"], quat=ad["mount_quat"])
        base.add_geom(name="adapter_bridge", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.105, 0.0, 0.012], size=[0.018, 0.075, 0.020],
                      rgba=[0.12, 0.13, 0.15, 1], contype=0, conaffinity=0)
        base.add_geom(name="adapter_mount", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.08, 0.0, 0.0], size=[0.030, 0.035, 0.028],
                      rgba=[0.12, 0.13, 0.15, 1], contype=0, conaffinity=0)
        pad_size = [0.060, float(ad["pad_size_mj"][1]), float(ad["pad_size_mj"][2])]
        for sign, nm in [(1.0, "pos"), (-1.0, "neg")]:
            jb = base.add_body(name=f"adapter_jaw_{nm}", pos=[0, 0, 0])
            jb.add_joint(name=f"adapter_jaw_{nm}_joint", type=mujoco.mjtJoint.mjJNT_SLIDE, axis=[0, 1, 0],
                         range=sorted([sign * 0.020, sign * 0.092]), limited=True, damping=2.0, armature=0.01)
            jb.add_geom(name=f"adapter_pad_{nm}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[0, 0, 0], size=pad_size,
                        mass=0.10, friction=[1.5, 0.02, 0.02], rgba=[0.95, 0.36, 0.06, 1],
                        condim=3, solref=[0.0015, 1.0], priority=2)
            jb.add_geom(name=f"adapter_arm_{nm}", type=mujoco.mjtGeom.mjGEOM_BOX, pos=[-0.07, 0.0, 0.008], size=[0.032, 0.009, 0.011],
                        rgba=[0.16, 0.17, 0.19, 1], contype=0, conaffinity=0)
        for nm in ("pos", "neg"):
            spec.add_actuator(name=f"adapter_jaw_{nm}_pos", target=f"adapter_jaw_{nm}_joint",
                              trntype=mujoco.mjtTrn.mjTRN_JOINT, gaintype=mujoco.mjtGain.mjGAIN_FIXED,
                              gainprm=[float(ad["kp"]), 0, 0, 0, 0, 0, 0, 0, 0, 0], biastype=mujoco.mjtBias.mjBIAS_AFFINE,
                              biasprm=[0, -float(ad["kp"]), -float(ad["kv"]), 0, 0, 0, 0, 0, 0, 0],
                              ctrllimited=1, ctrlrange=(-0.092, 0.092), forcelimited=1, forcerange=(-80, 80))
        # shelf: board + 4 corner posts + low back panel (all priority 3, soft: robots/cargo can collide)
        sh = p4["shelf"]
        bc, bh = sh["board_center"], sh["board_half"]
        spec.worldbody.add_geom(name="shelf_board", type=mujoco.mjtGeom.mjGEOM_BOX, pos=bc, size=bh,
                                rgba=[0.48, 0.36, 0.24, 1], friction=[0.85, 0.02, 0.001], condim=3, solref=soft, priority=3,
                                contype=3, conaffinity=3)
        for i, (px, py) in enumerate(sh["post_xy"]):
            spec.worldbody.add_geom(name=f"shelf_post_{i}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                    pos=[px, py, sh["post_z"]], size=sh["post_half"], rgba=[0.36, 0.27, 0.18, 1],
                                    friction=[0.8, 0.02, 0.001], condim=3, solref=soft, priority=3, contype=3, conaffinity=3)
        spec.worldbody.add_geom(name="shelf_sign", type=mujoco.mjtGeom.mjGEOM_BOX, pos=sh["back_panel_center"],
                                size=sh["back_panel_half"], rgba=[0.62, 0.46, 0.28, 1], friction=[0.8, 0.02, 0.001],
                                condim=3, solref=soft, priority=3, contype=3, conaffinity=3)
        # pallet base + 3 magenta slot mats
        pl = p4["pallet"]
        spec.worldbody.add_geom(name="pallet_base", type=mujoco.mjtGeom.mjGEOM_BOX, pos=pl["center"], size=pl["half"],
                                rgba=[0.46, 0.32, 0.19, 1], friction=[0.9, 0.02, 0.001], condim=3, solref=soft, priority=3,
                                contype=3, conaffinity=3)
        for sk, (sx, sy) in pl["slots"].items():
            spec.worldbody.add_geom(name=f"pallet_mat_{sk}", type=mujoco.mjtGeom.mjGEOM_BOX,
                                    pos=[sx, sy, pl["mat_top_z"] - 0.001], size=pl["mat_half"], rgba=[0.85, 0.27, 0.94, 1],
                                    friction=[0.95, 0.02, 0.001], condim=3, solref=soft, priority=3, contype=0, conaffinity=0)
        # cargo boxes: main geom (bit1, stiff for pads), proxy geom (bit2, soft for support)
        for lang, cm in p4["cargo_types"].items():
            pass
        # layout cargo ids are instantiated per layout in _ensure_layout_model?  We instead instantiate all
        # cargo ids of every layout at fixed bodies, parked on the shelf; reset moves active ones.
        self.cargo_defs = []
        all_ids = []
        for lay in p4["cargo_layouts"].values():
            for c in lay:
                if c["id"] not in all_ids:
                    all_ids.append(c["id"])
        self._cargo_meta = {}
        for cid in all_ids:
            ct = next(c["type"] for lay in p4["cargo_layouts"].values() for c in lay if c["id"] == cid)
            cm = p4["cargo_types"][ct]
            self._cargo_meta[cid] = {"type": ct, **cm}
            b = spec.worldbody.add_body(name=f"cargo_{cid}", pos=[0.52, -0.34, 0.90 + cm["half"][2] + 0.002])
            b.add_freejoint(name=f"cargo_{cid}_free")
            hx, hy, hz = [float(v) for v in cm["half"]]
            b.add_geom(name=f"cargo_{cid}_geom", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=float(cm["mass"]),
                       friction=[1.5, 0.02, 0.02], rgba=[*(v / 255.0 for v in cm["rgb"]), 1],
                       condim=3, solref=[0.0015, 1.0], priority=1, contype=1, conaffinity=1)
            b.add_geom(name=f"cargo_{cid}_proxy", type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=0.0,
                       friction=[1.0, 0.02, 0.02], rgba=[0, 0, 0, 0], condim=3, solref=soft, priority=1,
                       contype=2, conaffinity=2, group=3)
        m = spec.compile()
        for g in range(m.ngeom):
            nm = m.geom(g).name or ""
            bn = m.body(int(m.geom_bodyid[g])).name
            if nm.startswith("adapter_") or nm.startswith("cargo_") or nm.startswith("shelf_") or nm.startswith("pallet_") or nm in ("floor", "p4_table_top"):
                continue
            # TALOS arm-link / gripper visual collision geometry is disabled in the P4 cell:
            # only the project adapter pads (and cargo/shelf/pallet) take part in contact, so the
            # forearm cannot sweep neighbouring shelf cartons; all grasp/support forces are real.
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
        self.JAW_BODY = {nm: int(m.body(f"adapter_jaw_{nm}").id) for nm in ("pos", "neg")}
        self.TORSO_D = np.array([int(m.jnt_dofadr[m.joint(n).id]) for n in ("torso_1_joint", "torso_2_joint")])
        self.TORSO_Q = np.array([int(m.jnt_qposadr[m.joint(n).id]) for n in ("torso_1_joint", "torso_2_joint")])
        self.CAM_ID = int(m.camera(cam["name"]).id)
        self.JAW_JIDS = {"pos": int(m.joint("adapter_jaw_pos_joint").id), "neg": int(m.joint("adapter_jaw_neg_joint").id)}
        self.JAW_RANGE0 = {k: m.jnt_range[j].copy() for k, j in self.JAW_JIDS.items()}
        free_j = [j for j in range(m.njnt) if int(m.jnt_type[j]) == int(mujoco.mjtJoint.mjJNT_FREE)]
        self.ROOT_Q = int(m.jnt_qposadr[free_j[0]])
        self.ROOT_D = int(m.jnt_dofadr[free_j[0]])
        m0 = mujoco.MjModel.from_xml_path(str(ROOT / "assets" / "robots" / "pal_talos" / "scene_position.xml"))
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
        self.HOME_QPOS = home_q; self.HOME_CTRL = home_c
        self.ROOT_HOME = self.HOME_QPOS[self.ROOT_Q:self.ROOT_Q + 7].copy()
        self._cam_params = {"name": cam["name"], "fovy": float(cam["fovy"]), "width": int(cam["width"]), "height": int(cam["height"])}
        self.CARGO = {}
        for cid in all_ids:
            bid = int(m.body(f"cargo_{cid}").id)
            j = m.joint(f"cargo_{cid}_free")
            self.CARGO[cid] = {"bid": bid, "q": int(m.jnt_qposadr[j.id]), "d": int(m.jnt_dofadr[j.id]),
                               "geom": int(m.geom(f"cargo_{cid}_geom").id), "proxy": int(m.geom(f"cargo_{cid}_proxy").id),
                               **self._cargo_meta[cid]}
        self._shelf_geoms = {f"shelf_post_{i}" for i in range(len(sh["post_xy"]))} | {"shelf_board", "shelf_sign"}
        self._pallet_geom = "pallet_base"
        self.CUP_BID = next(iter(self.CARGO.values()))["bid"]
        self.CUP_D = next(iter(self.CARGO.values()))["d"]

    # ------------------------------------------------------------------ state helpers
    def _init_state(self) -> None:
        self._task = {"active": False, "done": False, "success": False, "failed": False, "fail_reason": None,
                      "phase": "IDLE", "trial_id": 0, "fault": None, "flags": {}, "events": [], "recovery": None,
                      "layout": None, "cargo_plan": [], "current": 0, "moved": [], "recovered": False}
        self._phase = "IDLE"; self._phase_t0 = 0.0; self._task_t0 = 0.0; self._fault = None
        self._allow_recover = True; self._recovery_attempts = 0; self._recovery = None
        self._fault_fired = False; self._fault_triggered = False; self._numeric_guard = False
        self._events: list[dict[str, Any]] = []
        self._perception: dict[str, Any] = {}
        self._cargo_state: dict[str, dict[str, Any]] = {}
        self._target_est: dict[str, list[float]] = {}
        self._place_extra = np.zeros(2)
        self._place_corrections = 0
        self._plan_data = None
        self._path = []; self._path_q = []; self._path_R = np.eye(3); self._path_from_q = self.q_safe.copy()
        self._path_from_R = np.eye(3); self._path_t0 = 0.0; self._path_dur = 0.0; self._path_from_pos = self._safe_pos.copy()
        self._jaw_target = float(self.p4c["jaw_open"]); self._jaw_from = self._jaw_target; self._jaw_ms = 0.0; self._jaw_t0 = 0.0
        self._manual_jaw = float(self.p4c["jaw_open"])
        self._endpoint_trace: list[dict[str, Any]] = []
        self._trace_last_t = -1.0
        self._reset_info = {}
        self._target_xy = np.array([0.645, -0.335])
        self._grasp_prior = None; self._grasp_since = None
        self._p4_relief = False; self._p4_retreat = False; self._p4_open_t = 0.0

    def _ev(self, phase: str, extra: dict[str, Any] | None = None) -> None:
        d = self.data
        rec = {"phase": phase, "t_sim": round(float(d.time), 3), "t_task": round(float(d.time - self._task_t0), 3),
               "current": int(self._task.get("current", 0))}
        if extra:
            rec.update(extra)
        self._events.append(rec)
        self._task["events"] = self._events[-80:]
        self._task["events_count"] = len(self._events)

    def _enter(self, ph: str) -> None:
        self._phase = ph
        self._phase_t0 = float(self.data.time)
        self._task["phase"] = ph
        if ph == "PRE_GRASP":
            self._preclosed = False
            self._preclose_t = 0.0

    def _cargo_pose(self, cid: str) -> tuple[np.ndarray, np.ndarray]:
        c = self.CARGO[cid]; d = self.data
        return d.xpos[c["bid"]].copy(), d.xmat[c["bid"]].reshape(3, 3).copy()

    def _cargo_speed(self, cid: str) -> float:
        c = self.CARGO[cid]
        return float(np.linalg.norm(self.data.qvel[c["d"]:c["d"] + 3]))

    def _cargo_tilt(self, cid: str) -> float:
        R = self.data.xmat[self.CARGO[cid]["bid"]].reshape(3, 3)
        return float(math.degrees(math.acos(float(np.clip(R[2, 2], -1.0, 1.0)))))

    def _contacts_raw(self) -> list[dict[str, Any]]:
        m, d = self.model, self.data
        out = []
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            n1, n2 = m.geom(g1).name, m.geom(g2).name
            b1 = m.body(int(m.geom_bodyid[g1])).name
            b2 = m.body(int(m.geom_bodyid[g2])).name
            F = np.zeros(6); mujoco.mj_contactForce(m, d, i, F)
            out.append({"g1": n1, "g2": n2, "b1": b1, "b2": b2, "normal": float(F[0]), "dist": float(c.dist), "pos": c.pos.copy()})
        return out

    def _cargo_contacts(self, cid: str) -> list[dict[str, Any]]:
        c = self.CARGO[cid]
        names = {f"cargo_{cid}_geom", f"cargo_{cid}_proxy"}
        out = []
        for ct in self._contacts_raw():
            if ct["g1"] in names or ct["g2"] in names:
                mine = ct["g1"] in names
                out.append({"geom": ct["g2"] if mine else ct["g1"], "body": ct["b2"] if mine else ct["b1"],
                            "normal": ct["normal"], "dist": ct["dist"], "pos": ct["pos"],
                            "cargo_geom": ct["g1"] if mine else ct["g2"], "other_geom": ct["g2"] if mine else ct["g1"]})
        return out

    def _grip_contacts(self, cid: str) -> list[dict[str, Any]]:
        return [c for c in self._cargo_contacts(cid) if c["cargo_geom"] == f"cargo_{cid}_geom"
                and (c["body"].startswith("adapter") or "adapter_" in c["geom"])]

    def _support_contacts(self, cid: str) -> list[dict[str, Any]]:
        return [c for c in self._cargo_contacts(cid) if c["other_geom"] == self._pallet_geom or c["body"].startswith("cargo_")
                or c["other_geom"] == "shelf_board" or c["other_geom"] == "p4_table_top" or c["other_geom"] == "floor"]

    def _shelf_hits(self) -> list[dict[str, Any]]:
        return [c for c in self._contacts_raw() if (c["g1"] in self._shelf_geoms or c["g2"] in self._shelf_geoms)
                and (c["b1"].startswith("adapter") or c["b2"].startswith("adapter") or c["b1"].startswith("arm_right") or c["b2"].startswith("arm_right"))]

    # ------------------------------------------------------------------ reset / start
    def reset(self, cup_key=None, target_key=None, yaw_deg=None, gripper_init=None, cup_friction=None, cup_mass=None,
              cup_xy=None, target_xy=None, fault=None, obstacle=True, settle=True, cup_type=None, noise_level=0.0,
              recovery=True, layout: str = "two", cargo_shift=(0.0, 0.0), **kw) -> dict[str, Any]:
        self._fault = fault
        self._yaw_rad = math.radians(float(yaw_deg or 0.0))
        self._cargo_shift = (float(cargo_shift[0]), float(cargo_shift[1]))
        self._allow_recover = bool(recovery)
        self._recovery_attempts = 0; self._recovery = None; self._fault_fired = False; self._fault_triggered = False
        self._numeric_guard = False; self._events = []; self._perception = {}
        self._cargo_state = {}; self._target_est = {}
        self._place_extra = np.zeros(2); self._place_corrections = 0; self._plan_data = None
        self._task.update({"active": False, "done": False, "success": False, "failed": False, "fail_reason": None,
                           "events": [], "recovery": None, "moved": [], "current": 0, "recovered": False})
        d = self.data; m = self.model
        d.qpos[:] = self.HOME_QPOS
        d.qpos[self.JAW_Q["pos"]] = float(self.p4c["jaw_open"])
        d.qpos[self.JAW_Q["neg"]] = -float(self.p4c["jaw_open"])
        d.qvel[:] = 0.0
        d.ctrl[:] = self.HOME_CTRL
        # choose cargo layout
        lays = self.p4cfg["cargo_layouts"]
        if layout in lays:
            plan0 = lays[layout]
            cargo_ids = [c["id"] for c in plan0]
            cargo_xy = {c["id"]: c["xy"] for c in plan0}
            slot_keys = ["A", "B", "C"][:len(cargo_ids)]
            mode = "stack" if layout == "stack" else "sequence"
        else:
            plan0 = lays["sequential"]
            cargo_ids = [c["id"] for c in plan0][:2]
            cargo_xy = {c["id"]: c["xy"] for c in plan0}
            slot_keys = ["A", "B"]
            mode = "sequence"
        self._cargo_ids = cargo_ids
        self._slot_keys = slot_keys
        self._stack_mode = (mode == "stack")
        if self._stack_mode:
            self._slot_keys = [slot_keys[0], slot_keys[0]]
        # lay out all cargo bodies parked far below (inactive), then place active ones on shelf
        for cid, c in self.CARGO.items():
            qa = c["q"]
            d.qpos[qa:qa + 3] = [-2.0, 2.0, 0.075]
            d.qpos[qa + 3:qa + 7] = [1, 0, 0, 0]
            d.qvel[c["d"]:c["d"] + 6] = 0.0
        for cid in cargo_ids:
            c = self.CARGO[cid]
            x, y = cargo_xy[cid]
            x += self._cargo_shift[0]; y += self._cargo_shift[1]
            z = 0.900 + float(c["half"][2]) + 0.001
            qa = c["q"]
            d.qpos[qa:qa + 3] = [x, y, z]
            d.qpos[qa + 3:qa + 7] = [math.cos(self._yaw_rad / 2.0), 0.0, 0.0, math.sin(self._yaw_rad / 2.0)]
            d.qvel[c["d"]:c["d"] + 6] = 0.0
            self._cargo_state[cid] = {"id": cid, "type": c["type"], "label": c["label"], "half": list(c["half"]),
                                       "start": [round(x, 4), round(y, 4), round(z, 4)], "placed": False,
                                       "place_error_mm": None, "supported": None, "tilt_deg": None, "verify_ok": None,
                                       "target_slot": None, "target": None, "grasp_contacts": 0, "lifted": False, "status": "on_shelf"}
        # arm safe pose, open jaws, pin root
        d.qpos[self.QADR] = self.q_safe; d.qpos[self.ROOT_Q:self.ROOT_Q + 7] = self.ROOT_HOME
        d.qvel[:] = 0.0; d.qacc_warmstart[:] = 0.0
        d.ctrl[:] = self.HOME_CTRL
        for k, a in enumerate(self.RA):
            d.ctrl[a] = float(self.q_safe[k])
        d.ctrl[self.JAW_ACT["pos"]] = float(self.p4c["jaw_open"]); d.ctrl[self.JAW_ACT["neg"]] = -float(self.p4c["jaw_open"])
        self._jaw_target = float(self.p4c["jaw_open"]); self._jaw_from = self._jaw_target; self._jaw_ms = 0.0
        self._manual_jaw = float(self.p4c["jaw_open"])
        d.xfrc_applied[:] = 0.0
        mujoco.mj_forward(m, d)
        d.qacc_warmstart[:] = 0.0
        # settle 0.55 s (boxes on shelf, arm held at safe); then pin root/time base
        for _ in range(550):
            self._gcomp(); mujoco.mj_step(m, d)
            d.qpos[self.ROOT_Q:self.ROOT_Q + 7] = self.ROOT_HOME; d.qvel[self.ROOT_D:self.ROOT_D + 6] = 0.0
            d.qpos[self.TORSO_Q] = self.HOME_QPOS[self.TORSO_Q]; d.qvel[self.TORSO_D] = 0.0
            # hold the arm at its safe pose while cargo settles (identical reset pose to P3); pinning
            # avoids any transient from ctrl-index mapping affecting the measured initial arm state.
            d.qpos[self.QADR] = self.q_safe; d.qvel[self.DADR] = 0.0
            d.ctrl[self.RA] = self.q_safe
        mujoco.mj_forward(m, d)
        self.cup_start = d.xpos[self.CARGO[cargo_ids[0]]["bid"]].copy()
        self.cup_meta = self.CARGO[cargo_ids[0]]
        self.CUP_BID = self.CARGO[cargo_ids[0]]["bid"]; self.CUP_D = self.CARGO[cargo_ids[0]]["d"]
        self._trial_setup = {"cargo_ids": cargo_ids, "slot_keys": self._slot_keys, "mode": mode,
                             "cargo_xy": {k: list(v) for k, v in cargo_xy.items()}, "fault": fault,
                             "recovery": bool(recovery), "noise": float(noise_level),
                             "yaw_deg": math.degrees(self._yaw_rad), "cargo_shift": list(self._cargo_shift)}
        self._noise_level = float(noise_level)
        self._noise_rng = np.random.default_rng(1234)
        self._phase = "IDLE"; self._task["phase"] = "IDLE"
        self._endpoint_trace = []; self._trace_last_t = -1.0
        self._reset_info = {"settle_s": round(0.55, 3), "stable": True,
                            "cargo": {cid: [round(float(v), 4) for v in d.xpos[self.CARGO[cid]["bid"]]] for cid in cargo_ids}}
        self._target_xy = np.array(self.p4cfg["pallet"]["slots"][self._slot_keys[0]], dtype=float)
        self._grasp_prior = None; self._grasp_since = None
        self._p4_relief = False; self._p4_retreat = False; self._p4_open_t = 0.0
        self._q_cmd = self.q_safe.copy(); self._last_q_cmd = self.q_safe.copy()
        self._metrics = {"max_pos_err_mm": 0.0, "pos_err_sum_mm": 0.0, "pos_err_n": 0, "max_rot_err_deg": 0.0,
                         "max_joint_step_rad": 0.0, "max_joint_speed": 0.0, "joint_limit_hits": 0}
        self._trace_last_t = -1.0
        self._contact_state = "NO_CONTACT"
        return self._reset_info

    def start_task(self, fault: str | None = None, recovery: bool | None = None, allow_adjust: bool = True,
                   mode: str | None = None, **kw) -> dict[str, Any]:
        if self._task.get("active"):
            return {"ok": False, "error": "task already running"}
        if fault is not None:
            self._fault = fault
        if recovery is not None:
            self._allow_recover = bool(recovery)
        self._trial_serial += 1
        self._task_t0 = float(self.data.time); self._phase_t0 = self._task_t0
        self._events = []; self._endpoint_trace = []; self._trace_last_t = -1.0
        self._task.update({"active": True, "done": False, "success": False, "failed": False, "fail_reason": None,
                           "trial_id": self._trial_serial, "fault": self._fault, "current": 0, "moved": [],
                           "recovery": None, "recovered": False, "events": []})
        self._phase = "OBSERVE"; self._phase_t0 = float(self.data.time); self._task["phase"] = "OBSERVE"
        self._grasp_prior = None; self._grasp_since = None
        self._p4_relief = False; self._p4_retreat = False; self._p4_open_t = 0.0
        self._q_cmd = self.q_safe.copy(); self._last_q_cmd = self.q_safe.copy()
        self._metrics = {"max_pos_err_mm": 0.0, "pos_err_sum_mm": 0.0, "pos_err_n": 0, "max_rot_err_deg": 0.0,
                         "max_joint_step_rad": 0.0, "max_joint_speed": 0.0, "joint_limit_hits": 0}
        self._contact_state = "NO_CONTACT"
        self._task["flags"] = {"observe": False, "grasp": False, "lift": False, "transport": False, "place": False, "recovery": False}
        self._ev("TASK_START", {"cargo_ids": self._cargo_ids, "slots": self._slot_keys, "fault": self._fault,
                                "mode": "stack" if self._stack_mode else "sequence"})
        return {"ok": True, "phase": self._phase, "trial_id": self._trial_serial}

    def abort_task(self) -> dict[str, Any]:
        if not self._task.get("active"):
            return {"ok": False, "error": "no active task"}
        self._terminal("ABORTED", "ABORTED")
        return {"ok": True, "phase": "ABORTED"}

    # ------------------------------------------------------------------ perception
    def _hsv_mask(self, rgb: np.ndarray, hsv_range) -> np.ndarray:
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        lo, hi = hsv_range
        return cv2.inRange(hsv, np.array(lo, dtype=np.uint8), np.array(hi, dtype=np.uint8)) > 0

    def _detect_objects(self, rgb: np.ndarray, depth: np.ndarray, stage: str) -> dict[str, Any]:
        cam_pos = self.data.cam_xpos[self.CAM_ID].copy()
        cam_R = self.data.cam_xmat[self.CAM_ID].reshape(3, 3).copy()
        P = unproject(rgb, depth, cam_pos, cam_R, float(self._cam_params["fovy"]))
        X, Y, Z = P[:, :, 0], P[:, :, 1], P[:, :, 2]
        x0, x1, y0, y1 = self.percfg["roi_xy"]
        valid = (X > x0) & (X < x1) & (Y > y0) & (Y < y1) & (Z > self.table_z - 0.02) & (Z < 1.35)
        out: dict[str, Any] = {"cargos": {}, "targets": {}, "errors": [], "hsv": {}}
        # cargo colours: choose the best (largest-area) blob per class
        for ct, cm in self.p4cfg["cargo_types"].items():
            mk = self._hsv_mask(rgb, cm["hsv"]) & valid
            mk = cv2.morphologyEx(mk.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
            mk = cv2.dilate(mk.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
            nl, lab, stats, cents = cv2.connectedComponentsWithStats(mk.astype(np.uint8), 8)
            best = None
            for k in range(1, nl):
                area = int(stats[k, cv2.CC_STAT_AREA])
                if area < int(self.percfg["min_cargo_pixels"]):
                    continue
                yy, xx = np.where(lab == k)
                zz = Z[yy, xx]
                ztop = float(np.percentile(zz, 95))
                top = zz > ztop - 0.010
                if int(top.sum()) < 20:
                    continue
                cx = float(np.mean(X[yy[top], xx[top]])); cy = float(np.mean(Y[yy[top], xx[top]]))
                hh = float(cm["half"][2])
                rec = {"x": cx, "y": cy, "z_top": round(ztop, 4), "z_center": round(ztop - hh, 4), "type": ct,
                       "label": cm["label"], "pixels": int(area), "confidence": 1.0, "hsv": cm["hsv"]}
                if best is None or area > best["pixels"]:
                    best = rec
            if best is not None:
                out["cargos"][ct] = best
        # target mats (magenta) -> cluster by y, label A/B/C top-to-bottom
        mk = self._hsv_mask(rgb, self.percfg["target_hsv"]) & valid
        mk = cv2.morphologyEx(mk.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
        nl, lab, stats, cents = cv2.connectedComponentsWithStats(mk.astype(np.uint8), 8)
        blobs = []
        for k in range(1, nl):
            area = int(stats[k, cv2.CC_STAT_AREA])
            if area < int(self.percfg["min_target_pixels"]):
                continue
            yy, xx = np.where(lab == k)
            zz = Z[yy, xx]; ztop = float(np.percentile(zz, 95)); top = zz > ztop - 0.006
            if int(top.sum()) < 10:
                continue
            blobs.append({"x": float(np.mean(X[yy[top], xx[top]])), "y": float(np.mean(Y[yy[top], xx[top]])), "z_top": round(ztop, 4), "pixels": area})
        blobs.sort(key=lambda b: -b["y"])  # A (nearest, y=-.265), B, C
        for i, b in enumerate(blobs[:3]):
            out["targets"]["ABC"[i]] = b
        return out

    def _observe(self, stage: str, active_type: str | None = None, target_hint: list[float] | None = None) -> dict[str, Any]:
        t0 = time.perf_counter()
        mujoco.mj_forward(self.model, self.data)
        rgb, depth, _ = self._render_rgb_depth()
        t_r = time.perf_counter()
        if self._noise_level > 0:
            rgb = np.clip(rgb.astype(np.float32) + self._noise_rng.normal(0, 4.0 * self._noise_level, rgb.shape), 0, 255).astype(np.uint8)
            depth = np.maximum(0.15, depth + self._noise_rng.normal(0, 0.0010 * self._noise_level, depth.shape).astype(np.float32))
        det = self._detect_objects(rgb, depth, stage)
        t_e = time.perf_counter()
        gt = self._gt_p4()
        ev = {"cargo_xy_err_mm": None, "cargo_z_err_mm": None, "target_xy_err_mm": None, "inhand_xy_err_mm": None, "inhand_z_err_mm": None}
        # evaluation against GT (never used by controller)
        for cid in self._cargo_ids:
            c = self.CARGO[cid]; ctype = c["type"]
            gt_xyz = self.data.xpos[c["bid"]]
            if stage == "inhand" and cid == self._task.get("active_cargo"):
                dc = det["cargos"].get(ctype)
                # in-hand: restrict to near-adapter region using depth mask? handled below in _estimate_inhand
            d = det["cargos"].get(ctype)
            if d is not None and cid == (self._task.get("active_cargo") or self._cargo_ids[0]):
                ev["cargo_xy_err_mm"] = round(float(math.hypot(d["x"] - gt_xyz[0], d["y"] - gt_xyz[1]) * 1000.0), 2)
                ev["cargo_z_err_mm"] = round(float((d["z_center"] - gt_xyz[2]) * 1000.0), 2)
        for sk, target in det["targets"].items():
            if sk in self.p4cfg["pallet"]["slots"]:
                tx, ty = self.p4cfg["pallet"]["slots"][sk]
                ev["target_xy_err_mm"] = round(float(math.hypot(target["x"] - tx, target["y"] - ty) * 1000.0), 2)
        # overlay
        ov = rgb.copy()
        for ctype, d in det["cargos"].items():
            try:
                px = int(round((d["x"] - 0.5) * 0))  # overlay markers drawn by reprojecting GT-free estimates
            except Exception:
                pass
        try:
            cam_pos = self.data.cam_xpos[self.CAM_ID]; cam_R = self.data.cam_xmat[self.CAM_ID].reshape(3, 3)
            f = 0.5 * float(self._cam_params["height"]) / math.tan(math.radians(float(self._cam_params["fovy"])) / 2.0)
            for d in list(det["cargos"].values()) + list(det["targets"].values()):
                p = np.array([d["x"], d["y"], d["z_top"]])
                pc = cam_R.T @ (p - cam_pos)
                if pc[2] < 0.05:
                    continue
                u = int(self._cam_params["width"] / 2 + f * pc[0] / pc[2]); v = int(self._cam_params["height"] / 2 - f * pc[1] / pc[2])
                cv2.circle(ov, (u, v), 6, (0, 255, 255) if "half" in d else (255, 0, 255), 2)
                cv2.putText(ov, d.get("type", "T")[:6], (u + 8, v), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
        except Exception:
            pass
        ok_rgb, buf_rgb = cv2.imencode(".png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
        ok_ov, buf_ov = cv2.imencode(".png", cv2.cvtColor(ov, cv2.COLOR_RGB2BGR))
        if ok_rgb:
            self.latest_rgb_png = buf_rgb.tobytes()
        if ok_ov:
            self.latest_overlay_png = buf_ov.tobytes()
        self._obs_seq += 1
        res = {"stage": stage, "ok": len(det["cargos"]) > 0 or stage in ("inhand",), "cargos": det["cargos"], "targets": det["targets"],
               "errors": det["errors"], "eval": ev,
               "timing_ms": {"render": round((t_r - t0) * 1000.0, 2), "estimate": round((t_e - t_r) * 1000.0, 2),
                             "total": round((t_e - t0) * 1000.0, 2)},
               "gt": gt, "seq": self._obs_seq}
        self._perception[stage] = res
        self.last_observation = res
        if self.save_observations and self.evidence_dir is not None:
            try:
                self.evidence_dir.mkdir(parents=True, exist_ok=True)
                tag = f"trial{self._trial_serial:02d}_{stage}"
                (self.evidence_dir / f"{tag}_rgb.png").write_bytes(self.latest_rgb_png or b"")
                (self.evidence_dir / f"{tag}_overlay.png").write_bytes(self.latest_overlay_png or b"")
                (self.evidence_dir / f"{tag}_perception.json").write_text(json.dumps({**res, "gt": gt}, indent=2), encoding="utf-8")
            except Exception:
                pass
        return res

    def _associate_targets(self, targets: dict[str, Any]) -> None:
        """Attach detected mat centres to stable slot identities.

        `_detect_objects` labels magenta blobs A/B/C by y-order in EACH frame.  Once an earlier
        carton covers mat A (or B), the remaining blobs re-sort and a naive overwrite would
        relabel B as A and C as B - making the next carton target the wrong pallet slot.  The
        first observation establishes slot identities; later observations only refine the
        nearest existing slot (<=35 mm) and never relabel.
        """
        if not targets:
            return
        if not self._target_est:
            ordered = sorted(targets.values(), key=lambda t: -float(t.get("y", 0.0)))
            for i, t in enumerate(ordered[:3]):
                self._target_est["ABC"[i]] = [float(t["x"]), float(t["y"])]
            return
        for t in targets.values():
            tx, ty = float(t["x"]), float(t["y"])
            best = min(self._target_est.keys(), key=lambda k: math.hypot(tx - self._target_est[k][0], ty - self._target_est[k][1]))
            ex, ey = self._target_est[best]
            if math.hypot(tx - ex, ty - ey) <= 0.035:
                self._target_est[best] = [tx, ty]

    def _gt_p4(self) -> dict[str, Any]:
        d = self.data
        out = {"cargos": {}, "targets": dict(self.p4cfg["pallet"]["slots"]), "shelf_top": 0.90, "pallet_top": self.p4cfg["pallet"]["top_z"]}
        for cid, c in self.CARGO.items():
            p = d.xpos[c["bid"]]; R = d.xmat[c["bid"]].reshape(3, 3)
            out["cargos"][cid] = {"x": round(float(p[0]), 4), "y": round(float(p[1]), 4), "z": round(float(p[2]), 4),
                                  "tilt_deg": round(float(math.degrees(math.acos(float(np.clip(R[2, 2], -1.0, 1.0))))), 2),
                                  "type": c["type"]}
        return out

    # ------------------------------------------------------------------ planning
    def _slot_target(self, slot: str, cid: str, layer: int = 0) -> np.ndarray:
        xy = self._target_est.get(slot) or list(self.p4cfg["pallet"]["slots"][slot])
        tz = float(self.p4cfg["pallet"]["mat_top_z"])
        c = self.CARGO[cid]
        if layer == 0:
            return np.array([float(xy[0]), float(xy[1]), tz + float(c["half"][2]) + 0.001], dtype=float)
        # stacked on previous cargo in the same slot (layer 1): only stack-mode supports this.
        prev_id = self._cargo_ids[int(self._task.get("current", 1)) - 1]
        pc = self.CARGO[prev_id]
        return np.array([float(xy[0]), float(xy[1]), tz + 2.0 * float(pc["half"][2]) + float(c["half"][2]) + 0.002], dtype=float)

    def _ik_plan(self, plan: dict[str, Any], offsets: dict[str, float] | None = None) -> tuple[bool, str, dict[str, Any] | None]:
        """Try base plan and small approach/grasp offset fallbacks; all 7 waypoints IK-checked."""
        p1 = self.p1
        raw = offsets or {}
        offs = {"pre_dx": float(raw.get("pre_dx", 0.0)), "pre_dz": float(raw.get("pre_dz", 0.0)),
                "app_dx": float(raw.get("app_dx", 0.0)), "app_dz": float(raw.get("app_dz", 0.0)),
                "gx": float(raw.get("gx", 0.0)), "gy": float(raw.get("gy", 0.0)), "gz": float(raw.get("gz", 0.0))}
        pre = plan["pre"] + np.array([offs["pre_dx"], 0.0, offs["pre_dz"]])
        app = plan["approach"] + np.array([offs["app_dx"], 0.0, offs["app_dz"]])
        gr = plan["grasp"] + np.array([offs["gx"], offs["gy"], offs["gz"]])
        lift = plan["lift"] + np.array([offs["gx"], offs["gy"], 0.0])
        transit = np.array([pre[0], pre[1], 1.125])
        hover = plan["hover"]
        place = plan["place"]
        retreat = plan["retreat"]
        R = _yaw_R(float(plan.get("yaw", getattr(self, "_yaw_rad", 0.0))))
        seeds = {"transit": "pre", "pre": "pre", "approach": "approach", "grasp": "grasp", "lift": "lift", "hover": "transport", "place": "place", "retreat": "lift"}
        poses = {"transit": transit, "pre": pre, "approach": app, "grasp": gr, "lift": lift, "hover": hover, "place": place, "retreat": retreat}
        out = {"R": R, **{k: v for k, v in poses.items()}, "ik": {}, "ikq": {}, "offsets": offs}
        jm_req = float(self.p4c.get("ik_joint_margin_rad", 0.0))
        worst = 1e9
        last_q = np.array(p1["waypoints"]["pre"], dtype=float)
        for nm in ("transit", "pre", "approach", "grasp", "lift", "hover", "place", "retreat"):
            # prefer the previous waypoint's solution for branch continuity (avoids large wrist-roll
            # jumps while holding a carton, which can saturate the 8 N·m wrist torque limit)
            cand_seeds = [last_q, np.array(p1["waypoints"][seeds[nm]], dtype=float),
                          np.array(p1["waypoints"]["grasp"], dtype=float), np.array(p1["waypoints"]["lift"], dtype=float)]
            q, pe, re = self._ik_pose(poses[nm], R, cand_seeds[0], iters=300)
            lo_s, hi_s = self.model.jnt_range[self.RJ, 0], self.model.jnt_range[self.RJ, 1]
            for qs in cand_seeds[1:]:
                if pe <= float(self.p4c["ik_pos_tol_mm"]) / 1000.0 and re <= float(self.p4c["ik_rot_tol_deg"]):
                    break
                q2, pe2, re2 = self._ik_pose(poses[nm], R, qs, iters=300)
                if pe2 < pe:
                    q, pe, re = q2, pe2, re2
            if not np.all(np.isfinite(q)):
                return False, f"IK {nm} non-finite", None
            lo, hi = self.model.jnt_range[self.RJ, 0], self.model.jnt_range[self.RJ, 1]
            jm = float(min(np.min(q - lo), np.min(hi - q))); worst = min(worst, jm)
            out["ik"][nm] = {"pos_err_mm": round(pe * 1000, 1), "rot_err_deg": round(re, 2), "joint_margin_rad": round(jm, 4)}
            out["ikq"][nm] = q
            if pe <= float(self.p4c["ik_pos_tol_mm"]) / 1000.0 and re <= float(self.p4c["ik_rot_tol_deg"]):
                last_q = q
            if pe > float(self.p4c["ik_pos_tol_mm"]) / 1000.0 or re > float(self.p4c["ik_rot_tol_deg"]):
                return False, f"IK {nm} unreachable: perr={pe*1000:.1f}mm rerr={re:.1f}deg", out
            if jm < jm_req:
                return False, f"IK {nm} joint margin {jm:.3f} < {jm_req:.3f}", out
        out["ik_min_joint_margin_rad"] = round(worst, 4)
        return True, "ok", out

    def _plan_current(self, stage: str = "initial") -> tuple[bool, str]:
        cid = self._cargo_ids[int(self._task["current"])]
        ctype = self.CARGO[cid]["type"]
        obs = self._perception.get(stage) or self._perception.get("initial") or {}
        c_est = (obs.get("cargos") or {}).get(ctype)
        if stage != "inhand" and c_est is not None:
            # update per-cargo last seen (by type; cargo ids of distinct types in a layout)
            self._cargo_state[cid]["est"] = [c_est["x"], c_est["y"], c_est["z_center"]]
        if c_est is None:
            # allow reusing last estimate from earlier observation for this cargo type
            last = None
            for st in ("recovery", "next", "initial"):
                o = (self._perception.get(st) or {}).get("cargos") or {}
                if ctype in o:
                    last = o[ctype]; break
            if last is None:
                return False, f"cargo {cid} ({ctype}) not perceived"
            c_est = last
        # targets from initial perception establish A/B/C identities; later frames refine by
        # nearest-slot association (covered mats must not cause relabelling - see method).
        self._associate_targets(obs.get("targets") or {})
        if not self._target_est:
            for sk, xy in self.p4cfg["pallet"]["slots"].items():
                self._target_est[sk] = list(xy)
        slot = self._slot_keys[int(self._task["current"])]
        layer = 1 if (self._stack_mode and int(self._task["current"]) == 1) else 0
        target = self._slot_target(slot, cid, layer=layer)
        txy = target[:2] + self._place_extra
        target = np.array([txy[0], txy[1], target[2]])
        gz = float(c_est["z_center"]) + float(self.p4c["grasp_z_offset"])
        gx = float(c_est["x"]); gy = float(c_est["y"])
        pre_off = self.p4c["pre_offset"]; app_off = self.p4c["approach_offset"]
        lift_z = float(self.p4c["lift_z"])
        place_z = float(target[2]) + 0.008
        plan = {"pre": np.array([gx + pre_off[0], gy + pre_off[1], gz + pre_off[2]]),
                "approach": np.array([gx + app_off[0], gy + app_off[1], gz + app_off[2]]),
                "grasp": np.array([gx, gy, gz]), "lift": np.array([gx, gy, lift_z]),
                "hover": np.array([txy[0] - 0.04, txy[1], lift_z]),
                "place": np.array([txy[0], txy[1], place_z]),
                "retreat": np.array([txy[0] - 0.16, txy[1], lift_z]),
                "target": target, "target_slot": slot, "layer": layer, "cargo": cid, "cargo_type": ctype,
                "yaw": float(getattr(self, "_yaw_rad", 0.0)),
                "cargo_est": [float(c_est["x"]), float(c_est["y"]), float(c_est["z_center"])],
                "fault_offset": None, "fallback": None}
        # collision fault: deliberately shift the approach/grasp in +y so the open pads hit the shelf side post
        if self._fault == "collision" and self._recovery_attempts == 0 and self._task["current"] == 0:
            plan["approach"] = plan["approach"] + np.array([0.085, -0.075, 0.0])
            plan["grasp"] = plan["grasp"] + np.array([0.085, -0.075, 0.0])
            plan["fault_offset"] = [0.085, -0.075]
            self._fault_triggered = True
        # unreachable fault: aim the first cargo at an unreachable slot target
        if self._fault == "unreachable" and self._recovery_attempts == 0 and self._task["current"] == 0:
            target_bad = np.array([0.78, -0.47, target[2]])
            plan["target"] = target_bad
            plan["hover"] = np.array([target_bad[0] - 0.10, target_bad[1], lift_z])
            plan["place"] = np.array([target_bad[0], target_bad[1], target_bad[2] + 0.008])
            plan["retreat"] = np.array([target_bad[0] - 0.16, target_bad[1], lift_z])
        attempts = []
        cands = [
            ("base", {}),
            ("approach_wide", {"pre_dx": -0.03, "app_dx": -0.025, "pre_dz": 0.012}),
            ("approach_high", {"pre_dz": 0.02, "app_dz": 0.012}),
            ("grasp_y+", {"gy": 0.004}), ("grasp_y-", {"gy": -0.004}), ("grasp_x-", {"gx": -0.005}),
            ("grasp_z+", {"gz": 0.004}),
        ]
        chosen = None; chosen_why = "unreachable"; chosen_ik = None
        for lab, offs in cands:
            ok, why, ik = self._ik_plan(plan, offs)
            attempts.append({"label": lab, "ok": bool(ok), "msg": why})
            chosen_ik = ik; chosen_why = why
            if ok:
                chosen = lab; break
        plan["ik_precheck"] = attempts; plan["ik_precheck_attempts"] = len(attempts)
        plan["ik_ok"] = chosen is not None; plan["ik_msg"] = chosen_why
        plan["fallback"] = None if chosen in (None, "base") else chosen
        plan["_ik_plan"] = chosen_ik or {}
        self._plan_data = plan
        self._task["cargo_plan"] = {**plan["_ik_plan"], "target": plan["target"], "slot": slot, "cargo": cid}
        if chosen is None:
            return False, chosen_why
        return True, "ok"

    # ------------------------------------------------------------------ phase helpers
    def _start_plan_ik_path(self, names: list[str], durs: list[float]) -> None:
        p = self._plan_data["_ik_plan"]
        self._start_path([(p[n], d) for n, d in zip(names, durs)], p["R"], [p["ikq"][n] for n in names])

    def _pose_err(self, name: str) -> tuple[float, float]:
        p = self._plan_data["_ik_plan"]
        d = self.data
        pa = d.xpos[self.BASE]; Ra = d.xmat[self.BASE].reshape(3, 3)
        pe = float(np.linalg.norm(p[name] - pa) * 1000.0)
        from .p3 import _rot_err
        re = float(np.degrees(np.linalg.norm(_rot_err(Ra, p["R"]))))
        return pe, re

    def _grasp_contacts(self, cid: str | None = None) -> list[dict[str, Any]]:
        return self._grip_contacts(cid or self._task.get("active_cargo") or self._cargo_ids[0])

    def _active_id(self) -> str:
        # After the last carton is placed `current == len(cargo_ids)`; snapshots/telemetry are
        # still requested in TASK_COMPLETED, so resolve to the last carton instead of raising.
        idx = max(0, min(int(self._task.get("current", 0)), len(self._cargo_ids) - 1))
        return self._cargo_ids[idx]

    def _terminal(self, phase: str, reason: str | None) -> None:
        if phase == "TASK_COMPLETED" and self._recovery_attempts > 0:
            self._task["recovered"] = True
            if self._recovery is not None:
                self._recovery.update({"success": True, "failure_reason": None})
        self._task.update({"active": False, "done": True, "success": phase == "TASK_COMPLETED", "failed": phase != "TASK_COMPLETED",
                           "fail_reason": reason if phase != "TASK_COMPLETED" else None})
        self._phase = phase; self._task["phase"] = phase
        self._ev(phase, {"reason": reason})
        self._finalize()

    def _finalize(self) -> None:
        moved = self._task.get("moved", [])
        errs = [self._cargo_state[c].get("place_error_mm") for c in moved if self._cargo_state[c].get("place_error_mm") is not None]
        self._metrics_final = {
            "phase": self._phase, "cargo_moved": len(moved), "cargo_total": len(self._cargo_ids),
            "place_errors_mm": errs, "mean_place_error_mm": round(sum(errs) / len(errs), 2) if errs else None,
            "max_place_error_mm": round(max(errs), 2) if errs else None,
            "all_supported": bool(moved) and all(bool(self._cargo_state[c].get("supported")) for c in moved),
            "all_tilt_ok": bool(moved) and all((self._cargo_state[c].get("tilt_deg") if self._cargo_state[c].get("tilt_deg") is not None else 99.0) <= float(self.p4c["tilt_limit_deg"]) for c in moved),
            "pallet_stable": bool(moved) and all(bool(self._cargo_state[c].get("stable")) for c in moved),
            "recovery_attempts": int(self._recovery_attempts), "recovered": bool(self._task.get("recovered", False)),
            "numeric_guard_triggered": bool(self._numeric_guard), "task_time_s": round(float(self.data.time - self._task_t0), 3),
            "fault": self._fault, "events": len(self._events),
        }

    def _begin_recovery(self, reason: str, place_adjust: bool = False) -> None:
        if self._recovery_attempts >= int(self.p4c.get("max_recovery_attempts", 1)):
            self._terminal("RECOVERY_FAILED", "RECOVERY_FAILED")
            return
        # In-place recovery for transient gripper faults: no arm repositioning is required, so the
        # cargo and its neighbours are not disturbed by a safe-pose sweep.
        if reason == "GRASP_FAILED" and self._fault == "grasp_miss":
            self._recovery_attempts += 1
            self._fault_fired = True; self._task["flags"]["recovery"] = True
            self._recovery = {"attempt": self._recovery_attempts, "original_failure": reason, "kind": "in_place_regrasp",
                              "executed": ["FAILURE_CLASSIFICATION", "GRIPPER_RECLOSE"], "success": None, "failure_reason": None}
            self._task["recovery"] = self._recovery
            self._ev("FAILURE_CLASSIFICATION", {"reason": reason, "attempt": self._recovery_attempts})
            self._ev("ROBOT_SAFE_STATE", {"mode": "in_place_hold"})
            cid = self._active_id()
            self._grasp_since = None; self._grasp_prior = None
            self._start_jaw(float(self.CARGO[cid].get("jaw_close", self.p4c["jaw_close"])), 420.0)
            self._enter("GRASP_VERIFY")
            return
        if reason == "TIMEOUT" and self._phase == "PRE_GRASP":
            self._recovery_attempts += 1
            self._fault_fired = True; self._task["flags"]["recovery"] = True
            self._recovery = {"attempt": self._recovery_attempts, "original_failure": reason, "kind": "resume_after_stall",
                              "executed": ["FAILURE_CLASSIFICATION", "RESUME_PLANNED_MOTION"], "success": None, "failure_reason": None}
            self._task["recovery"] = self._recovery
            self._ev("FAILURE_CLASSIFICATION", {"reason": reason, "attempt": self._recovery_attempts})
            self._ev("ROBOT_SAFE_STATE", {"mode": "hold_and_resume"})
            self._path_t0 = float(self.data.time) - self._path_dur + 0.02
            self._enter("PRE_GRASP")
            return
        self._recovery_attempts += 1
        self._task["flags"]["recovery"] = True
        self._task["recovered"] = False
        if place_adjust:
            self._place_corrections += 1
            obs = self._perception.get("verify") or {}
            cid = self._task.get("active_cargo") or self._active_id()
            c = self.CARGO[cid]
            est = None
            for ct in obs.get("cargos", {}).values():
                if ct["type"] == c["type"]:
                    est = ct; break
            if est is not None and self._plan_data is not None:
                tgt = self._plan_data["target"]
                self._place_extra = self._place_extra + np.array([float(tgt[0]) - est["x"], float(tgt[1]) - est["y"]])
        self._recovery = {"attempt": self._recovery_attempts, "original_failure": reason, "kind": "place_adjust" if place_adjust else "recovery",
                          "executed": ["FAILURE_CLASSIFICATION", "ROBOT_SAFE_STATE"], "success": None, "failure_reason": None}
        self._task["recovery"] = self._recovery
        self._ev("FAILURE_CLASSIFICATION", {"reason": reason, "attempt": self._recovery_attempts, "place_adjust": place_adjust})
        self._fault_fired = True
        # stop active manipulation: freeze path at current pose, open jaws, then go to safe pose
        d = self.data
        self._enter("RECOVERY_SAFE")
        self._path = [(d.xpos[self.BASE].copy(), 0.10)]
        self._path_q = [d.qpos[self.QADR].copy()]; self._path_from_q = self._path_q[0].copy()
        self._path_from_pos = d.xpos[self.BASE].copy(); self._path_from_R = d.xmat[self.BASE].reshape(3, 3).copy(); self._path_R = self._path_from_R.copy()
        self._path_t0 = float(d.time); self._path_dur = 0.10
        # move to the safe pose with the jaws narrowed (not wide open) so the pads cannot sweep
        # neighbouring shelf cartons; a held/remaining cargo was already released or dropped.
        self._start_jaw(0.040, 260.0)
        self._ev("ROBOT_SAFE_STATE", {"adapter": [round(float(v), 4) for v in d.xpos[self.BASE]]})

    def _after_recovery_safe(self, elapsed: float) -> None:
        d = self.data
        if self._phase == "RECOVERY_SAFE":
            if elapsed >= 0.45:
                self._start_path([(self._safe_pos, 1.35)], np.eye(3), [self.q_safe])
                self._enter("RECOVERY_OBSERVE")
            return
        if self._phase == "RECOVERY_OBSERVE":
            if not self._path_done() or elapsed < 1.35 + 0.25:
                return
            obs = self._observe("recovery")
            ok = len(obs.get("cargos") or {}) > 0
            self._recovery["executed"].append("OBJECT_STATE_REESTIMATION")
            self._recovery["reobserved"] = {k: {"x": v["x"], "y": v["y"], "z": v["z_center"]} for k, v in obs["cargos"].items()}
            self._ev("OBJECT_STATE_REESTIMATION", {"found": list(obs["cargos"].keys())})
            cid = self._task.get("active_cargo") or self._active_id()
            ct = self.CARGO[cid]["type"]
            found = ct in obs["cargos"]
            if not found:
                self._recovery.update({"success": False, "failure_reason": "RECOVERY_OBJECT_NOT_FOUND"})
                self._terminal("RECOVERY_FAILED", "RECOVERY_OBJECT_NOT_FOUND")
                return
            ok, why = self._plan_current(stage="recovery")
            if not ok:
                self._recovery.update({"success": False, "failure_reason": "IK_FAILED"})
                self._terminal("RECOVERY_FAILED", "IK_FAILED")
                return
            self._recovery["executed"].append("RECOVERY_PLANNING")
            self._ev("RECOVERY_PLANNING", {"reason": why, "target": [round(float(v), 4) for v in self._plan_data["target"]]})
            self._task["flags"]["observe"] = True
            self._start_plan_ik_path(["transit", "pre"], [1.5, 0.7])
            self._enter("PRE_GRASP")
            return

    def _fail(self, reason: str, place_adjust: bool = False) -> None:
        if not self._task.get("active"):
            return
        self._ev("FAILURE_DETECTED", {"reason": reason})
        if self._allow_recover and (self._recovery_attempts < int(self.p4c.get("max_recovery_attempts", 1))):
            if reason == "PLACE_FAILED":
                if self._place_corrections < int(self.p4c.get("max_place_corrections", 1)):
                    self._begin_recovery(reason, place_adjust=True); return
            elif reason in ("GRASP_FAILED", "SLIPPING", "OBJECT_DROPPED", "COLLISION", "TIMEOUT"):
                self._begin_recovery(reason); return
        if self._recovery is not None:
            self._recovery.update({"success": False, "failure_reason": reason})
            self._terminal("RECOVERY_FAILED", reason)
        else:
            self._terminal(reason, reason)

    # ------------------------------------------------------------------ tick
    def _jaw_cmd(self, q: float) -> None:
        d = self.data
        d.ctrl[self.JAW_ACT["pos"]] = float(q); d.ctrl[self.JAW_ACT["neg"]] = -float(q)

    def _start_jaw(self, target: float, ms: float) -> None:
        self._jaw_from = float(self.data.ctrl[self.JAW_ACT["pos"]]); self._jaw_target = float(target)
        self._jaw_t0 = float(self.data.time); self._jaw_ms = float(ms)

    def _phase_servo(self) -> bool:
        return self._phase in ("PRE_GRASP", "CONTACT_APPROACH", "GRASP_VERIFY", "LIFT_VERIFY", "TRANSPORT", "PLACE", "RELEASE_VERIFY", "RECOVERY_SAFE", "RECOVERY_OBSERVE")

    def tick(self) -> None:
        if not self._task.get("active"):
            self._jaw_cmd(self._manual_jaw); self._phys_step(); return
        t_prev = float(self.data.time)
        self._jaw_tick()
        if self._phase_servo():
            self._servo_tick()
        self._phys_step()
        # numeric / finite divergence guard
        if float(self.data.time) < t_prev - 1e-6 or not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel)):
            self._numeric_guard = True; self._terminal("CONTROL_UNSTABLE", "CONTROL_UNSTABLE"); return
        if self._phase not in ("TASK_COMPLETED", "ABORTED"):
            for cid in self._cargo_ids:
                p = self.data.xpos[self.CARGO[cid]["bid"]]; sp = self._cargo_speed(cid)
                if sp > 20.0 or float(p[2]) < -0.05 or float(np.max(np.abs(p))) > 2.5:
                    self._numeric_guard = True; self._terminal("CONTROL_UNSTABLE", "CONTROL_UNSTABLE"); return
        self._after_step()

    def _trace(self, force: bool = False) -> None:
        t = round(float(self.data.time - self._task_t0), 3)
        if not force and t - self._trace_last_t < 0.02:
            return
        self._trace_last_t = t
        d = self.data
        self._endpoint_trace.append({"t": t, "phase": self._phase, "adapter": [round(float(v), 4) for v in d.xpos[self.BASE]],
                                     "cup_z": round(float(d.xpos[self.CARGO[self._active_id()]["bid"]][2]), 4)})

    def _after_step(self) -> None:
        d = self.data; t = float(d.time); elapsed = t - self._phase_t0; total = t - self._task_t0
        ph = self._phase
        self._trace()
        if ph == "NEXT_OBSERVE":
            if elapsed >= 0.42:
                obs = self._observe("next")
                ok, why = self._plan_current(stage="next")
                if not ok:
                    self._fail("IK_FAILED"); return
                self._task["active_cargo"] = self._active_id()
                self._ev("PLANNING", {"cargo": self._active_id(), "slot": self._plan_data["target_slot"],
                                      "ik_tries": self._plan_data["ik_precheck_attempts"], "fallback": self._plan_data["fallback"],
                                      "target": [round(float(v), 4) for v in self._plan_data["target"]]})
                self._start_plan_ik_path(["transit", "pre"], [1.5, 0.7])
                self._enter("PRE_GRASP")
            return
        if ph in ("RECOVERY_SAFE", "RECOVERY_OBSERVE"):
            self._after_recovery_safe(elapsed); return
        if total > 150.0:
            self._fail("TIMEOUT"); return
        if ph == "OBSERVE":
            if elapsed >= 0.05:
                obs = self._observe("initial")
                self._perception["initial"] = obs
                self._task["flags"]["observe"] = True
                ok, why = self._plan_current(stage="initial")
                if not ok:
                    self._fail("IK_FAILED"); return
                self._task["active_cargo"] = self._active_id()
                self._task["cargo_state"] = self._cargo_state[self._active_id()]
                self._ev("PLANNING", {"cargo": self._active_id(), "slot": self._plan_data["target_slot"],
                                      "ik_tries": self._plan_data["ik_precheck_attempts"], "fallback": self._plan_data["fallback"],
                                      "target": [round(float(v), 4) for v in self._plan_data["target"]]})
                self._start_plan_ik_path(["transit", "pre"], [1.5, 0.7])
                self._enter("PRE_GRASP")
            return
        if ph == "PRE_GRASP":
            cid = self._active_id()
            if self._fault == "timeout" and self._recovery_attempts == 0 and self._task["current"] == 0 and elapsed > 0.8:
                if not self._fault_fired:
                    self._fault_fired = True; self._fault_triggered = True
                    self._ev("FAULT_TIMEOUT_STALL", {"phase": "PRE_GRASP"})
                self._path_t0 += self.dt
                if elapsed >= 2.8:
                    self._fail("TIMEOUT"); return
                return
            if not self._path_done():
                return
            if elapsed < self._path_dur + 0.35:
                return
            pe, re = self._pose_err("pre")
            if pe > 30.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            # collision fault: in the shifted approach the pads hit the shelf post -> real contact
            hits = self._shelf_hits()
            if hits and float(max(h["normal"] for h in hits)) > float(self.p4c["cm_collision_force_N"]):
                self._metrics_collision_f = round(float(max(h["normal"] for h in hits)), 2)
                self._ev("CONTACT_SHELF", {"force_N": self._metrics_collision_f, "pairs": len(hits)})
                self._fail("COLLISION"); return
            # close the jaws to a narrow opening and WAIT until closed before moving in: inner faces
            # sit 12 mm outside the target carton sides and stay ~20 mm clear of a neighbour 100 mm
            # away (an open 92 mm jaw would sweep the adjacent carton on the shelf).
            if not self._preclosed:
                self._start_jaw(float(self.CARGO[cid]["half"][1]) + 0.018, 300.0)
                self._preclosed = True
                self._preclose_t = t
                return
            if t - self._preclose_t < 0.38:
                return
            self._start_plan_ik_path(["approach", "grasp"], [0.85, 1.0])
            self._ev("CONTACT_APPROACH", {"cargo": cid})
            self._enter("CONTACT_APPROACH")
            return
        if ph == "CONTACT_APPROACH":
            cid = self._active_id()
            if elapsed > 0.5:
                hits = self._shelf_hits()
                if hits and float(max(h["normal"] for h in hits)) > float(self.p4c["cm_collision_force_N"]):
                    self._metrics_collision_f = round(float(max(h["normal"] for h in hits)), 2)
                    self._ev("CONTACT_SHELF", {"force_N": self._metrics_collision_f, "pairs": len(hits)})
                    self._fail("COLLISION"); return
            if not self._path_done():
                return
            if elapsed < self._path_dur + 0.30:
                return
            pe, re = self._pose_err("grasp")
            if pe > 30.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            self._ev("GRASP_VERIFY", {"cargo": cid, "pose_err_mm": round(pe, 2)})
            self._enter("GRASP_VERIFY")
            jaw_close = float(self.CARGO[cid].get("jaw_close", self.p4c["jaw_close"]))
            if self._fault == "grasp_miss" and self._recovery_attempts == 0 and self._task["current"] == 0:
                # jaw stalls at the pre-close width: no contact at all, but the cargo is not pushed
                jaw_close = float(self.CARGO[cid]["half"][1]) + 0.018
                if not self._fault_fired:
                    self._fault_fired = True; self._fault_triggered = True
                    self._ev("FAULT_GRASP_MISS", {"jaw_target": jaw_close})
            self._start_jaw(jaw_close, 420.0)
            self._grasp_since = None
            return
        if ph == "GRASP_VERIFY":
            cid = self._active_id()
            n = len(self._grasp_contacts(cid))
            if n >= 2 and self._grasp_since is None:
                self._grasp_since = t
            if self._grasp_since is not None and t - self._grasp_since >= float(self.p4c["grasp_stable_s"]) and n >= int(self.p4c["grasp_contacts_min"]):
                self._cargo_state[cid]["grasp_contacts"] = n
                self._task["flags"]["grasp"] = True
                self._grasp_prior = self._cargo_state[cid]["est"] - d.xpos[self.BASE].copy() if self._cargo_state[cid].get("est") else np.array([0, 0, -0.006])
                self._ev("GRASP_STABLE", {"cargo": cid, "contacts": n, "force_N": round(float(sum(c["normal"] for c in self._grasp_contacts(cid))), 2)})
                self._start_plan_ik_path(["lift"], [1.25])
                self._enter("LIFT_VERIFY")
                return
            if elapsed >= 2.2:
                self._fail("GRASP_FAILED"); return
            return
        if ph == "LIFT_VERIFY":
            cid = self._active_id()
            n = len(self._grasp_contacts(cid))
            p = d.xpos[self.CARGO[cid]["bid"]]
            if (self._fault == "slip" and self._recovery_attempts == 0 and not self._fault_fired
                    and self._task["current"] == len(self._cargo_ids) - 1 and elapsed >= 0.30):
                self._fault_fired = True; self._fault_triggered = True
                self._start_jaw(float(self.p4c["jaw_open"]), 120.0)
                self._ev("FAULT_SLIP_TRIGGER", {"phase": "lift"})
            if n == 0 and elapsed > 0.5:
                self._fail("OBJECT_DROPPED"); return
            if not self._path_done():
                return
            if elapsed < self._path_dur + 0.35:
                return
            pe, re = self._pose_err("lift")
            if pe > 30.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            if n < 1 or float(p[2]) < float(self._cargo_state[cid]["start"][2]) + 0.035:
                self._fail("OBJECT_DROPPED" if n == 0 else "GRASP_FAILED"); return
            self._cargo_state[cid]["lifted"] = True
            self._task["flags"]["lift"] = True
            self._ev("LIFT_VERIFY", {"cargo": cid, "contacts": n, "cup_z": round(float(p[2]), 4)})
            # transport to hover
            self._start_plan_ik_path(["hover"], [1.7])
            self._enter("TRANSPORT")
            return
        if ph == "TRANSPORT":
            cid = self._active_id(); n = len(self._grasp_contacts(cid))
            if (self._fault == "slip" and self._recovery_attempts == 0 and not self._fault_fired and elapsed >= 0.55
                    and self._task["current"] == len(self._cargo_ids) - 1):
                self._fault_fired = True; self._fault_triggered = True
                self._start_jaw(float(self.p4c["jaw_open"]), 120.0)
                self._ev("FAULT_SLIP_TRIGGER", {"phase": "transport"})
            if n <= 1 and elapsed > 0.5:
                # allow a short drop window; cargo falls to shelf/table/pallet (proxy soft contact)
                if self._fault == "slip" or n == 0:
                    self._fail("OBJECT_DROPPED"); return
            if not self._path_done():
                return
            if elapsed < self._path_dur + 0.30:
                return
            pe, re = self._pose_err("hover")
            if pe > 30.0 or re > 12.0:
                self._fail("IK_FAILED"); return
            if n < 1:
                self._fail("OBJECT_DROPPED"); return
            self._task["flags"]["transport"] = True
            # in-hand RGB-D estimate of the cargo relative to the adapter
            obs = self._observe("inhand", active_type=self.CARGO[cid]["type"])
            ih = obs["cargos"].get(self.CARGO[cid]["type"])
            if ih is not None:
                off = np.array([ih["x"] - d.xpos[self.BASE][0], ih["y"] - d.xpos[self.BASE][1], ih["z_center"] - d.xpos[self.BASE][2]])
                used = True
            else:
                off = self._grasp_prior.copy() if self._grasp_prior is not None else np.array([0.0, 0.0, -0.006])
                used = False
            self._task["inhand"] = {"used": used, "offset_mm": [round(float(v) * 1000, 2) for v in off]}
            # final place target: cargo target centre minus in-hand offset
            tgt = self._plan_data["target"].copy()
            place = np.array([float(tgt[0]) - float(off[0]), float(tgt[1]) - float(off[1]), float(tgt[2]) - float(off[2]) + float(self.p4c["place_z_extra"])])
            self._plan_data["place"] = place
            self._plan_data["hover"] = np.array([place[0] - 0.04, place[1], float(self.p4c["lift_z"])])
            self._plan_data["retreat"] = np.array([place[0] - 0.16, place[1], float(self.p4c["lift_z"])])
            ok, why, ik = self._ik_plan({**self._plan_data, "place": place, "hover": self._plan_data["hover"], "retreat": self._plan_data["retreat"]})
            if not ok or ik is None:
                self._fail("IK_FAILED"); return
            self._plan_data["_ik_plan"] = ik
            self._start_plan_ik_path(["place"], [1.0])
            self._enter("PLACE")
            return
        if ph == "PLACE":
            cid = self._active_id(); n = len(self._grasp_contacts(cid))
            if elapsed > 0.4 and n == 0:
                self._fail("OBJECT_DROPPED"); return
            if not self._path_done():
                return
            if elapsed < self._path_dur + 0.22:
                return
            # relieve the pad/cargo/pallet pinch with a 6 mm lift, then open in the air
            if not getattr(self, "_p4_relief", False):
                self._p4_relief = True
                rp = self._plan_data["place"] + np.array([0.0, 0.0, float(self.p4c["place_relief_z_m"])])
                yr = _yaw_R(float(self._plan_data.get("yaw", 0.0)))
                q, pe, re = self._ik_pose(rp, yr, self._plan_data["_ik_plan"]["ikq"]["place"], iters=180)
                if np.all(np.isfinite(q)) and pe < 0.02 and re < 8.0:
                    self._start_path([(rp, float(self.p4c["place_relief_s"]))], yr, [q])
                    self._ev("PLACE_RELIEF", {"dz_mm": float(self.p4c["place_relief_z_m"]) * 1000})
                    return
            if not self._path_done():
                return
            self._start_jaw(float(self.p4c["jaw_open"]), 900.0)
            self._ev("GRIPPER_OPEN_PLACE", {"cargo": cid})
            self._p4_open_t = t
            self._enter("RELEASE_VERIFY")
            return
        if ph == "RELEASE_VERIFY":
            cid = self._active_id(); n = len(self._grasp_contacts(cid))
            # wait for jaws open + cargo settled (or 1.6 s), reject if still held
            if (t - getattr(self, "_p4_open_t", 0)) < 0.95:
                return
            # retreat a little to unocclude before verification if still touching adapter
            if not getattr(self, "_p4_retreat", False):
                self._p4_retreat = True
                # retreat STRAIGHT UP with the jaws open: a lateral retreat at open-jaw width
                # (pads at y +-92 mm) would sweep through the neighbouring shelf cargo / post.
                rp = self._plan_data["place"] + np.array([0.0, 0.0, 0.10])
                yr = _yaw_R(float(self._plan_data.get("yaw", 0.0)))
                q, pe, re = self._ik_pose(rp, yr, self._plan_data["_ik_plan"]["ikq"]["place"], iters=180)
                if np.all(np.isfinite(q)) and pe < 0.025 and re < 10.0:
                    self._start_path([(rp, 0.55)], yr, [q])
                    return
            if not self._path_done():
                return
            if (t - getattr(self, "_p4_open_t", 0)) < 1.55 and n > 0:
                return
            obs = self._observe("verify")
            cty = self.CARGO[cid]["type"]
            est = obs["cargos"].get(cty)
            tgt = self._plan_data["target"]
            p = d.xpos[self.CARGO[cid]["bid"]]
            if est is not None:
                err = float(math.hypot(est["x"] - tgt[0], est["y"] - tgt[1]) * 1000.0)
                ez = float((est["z_center"] - tgt[2]) * 1000.0)
            else:
                err = 999.0; ez = 999.0
            tilt = self._cargo_tilt(cid); speed = self._cargo_speed(cid)
            sup = self._support_contacts(cid)
            other_cargo = [c for c in sup if c["body"].startswith("cargo_")]
            on_pallet = any(c["other_geom"] == self._pallet_geom for c in sup)
            layer = int(self._plan_data.get("layer", 0))
            supported = bool((on_pallet and layer == 0) or (other_cargo and layer == 1))
            if layer == 1 and other_cargo:
                below = other_cargo[0]["body"].replace("cargo_", "")
                supported = supported and (below == self._cargo_ids[int(self._task["current"]) - 1])
            self._cargo_state[cid].update({"place_error_mm": round(err, 2), "place_z_err_mm": round(ez, 2), "tilt_deg": round(tilt, 2),
                                           "supported": bool(supported), "on_pallet": bool(on_pallet), "speed": round(speed, 5),
                                           "stable": bool(supported and tilt <= float(self.p4c["tilt_limit_deg"]) and speed <= float(self.p4c["speed_tol_mps"])
                                                          and abs(ez) <= 20.0 and err <= float(self.p4c["place_accept_mm"]))})
            self._task["flags"]["place"] = True
            self._ev("RELEASE_VERIFY", {"cargo": cid, "verify_mm": round(err, 2), "z_err_mm": round(ez, 2), "tilt_deg": round(tilt, 2),
                                        "supported": bool(supported), "on_pallet": bool(on_pallet), "other_cargo": bool(other_cargo), "speed": round(speed, 4)})
            ok = (est is not None and err <= float(self.p4c["place_verify_tol_mm"]) and supported
                  and tilt <= float(self.p4c["tilt_limit_deg"]) and speed <= float(self.p4c["speed_tol_mps"]))
            if ok:
                self._cargo_state[cid]["placed"] = True
                self._cargo_state[cid]["verify_ok"] = True
                self._cargo_state[cid]["status"] = "placed"
                if cid not in self._task["moved"]:
                    self._task["moved"].append(cid)
                if int(self._task["current"]) + 1 < len(self._cargo_ids):
                    # narrow the jaws while still stationary above the pallet, before sweeping
                    # back to the shelf (open 92 mm jaws would clip a neighbouring carton/post)
                    self._start_jaw(0.040, 330.0)
                self._next_cargo()
                return
            # if error is small enough and stable, accept without correction (e.g. 10-20 mm within accept)
            if est is not None and err <= float(self.p4c["place_accept_mm"]) and supported and tilt <= float(self.p4c["tilt_limit_deg"]) and speed <= float(self.p4c["speed_tol_mps"]):
                self._cargo_state[cid]["placed"] = True
                self._cargo_state[cid]["verify_ok"] = False
                self._cargo_state[cid]["status"] = "placed_accepted_limit"
                if cid not in self._task["moved"]:
                    self._task["moved"].append(cid)
                if int(self._task["current"]) + 1 < len(self._cargo_ids):
                    self._start_jaw(0.040, 330.0)
                self._next_cargo()
                return
            self._fail("PLACE_FAILED")
            return

    def _next_cargo(self) -> None:
        self._task["current"] = int(self._task["current"]) + 1
        self._p4_relief = False; self._p4_retreat = False; self._p4_open_t = 0.0
        self._place_extra = np.zeros(2); self._place_corrections = 0
        self._grasp_since = None; self._grasp_prior = None
        if self._task["current"] >= len(self._cargo_ids):
            # final pallet stability check
            moved = self._task.get("moved", [])
            stable = bool(moved) and all(bool(self._cargo_state[c].get("stable")) and self._cargo_state[c].get("supported") for c in moved)
            # cargo-cargo collisions for non-stack layouts: any direct cargo-cargo contact is a collision
            self._final_extra = {"pallet_stable": stable, "collision_pairs": 0}
            for cid in self._cargo_ids:
                cs = self._cargo_contacts(cid)
                for cc in cs:
                    if cc["body"].startswith("cargo_") and not self._stack_mode:
                        self._final_extra["collision_pairs"] += 1
            self._task["recovery"] = self._recovery
            self._terminal("TASK_COMPLETED", None)
            return
        self._task["active_cargo"] = self._active_id()
        self._ev("NEXT_CARGO", {"current": self._task["current"], "cargo": self._active_id()})
        self._enter("NEXT_OBSERVE")
        self._next_t0 = float(self.data.time)

    def _after_step_next(self, ph: str, elapsed: float) -> None:
        pass

    # override after_step tail: handle NEXT_OBSERVE before regular dispatch (called from _after_step via hook)
    # (we add a small branch at the top of _after_step wrapper below)

    # ------------------------------------------------------------------ snapshot
    def task_state(self) -> dict[str, Any]:
        move_ok = bool(self._task.get("active")) or self._phase in ("TASK_COMPLETED", "RECOVERY_FAILED", "FAILED", "ABORTED", "IK_FAILED", "TIMEOUT", "GRASP_FAILED", "OBJECT_DROPPED", "COLLISION", "PLACE_FAILED", "CONTROL_UNSTABLE")
        self._task["current"] = int(self._task.get("current", 0))
        st = {"active": bool(self._task.get("active")), "done": bool(self._task.get("done")), "success": bool(self._task.get("success")),
              "failed": bool(self._task.get("failed")), "phase": self._phase, "fail_reason": self._task.get("fail_reason"),
              "trial_id": self._task.get("trial_id"), "fault": self._fault, "recovered": bool(self._task.get("recovered", False)),
              "recovery": self._recovery, "task_time_s": round(float(self.data.time - self._task_t0), 3),
              "current": self._task.get("current", 0), "cargo_total": len(self._cargo_ids), "cargo_ids": list(self._cargo_ids),
              "slot_keys": list(self._slot_keys), "mode": "stack" if self._stack_mode else "sequence",
              "cargo_state": {cid: {k: (round(float(v), 5) if isinstance(v, (int, float, np.floating)) and not isinstance(v, bool) else v)
                                    for k, v in self._cargo_state[cid].items() if k != "half"} for cid in self._cargo_ids},
              # NOTE: raw cargo_plan contains numpy arrays (IK poses); the WebSocket state must be
              # JSON-serializable. The compact plan summary is exposed via snapshot_p4()["plan"].
              "moved": list(self._task.get("moved", [])), "cargo_plan": None,
              "events": [dict(e) for e in self._events][-40:], "flags": dict(self._task.get("flags", {})),
              "inhand": self._task.get("inhand"), "metrics": getattr(self, "_metrics_final", {})}
        return st

    def snapshot_p4(self) -> dict[str, Any]:
        d = self.data
        cargoes = []
        for cid in self._cargo_ids:
            c = self.CARGO[cid]; p = d.xpos[c["bid"]]; R = d.xmat[c["bid"]].reshape(3, 3)
            cs = self._cargo_state.get(cid, {})
            cargoes.append({"id": cid, "type": c["type"], "label": c["label"], "half": list(c["half"]), "hex": c["hex"],
                            "x": round(float(p[0]), 4), "y": round(float(p[1]), 4), "z": round(float(p[2]), 4),
                            "tilt_deg": round(self._cargo_tilt(cid), 2), "speed": round(self._cargo_speed(cid), 4),
                            "status": cs.get("status", "on_shelf"), "target_slot": self._slot_keys[self._cargo_ids.index(cid)] if self._cargo_ids.index(cid) < len(self._slot_keys) else None,
                            "target": cs.get("target"), "place_error_mm": cs.get("place_error_mm"), "supported": cs.get("supported"),
                            "grasp_contacts": cs.get("grasp_contacts", 0)})
        # dynamic props for Web (browser coords y-up: x, z, -y)
        props = {}
        all_props = {}
        for cid, c in self.CARGO.items():
            p = d.xpos[c["bid"]]; q = d.xquat[c["bid"]].copy()
            rec = {"position": [round(float(p[0]), 5), round(float(p[2]), 5), round(float(-p[1]), 5)],
                   "quaternion": [round(float(q[0]), 5), round(float(q[1]), 5), round(float(q[3]), 5), round(float(-q[2]), 5)]}
            all_props[cid] = rec
            if cid in self._cargo_ids:
                props[cid] = rec
        pairs = []
        for ct in self._contacts_raw()[:16]:
            pairs.append({"a": ct["b1"], "b": ct["b2"], "geom_a": ct["g1"], "geom_b": ct["g2"]})
        return {
            "cargoes": cargoes, "props": props, "all_props": all_props,
            "yaw_deg": round(math.degrees(self._yaw_rad), 2), "cargo_shift": list(self._cargo_shift),
            "targets": {k: [round(float(v[0]), 4), round(float(v[1]), 4)] for k, v in self._target_est.items()},
            "pallet": self.p4cfg["pallet"], "shelf": self.p4cfg["shelf"],
            "contact_pairs": pairs, "grip_contacts": len(self._grip_contacts(self._active_id())),
            "inhand": self._task.get("inhand"), "recovery": self._recovery,
            "fault": self._fault, "phase": self._phase, "active": bool(self._task.get("active")),
            "current": self._task.get("current", 0), "cargo_total": len(self._cargo_ids),
            "plan": None if self._plan_data is None else {
                "target": [round(float(v), 4) for v in self._plan_data["target"]],
                "target_slot": self._plan_data["target_slot"], "cargo": self._plan_data["cargo"],
                "ik_precheck_attempts": self._plan_data.get("ik_precheck_attempts"),
                "ik_ok": self._plan_data.get("ik_ok"), "fallback": self._plan_data.get("fallback"),
                "ik_min_joint_margin_rad": (self._plan_data.get("_ik_plan") or {}).get("ik_min_joint_margin_rad"),
                "inhand": self._task.get("inhand")},
            "stability": {"stable": getattr(self, "_metrics_final", {}).get("pallet_stable"),
                          "all_supported": getattr(self, "_metrics_final", {}).get("all_supported"),
                          "all_tilt_ok": getattr(self, "_metrics_final", {}).get("all_tilt_ok"),
                          "mean_place_error_mm": getattr(self, "_metrics_final", {}).get("mean_place_error_mm"),
                          "max_place_error_mm": getattr(self, "_metrics_final", {}).get("max_place_error_mm")},
            "flags": dict(self._task.get("flags", {})), "events": [dict(e) for e in self._events][-30:],
            "metrics": {k: v for k, v in (getattr(self, "_metrics_final", {}) or {}).items() if k != "events"},
            "observation_seq": self._obs_seq, "gt" if False else "gt_debug": self._gt_p4() if self.debug else None,
            "debug": bool(self.debug),
            "reset": self._reset_info,
        }

    def set_debug(self, on: bool) -> dict[str, Any]:
        self.debug = bool(on); return {"ok": True, "debug": self.debug}

    def observation_png(self, kind: str = "overlay") -> bytes | None:
        return self.latest_overlay_png if kind == "overlay" else self.latest_rgb_png

    def _do_initial_observation(self) -> bool:
        obs = self._observe("initial")
        return bool(obs.get("ok"))


class P4SimSession(SimSession):
    """WebSocket-facing P4 session; uses the shared P4Env and exposes P4 state to the Web UI."""

    def __init__(self, scenario_id: str = P4_SCENARIO_ID) -> None:
        self.scenario_id = scenario_id
        self.cfg = get_scenario_config(scenario_id)
        self.defaults = json.loads((ROOT / "config" / "scenarios.json").read_text(encoding="utf-8"))["defaults"]
        self.rate_hz = 60.0; self.dt = 0.001; self.substeps = 8
        self.adapters = make_adapters(scenario_id)
        self._lock = threading.RLock()
        self.clients = 0; self.paused = False; self._running = True; self.seq = 0
        self._fps = 60.0; self._last_fps_time = time.perf_counter(); self._fps_frames = 0
        self.env = P4Env(save_observations=False)
        self.model = self.env.model; self.data = self.env.data
        self._primary_adapter = self.adapters[0]
        self._thread = threading.Thread(target=self._loop, name=f"ersim-{scenario_id}", daemon=True)
        self._thread.start()

    def _reset_locked(self, reset_seq: bool = True, layout: str = "two", fault: str | None = None) -> None:
        self.env.reset(layout=layout, fault=fault, recovery=True)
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
                self._reset_locked(True, layout=str(payload.get("layout", "two")), fault=payload.get("fault"))
                return {"type": "ack", "action": "reset", "ok": True}
            if action == "pause":
                self.paused = True; return {"type": "ack", "action": "pause", "ok": True}
            if action == "resume":
                self.paused = False; self._last_fps_time = time.perf_counter(); self._fps_frames = 0
                return {"type": "ack", "action": "resume", "ok": True}
            if action == "start_task":
                layout = str(payload.get("layout", "two"))
                fault = payload.get("fault") or None
                recovery = payload.get("recovery", True)
                noise_level = float(payload.get("noise_level", 0.0) or 0.0)
                if self.env._task.get("active"):
                    return {"type": "error", "message": "task already running"}
                self.env.reset(layout=layout, fault=fault, recovery=bool(recovery), noise_level=noise_level)
                res = self.env.start_task(fault=fault, recovery=bool(recovery))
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
                return {"type": "ack", "action": "set_debug", "ok": True, **self.env.set_debug(bool(payload.get("on", True)))}
            if action == "step":
                if not self.paused:
                    return {"type": "error", "message": "pause the simulation before single-step"}
                for _ in range(self.substeps):
                    self.env.tick()
                self.seq += 1
                return {"type": "ack", "action": "step", "ok": True, "seq": int(self.seq)}
            return {"type": "error", "message": f"unknown action: {action}"}

    def observation_png(self, kind: str = "overlay") -> bytes | None:
        with self._lock:
            return self.env.observation_png(kind)

    def snapshot_state(self) -> dict[str, Any]:
        with self._lock:
            m, d = self.model, self.data; env = self.env
            rv = self._primary_adapter.visual_state(m, d)
            bodies = {k: v for k, v in rv["bodies"].items() if not k.startswith("gripper_right")}
            for key, bid in [("cup_adapter_base", env.BASE), ("adapter_jaw_pos", env.JAW_BODY["pos"]), ("adapter_jaw_neg", env.JAW_BODY["neg"])]:
                bodies[key] = [round(float(v), 5) for v in [*mj_vec_to_browser(d.xpos[bid]), *mj_quat_to_browser(d.xquat[bid])]]
            p4 = env.snapshot_p4()
            ts = env.task_state()
            pairs = p4.get("contact_pairs", [])[:10]
            props_arr = {}
            for cid, rec in p4.get("props", {}).items():
                p = rec["position"]; q = rec["quaternion"]
                props_arr[cid] = [round(float(p[0]), 5), round(float(p[1]), 5), round(float(p[2]), 5),
                                  round(float(q[0]), 5), round(float(q[1]), 5), round(float(q[2]), 5), round(float(q[3]), 5)]
            state = {"type": "state", "scenario": self.scenario_id, "seq": int(self.seq), "sim_time": round(float(d.time), 4),
                     "paused": bool(self.paused), "mode": "logistics" if ts["active"] else ("completed" if ts["success"] else "idle"),
                     "robots": {"talos": {"bodies": bodies}}, "props": props_arr, "controls": {}, "targets": {},
                     "contacts": {"count": len(pairs), "robot_robot": 0, "pairs": pairs},
                     "task": ts, "p4": p4, "p2": None, "p3": None,
                     "telemetry": {"fps": round(float(self._fps), 1), "steps": int(self.seq), "gravity": 9.81,
                                   "fixed_base": True, "phase": ts["phase"]}}
            return state

    def stats(self) -> dict[str, Any]:
        with self._lock:
            return {"scenario": self.scenario_id, "clients": self.clients, "paused": self.paused, "seq": self.seq,
                    "sim_time": round(float(self.data.time), 4), "mode": self.env.task_state()["phase"]}

    def _loop(self) -> None:
        try:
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
        finally:
            # MuJoCo GL renderer is thread-affine: close it here on the owning sim thread, not at
            # GC/shutdown on the main thread (which caused a WGL context access violation).
            r = getattr(self.env, "_renderer", None)
            if r is not None:
                try:
                    r.close()
                except Exception:
                    pass
                self.env._renderer = None

    def add_client(self) -> None:
        with self._lock:
            self.clients += 1
            self._last_fps_time = time.perf_counter(); self._fps_frames = 0

    def remove_client(self) -> None:
        with self._lock:
            self.clients = max(0, self.clients - 1)
