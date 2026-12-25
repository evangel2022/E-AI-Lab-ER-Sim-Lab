"""Real MuJoCo simulation service: scenario build, stepping, commands, snapshots.

One SimSession exists per scenario.  Each session owns:
  * a compiled MjModel built from the scenario config (robots + static
    colliders + dynamic props),
  * a real-time stepping thread (60 Hz × 8 × 0.002 s),
  * a WebSocket-facing command handler and state snapshot method.

The browser only renders poses/frames from `snapshot_state()`.  No animation
or physics is computed in the frontend.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np

from .paths import ROOT
from .robot_adapter import (
    RobotAdapter,
    browser_quat_to_mj,
    browser_vec_to_mj,
    mj_quat_to_browser,
    mj_vec_to_browser,
    yaw_quat,
)
from .scenarios import get_scenario_config, make_adapters, scenario_config, scenario_ids

WAVE_DURATION_S = 5.0
WAVE_SHOULDER_JOINT = "right_shoulder_pitch_joint"
WAVE_ELBOW_JOINT = "right_elbow_joint"


def _f(v: Any, nd: int = 4) -> float:
    return round(float(v), nd)


def _round(values: Any, nd: int = 5) -> list[float]:
    return [round(float(v), nd) for v in values]


def _quat_mul(a: list[float], b: list[float]) -> list[float]:
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]


def _collider_quat_browser(c: dict[str, Any]) -> list[float]:
    q = [1.0, 0.0, 0.0, 0.0]
    if c.get("rot_x_deg"):
        a = math.radians(float(c["rot_x_deg"])) / 2.0
        q = _quat_mul(q, [math.cos(a), math.sin(a), 0.0, 0.0])
    if c.get("rot_y_deg"):
        q = _quat_mul(yaw_quat(float(c["rot_y_deg"])), q)
    return q


@dataclass
class PropBinding:
    id: str
    kind: str
    body_id: int
    joint_id: int
    qpos_adr: int
    dof_adr: int
    initial_pos_browser: list[float]
    initial_quat_browser: list[float] = field(default_factory=lambda: [1.0, 0.0, 0.0, 0.0])


@dataclass
class ControlBinding:
    id: str
    robot_id: str
    joint_short: str
    actuator_idx: int
    qpos_adr: int
    lo: float
    hi: float


class SimSession:
    def __init__(self, scenario_id: str) -> None:
        self.scenario_id = scenario_id
        self.cfg = get_scenario_config(scenario_id)
        self.defaults = scenario_config()["defaults"]
        self.rate_hz = float(self.defaults["rate_hz"])
        self.substeps = int(self.defaults["substeps"])
        self.dt = float(self.defaults["timestep"])
        self.adapters: list[RobotAdapter] = make_adapters(scenario_id)
        self._lock = threading.RLock()
        self.clients = 0
        self.paused = False
        self._running = True
        self.seq = 0
        self._fps = 60.0
        self._last_fps_time = time.perf_counter()
        self._fps_frames = 0
        self._wave_start: float | None = None
        self._wave_base_shoulder = 0.0
        self._wave_base_elbow = 0.0
        self._lunge_start: float | None = None
        self._lunge_dir: dict[str, list[float]] = {}
        self._build()
        self._reset_locked(reset_seq=False)
        self._thread = threading.Thread(target=self._loop, name=f"ersim-{scenario_id}", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ build
    def _build(self) -> None:
        cfg = self.cfg
        defaults = self.defaults
        spec = mujoco.MjSpec()
        spec.option.timestep = self.dt
        spec.option.gravity = [float(v) for v in defaults.get("gravity", [0, 0, -9.81])]
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        # floor
        floor_friction = [float(v) for v in defaults.get("floor_friction", [0.9, 0.02, 0.001])]
        spec.worldbody.add_geom(
            name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, 0.05],
            rgba=[0.18, 0.2, 0.23, 1.0], friction=floor_friction, condim=3,
        )
        # static colliders (visual assets have independent simplified colliders)
        for c in cfg.get("physics", {}).get("colliders", []):
            pos = browser_vec_to_mj(c["pos"])
            q_b = _collider_quat_browser(c)
            q_mj = browser_quat_to_mj(q_b)
            kwargs: dict[str, Any] = {
                "name": c["name"], "pos": pos, "quat": q_mj,
                "friction": [float(v) for v in c.get("friction", [0.8, 0.02, 0.001])],
                "rgba": [float(v) for v in c.get("rgba", [0.35, 0.35, 0.35, 1.0])],
                "condim": 3,
            }
            if c["shape"] == "box":
                kwargs["type"] = mujoco.mjtGeom.mjGEOM_BOX
                # collider half extents are authored in browser (x,y,z); MuJoCo
                # boxes are (x, y_mj, z_mj) = (x_b, -z_b, y_b).
                hb = [float(v) for v in c["half"]]
                kwargs["size"] = [hb[0], hb[2], hb[1]]
            elif c["shape"] == "cylinder":
                kwargs["type"] = mujoco.mjtGeom.mjGEOM_CYLINDER
                kwargs["size"] = [float(c["radius"]), float(c["half_height"])]
            else:
                raise ValueError(f"Unsupported collider shape: {c['shape']}")
            spec.worldbody.add_geom(**kwargs)
        # dynamic prop bodies
        self._prop_cfgs = list(cfg.get("physics", {}).get("props", []))
        for p in self._prop_cfgs:
            pos_mj = browser_vec_to_mj(p["position"])
            body = spec.worldbody.add_body(name=f"prop_{p['id']}", pos=pos_mj)
            body.add_freejoint(name=f"prop_{p['id']}_joint")
            common: dict[str, Any] = {
                "name": f"prop_{p['id']}_geom",
                "mass": float(p.get("mass", 0.5)),
                "friction": [float(v) for v in p.get("friction", [0.7, 0.02, 0.001])],
                "rgba": [0.5, 0.45, 0.35, 1.0],
                "condim": 3,
            }
            if p.get("solref"):
                common["solref"] = [float(v) for v in p["solref"]]
            if p["kind"] == "sphere":
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[float(p["radius"])], **common)
            elif p["kind"] == "box":
                sz = [float(v) for v in p["size"]]
                # full browser extents (x,y,z) -> MuJoCo half extents (x, z, y)
                body.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[sz[0] / 2.0, sz[2] / 2.0, sz[1] / 2.0], **common)
            else:
                raise ValueError(f"Unsupported prop kind: {p['kind']}")
        # robots attached into the same world with unique prefixes
        for a in self.adapters:
            a.attach(spec)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        m = self.model

        # bindings
        self._joints: dict[str, dict[str, int]] = {}
        self._act_by_joint: dict[str, dict[str, int]] = {}
        self._root_body: dict[str, int] = {}
        self._root_joint: dict[str, int] = {}
        for a in self.adapters:
            self._joints[a.id] = a.joint_index(m)
            self._act_by_joint[a.id] = a.actuator_index_by_joint(m)
            self._root_body[a.id] = int(m.body(a.prefix + a.root_body_name).id)
            self._root_joint[a.id] = int(m.joint(a.prefix + a.root_joint_name).id)

        self.props: dict[str, PropBinding] = {}
        for p in self._prop_cfgs:
            j = m.joint(f"prop_{p['id']}_joint")
            self.props[p["id"]] = PropBinding(
                id=p["id"], kind=p["kind"], body_id=int(m.body(f"prop_{p['id']}").id),
                joint_id=int(j.id), qpos_adr=int(m.jnt_qposadr[j.id]), dof_adr=int(m.jnt_dofadr[j.id]),
                initial_pos_browser=[float(v) for v in p["position"]],
                initial_quat_browser=[1.0, 0.0, 0.0, 0.0],
            )

        self.controls: dict[str, ControlBinding] = {}
        for a in self.adapters:
            for c in a.controls:
                short = c["joint"][len(a.prefix):]
                jid = self._joints[a.id].get(short)
                aid = self._act_by_joint[a.id].get(short)
                if jid is None or aid is None:
                    raise KeyError(f"Control {c['id']} has no joint/actuator in merged model")
                self.controls[c["id"]] = ControlBinding(
                    id=c["id"], robot_id=a.id, joint_short=short, actuator_idx=int(aid),
                    qpos_adr=int(m.jnt_qposadr[jid]), lo=float(c["min"]), hi=float(c["max"]),
                )

        # wave binding (G1 right arm) ----------------------------------------
        self._wave_robot: RobotAdapter | None = next((a for a in self.adapters if a.wave), None)
        self._wave_shoulder: int | None = None
        self._wave_elbow: int | None = None
        if self._wave_robot is not None:
            amap = self._act_by_joint[self._wave_robot.id]
            self._wave_shoulder = amap.get(WAVE_SHOULDER_JOINT)
            self._wave_elbow = amap.get(WAVE_ELBOW_JOINT)

        # arena lunge binding -------------------------------------------------
        self._lunge_cfg = cfg.get("lunge")
        self._lunge_forces: list[tuple[int, list[float], float]] = []
        if self._lunge_cfg:
            for a in self.adapters:
                yaw = math.radians(a.yaw_deg)
                # MuJoCo root direction for the robot's forward (+X local) axis
                dir_mj = [math.cos(yaw), math.sin(yaw), 0.0]
                self._lunge_forces.append((self._root_body[a.id], dir_mj, float(self._lunge_cfg["force_n"])))

        self._robot_prefixes = {a.id: a.prefix for a in self.adapters}
        self._primary = str(cfg["primary_robot"])

    # ------------------------------------------------------------- lifecycle
    def _reset_locked(self, reset_seq: bool = True) -> None:
        m, d = self.model, self.data
        mujoco.mj_resetData(m, d)
        d.qpos[:] = 0.0
        d.qvel[:] = 0.0
        d.ctrl[:] = 0.0
        d.qfrc_applied[:] = 0.0
        d.xfrc_applied[:] = 0.0
        for a in self.adapters:
            a.apply_home(m, d)
        for p in self.props.values():
            pos_mj = browser_vec_to_mj(p.initial_pos_browser)
            d.qpos[p.qpos_adr:p.qpos_adr + 7] = [*pos_mj, *browser_quat_to_mj(p.initial_quat_browser)]
        mujoco.mj_forward(m, d)
        self._wave_start = None
        self._lunge_start = None
        self.paused = False
        self._last_fps_time = time.perf_counter()
        self._fps_frames = 0
        self._fps = float(self.rate_hz)
        if reset_seq:
            self.seq = 0

    def shutdown(self) -> None:
        self._running = False
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def add_client(self) -> None:
        with self._lock:
            first = self.clients == 0
            self.clients += 1
            if first:
                self._reset_locked(reset_seq=False)
                self.seq += 1

    def remove_client(self) -> None:
        with self._lock:
            self.clients = max(0, self.clients - 1)

    # ----------------------------------------------------------- step thread
    def _loop(self) -> None:
        interval = 1.0 / self.rate_hz
        target = time.perf_counter()
        while self._running:
            should_step = False
            with self._lock:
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

    def _apply_actuation_locked(self, now: float) -> None:
        """Wave targets and arena lunge forces are applied immediately before mj_step."""
        d = self.data
        m = self.model
        # arena impulse: applied through xfrc_applied on each root body
        d.xfrc_applied[:] = 0.0
        if self._lunge_start is not None and self._lunge_cfg:
            elapsed = now - self._lunge_start
            window = float(self._lunge_cfg.get("window_s", 2.8))
            duration = float(self._lunge_cfg.get("duration_s", 1.0))
            if elapsed > window:
                self._lunge_start = None
            elif elapsed <= duration:
                for body_id, dir_mj, force in self._lunge_forces:
                    d.xfrc_applied[body_id, 0] = dir_mj[0] * force
                    d.xfrc_applied[body_id, 1] = dir_mj[1] * force
                    d.xfrc_applied[body_id, 2] = dir_mj[2] * force
        # wave: real position-actuator targets with smooth ramp in/out
        if self._wave_start is not None:
            elapsed = now - self._wave_start
            if elapsed >= WAVE_DURATION_S or self._wave_shoulder is None:
                d.ctrl[self._wave_shoulder] = self._wave_base_shoulder if self._wave_shoulder is not None else 0.0
                if self._wave_elbow is not None:
                    d.ctrl[self._wave_elbow] = self._wave_base_elbow
                self._wave_start = None
            else:
                env = max(0.0, min(1.0, elapsed / 0.35, (WAVE_DURATION_S - elapsed) / 0.45))
                phase = 2.0 * math.pi * 1.1 * elapsed
                ctrl_range = m.actuator_ctrlrange
                sh = self._wave_base_shoulder - 0.55 * math.sin(phase) * env
                el = self._wave_base_elbow + 0.35 * math.sin(phase) * env
                d.ctrl[self._wave_shoulder] = float(np.clip(sh, ctrl_range[self._wave_shoulder, 0], ctrl_range[self._wave_shoulder, 1]))
                if self._wave_elbow is not None:
                    d.ctrl[self._wave_elbow] = float(np.clip(el, ctrl_range[self._wave_elbow, 0], ctrl_range[self._wave_elbow, 1]))

    def _step_tick_locked(self) -> None:
        m, d = self.model, self.data
        for _ in range(self.substeps):
            self._apply_actuation_locked(float(d.time))
            mujoco.mj_step(m, d)
        # clear leftover external force once the lunge window is over
        if self._lunge_start is None:
            d.xfrc_applied[:] = 0.0
        self.seq += 1
        self._fps_frames += 1
        now_p = time.perf_counter()
        if now_p - self._last_fps_time >= 0.5:
            self._fps = self._fps_frames / (now_p - self._last_fps_time)
            self._fps_frames = 0
            self._last_fps_time = now_p

    # -------------------------------------------------------------- commands
    def command(self, payload: dict[str, Any]) -> dict[str, Any]:
        action = str(payload.get("action", ""))
        with self._lock:
            if action == "reset":
                self._reset_locked(reset_seq=True)
                return {"type": "ack", "action": "reset", "ok": True}
            if action == "pause":
                self.paused = True
                return {"type": "ack", "action": "pause", "ok": True}
            if action == "resume":
                self.paused = False
                self._last_fps_time = time.perf_counter()
                self._fps_frames = 0
                return {"type": "ack", "action": "resume", "ok": True}
            if action == "wave":
                if self._wave_robot is None or self._wave_shoulder is None:
                    return {"type": "error", "message": "wave is not available in this scenario"}
                if self._wave_start is not None:
                    return {"type": "ack", "action": "wave", "ok": True, "already": True}
                self._wave_start = float(self.data.time)
                self._wave_base_shoulder = float(self.data.ctrl[self._wave_shoulder])
                self._wave_base_elbow = float(self.data.ctrl[self._wave_elbow]) if self._wave_elbow is not None else 0.0
                if self.paused:
                    self.paused = False
                return {"type": "ack", "action": "wave", "ok": True}
            if action == "set_control":
                cid = str(payload.get("id", ""))
                cb = self.controls.get(cid)
                if cb is None:
                    return {"type": "error", "message": f"unknown control: {cid}"}
                try:
                    val = float(payload.get("value"))
                except (TypeError, ValueError):
                    return {"type": "error", "message": "value must be numeric"}
                if not math.isfinite(val):
                    return {"type": "error", "message": "value must be finite"}
                val = min(cb.hi, max(cb.lo, val))
                # manual control cancels an active wave but keeps its current arm pose
                if self._wave_start is not None:
                    if self._wave_shoulder is not None:
                        self.data.ctrl[self._wave_shoulder] = self._wave_base_shoulder
                    if self._wave_elbow is not None:
                        self.data.ctrl[self._wave_elbow] = self._wave_base_elbow
                    self._wave_start = None
                self.data.ctrl[cb.actuator_idx] = val
                if self.paused:
                    self.paused = False
                return {"type": "ack", "action": "set_control", "ok": True, "id": cid, "value": val}
            if action == "lunge":
                if not self._lunge_cfg:
                    return {"type": "error", "message": "lunge is not available in this scenario"}
                if self._lunge_start is not None:
                    return {"type": "ack", "action": "lunge", "ok": True, "already": True}
                self._lunge_start = float(self.data.time)
                if self.paused:
                    self.paused = False
                return {"type": "ack", "action": "lunge", "ok": True}
            return {"type": "error", "message": f"unknown action: {action}"}

    # --------------------------------------------------------------- snapshot
    def snapshot_state(self) -> dict[str, Any]:
        with self._lock:
            m, d = self.model, self.data
            robots: dict[str, Any] = {}
            for a in self.adapters:
                robots[a.id] = a.visual_state(m, d)
            props: dict[str, list[float]] = {}
            for pid, p in self.props.items():
                props[pid] = _round([*mj_vec_to_browser(d.xpos[p.body_id]), *mj_quat_to_browser(d.xquat[p.body_id])], 5)
            controls = {cid: _f(d.qpos[cb.qpos_adr], 4) for cid, cb in self.controls.items()}
            targets = {cid: _f(d.ctrl[cb.actuator_idx], 4) for cid, cb in self.controls.items()}
            # contacts: count real ncon; prioritise robot-robot pairs
            rr = 0
            rr_pairs: list[dict[str, Any]] = []
            other_pairs: list[dict[str, Any]] = []
            seen: set[tuple[str, ...]] = set()
            for ci in range(d.ncon):
                con = d.contact[ci]
                g1, g2 = int(con.geom1), int(con.geom2)
                b1 = m.body(int(m.geom_bodyid[g1])).name
                b2 = m.body(int(m.geom_bodyid[g2])).name
                is_rr = any(b1.startswith(p) for p in self._robot_prefixes.values()) and any(b2.startswith(p) for p in self._robot_prefixes.values()) and self._robot_owner(b1) != self._robot_owner(b2)
                key = (b1, b2, m.geom(g1).name or "", m.geom(g2).name or "")
                if is_rr:
                    rr += 1
                if key in seen:
                    continue
                seen.add(key)
                pt = mj_vec_to_browser(con.pos) if hasattr(con, "pos") else [0.0, 0.0, 0.0]
                pair = {"a": b1, "b": b2, "geom_a": m.geom(g1).name or "", "geom_b": m.geom(g2).name or "", "point": _round(pt, 3)}
                (rr_pairs if is_rr else other_pairs).append(pair)
            pairs = (rr_pairs + other_pairs)[:12]
            robot_heights = {a.id: _f(d.xpos[self._root_body[a.id]][2], 4) for a in self.adapters}
            probe_height = None
            if "probe" in self.props:
                probe_height = _f(d.xpos[self.props["probe"].body_id][2], 4)
            mode = "wave" if self._wave_start is not None else ("lunge" if self._lunge_start is not None else "idle")
            state = {
                "type": "state",
                "scenario": self.scenario_id,
                "seq": int(self.seq),
                "sim_time": _f(d.time, 4),
                "paused": bool(self.paused),
                "mode": mode,
                "robots": robots,
                "props": props,
                "controls": controls,
                "targets": targets,
                "contacts": {"count": int(d.ncon), "robot_robot": int(rr), "pairs": pairs},
                "telemetry": {
                    "fps": round(float(self._fps), 1),
                    "steps": int(self.seq),
                    "root_height": robot_heights.get(self._primary),
                    "probe_height": probe_height,
                    "robot_heights": robot_heights,
                    "gravity": 9.81,
                    "wave_duration_s": WAVE_DURATION_S if self._wave_start is not None else 0.0,
                },
            }
            return state

    def _robot_owner(self, body_name: str) -> str | None:
        for rid, prefix in self._robot_prefixes.items():
            if body_name.startswith(prefix):
                return rid
        return None

    def stats(self) -> dict[str, Any]:
        with self._lock:
            return {"scenario": self.scenario_id, "clients": self.clients, "paused": self.paused,
                    "seq": self.seq, "sim_time": _f(self.data.time, 4), "mode": ("wave" if self._wave_start is not None else ("lunge" if self._lunge_start is not None else "idle"))}


class SimulationService:
    def __init__(self) -> None:
        self.sessions: dict[str, SimSession] = {}
        self.build_errors: dict[str, str] = {}
        for sid in scenario_ids():
            try:
                if sid == "home_grasp":
                    from .grasp import GraspSimSession
                    self.sessions[sid] = GraspSimSession(sid)
                elif sid == "home_adaptive":
                    from .p2 import P2SimSession
                    self.sessions[sid] = P2SimSession(sid)
                elif sid == "home_generalist":
                    from .p3 import P3SimSession
                    self.sessions[sid] = P3SimSession(sid)
                elif sid == "warehouse_logistics":
                    from .p4 import P4SimSession
                    self.sessions[sid] = P4SimSession(sid)
                elif sid == "multi_robot":
                    from .p5 import P5SimSession
                    self.sessions[sid] = P5SimSession(sid)
                else:
                    self.sessions[sid] = SimSession(sid)
            except Exception as e:  # surface build problems in /api/health instead of crashing all scenes
                self.build_errors[sid] = f"{type(e).__name__}: {e}"
                import traceback
                traceback.print_exc()

    def get(self, scenario_id: str) -> SimSession:
        if scenario_id not in self.sessions:
            raise KeyError(scenario_id)
        return self.sessions[scenario_id]

    def shutdown(self) -> None:
        for s in self.sessions.values():
            s.shutdown()
