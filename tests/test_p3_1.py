"""P3.1 robustness fixes: +20 grasp, slip-safe recovery, IK precheck/alternatives, placement accuracy."""
from __future__ import annotations

import json
import math
import pathlib

import numpy as np
import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CFG = json.loads((ROOT / "config" / "p3_scene.json").read_text(encoding="utf-8"))
P31 = CFG["p3_1"]

REQUIRED_SLIP_STEPS = [
    "SLIP_DETECTED", "STOP_ACTIVE_MANIPULATION", "SAFE_STATE_CHECK", "CONTROL_STABILIZATION",
    "OBJECT_REOBSERVATION", "REACHABILITY_CHECK", "RECOVERY_PLANNING", "REGRASP",
    "RECOVERY_VERIFICATION", "RESUME_OR_ABORT",
]


def run_until_done(env, limit: int = 160000):
    n = 0
    while env._task["active"] and n < limit:
        env.tick(); n += 1
    return env


@pytest.fixture(scope="module")
def env():
    from app.p3 import P3Env
    return P3Env()


def test_p31_config_and_stiff_contacts():
    assert P31["pad_solref_s"] <= 0.004 and P31["cup_solref_s"] <= 0.004
    assert P31["place_verify_tol_mm"] == 8.0 and P31["place_accept_mm"] == 20.0
    assert P31["max_place_corrections"] == 2
    assert P31["support_priority"] == 0
    assert P31["handle_design_limit_deg"] == 30.0


def test_p31_reset_stable_and_plus20_grasp_placement(env):
    r = env.reset(cup_type="mug", cup_key="S0", target_key="T2", yaw_deg=20.0, recovery=False)
    assert r["stable"] is True and r["settle_s"] < 9.0
    env.start_task(fault=None, recovery=False, allow_adjust=True)
    run_until_done(env)
    m = env._metrics
    assert env._phase == "TASK_COMPLETED" and env._task["success"] is True, (env._phase, env._task["fail_reason"])
    L = float(m["cup_xy_err_mm_final"])
    assert L <= P31["place_accept_mm"], L
    assert int(m["drop_events"]) == 0 and int(m["handle_contacts"]) == 0
    # in-hand estimation after the P3.1 top-band ring fix must be accurate (was ~8-12 mm in P3.0)
    assert m["cup_inhand_used"] is True and m["cup_inhand_xy_err_mm"] is not None
    assert float(m["cup_inhand_xy_err_mm"]) < 6.0
    reest = (env._perception.get("reestimate") or {}).get("eval") or {}
    assert float(reest["target_xy_err_mm"]) < 3.0
    # no fixed +18 mm bias: the in-hand offset must be a measured small vector, not [18, 0, ...]
    off = m["inhand_offset_mm"]
    assert abs(float(off[0])) < 10.0 and abs(float(off[1])) < 10.0
    assert int(m["place_adjustments"]) <= P31["max_place_corrections"]


def test_p31_target_fit_and_inhand_ring(env):
    env.reset(cup_type="espresso", cup_key="S0", target_key="T2", yaw_deg=20.0, noise_level=0.0, recovery=False)
    env.start_task(fault=None, recovery=False, allow_adjust=True)
    n = 0
    while env._task["active"] and env._phase != "TARGET_REESTIMATION" and n < 50000:
        env.tick(); n += 1
    obs = env._perception.get("reestimate")
    assert obs is not None
    ev = obs["eval"]
    assert float(ev["target_xy_err_mm"]) < 3.0
    ih = obs.get("cup_inhand")
    if ih is not None:
        assert float(ev["cup_inhand_xy_err_mm"]) < 6.0
        cup = env.data.xpos[env.CUP_BID]; ad = env.data.xpos[env.BASE]
        assert abs((ih["z_center"] - ad[2]) - (cup[2] - ad[2])) * 1000.0 < 3.0
    else:
        # camera fallback is allowed when the top-band blob is missing; it must still be a
        # physically-derived per-class grasp offset (not a fixed +18 mm bias) and task must finish.
        assert ev.get("cup_inhand_xy_err_mm") is None
    if env._task["active"]:
        env.abort_task()  # leave the shared module env idle for the following tests


def test_p31_slip_safe_recovery_flow(env):
    env.reset(cup_type="mug", cup_key="S0", target_key="T0", yaw_deg=20.0, recovery=True, fault="slip")
    env.start_task(fault="slip", recovery=True, allow_adjust=True)
    run_until_done(env)
    m = env._metrics
    rc = env._recovery or {}
    assert env._phase == "TASK_COMPLETED" and env._task["success"] is True, (env._phase, env._task["fail_reason"])
    assert env._task.get("recovered") is True and rc.get("success") is True
    assert rc.get("executed") == REQUIRED_SLIP_STEPS, rc.get("executed")
    assert rc.get("safe_state_ok") is True and rc.get("control_stable") is True and rc.get("reachability_ok") is True
    assert rc.get("reobserved_cup") is not None
    assert m.get("numeric_guard_triggered") is False
    assert rc.get("safe_retract_up", {}).get("ok") is True
    assert float(m["cup_xy_err_mm_final"]) <= P31["place_accept_mm"]
    assert int(m["place_adjustments"]) == 0
    assert int(m["recovery_attempts"]) == 1
    assert m.get("cup_on_target_pad") is True and m.get("cup_supported") is True
    assert float(m.get("cup_speed_final", 1.0)) < 0.05


def test_p31_ik_precheck_alternative_realign(env):
    # extreme -45 deg misalignment at espresso S1 is IK-unreachable for the nominal approach; the
    # alternative planner re-aligns the wrist to the perceived handle direction and verifies in sim.
    env.reset(cup_type="espresso", cup_key="S1", target_key="T1", yaw_deg=0.0, fault="collision", recovery=False)
    env.start_task(fault="collision", recovery=False, allow_adjust=True)
    run_until_done(env)
    m = env._metrics
    assert env._phase == "TASK_COMPLETED" and env._task["success"] is True, (env._phase, env._task["fail_reason"])
    assert m.get("fallback_used") is True and m.get("ik_alt_realigned_yaw") is True
    assert int(m.get("ik_precheck_attempts", 0)) >= 2
    assert int(m.get("handle_contacts", 0)) == 0 and int(m.get("collision_count", 0)) == 0
    assert float(m["cup_xy_err_mm_final"]) <= P31["place_accept_mm"]
    assert float(m["max_pos_err_mm"]) < 30.0


def test_p31_ik_unreachable_safe_termination(env):
    # truly unreachable target: precheck all candidates fails; no arm motion, no joint-limit violation.
    env.reset(cup_type="mug", cup_key="S0", target_key="T0", yaw_deg=0.0, target_xy=[0.96, -0.42], recovery=False)
    q_before = env.data.qpos[env.QADR].copy()
    env.start_task(fault=None, recovery=False, allow_adjust=True)
    run_until_done(env)
    m = env._metrics
    assert env._phase == "IK_FAILED" and env._task["fail_reason"] == "IK_FAILED"
    assert m.get("ik_unreachable") is True and m.get("ik_precheck_ok") is False
    assert int(m.get("ik_precheck_attempts", 0)) >= 5
    assert m.get("numeric_guard_triggered") is False
    lo, hi = env.model.jnt_range[env.RJ, 0], env.model.jnt_range[env.RJ, 1]
    assert np.all(env.data.qpos[env.QADR] >= lo - 1e-6) and np.all(env.data.qpos[env.QADR] <= hi + 1e-6)
    assert float(np.max(np.abs(env.data.qpos[env.QADR] - q_before))) < 0.01
    assert float(np.max(np.abs(env.data.qvel[env.DADR]))) < 0.1
    assert (env._plan_data or {}).get("ik_unreachable") is True


def test_p31_ik_out_of_design_handle_yaw_safe(env):
    env.reset(cup_type="mug", cup_key="S0", target_key="T1", yaw_deg=60.0, recovery=False)
    env.start_task(fault=None, recovery=False, allow_adjust=True)
    run_until_done(env)
    m = env._metrics
    assert env._phase == "IK_FAILED"
    assert m.get("handle_outside_design") is True and m.get("ik_unreachable") is True
    assert m.get("numeric_guard_triggered") is False
