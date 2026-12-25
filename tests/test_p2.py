"""P2 perception / closed-loop / contact / adaptive task / fault checks (offline, real MuJoCo)."""
from __future__ import annotations

import numpy as np

from app.p2 import P2Env


def _run(env: P2Env, fault: str | None = None, limit: int = 40000) -> dict:
    env.start_task(fault=fault)
    n = 0
    while env._task["active"] and n < limit:
        env.tick(); n += 1
    return env.task_state()


def test_p2_perception_accuracy_and_gt_separation():
    env = P2Env()
    for cup, tgt, yaw in [("S0", "T0", 0.0), ("S1", "T1", -25.0), ("S4", "T2", 25.0)]:
        env.reset(cup_key=cup, target_key=tgt, yaw_deg=yaw)
        ok = env._do_initial_observation()
        assert ok, env._perception["initial"]["errors"]
        ev = env._perception["initial"]["eval"]
        assert ev["cup_xy_err_mm"] < 6.0, ev
        assert abs(ev["cup_yaw_err_deg"]) < 6.0, ev
        assert ev["target_xy_err_mm"] < 5.0, ev
        assert ev["obstacle_xy_err_mm"] < 5.0, ev
        assert ev["obstacle_top_err_mm"] < 5.0, ev
        # the estimate is a pixel-derived blob result; GT is only in the separate eval/gt block
        assert env._perception["initial"]["cup"]["pixels"] > 500
        assert "gt" in env._perception["initial"] and "eval" in env._perception["initial"]


def test_p2_stability_based_reset():
    env = P2Env()
    info = env.reset(cup_key="S2", target_key="T1", yaw_deg=25.0)
    assert info["stable"] is True
    assert 0.5 < info["settle_s"] < 9.0
    assert info["final_arm_vel"] < env.cfg["stability"]["arm_vel_tol"]
    assert info["final_cup_speed"] < env.cfg["stability"]["cup_speed_tol"]


def test_p2_adaptive_task_completes_with_perception_and_contact():
    env = P2Env()
    env.reset(cup_key="S2", target_key="T2", yaw_deg=25.0)
    ts = _run(env)
    assert ts["phase"] == "TASK_COMPLETED", (ts["phase"], ts["fail_reason"])
    assert ts["success"] is True and ts["flags"]["perception"] is True
    assert all(ts["flags"][k] for k in ("grasp", "lift", "transport", "place"))
    m = ts["metrics"]
    assert m["cup_xy_err_mm"] < 6.0
    assert abs(m["cup_yaw_err_deg"]) < 6.0
    assert m["cup_xy_err_mm_final"] <= 30.0
    assert m["cup_on_target_pad"] is True and m["adapter_contacts_final"] == 0
    assert m["grasp_contacts"] >= 2 and m["lift_contacts"] >= 2 and m["transport_contacts"] >= 2
    assert m["target_reestimated"] is True
    assert "STABLE_GRASP" in [c["state"] for c in m["contact_states"]]
    assert m["max_joint_step_rad"] < 0.1 and m["max_joint_speed"] < 8.0
    assert m["joint_limit_hits"] == 0


def test_p2_manual_target_and_observation_endpoint():
    env = P2Env()
    env.reset(cup_key="S0", target_key="T0", yaw_deg=0.0)
    res = env.set_target(target_key="T1")
    assert res["ok"] and res["target_xy"] == [0.64, -0.305]
    assert env._do_initial_observation()
    tgt = env._perception["initial"]["target"]
    assert abs(tgt["x"] - 0.64) < 0.006 and abs(tgt["y"] + 0.305) < 0.006
    assert env.latest_overlay_png and len(env.latest_overlay_png) > 5000


def test_p2_fault_branches():
    env = P2Env()
    env.reset(cup_key="S0", target_key="T0", yaw_deg=0.0, fault="perception_no_cup")
    assert _run(env)["phase"] == "PERCEPTION_FAILED"
    env.reset(cup_key="S0", target_key="T0", yaw_deg=0.0, fault="perception_no_target")
    assert _run(env)["phase"] == "PERCEPTION_FAILED"
    env.reset(cup_key="S0", target_key="T0", yaw_deg=0.0, fault="unreachable_target")
    assert _run(env)["phase"] == "IK_FAILED"
    env.reset(cup_key="S0", target_key="T0", yaw_deg=0.0)
    assert _run(env, fault="weak_grip")["phase"] == "GRASP_FAILED"
    env.reset(cup_key="S0", target_key="T0", yaw_deg=0.0)
    assert _run(env, fault="early_release")["phase"] == "OBJECT_DROPPED"
    env.reset(cup_key="S0", target_key="T0", yaw_deg=0.0)
    env.start_task()
    n = 0
    while env._task["active"] and n < 40000:
        env.tick(); n += 1
        if env._phase in ("LIFT_VERIFY", "CLOSED_LOOP_TRANSPORT") and env.data.time - env._task_t0 > 7.0:
            break
    env.abort_task()
    assert env._phase == "ABORTED"
