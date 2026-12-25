"""P3.0 multi-cup assets, handle perception/yaw, closed-loop placement, fault detection & recovery."""
from __future__ import annotations

import json
import math
import pathlib

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
CFG = json.loads((ROOT / "config" / "p3_scene.json").read_text(encoding="utf-8"))


def run_until_done(env, limit: int = 140000):
    n = 0
    while env._task["active"] and n < limit:
        env.tick(); n += 1
    return env


@pytest.fixture(scope="module")
def env():
    from app.p3 import P3Env
    e = P3Env()
    return e


def test_three_cup_assets_and_parameters(env):
    assert set(env.cup_types) == {"mug", "espresso", "tumbler"}
    for ct, cm in CFG["cup_types"].items():
        p = ROOT / cm["visual_stl"]
        assert p.is_file() and p.stat().st_size > 100000
        assert cm["radius"] > 0.03 and cm["half_height"] > 0.02 and cm["mass"] > 0.1 and cm["friction"] > 1.0
        hb = cm.get("handle_boxes", [])
        assert (len(hb) == 3) if cm["handle"] else (hb == [])
        # handle boxes are local to the cup body (near rim / below top); not floating above it
        for h in hb:
            assert h[2] + h[5] < cm["half_height"] + 0.008
    for ct in ("mug", "espresso", "tumbler"):
        r = env.reset(cup_type=ct, cup_key="S0", target_key="T0", yaw_deg=(20.0 if CFG["cup_types"][ct]["handle"] else 0.0), recovery=False)
        assert r["stable"] is True and r["settle_s"] < 9.0
        assert len(env._handle_contacts()) == 0
        assert abs(env.data.xpos[env.CUP_BID][2] - (env.table_z + CFG["cup_types"][ct]["half_height"])) < 0.004


def test_perception_handle_yaw_and_tumbler_na(env):
    env.reset(cup_type="mug", cup_key="S0", target_key="T0", yaw_deg=-20.0, recovery=False)
    obs = env._do_initial_observation() and env._perception["initial"]
    assert obs["ok"] and obs["cup"]["handles_visible"] is True
    assert obs["cup"]["handle_pixels"] > 100 and obs["eval"]["cup_xy_err_mm"] < 6.0
    assert abs(obs["eval"]["cup_yaw_err_deg"]) < 10.0
    env.reset(cup_type="tumbler", cup_key="S0", target_key="T0", yaw_deg=0.0, recovery=False)
    env._do_initial_observation()
    obs = env._perception["initial"]
    assert obs["ok"] and obs["cup"]["yaw_applicable"] is False and obs["cup"]["yaw_deg"] is None and obs["cup"]["handle_pixels"] == 0


def test_yaw_control_and_closed_loop_placement(env):
    env.reset(cup_type="mug", cup_key="S0", target_key="T0", yaw_deg=-20.0, recovery=False)
    env.start_task(fault=None, recovery=False, allow_adjust=True)
    run_until_done(env)
    m = env._metrics
    assert env._phase == "TASK_COMPLETED" and env._task["success"] is True, (env._phase, env._task["fail_reason"])
    assert m["initial_yaw_cmd_deg"] is not None and m["initial_yaw_actual_deg"] is not None
    assert abs(m["initial_yaw_cmd_deg"] - (-20.0)) < 10.0
    assert abs(m["initial_yaw_actual_deg"] - m["initial_yaw_cmd_deg"]) < 2.0
    assert m["handle_contacts"] == 0 and m["collision_count"] == 0
    assert m["cup_inhand_used"] is True and m["inhand_offset_mm"] is not None
    assert m["place_error_verify_mm"] is not None and m["place_error_verify_mm"] <= 14.0
    assert m["cup_xy_err_mm_final"] is not None and m["cup_xy_err_mm_final"] <= 22.0
    assert m["cup_on_target_pad"] is True and m["cup_supported"] is True
    assert m["place_adjustments"] in (0, 1)


def test_handle_collision_fault_is_real_contact(env):
    env.reset(cup_type="mug", cup_key="S0", target_key="T0", yaw_deg=20.0, recovery=False, fault="collision")
    env.start_task(fault=None, recovery=False, allow_adjust=False)
    run_until_done(env)
    m = env._metrics
    assert env._phase == "COLLISION" and env._task["fail_reason"] == "COLLISION"
    assert m["handle_contacts"] > 0 and m["collision_count"] > 0
    assert m["grasp_contacts"] == 0  # handle-only contacts must never count as a stable body grasp


def test_gripper_blocked_fault(env):
    env.reset(cup_type="mug", cup_key="S0", target_key="T0", yaw_deg=20.0, recovery=False)
    env.start_task(fault="gripper_blocked", recovery=False, allow_adjust=False)
    run_until_done(env)
    m = env._metrics
    assert env._phase == "GRASP_FAILED"
    assert m["grasp_contacts"] == 0 and m["fault_triggered"] is True


def test_perception_brief_terminal(env):
    env.reset(cup_type="espresso", cup_key="S0", target_key="T0", yaw_deg=0.0, recovery=False, fault="perception_brief")
    env.start_task(fault=None, recovery=False, allow_adjust=False)
    run_until_done(env)
    assert env._phase == "PERCEPTION_FAILED"


def test_collision_fault_recovery(env):
    env.reset(cup_type="mug", cup_key="S0", target_key="T0", yaw_deg=20.0, recovery=True, fault="collision")
    env.start_task(fault=None, recovery=True, allow_adjust=True)
    run_until_done(env)
    m = env._metrics
    rc = env._recovery or {}
    assert env._phase == "TASK_COMPLETED" and env._task["success"] is True
    assert m["recovered"] is True and m["recovery_success"] is True and m["fault_triggered"] is True
    assert rc.get("original_failure") == "COLLISION" and rc.get("success") is True
    steps = rc.get("executed", [])
    for s in ("ROBOT_SAFE_STATE", "OBJECT_STATE_REESTIMATION", "RECOVERY_PLANNING", "REGRASP_OR_REPLAN", "RECOVERY_VERIFY"):
        assert s in steps, (s, steps)
    assert m["recovery_attempts"] == 1
    assert m["cup_on_target_pad"] is True and m["cup_xy_err_mm_final"] <= 22.0
