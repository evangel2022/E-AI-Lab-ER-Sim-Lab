"""P4 warehouse logistics: manifest, RGB-D perception, IK plan and safe abort (fast tests)."""
from __future__ import annotations

import json
import pathlib

from app.p4 import P4Env, P4_CFG_PATH, P4_SCENARIO_ID
from app.scenarios import build_manifest

ROOT = pathlib.Path(__file__).resolve().parents[1]


def test_p4_manifest_and_config():
    m = build_manifest(P4_SCENARIO_ID)
    assert m["primary_robot"] == "talos"
    assert {p["id"] for p in m["props"]} == {"c0", "c1"}
    aux = {a["instance_id"] for a in m["environment"]["auxiliary"]}
    assert {"p4_shelf_board", "p4_pallet_base", "p4_slot_A", "p4_slot_B", "p4_slot_C"} <= aux
    assert any("shelf_post" in a for a in aux)
    assert [p["kind"] for p in m["props"]] == ["box", "box"]
    assert m["features"]["p4_task"] is True
    assert "Apache-2.0" in m["attribution"] and "CC0" in m["attribution"]
    cfg = json.loads(P4_CFG_PATH.read_text(encoding="utf-8"))
    assert set(cfg["cargo_types"]) == {"carton_s", "carton_m", "carton_l"}
    assert len({v["mass"] for v in cfg["cargo_types"].values()}) >= 2


def test_p4_perception_plan_and_abort():
    env = P4Env()
    env.reset(layout="two")
    obs = env._observe("initial")
    assert {"carton_s", "carton_m"} <= set(obs["cargos"])
    for t in obs["cargos"].values():
        assert 0.45 < t["x"] < 0.60 and 0.85 < t["z_center"] < 1.0
    assert {"A", "B", "C"} <= set(obs["targets"])
    ok, why = env._plan_current(stage="initial")
    assert ok, why
    plan = env._plan_data
    assert plan["ik_precheck_attempts"] >= 1 and plan["_ik_plan"]["ik_min_joint_margin_rad"] > 0
    assert plan["target_slot"] == "A"
    res = env.start_task()
    assert res["ok"]
    for _ in range(120):
        env.tick()
    assert env._phase in ("PRE_GRASP", "CONTACT_APPROACH")
    assert env.abort_task()["ok"]
    assert env._phase == "ABORTED"
    assert env.task_state()["failed"] is True


def test_p4_fault_ik_unreachable_is_detected():
    env = P4Env()
    env.reset(layout="two", fault="unreachable", recovery=False)
    env.start_task(fault="unreachable", recovery=False)
    for _ in range(400):
        if not env._task["active"]:
            break
        env.tick()
    assert env._phase == "IK_FAILED"
    assert env._task["fail_reason"] == "IK_FAILED"
