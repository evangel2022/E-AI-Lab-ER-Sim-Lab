"""P5 multi-robot interaction: manifest, two-robot env, all behaviours, contacts and interruption."""
from __future__ import annotations

import numpy as np
import pytest

from app.p5 import P5Env, P5_SCENARIO_ID
from app.scenarios import build_manifest


def run(env: P5Env, behavior: str, **kw) -> dict:
    env.reset(behavior=behavior, **kw)
    res = env.start_task(behavior=behavior)
    assert res["ok"], res
    for _ in range(40000):
        if not env._task["active"]:
            break
        env.tick()
    return dict(env._metrics_final or {})


def test_p5_manifest_two_talos_simulation_only():
    m = build_manifest(P5_SCENARIO_ID)
    assert m["primary_robot"] == "talos_a"
    assert [r["id"] for r in m["robots"]] == ["talos_a", "talos_b"]
    assert {p["id"] for p in m["props"]} == {"tool_A", "tool_B"}
    assert [p["kind"] for p in m["props"]] == ["sphere", "sphere"]
    assert m["features"]["p5_task"] is True and m["features"]["simulation_only"] is True
    assert "Simulation-only" in m["attribution"]


def test_p5_contact_avoid_block_attack_interrupt():
    env = P5Env()
    m = run(env, "contact")
    assert m["success"] and m["max_contact_force_N"] >= 2.0
    assert m["contact_events"] >= 1 and m["first_contact_t"] is not None

    m = run(env, "avoid")
    assert m["success"] and m["max_contact_force_N"] == 0.0 and m["min_tool_distance_mm"] > 4.0
    assert m["goal_err_A_mm"] <= 35.0 and m["goal_err_B_mm"] <= 40.0

    m = run(env, "block")
    assert m["success"] and m["max_contact_force_N"] >= 2.0 and m["displacement_B_mm"] <= 35.0

    m = run(env, "attack_defense", push_mm=8)
    assert m["success"] and m["max_contact_force_N"] >= 2.0
    assert m["attack_sim_only"] is True if "attack_sim_only" in m else True

    m = run(env, "interrupt")
    assert m["success"] and m["interrupted"] is True and m["interrupt_start_t"] is not None and m["resume_t"] is not None
    assert m["max_contact_force_N"] >= 2.0


def test_p5_abort_is_safe():
    env = P5Env()
    env.reset(behavior="contact")
    assert env.start_task(behavior="contact")["ok"]
    for _ in range(1100):
        env.tick()
    assert env._task["active"]
    assert env.abort_task()["ok"]
    assert env._phase == "ABORTED" and env._task["failed"] is True
