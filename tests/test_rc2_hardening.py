"""RC2 hardening regressions: P4 terminal snapshot, P4 target identity, P5 live snapshot JSON."""
from __future__ import annotations

import json

from app.p4 import P4Env
from app.p5 import P5SimSession


def test_p4_active_id_and_snapshot_are_safe_after_terminal():
    """Regression for the P4 browser-WS disconnect: post-TASK_COMPLETED snapshot raised IndexError."""
    env = P4Env()
    env.reset(layout="two")
    env._task["active"] = False
    env._task["done"] = True
    env._task["success"] = True
    env._task["phase"] = "TASK_COMPLETED"
    env._phase = "TASK_COMPLETED"
    env._task["current"] = len(env._cargo_ids)  # as after _next_cargo() on the last carton
    assert env._active_id() == env._cargo_ids[-1]
    # task_state / snapshot_p4 must be JSON-serializable at terminal (what the WS sender needs)
    ts = env.task_state()
    assert ts["phase"] == "TASK_COMPLETED" and ts["cargo_plan"] is None
    snap = env.snapshot_p4()
    txt = json.dumps({"task": ts, "p4": snap}, allow_nan=False)
    assert len(txt) > 500 and snap["cargoes"] and "props" in snap


def test_p4_target_identity_does_not_shift_when_mat_is_covered():
    """Regression for P4 placing c1 on slot C: covered mat A made B/C re-sort and relabel."""
    env = P4Env()
    env.reset(layout="two")
    # initial frame: three mats
    env._associate_targets({"A": {"x": 0.675, "y": -0.25}, "B": {"x": 0.675, "y": -0.35}, "C": {"x": 0.675, "y": -0.45}})
    assert [round(env._target_est[k][1], 3) for k in "ABC"] == [-0.25, -0.35, -0.45]
    # next frame after c0 covers slot A: detector only sees two blobs, labelled A/B by y-order
    env._associate_targets({"A": {"x": 0.676, "y": -0.352}, "B": {"x": 0.674, "y": -0.449}})
    assert [round(env._target_est[k][1], 3) for k in "ABC"] == [-0.25, -0.352, -0.449]
    # a still-covered A must remain at its initial estimate, not become B/C
    assert env._slot_target("A", "c0")[1] < -0.24 and env._slot_target("B", "c1")[1] > -0.36


def test_p5_snapshot_json_during_contact_and_terminal():
    s = P5SimSession()
    e = s.env
    e.reset(behavior="contact")
    e.start_task(behavior="contact")
    checked = 0
    for step in range(1, 5000):
        e.tick()
        if step in (1500, 2500, 3400) or not e._task["active"]:
            st = s.snapshot_state()
            txt = json.dumps(st, allow_nan=False)
            assert st["p5"]["behavior"] == "contact" and len(txt) > 1000
            checked += 1
        if not e._task["active"]:
            break
    assert e._phase == "TASK_COMPLETED" and checked >= 2
    assert st["p5"]["max_force_N"] >= 2.0 and st["p5"]["contact_events"] >= 1
    s.shutdown()
