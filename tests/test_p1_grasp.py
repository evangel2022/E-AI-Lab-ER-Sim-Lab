"""P1 real grasp task tests (GraspEnv; real MuJoCo, no WebSocket)."""
from __future__ import annotations

import json
import pathlib

from app.grasp import GraspEnv
from app.paths import ROOT


def _run(env: GraspEnv, fault: str | None = None, limit: int = 40000) -> dict:
    env.reset()
    res = env.start_task(fault=fault)
    assert res["ok"] is True
    n = 0
    while env._task["active"] and n < limit:
        env.tick()
        n += 1
    return env.task_state()


def test_p1_cup_task_completes_with_real_contacts():
    env = GraspEnv()
    ts = _run(env)
    assert ts["phase"] == "COMPLETED", ts["phase"]
    assert ts["success"] is True and ts["failed"] is False
    assert all(ts["flags"].values()), ts["flags"]
    assert ts["metrics"]["grasp_contacts"] >= 2
    assert ts["metrics"]["lift_contacts"] >= 1
    assert ts["metrics"]["cup_on_target_pad"] is True
    assert ts["metrics"]["cup_supported"] is True
    assert ts["cup_xy_error_mm"] <= 35.0
    assert ts["cup_resting_contacts"] and "p1_target_pad" in ts["cup_resting_contacts"]
    # the cup must be a free body: its qpos is not written by the controller during a task
    assert env.model.jnt_type[env.model.joint("cup_free").id] == 0


def test_p1_weak_grip_fails_without_contact():
    env = GraspEnv()
    ts = _run(env, fault="weak_grip", limit=20000)
    assert ts["phase"] == "GRASP_FAILED", ts["phase"]
    assert ts["failed"] is True and ts["success"] is False
    # the loose closed target only grazes the cup: fewer than the required 2 contacts → GRASP_FAILED
    assert ts["metrics"]["grasp_contacts"] < 2


def test_p1_early_release_detected_as_drop():
    env = GraspEnv()
    ts = _run(env, fault="early_release", limit=24000)
    assert ts["phase"] == "OBJECT_DROPPED", ts["phase"]
    assert ts["fail_reason"] == "OBJECT_DROPPED"


def test_p1_assets_and_provenance():
    cfg = json.loads((ROOT / "config" / "p1_grasp.json").read_text(encoding="utf-8"))
    assert cfg["schema"] == "er-sim.p1-grasp/v1"
    assert cfg["cup"]["gltf_url"].endswith("cup_single.gltf")
    src = json.loads((ROOT / "assets/p1/cup_single/_source.json").read_text(encoding="utf-8"))
    assert src["license"] == "CC0-1.0"
    assert "tea_set_01" in src["source_url"]
    assert (ROOT / "assets/p1/cup_single/cup_single.gltf").is_file()
    assert (ROOT / "assets/p1/gripper_adapter/adapter_pad.stl").is_file()
    # Historical P1_SHA256SUMS is an internal acceptance artifact; the public release ships
    # its own SHA256SUMS manifest. The P1 asset/config provenance above remains checked.
    assert (ROOT / "SHA256SUMS").is_file()
