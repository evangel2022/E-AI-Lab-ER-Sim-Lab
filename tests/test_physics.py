"""Real MuJoCo physics checks for the three P0 scenarios.

These tests instantiate the same SimSession used by the Web demo.  They are
not mocks: every value comes from stepping the compiled MuJoCo model.
"""
from __future__ import annotations

import time

import pytest

from app.sim import SimSession


def wait_for(predicate, timeout=6.0, interval=0.05):
    t0 = time.perf_counter()
    last = None
    while time.perf_counter() - t0 < timeout:
        last = predicate()
        if last:
            return last
        time.sleep(interval)
    raise AssertionError(f"condition not met within {timeout}s (last={last})")


@pytest.fixture()
def session_factory():
    sessions: list[SimSession] = []

    def make(sid: str) -> SimSession:
        s = SimSession(sid)
        sessions.append(s)
        s.add_client()
        return s

    yield make
    for s in sessions:
        s.shutdown()


def test_home_g1_stands_on_floor_and_probe_falls_onto_table(session_factory):
    s = session_factory("home")
    initial = s.snapshot_state()
    # browser Y-up: the Gravity probe starts above the table and drops.
    assert initial["props"]["probe"][1] == pytest.approx(1.52, abs=0.02)
    st = wait_for(lambda: (x := s.snapshot_state())["sim_time"] > 1.4 and x)
    root = st["robots"]["g1"]["bodies"]["g1/pelvis"]
    assert st["telemetry"]["root_height"] > 0.75, "G1 must remain standing under gravity"
    assert abs(root[0]) < 0.2 and abs(root[2]) < 0.2, "G1 must not drift away"
    probe = st["props"]["probe"]
    assert probe[1] < 1.0, "probe must have fallen under gravity"
    assert probe[1] == pytest.approx(0.932, abs=0.015), "probe should rest on the table collider (0.877 + 0.055)"
    assert st["contacts"]["count"] >= 4
    table_contacts = [p for p in st["contacts"]["pairs"] if p["a"] == "prop_probe" and p["geom_b"] == "home_table_collider"]
    assert table_contacts, "probe must physically contact the dining-table collider"
    # foot contacts are real, not scripted
    assert any(p["b"].startswith("g1/") and p["geom_a"] == "floor" for p in st["contacts"]["pairs"])


def test_home_gravity_drop_and_wave_are_real_physics(session_factory):
    s = session_factory("home")
    s.command({"action": "reset"})
    t0 = time.perf_counter()
    st0 = s.snapshot_state()
    assert st0["props"]["probe"][1] > 1.45
    # Free-fall: wait for ~0.22 s of SIMULATED time (wall-clock sleeps are flaky when the
    # machine is loaded, because the 60 Hz sim thread can run below real-time).
    st1 = wait_for(lambda: (x := s.snapshot_state())["sim_time"] >= 0.22 and x, timeout=5.0)
    drop = st0["props"]["probe"][1] - st1["props"]["probe"][1]
    assert drop > 0.15, f"expected gravity drop > 0.15 m, got {drop:.3f}"
    # Check acceleration from MuJoCo qvel (MuJoCo z == browser y): ~ -9.81 m/s^2.
    with s._lock:
        pb = s.props["probe"]
        vz = float(s.data.qvel[pb.dof_adr + 2])
        t = float(s.data.time)
    # free-fall velocity v = -g*t (about -2.0 m/s after 0.21 s); the implied
    # acceleration must be consistent with 9.81 m/s^2.
    assert 0.1 < t < 0.6, t
    implied_g = -vz / t
    assert 8.8 < implied_g < 10.5, (vz, t, implied_g)

    baseline = s.snapshot_state()["controls"]["right_shoulder_pitch"]
    ack = s.command({"action": "wave"})
    assert ack["ok"] is True
    moved = wait_for(lambda: (x := s.snapshot_state())["mode"] == "wave" and abs(x["controls"]["right_shoulder_pitch"] - baseline) > 0.12 and x, timeout=3.0)
    assert moved["targets"]["right_shoulder_pitch"] != pytest.approx(baseline, abs=0.05)
    root_h = moved["telemetry"]["root_height"]
    assert root_h > 0.75, "G1 should stay standing through the arm wave"
    # Manual joint target: sends a real position target, cancels wave, and the joint tracks it.
    ack = s.command({"action": "set_control", "id": "right_shoulder_pitch", "value": 0.8})
    assert ack["ok"] is True and ack["value"] == pytest.approx(0.8)
    tracked = wait_for(lambda: (x := s.snapshot_state())["mode"] == "idle" and abs(x["controls"]["right_shoulder_pitch"] - 0.8) < 0.08 and x, timeout=3.0)
    assert tracked["targets"]["right_shoulder_pitch"] == pytest.approx(0.8, abs=0.001)
    # Out-of-range control is clamped server-side.
    ack = s.command({"action": "set_control", "id": "right_shoulder_pitch", "value": 99})
    assert ack["value"] == pytest.approx(1.8)


def test_home_pause_resume_and_reset(session_factory):
    s = session_factory("home")
    wait_for(lambda: s.snapshot_state()["sim_time"] > 0.25)
    assert s.command({"action": "pause"})["ok"]
    st = s.snapshot_state()
    assert st["paused"] is True
    t1 = st["sim_time"]
    time.sleep(0.35)
    t2 = s.snapshot_state()["sim_time"]
    assert abs(t2 - t1) < 0.06, "paused simulation must not advance"
    assert s.command({"action": "resume"})["ok"]
    wait_for(lambda: s.snapshot_state()["sim_time"] > t2 + 0.15)
    s.command({"action": "reset"})
    st = s.snapshot_state()
    assert st["sim_time"] < 0.1
    assert st["props"]["probe"][1] > 1.45, "reset must re-arm the gravity probe"
    assert st["paused"] is False


def test_warehouse_cartons_drop_and_settle_on_pallet(session_factory):
    s = session_factory("warehouse")
    s.command({"action": "reset"})
    st0 = s.snapshot_state()
    start = {k: list(v[:3]) for k, v in st0["props"].items()}
    assert start["carton_a"][1] == pytest.approx(0.44, abs=0.02)
    assert start["carton_c"][1] == pytest.approx(0.83, abs=0.02)
    st = wait_for(lambda: (x := s.snapshot_state())["sim_time"] > 1.2 and x)
    p = st["props"]
    # Browser Y-up: lower cartons rest at 0.14 pallet + 0.17 half height = 0.31; top at 0.65.
    a_y, b_y, c_y = p["carton_a"][1], p["carton_b"][1], p["carton_c"][1]
    assert 0.28 < a_y < 0.35, a_y
    assert 0.28 < b_y < 0.35, b_y
    assert 0.60 < c_y < 0.72, c_y
    assert a_y < start["carton_a"][1] - 0.08
    assert c_y < start["carton_c"][1] - 0.10
    assert st["contacts"]["count"] > 10
    assert st["telemetry"]["robot_heights"]["g1"] > 0.75
    # positions should settle (no teleport / no fake wobble): compare after another 0.8 s
    time.sleep(0.8)
    st2 = s.snapshot_state()
    for k in ("carton_a", "carton_b", "carton_c"):
        assert abs(st2["props"][k][1] - st["props"][k][1]) < 0.02, k


def test_arena_dual_humanoid_real_collision(session_factory):
    s = session_factory("arena")
    pre = wait_for(lambda: (x := s.snapshot_state())["sim_time"] > 0.7 and x)
    assert pre["contacts"]["robot_robot"] == 0, "no robot-robot contact expected before the clash"
    assert set(pre["robots"].keys()) == {"g1", "talos"}
    assert pre["telemetry"]["robot_heights"]["g1"] > 0.75
    assert pre["telemetry"]["robot_heights"]["talos"] > 0.95
    assert len(pre["robots"]["g1"]["bodies"]) > 20 and len(pre["robots"]["talos"]["bodies"]) > 30
    ack = s.command({"action": "lunge"})
    assert ack["ok"] is True
    collide = wait_for(lambda: (x := s.snapshot_state())["contacts"]["robot_robot"] > 0 and x, timeout=5.0)
    assert collide["mode"] == "lunge"
    pairs = [p for p in collide["contacts"]["pairs"] if p["a"].startswith(("g1/", "talos/")) and p["b"].startswith(("g1/", "talos/"))]
    assert pairs, "robot-robot contact pairs should be present"
    assert any((p["a"].startswith("g1/") and p["b"].startswith("talos/")) or (p["a"].startswith("talos/") and p["b"].startswith("g1/")) for p in pairs)
    # Both robots actually reacted to the impulse.
    assert collide["telemetry"]["robot_heights"]["g1"] < pre["telemetry"]["robot_heights"]["g1"] - 0.15
    # Reset restores both stance and clears external forces / robot contacts.
    assert s.command({"action": "reset"})["ok"]
    time.sleep(0.35)
    post = s.snapshot_state()
    assert post["contacts"]["robot_robot"] == 0
    assert post["telemetry"]["robot_heights"]["g1"] > 0.75
    assert post["telemetry"]["robot_heights"]["talos"] > 0.95
    assert post["mode"] == "idle"
