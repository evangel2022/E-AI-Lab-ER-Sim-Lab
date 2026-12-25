"""HTTP + WebSocket integration tests against the FastAPI app (TestClient)."""
from __future__ import annotations

import time

from fastapi.testclient import TestClient

from app.main import app


def test_http_meta_health_scenarios_assets():
    with TestClient(app) as client:
        meta = client.get("/api/meta").json()
        assert meta["physics"] == "MuJoCo 4.2.0"
        assert meta["scenarios"] == ["home", "warehouse", "arena", "home_grasp", "home_adaptive", "home_generalist", "warehouse_logistics", "multi_robot"]
        health = client.get("/api/health").json()
        assert health["status"] == "ok", health
        assert health["build_errors"] == {}
        assert health["mujoco_version"] == "4.2.0"
        assert set(health["scenarios"]) == {"home", "warehouse", "arena", "home_grasp", "home_adaptive", "home_generalist", "warehouse_logistics", "multi_robot"}

        summaries = client.get("/api/scenarios").json()["scenarios"]
        assert [s["id"] for s in summaries] == ["home", "warehouse", "arena", "home_grasp", "home_adaptive", "home_generalist", "warehouse_logistics", "multi_robot"]

        # P1 Home Grasp manifest (TALOS + project cup adapter + single cup)
        p1 = client.get("/api/scenarios/home_grasp").json()
        assert p1["primary_robot"] == "talos"
        assert p1["physics"]["timestep"] == 0.001 and p1["physics"]["substeps"] == 8
        assert p1["physics"]["fixed_base"] is True
        assert [p["kind"] for p in p1["props"]] == ["cup"]
        assert p1["props"][0]["gltf_url"] == "/assets/p1/cup_single/cup_single.gltf"
        p1_bodies = {b["name"] for b in p1["robots"][0]["visual"]["bodies"]}
        assert {"cup_adapter_base", "adapter_jaw_pos", "adapter_jaw_neg"} <= p1_bodies
        assert not any(n.startswith("gripper_right") for n in p1_bodies)
        assert p1["environment"]["auxiliary"][0]["kind"] == "target"

        # P2 Home Adaptive manifest (RGB-D perception, dynamic target, obstacle, same cup/adapter)
        p2 = client.get("/api/scenarios/home_adaptive").json()
        assert p2["features"]["adaptive_task"] is True and p2["features"]["perception"] is True
        assert p2["features"]["grasp_task"] is False
        assert p2["physics"]["fixed_base"] is True and p2["physics"]["timestep"] == 0.001
        assert [p["kind"] for p in p2["props"]] == ["cup"]
        p2_bodies = {b["name"] for b in p2["robots"][0]["visual"]["bodies"]}
        assert {"cup_adapter_base", "adapter_jaw_pos", "adapter_jaw_neg"} <= p2_bodies
        aux = {a["instance_id"]: a for a in p2["environment"]["auxiliary"]}
        assert aux["p2_target_marker"]["dynamic"] is True and aux["p2_target_marker"]["position"] == [0.0, 0.0, 0.0]
        assert aux["p2_obstacle"]["kind"] == "obstacle"
        obs = client.get("/api/p2/observation/home_adaptive")
        assert obs.status_code == 200 and obs.headers["content-type"].startswith("image/png")
        assert len(obs.content) > 5000

        # P3 Home Generalist manifest: three real cup props, dynamic target, obstacle, P3 features
        p3 = client.get("/api/scenarios/home_generalist").json()
        assert p3["features"]["adaptive_task"] is True and p3["features"]["p3_task"] is True
        prop_ids = [p["id"] for p in p3["props"]]
        assert prop_ids == ["cup_mug", "cup_espresso", "cup_tumbler"], prop_ids
        assert all(p["kind"] == "cup" and p["gltf_url"] for p in p3["props"])
        aux3 = {a["instance_id"]: a for a in p3["environment"]["auxiliary"]}
        assert aux3["p3_target_marker"]["dynamic"] is True and aux3["p3_target_marker"]["position"] == [0.0, 0.0, 0.0]
        assert aux3["p3_obstacle"]["kind"] == "obstacle"
        obs3 = client.get("/api/p2/observation/home_generalist")
        assert obs3.status_code == 200 and obs3.headers["content-type"].startswith("image/png")
        assert len(obs3.content) > 5000

        home = client.get("/api/scenarios/home").json()
        assert home["primary_robot"] == "g1"
        assert home["coordinate_system"] == "three_y_up"
        assert home["robots"][0]["joint_count"] == 29
        assert home["robots"][0]["license"] == "BSD-3-Clause"
        assert home["robots"][0]["visual"]["mesh_axes"] == "mujoco_z_up"
        assert len(home["robots"][0]["visual"]["bodies"]) >= 25
        assert any(b["name"] == "g1/pelvis" for b in home["robots"][0]["visual"]["bodies"])
        assert len(home["environment"]["items"]) >= 5
        assert home["environment"]["items"][0]["gltf_url"].startswith("/assets/polyhaven/")
        assert home["environment"]["hdri_url"].startswith("/assets/hdri/")
        assert [c["id"] for c in home["cameras"]] == ["overview", "robot", "table", "side"]
        assert home["props"][0]["kind"] == "sphere"

        arena = client.get("/api/scenarios/arena").json()
        assert [r["id"] for r in arena["robots"]] == ["g1", "talos"]
        assert arena["robots"][1]["license"] == "Apache-2.0"
        assert arena["features"]["lunge"] is True and arena["features"]["wave"] is False

        warehouse = client.get("/api/scenarios/warehouse").json()
        assert [p["id"] for p in warehouse["props"]] == ["carton_a", "carton_b", "carton_c"]
        assert all(p["kind"] == "box" and p["gltf_url"].startswith("/assets/polyhaven/") for p in warehouse["props"])
        assert warehouse["environment"]["auxiliary"][0]["kind"] == "pallet"

        assets = client.get("/api/assets").json()
        assert assets["count"] >= 20
        assert "BSD-3-Clause" in assets["licenses"] and "CC0-1.0" in assets["licenses"]
        lic = client.get("/api/licenses/CC0-1.0").json()
        assert lic["redistribution"] is True and lic["attribution_required"] is False
        assert client.get("/api/scenarios/nope").status_code == 404
        assert client.get("/api/licenses/nope").status_code == 404

        # Real asset bytes are served by FastAPI (not only listed in JSON).
        r = client.get("/assets/robots/unitree_g1/g1.xml")
        assert r.status_code == 200 and b"<mujoco" in r.content
        r = client.get("/assets/polyhaven/dining_table/dining_table_2k.gltf")
        assert r.status_code == 200 and b'"asset"' in r.content
        r = client.get("/assets/hdri/studio_small_03_1k.hdr")
        assert r.status_code == 200 and len(r.content) > 1_000_000
        # Missing asset must not fall through to index.html.
        assert client.get("/assets/robots/does-not-exist.stl").status_code == 404


def test_websocket_streams_real_state_and_accepts_control():
    with TestClient(app) as client:
        with client.websocket_connect("/ws/sim/home") as ws:
            st = ws.receive_json()
            assert st["type"] == "state" and st["scenario"] == "home"
            assert len(st["robots"]["g1"]["bodies"]) >= 25
            assert "probe" in st["props"]
            # let a few frames arrive and assert simulation advances
            seqs = [st["seq"]]
            for _ in range(12):
                st = ws.receive_json()
                if st.get("type") == "state":
                    seqs.append(st["seq"])
            assert max(seqs) > min(seqs) >= 1, seqs

            ws.send_json({"type": "command", "action": "wave"})
            ack = None
            saw_wave = None
            deadline = time.time() + 5
            while time.time() < deadline:
                msg = ws.receive_json()
                if msg.get("type") == "ack":
                    ack = msg
                elif msg.get("type") == "state" and msg.get("mode") == "wave":
                    saw_wave = msg
                    break
            assert ack == {"type": "ack", "action": "wave", "ok": True}
            assert saw_wave is not None

            ws.send_json({"type": "command", "action": "set_control", "id": "right_shoulder_pitch", "value": 0.65})
            got_target = None
            deadline = time.time() + 4
            while time.time() < deadline:
                msg = ws.receive_json()
                if msg.get("type") == "state" and msg.get("mode") == "idle" and abs(msg["targets"]["right_shoulder_pitch"] - 0.65) < 1e-6:
                    got_target = msg
                    break
            assert got_target is not None

            ws.send_json({"type": "command", "action": "reset"})
            reset_seen = False
            deadline = time.time() + 3
            while time.time() < deadline:
                msg = ws.receive_json()
                if msg.get("type") == "ack" and msg.get("action") == "reset":
                    reset_seen = True
                if msg.get("type") == "state" and msg["sim_time"] < 0.15 and msg["props"]["probe"][1] > 1.4:
                    break
            assert reset_seen

            ws.send_json({"type": "command", "action": "does_not_exist"})
            err = None
            for _ in range(20):
                msg = ws.receive_json()
                if msg.get("type") == "error":
                    err = msg
                    break
            assert err and "unknown action" in err["message"]

        # After the client disconnects, a new connection resets the session again.
        with client.websocket_connect("/ws/sim/home") as ws:
            st = ws.receive_json()
            assert st["type"] == "state"
            assert st["sim_time"] < 0.2
            assert st["props"]["probe"][1] > 1.4


def test_websocket_arena_lunge_and_warehouse_boxes():
    with TestClient(app) as client:
        with client.websocket_connect("/ws/sim/arena") as ws:
            st = ws.receive_json()
            ws.send_json({"type": "command", "action": "lunge"})
            ack = None
            saw_rr = False
            deadline = time.time() + 6
            while time.time() < deadline:
                msg = ws.receive_json()
                if msg.get("type") == "ack":
                    ack = msg
                if msg.get("type") == "state" and msg["contacts"]["robot_robot"] > 0:
                    saw_rr = True
                    assert msg["mode"] == "lunge"
                    break
            assert ack == {"type": "ack", "action": "lunge", "ok": True}
            assert saw_rr, "lunge should produce real robot-robot contacts"

        with client.websocket_connect("/ws/sim/warehouse") as ws:
            st = ws.receive_json()
            assert {k for k in st["props"]} == {"carton_a", "carton_b", "carton_c"}
            deadline = time.time() + 3
            settled = None
            while time.time() < deadline:
                msg = ws.receive_json()
                if msg.get("type") == "state" and msg["sim_time"] > 1.2:
                    settled = msg
                    break
            assert settled is not None
            assert settled["props"]["carton_a"][1] < 0.36
            assert settled["props"]["carton_c"][1] < 0.72
            assert settled["telemetry"]["robot_heights"]["g1"] > 0.75
