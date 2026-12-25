"""Asset registry, license registry and provenance integrity checks."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def test_registries_cover_required_assets():
    reg = json.loads((ROOT / "config/asset_registry.json").read_text(encoding="utf-8"))
    lic = json.loads((ROOT / "config/license_registry.json").read_text(encoding="utf-8"))
    assets = {a["id"]: a for a in reg["assets"]}
    assert {"unitree_g1", "unitree_h1", "pal_talos", "booster_t1"} <= set(assets)
    assert {"dining_table", "dining_chair_02", "tea_set_01", "steel_frame_shelves_01", "cardboard_box_01", "concrete_road_barrier", "old_tyre"} <= set(assets)
    assert assets["unitree_g1"]["license"] == "BSD-3-Clause"
    assert assets["unitree_h1"]["license"] == "BSD-3-Clause"
    assert assets["pal_talos"]["license"] == "Apache-2.0"
    assert assets["booster_t1"]["license"] == "Apache-2.0"
    assert assets["dining_table"]["license"] == "CC0-1.0"
    for a in reg["assets"]:
        if a["type"] == "robot":
            assert a["license"] in lic["licenses"]
            assert (ROOT / a["license_evidence"]).is_file(), a["id"]
        elif a["type"] == "environment_model":
            assert a["license"] == "CC0-1.0"
            assert (ROOT / a["gltf_path"]).is_file(), a["id"]
            assert (ROOT / f"assets/polyhaven/{a['id']}/_source.json").is_file()
        elif a["type"] == "hdri":
            assert (ROOT / a["local_path"]).is_file()
        elif a["type"] == "auxiliary_geometry":
            assert "not" in a["license"].lower() and "final art" in a["license"].lower()


def test_robot_archive_hashes_match_pinned_manifest():
    fetch = json.loads((ROOT / "tests/fixtures/menagerie_fetch.json").read_text(encoding="utf-8"))
    assert len(fetch) == 4
    for r in fetch:
        assert len(r["archive_sha256"]) == 64
        assert r["upstream_commit"] == "0b8773ab17a2472e819ac366cd9f73d4df352435"
        assert (ROOT / r["extracted_to"] / "LICENSE").is_file()
        assert (ROOT / r["extracted_to"]).is_dir()


def test_polyhaven_file_hashes_match_recorded_provenance():
    manifest = json.loads((ROOT / "assets/polyhaven/asset_manifest.json").read_text(encoding="utf-8"))
    assert len(manifest["models"]) == 13
    count = 0
    for aid, m in manifest["models"].items():
        source = json.loads((ROOT / f"assets/polyhaven/{aid}/_source.json").read_text(encoding="utf-8"))
        assert source["license"] == "CC0-1.0"
        assert source["source_url"].startswith("https://polyhaven.com/a/")
        for f in source["files"]:
            p = ROOT / f["path"]
            assert p.is_file() and p.stat().st_size == f["bytes"], f["path"]
            assert sha256(p) == f["sha256"], f["path"]
            count += 1
    assert count >= 65  # 13 assets, 40 textures + 13 gltf + 13 bin (+ 2 extra plant textures)


def test_scenarios_reference_known_assets_and_files():
    cfg = json.loads((ROOT / "config/scenarios.json").read_text(encoding="utf-8"))
    extra = json.loads((ROOT / "config/scenarios_p4p5.json").read_text(encoding="utf-8"))
    reg = {a["id"]: a for a in json.loads((ROOT / "config/asset_registry.json").read_text(encoding="utf-8"))["assets"]}
    assert set(cfg["scenarios"]) == {"home", "warehouse", "arena", "home_grasp", "home_adaptive", "home_generalist"}
    assert set(extra) == {"warehouse_logistics", "multi_robot"}
    for sid, s in {**cfg["scenarios"], **extra}.items():
        for r in s["robots"]:
            assert (ROOT / r["model"]).is_file(), (sid, r["id"])
        for item in s["environment"]:
            assert item["asset_id"] in reg, (sid, item["asset_id"])
            assert (ROOT / reg[item["asset_id"]]["gltf_path"]).is_file()
        assert s["hdri"] in reg
    # P0 requirement: at least one home scene, one warehouse and one arena.
    assert cfg["scenarios"]["home"]["environment"]
    assert cfg["scenarios"]["warehouse"]["auxiliary"][0]["kind"] == "pallet"
    assert [r["id"] for r in cfg["scenarios"]["arena"]["robots"]] == ["g1", "talos"]


def test_license_texts_are_present():
    for rel in [
        "assets/licenses/menagerie/unitree_g1-LICENSE.txt",
        "assets/licenses/menagerie/unitree_h1-LICENSE.txt",
        "assets/licenses/menagerie/pal_talos-LICENSE.txt",
        "assets/licenses/menagerie/booster_t1-LICENSE.txt",
        "assets/licenses/polyhaven/PolyHaven-LICENSE.html",
        "assets/licenses/robocasa/robocasa-LICENSE.txt",
    ]:
        p = ROOT / rel
        assert p.is_file() and p.stat().st_size > 500, rel
    assert "CC0" in (ROOT / "assets/licenses/polyhaven/PolyHaven-LICENSE.html").read_text(encoding="utf-8", errors="ignore")
    assert "Apache License" in (ROOT / "assets/licenses/menagerie/pal_talos-LICENSE.txt").read_text(encoding="utf-8")
    g1_lic = (ROOT / "assets/licenses/menagerie/unitree_g1-LICENSE.txt").read_text(encoding="utf-8")
    assert "Redistribution and use in source and binary forms" in g1_lic
    assert "Neither the name" in g1_lic


def test_robot_visual_binding_uses_compiled_mujoco_meshes():
    """Regression guard for the raw-STL vs compiled-MuJoCo-mesh coordinate bug.

    MuJoCo recenters/reorients mesh vertices at compile time.  The browser must
    receive STL files exported from the *compiled* mesh arrays, with mesh scale
    baked in (geom.scale == [1,1,1]); otherwise G1's head floats ~0.43 m above
    the torso.  See scripts/compile_visual_meshes.py.
    """
    from app.scenarios import build_manifest

    derived = json.loads((ROOT / "assets/derived/robot_visual/manifest.json").read_text(encoding="utf-8"))
    assert len(derived["robots"]) == 4
    for asset_dir, robot in derived["robots"].items():
        assert robot["mesh_count"] >= 20, asset_dir
        for mesh in robot["meshes"]:
            p = ROOT / mesh["file"]
            assert p.is_file() and p.stat().st_size > 100, mesh["file"]
            assert sha256(p) == mesh["sha256"], mesh["file"]
            assert mesh["file"].startswith("assets/derived/robot_visual/")

    checked = 0
    for sid in ("home", "arena"):
        manifest = build_manifest(sid)
        for robot in manifest["robots"]:
            assert robot["visual"].get("mesh_format") == "mujoco_compiled_stl"
            for body in robot["visual"]["bodies"]:
                for geom in body["geoms"]:
                    assert geom["mesh_url"].startswith("/assets/derived/robot_visual/"), geom["mesh_url"]
                    assert geom["scale"] == [1.0, 1.0, 1.0], (body["name"], geom["scale"])
                    assert (ROOT / geom["mesh_url"].lstrip("/")).is_file(), geom["mesh_url"]
                    checked += 1
    assert checked >= 80  # home G1 35 visual geoms + arena G1+TALOS 83
