"""Scenario Loader: curated scene configs + browser manifests.

`config/scenarios.json` is the P0 scenario catalogue.  It is intentionally
small and declarative: layouts are authored in browser Y-up coordinates and
converted to MuJoCo frames by the simulation builder.
"""
from __future__ import annotations

import json
import pathlib
from functools import lru_cache
from typing import Any

from .paths import ROOT, SCENARIOS_JSON
from .registry import environment_urls, get_license, hdri_url, registry_summary
from .robot_adapter import RobotAdapter


@lru_cache(maxsize=1)
def scenario_config() -> dict[str, Any]:
    return json.loads(SCENARIOS_JSON.read_text(encoding="utf-8"))


def scenario_ids() -> list[str]:
    return list(scenario_config()["scenarios"].keys()) + list(_extra_scenarios().keys())


@lru_cache(maxsize=1)
def _extra_scenarios() -> dict[str, Any]:
    """P4/P5 scenarios live in a separate file so the frozen P0 catalogue stays byte-identical."""
    p = ROOT / "config" / "scenarios_p4p5.json"
    if not p.is_file():
        return {}
    return json.loads(p.read_text(encoding="utf-8"))


def get_scenario_config(scenario_id: str) -> dict[str, Any]:
    scenarios = {**scenario_config()["scenarios"], **_extra_scenarios()}
    if scenario_id not in scenarios:
        raise KeyError(scenario_id)
    return scenarios[scenario_id]


def _license_url(license_id: str) -> str:
    lic = get_license(license_id)
    return f"/api/licenses/{license_id}" if lic else ""


_ADAPTER_INFO = {
    "g1": ("unitree_g1", "BSD-3-Clause"),
    "talos": ("pal_talos", "Apache-2.0"),
    "h1": ("unitree_h1", "BSD-3-Clause"),
    "t1": ("booster_t1", "Apache-2.0"),
    "talos_a": ("pal_talos", "Apache-2.0"),
    "talos_b": ("pal_talos", "Apache-2.0"),
}


def make_adapter(robot_cfg: dict[str, Any]) -> RobotAdapter:
    rid = robot_cfg["id"]
    asset_id, lic = _ADAPTER_INFO[rid]
    return RobotAdapter(
        id=rid,
        display_name=robot_cfg["display_name"],
        license=lic,
        license_url=_license_url(lic),
        prefix=robot_cfg["prefix"],
        model_path=ROOT / robot_cfg["model"],
        position=list(robot_cfg["position"]),
        yaw_deg=float(robot_cfg.get("yaw_deg", 0.0)),
        control_defs=list(robot_cfg.get("controls", [])),
        wave=bool(robot_cfg.get("wave", False)),
    )


def make_adapters(scenario_id: str) -> list[RobotAdapter]:
    cfg = get_scenario_config(scenario_id)
    return [make_adapter(r) for r in cfg["robots"]]


def scenario_summary(scenario_id: str) -> dict[str, Any]:
    cfg = get_scenario_config(scenario_id)
    return {
        "id": scenario_id,
        "index": cfg["index"],
        "title": cfg["title"],
        "subtitle": cfg["subtitle"],
        "description": cfg["description"],
        "primary_robot": cfg["primary_robot"],
        "robot_ids": [r["id"] for r in cfg["robots"]],
        "features": cfg["features"],
    }


def list_summaries() -> list[dict[str, Any]]:
    return [scenario_summary(s) for s in scenario_ids()]


@lru_cache(maxsize=8)
def build_manifest(scenario_id: str) -> dict[str, Any]:
    cfg = get_scenario_config(scenario_id)
    adapters = make_adapters(scenario_id)
    defaults = scenario_config()["defaults"]
    rcfg = {r["id"]: r for r in cfg["robots"]}
    robots = []
    for a in adapters:
        m = a.manifest()
        m["role"] = "primary" if rcfg[a.id]["id"] == cfg["primary_robot"] else "opponent"
        robots.append(m)

    items = []
    for it in cfg.get("environment", []):
        urls = environment_urls(it["asset_id"])
        items.append({
            "instance_id": it["instance_id"],
            "asset_id": it["asset_id"],
            "label": it.get("label", it["asset_id"]),
            "gltf_url": urls["gltf_url"],
            "position": [float(v) for v in it["position"]],
            "rotation_y": float(it.get("rotation_y", 0.0)),
            "scale": float(it.get("scale", 1.0)),
            "normalize": it.get("normalize", "ground_center"),
            "cast_shadow": bool(it.get("cast_shadow", True)),
        })

    props = []
    for p in cfg.get("physics", {}).get("props", []):
        out = {
            "id": p["id"], "kind": p["kind"], "label": p.get("label", p["id"]),
            "color": p.get("color", "#c49a6c"),
        }
        if p["kind"] == "sphere":
            out["radius"] = float(p["radius"])
            if p.get("emissive"):
                out["emissive"] = p["emissive"]
                out["emissive_intensity"] = float(p.get("emissive_intensity", 0.5))
        elif p["kind"] == "box":
            out["size"] = [float(v) for v in p["size"]]
            if p.get("gltf_url"):
                out["gltf_url"] = p["gltf_url"]
        elif p["kind"] in ("cup", "model"):
            out["gltf_url"] = p["gltf_url"]
            out["origin_offset"] = [float(v) for v in p.get("origin_offset", [0, 0, 0])]
            out["mass_kg"] = float(p.get("mass", 0.0))
        props.append(out)

    auxiliary = []
    for a in cfg.get("auxiliary", []):
        auxiliary.append({
            "instance_id": a["instance_id"], "kind": a["kind"], "label": a.get("label", a["kind"]),
            "position": [float(v) for v in a["position"]],
            "rotation_y": float(a.get("rotation_y", 0.0)),
            "size": [float(v) for v in a["size"]], "color": a.get("color", "#946c42"),
            "dynamic": bool(a.get("dynamic", False)),
        })

    cameras = [
        {"id": c["id"], "label": c["label"], "position": [float(v) for v in c["position"]],
         "target": [float(v) for v in c["target"]], "fov": float(c.get("fov", 40))}
        for c in cfg.get("cameras", [])
    ]

    physics_meta = {
        "engine": "MuJoCo",
        "version": "4.2.0",
        "timestep": float(defaults["timestep"]),
        "substeps": int(defaults["substeps"]),
        "rate_hz": int(defaults["rate_hz"]),
        "gravity": float(abs(defaults["gravity"][2])),
    }
    # P1 grasp scenario: real TALOS + project adapter visuals, 1 ms physics, fixed-base task
    if scenario_id in ("home_grasp", "home_adaptive", "home_generalist", "warehouse_logistics"):
        import json
        p1 = json.loads((ROOT / "config" / "p1_grasp.json").read_text(encoding="utf-8"))
        physics_meta.update({"timestep": 0.001, "substeps": 8, "rate_hz": 60, "fixed_base": True,
                             "contact_solver": "impratio=10, noslip_iterations=10"})
        for robot in robots:
            if robot["id"] == "talos":
                visual = robot["visual"]
                visual["bodies"] = [b for b in visual["bodies"] if not b["name"].startswith("gripper_right")]
                visual["bodies"].extend(p1["adapter_visual"]["bodies"])
                visual["geom_count"] = int(visual.get("geom_count", 0)) + 5
                visual["mesh_count"] = int(visual.get("mesh_count", 0)) + 5
                visual["adapter_note"] = "Right-arm parallel-jaw cup adapter is project-generated P1/P2 hardware; native TALOS right-gripper visual is hidden in this scene only."
    return {
        "id": scenario_id,
        "index": cfg["index"],
        "title": cfg["title"],
        "subtitle": cfg["subtitle"],
        "kicker": cfg.get("kicker", ""),
        "description": cfg["description"],
        "primary_robot": cfg["primary_robot"],
        "coordinate_system": "three_y_up",
        "features": cfg["features"],
        "physics": physics_meta,
        "robots": robots,
        "environment": {
            "hdri_url": hdri_url(cfg["hdri"]),
            "background": cfg.get("background", "#0b0e13"),
            "background_blur": float(cfg.get("background_blur", 0.35)),
            "environment_intensity": float(cfg.get("environment_intensity", 0.7)),
            "floor": cfg.get("floor", {}),
            "items": items,
            "auxiliary": auxiliary,
        },
        "props": props,
        "cameras": cameras,
        "attribution": cfg.get("attribution", []),
    }


def meta() -> dict[str, Any]:
    return {
        "project": "ER-Sim Lab",
        "phase": "P6-RC1",
        "physics": "MuJoCo 4.2.0",
        "scenarios": scenario_ids(),
        "attribution": "Robot meshes: MuJoCo Menagerie (BSD-3-Clause / Apache-2.0). Environments & HDRIs: Poly Haven (CC0). P1/P2/P3 cup adapter, obstacle, perception & target marker; P4 shelf/pallet/cartons; P5 tools/table: project-generated. See P4_ASSET_LICENSES.md / P5_ASSET_LICENSES.md / P6_LICENSE_AUDIT.md.",
    }
