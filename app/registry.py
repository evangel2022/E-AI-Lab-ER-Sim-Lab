"""Minimal Asset Registry / License Registry / metadata loaders.

The P0 requirement is deliberately small: a JSON asset registry, a JSON
license registry and lookup helpers.  No database or management platform.
"""
from __future__ import annotations

import json
from functools import lru_cache
from typing import Any

from .paths import ASSET_REGISTRY_JSON, LICENSE_REGISTRY_JSON, ROOT


@lru_cache(maxsize=1)
def asset_registry() -> dict[str, Any]:
    return json.loads(ASSET_REGISTRY_JSON.read_text(encoding="utf-8"))


@lru_cache(maxsize=1)
def license_registry() -> dict[str, Any]:
    return json.loads(LICENSE_REGISTRY_JSON.read_text(encoding="utf-8"))


def asset_index() -> dict[str, dict[str, Any]]:
    return {a["id"]: a for a in asset_registry().get("assets", [])}


def get_asset(asset_id: str) -> dict[str, Any] | None:
    return asset_index().get(asset_id)


def get_license(license_id: str) -> dict[str, Any] | None:
    return license_registry().get("licenses", {}).get(license_id)


def asset_public_summary(asset_id: str) -> dict[str, Any]:
    """Only browser-safe fields (no local filesystem paths)."""
    a = get_asset(asset_id)
    if not a:
        return {"id": asset_id, "missing": True}
    keys = ("id", "type", "name", "license", "license_url", "source_url", "version", "role", "authors", "scenarios", "attribution")
    return {k: a[k] for k in keys if k in a}


def environment_urls(asset_id: str) -> dict[str, str]:
    """Resolve a Poly Haven asset id to its public glTF path."""
    a = get_asset(asset_id)
    if not a:
        raise KeyError(f"Unknown environment asset: {asset_id}")
    if a["type"] == "environment_model":
        return {"gltf_url": "/" + a["gltf_path"]}
    if a["type"] == "hdri":
        return {"hdri_url": "/" + a["local_path"]}
    raise ValueError(f"Asset {asset_id} is not a browser environment asset")


def hdri_url(hdri_id: str) -> str:
    a = get_asset(hdri_id)
    if not a or a["type"] != "hdri":
        raise KeyError(f"Unknown HDRI: {hdri_id}")
    return "/" + a["local_path"]


def registry_summary() -> dict[str, Any]:
    assets = asset_registry().get("assets", [])
    by_type: dict[str, int] = {}
    for a in assets:
        by_type[a["type"]] = by_type.get(a["type"], 0) + 1
    return {
        "schema": asset_registry().get("schema"),
        "generated_at_utc": asset_registry().get("generated_at_utc"),
        "count": len(assets),
        "by_type": by_type,
        "licenses": list(license_registry().get("licenses", {}).keys()),
        "assets": [asset_public_summary(a["id"]) for a in assets],
    }
