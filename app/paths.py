"""Filesystem locations for the ER-Sim Lab P0 demo."""
from __future__ import annotations

import pathlib

ROOT = pathlib.Path(__file__).resolve().parents[1]
APP_DIR = ROOT / "app"
ASSETS_DIR = ROOT / "assets"
CONFIG_DIR = ROOT / "config"
WEB_DIR = ROOT / "web"
WEB_DIST = WEB_DIR / "dist"
REPORTS_DIR = ROOT / "reports"
EVIDENCE_DIR = ROOT / "evidence"
SCENARIOS_JSON = CONFIG_DIR / "scenarios.json"
ASSET_REGISTRY_JSON = CONFIG_DIR / "asset_registry.json"
LICENSE_REGISTRY_JSON = CONFIG_DIR / "license_registry.json"
