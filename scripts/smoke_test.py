"""ER-Sim Lab smoke test: import the stack and exercise the FastAPI app in-process.

Runs under an isolated clean-environment venv or the
project .venv.  Builds the real SimulationService via the app lifespan, checks the
base P0-P3.1 scenarios, and also checks P4/P5 scenarios when present.

Usage:
    python scripts/p6_smoke.py [--out reports/p6_clean_env_smoke.json]

Exit code 0 = smoke passed (P4/P5 missing is reported as WARN, not failure);
1 = an import/health/manifest check failed.
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

BASE_SCENARIOS = ["home", "warehouse", "arena", "home_grasp", "home_adaptive", "home_generalist"]
P45_SCENARIOS = ["warehouse_logistics", "multi_robot"]
EXPECTED_TOTAL = 8


def main() -> int:
    ap = argparse.ArgumentParser(description="ER-Sim Lab P6 smoke test")
    ap.add_argument("--out", type=Path, default=None, help="write machine-readable result JSON here")
    ap.add_argument(
        "--allow-pending-p45",
        action="store_true",
        help="groundwork mode: missing P4/P5 scenarios (and count != 8) are warnings, not failures. "
        "Do NOT use this flag for the final RC gate.",
    )
    args = ap.parse_args()

    result: dict = {"ok": False, "checks": [], "warnings": [], "versions": {}, "scenarios": []}
    t0 = time.perf_counter()

    def check(name: str, cond: bool, detail: str = "") -> None:
        result["checks"].append({"name": name, "ok": bool(cond), "detail": detail})
        if not cond:
            print(f"[smoke] FAIL {name}: {detail}")
        else:
            print(f"[smoke] ok   {name}{(' - ' + detail) if detail else ''}")

    # --- imports of every direct dependency ---------------------------------
    mods = [
        "mujoco", "cv2", "numpy", "fastapi", "uvicorn", "websockets", "httpx",
        "PIL", "trimesh", "matplotlib", "playwright", "pytest", "mujoco_menagerie",
    ]
    import importlib

    for mod in mods:
        try:
            m = importlib.import_module(mod)
            ver = getattr(m, "__version__", None)
            result["versions"][mod] = str(ver) if ver is not None else "installed"
            check(f"import:{mod}", True, result["versions"][mod])
        except Exception as exc:  # noqa: BLE001 - smoke reports the exact failure
            check(f"import:{mod}", False, f"{type(exc).__name__}: {exc}")

    if not all(c["ok"] for c in result["checks"]):
        result["elapsed_s"] = round(time.perf_counter() - t0, 2)
        _write(args.out, result)
        return 1

    # --- real app + real MuJoCo sessions ------------------------------------
    try:
        from fastapi.testclient import TestClient

        from app.main import app

        with TestClient(app) as client:
            h = client.get("/api/health")
            health = h.json()
            check("GET /api/health 200", h.status_code == 200, f"status={h.status_code}")
            check("health.status == ok", health.get("status") == "ok", str(health.get("status")))
            check("build_errors empty", health.get("build_errors") == {}, json.dumps(health.get("build_errors")))
            check("mujoco_version == 4.2.0", health.get("mujoco_version") == "4.2.0", str(health.get("mujoco_version")))
            scenarios = list(health.get("scenarios", []))
            result["scenarios"] = scenarios
            missing_base = [s for s in BASE_SCENARIOS if s not in scenarios]
            check("base P0-P3.1 scenarios present", not missing_base, f"missing={missing_base}")
            missing_p45 = [s for s in P45_SCENARIOS if s not in scenarios]
            if missing_p45:
                msg = f"P4/P5 scenarios not registered yet: {missing_p45} (integration in progress)"
                result["warnings"].append(msg)
                print(f"[smoke] WARN {msg}")
                if not args.allow_pending_p45:
                    check("P4/P5 scenarios present", False, msg)
            else:
                check("P4/P5 scenarios present", True, ", ".join(P45_SCENARIOS))
            count_ok = len(scenarios) == EXPECTED_TOTAL
            if count_ok:
                check("scenario count == 8 (P0-P5)", True, f"count={len(scenarios)}")
            elif args.allow_pending_p45 and missing_p45:
                msg = f"scenario count is {len(scenarios)}, expected {EXPECTED_TOTAL} once P4/P5 land (--allow-pending-p45)"
                result["warnings"].append(msg)
                print(f"[smoke] WARN {msg}")
            else:
                check("scenario count == 8 (P0-P5)", False, f"count={len(scenarios)}: {scenarios}")

            r = client.get("/api/scenarios")
            check("GET /api/scenarios 200", r.status_code == 200, f"count={len(r.json().get('scenarios', []))}")
            for sid in [s for s in BASE_SCENARIOS + P45_SCENARIOS if s in scenarios]:
                m = client.get(f"/api/scenarios/{sid}")
                ok = m.status_code == 200 and m.json().get("id") == sid
                check(f"GET /api/scenarios/{sid}", ok, f"status={m.status_code}")

            r = client.get("/api/assets")
            check("GET /api/assets 200", r.status_code == 200, f"keys={sorted(r.json().keys())[:5]}")
            r = client.get("/api/licenses")
            check("GET /api/licenses 200", r.status_code == 200, f"licenses={sorted(r.json().get('licenses', {}).keys())}")

            idx = client.get("/")
            is_html = "text/html" in idx.headers.get("content-type", "")
            result["web_index"] = bool(is_html)
            if is_html:
                check("GET / serves built web UI", True, f"bytes={len(idx.content)}")
            else:
                result["warnings"].append("GET / is API-only: web/dist/index.html is missing (run npm run build in web/)")
                print("[smoke] WARN GET / is API-only: web/dist/index.html is missing")

        result["ok"] = all(c["ok"] for c in result["checks"])
    except Exception as exc:  # noqa: BLE001
        import traceback

        traceback.print_exc()
        check("app smoke", False, f"{type(exc).__name__}: {exc}")
        result["ok"] = False

    result["elapsed_s"] = round(time.perf_counter() - t0, 2)
    _write(args.out, result)
    print(f"[smoke] {'PASS' if result['ok'] else 'FAIL'} in {result['elapsed_s']} s; scenarios={result['scenarios']}")
    return 0 if result["ok"] else 1


def _write(path: Path | None, data: dict) -> None:
    if not path:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


if __name__ == "__main__":
    raise SystemExit(main())

