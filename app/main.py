"""ER-Sim Lab P0.1 FastAPI server.

Serves the built React/Three.js app, the asset registry and a real-time
WebSocket stream of MuJoCo simulation state.

Run:
    .venv\\Scripts\\python.exe -m uvicorn app.main:app --host 127.0.0.1 --port 8000
"""
from __future__ import annotations

import asyncio
import json
import time
import traceback
from contextlib import asynccontextmanager
from pathlib import Path
from typing import Any

import mujoco
from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, JSONResponse, Response
from fastapi.staticfiles import StaticFiles

from . import __version__
from .paths import ASSETS_DIR, WEB_DIST
from .registry import asset_public_summary, get_license, license_registry, registry_summary
from .scenarios import build_manifest, list_summaries, meta, scenario_ids
from .sim import SimulationService


@asynccontextmanager
async def lifespan(app: FastAPI):
    t0 = time.perf_counter()
    service = SimulationService()
    app.state.service = service
    app.state.started_at = time.time()
    app.state.build_seconds = round(time.perf_counter() - t0, 3)
    try:
        yield
    finally:
        service.shutdown()


app = FastAPI(title="ER-Sim Lab P0.1", version=__version__, lifespan=lifespan)
app.add_middleware(
    CORSMiddleware,
    allow_origins=["http://127.0.0.1:5173", "http://localhost:5173", "http://127.0.0.1:8000", "http://localhost:8000"],
    allow_methods=["*"],
    allow_headers=["*"],
)

# Project assets: /assets/robots/..., /assets/polyhaven/..., /assets/hdri/...
if ASSETS_DIR.is_dir():
    app.mount("/assets", StaticFiles(directory=str(ASSETS_DIR)), name="assets")
# Vite build.assetsDir is "app" so hashed JS/CSS/fonts live at /app/* (no clash with /assets).
_VITE_APP_DIR = WEB_DIST / "app"
if _VITE_APP_DIR.is_dir():
    app.mount("/app", StaticFiles(directory=str(_VITE_APP_DIR)), name="web-app")


def _service() -> SimulationService:
    return app.state.service


@app.get("/api/meta")
def api_meta() -> dict[str, Any]:
    return meta()


@app.get("/api/health")
def api_health() -> dict[str, Any]:
    svc = _service()
    return {
        "status": "ok" if not svc.build_errors else "degraded",
        "physics": "MuJoCo",
        "mujoco_version": mujoco.__version__,
        "scenarios": list(svc.sessions.keys()),
        "build_errors": svc.build_errors,
        "build_seconds": getattr(app.state, "build_seconds", None),
        "uptime_s": round(time.time() - getattr(app.state, "started_at", time.time()), 1),
        "sessions": {sid: s.stats() for sid, s in svc.sessions.items()},
        "time_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
    }


@app.get("/api/scenarios")
def api_scenarios() -> dict[str, Any]:
    return {"scenarios": list_summaries()}


@app.get("/api/scenarios/{scenario_id}")
def api_scenario(scenario_id: str) -> dict[str, Any]:
    if scenario_id not in scenario_ids():
        raise HTTPException(status_code=404, detail=f"unknown scenario: {scenario_id}")
    try:
        return build_manifest(scenario_id)
    except Exception as e:  # surface a useful error rather than a blank 500
        raise HTTPException(status_code=500, detail=f"{type(e).__name__}: {e}") from e


@app.get("/api/assets")
def api_assets() -> dict[str, Any]:
    return registry_summary()


@app.get("/api/assets/{asset_id}")
def api_asset(asset_id: str) -> dict[str, Any]:
    a = asset_public_summary(asset_id)
    if a.get("missing"):
        raise HTTPException(status_code=404, detail=f"unknown asset: {asset_id}")
    return a


@app.get("/api/licenses")
def api_licenses() -> dict[str, Any]:
    return license_registry()


@app.get("/api/licenses/{license_id}")
def api_license(license_id: str) -> dict[str, Any]:
    lic = get_license(license_id)
    if not lic:
        raise HTTPException(status_code=404, detail=f"unknown license: {license_id}")
    return {"id": license_id, **lic}


@app.get("/api/p2/observation/{scenario_id}")
def api_p2_observation(scenario_id: str, kind: str = "overlay") -> Response:
    """Latest real MuJoCo camera observation for a P2 adaptive scenario (PNG, no-store)."""
    try:
        session = _service().get(scenario_id)
    except KeyError:
        raise HTTPException(status_code=404, detail=f"unknown session: {scenario_id}")
    getter = getattr(session, "observation_png", None)
    if getter is None:
        raise HTTPException(status_code=404, detail="not a P2 adaptive session")
    data = getter("overlay" if kind == "overlay" else "rgb")
    if not data:
        raise HTTPException(status_code=404, detail="no observation rendered yet")
    return Response(content=data, media_type="image/png", headers={"Cache-Control": "no-store, max-age=0"})


@app.websocket("/ws/sim/{scenario_id}")
async def ws_sim(ws: WebSocket, scenario_id: str) -> None:
    if scenario_id not in scenario_ids():
        await ws.close(code=4404)
        return
    try:
        session = _service().get(scenario_id)
    except KeyError:
        await ws.close(code=1013)
        return
    await ws.accept()
    session.add_client()

    async def sender() -> None:
        while True:
            try:
                state = session.snapshot_state()
            except Exception as e:  # never drop the socket silently on a backend snapshot bug
                traceback.print_exc()
                try:
                    await ws.send_json({"type": "error", "message": f"state snapshot failed: {type(e).__name__}: {e}"})
                except Exception:
                    pass
                await ws.close(code=1011)
                return
            await ws.send_json(state)
            await asyncio.sleep(1.0 / 60.0)

    async def receiver() -> None:
        while True:
            raw = await ws.receive_text()
            try:
                payload = json.loads(raw)
            except json.JSONDecodeError:
                await ws.send_json({"type": "error", "message": "invalid JSON"})
                continue
            if not isinstance(payload, dict) or payload.get("type") != "command":
                await ws.send_json({"type": "error", "message": "expected {type:'command', action:...}"})
                continue
            ack = session.command(payload)
            await ws.send_json(ack)

    send_task = asyncio.create_task(sender())
    recv_task = asyncio.create_task(receiver())
    try:
        done, pending = await asyncio.wait({send_task, recv_task}, return_when=asyncio.FIRST_COMPLETED)
        for t in pending:
            t.cancel()
        for t in done:
            exc = t.exception()
            if exc and not isinstance(exc, (WebSocketDisconnect, asyncio.CancelledError)):
                # Connection closed under us / task failed: log it instead of hiding it.
                print(f"[ws:{scenario_id}] task ended: {type(exc).__name__}: {exc}", flush=True)
                traceback.print_exception(type(exc), exc, exc.__traceback__)
    except WebSocketDisconnect:
        pass
    finally:
        send_task.cancel()
        recv_task.cancel()
        session.remove_client()


@app.get("/")
def index() -> Any:
    index_file = WEB_DIST / "index.html"
    if index_file.is_file():
        return FileResponse(index_file, headers={"Cache-Control": "no-cache"})
    return JSONResponse({
        "service": "ER-Sim Lab P0.1 backend",
        "message": "Frontend build not found. Run `npm run build` in web/ (or use the Vite dev server on :5173).",
        "api": ["/api/health", "/api/scenarios", "/assets"],
    })


@app.get("/favicon.ico")
def favicon() -> Any:
    p = WEB_DIST / "favicon.ico"
    if p.is_file():
        return FileResponse(p)
    svg = WEB_DIST / "favicon.svg"
    if svg.is_file():
        return FileResponse(svg, media_type="image/svg+xml")
    return JSONResponse(status_code=204, content=None)


@app.get("/favicon.svg")
def favicon_svg() -> Any:
    p = WEB_DIST / "favicon.svg"
    if p.is_file():
        return FileResponse(p, media_type="image/svg+xml")
    return JSONResponse(status_code=404, content={"detail": "favicon not built"})
