# ER-Sim Lab P0 — Web / Backend API Contract (v1)

Backend: FastAPI on `http://127.0.0.1:8000`.
Frontend: Vite dev server proxies `/api`, `/ws`, `/assets` to the backend; the production build is served by FastAPI from `/`.

All coordinates sent to the browser are **metres, right-handed, Y-up** (Three.js convention). Quaternions are always `[w, x, y, z]`. Do not assume Euler angles. `rotation_y` in environment items is in **degrees** around the browser +Y axis.

The backend performs the MuJoCo→browser coordinate conversion `(X, Y, Z)_browser = (x, z, −y)_MuJoCo` for every robot body pose, prop pose, camera, environment/auxiliary placement, and visual local geom transform. **One exception:** robot STL vertex data is served unmodified in MuJoCo body axes, so the frontend must apply `geometry.rotateX(-Math.PI / 2)` **once when the STL geometry is loaded** (before caching/reuse), then apply the already-converted `geom.pos` / `geom.quat` / `geom.scale` locally. The manifest marks this with `visual.mesh_axes: "mujoco_z_up"` and `visual.mesh_transform: "rotateX(-90deg)"`.

## HTTP endpoints

### `GET /api/meta`
```json
{
  "project": "ER-Sim Lab",
  "phase": "P0.1",
  "physics": "MuJoCo 4.2.0",
  "scenarios": ["home", "warehouse", "arena"],
  "attribution": "Robot meshes: MuJoCo Menagerie (BSD-3-Clause / Apache-2.0). Environment: Poly Haven (CC0). See ASSET_LICENSES.md."
}
```

### `GET /api/scenarios`
```json
{
  "scenarios": [
    {
      "id": "home",
      "index": "01",
      "title": "Home Service",
      "subtitle": "Dining Lab",
      "description": "Unitree G1 holds a powered stance while a gravity probe drops onto a Poly Haven dining table.",
      "primary_robot": "g1",
      "robot_ids": ["g1"],
      "features": {"wave": true, "lunge": false, "gravity_probe": true}
    }
  ]
}
```
There are exactly three scenes: `home`, `warehouse`, `arena`.

### `GET /api/scenarios/{id}` — scene manifest
```json
{
  "id": "home",
  "index": "01",
  "title": "Home Service",
  "subtitle": "Dining Lab",
  "description": "…",
  "primary_robot": "g1",
  "coordinate_system": "three_y_up",
  "features": {"wave": true, "lunge": false, "gravity_probe": true},
  "physics": {"engine": "MuJoCo", "version": "4.2.0", "timestep": 0.002, "substeps": 8, "rate_hz": 60},
  "robots": [
    {
      "id": "g1",
      "display_name": "Unitree G1",
      "license": "BSD-3-Clause",
      "license_url": "/api/licenses/BSD-3-Clause",
      "prefix": "g1/",
      "joint_count": 29,
      "actuator_count": 29,
      "mass_kg": 35.0,
      "visual": {
        "mesh_axes": "mujoco_z_up",
        "mesh_transform": "rotateX(-90deg)",
        "bodies": [
          {
            "name": "g1/pelvis",
            "geoms": [
              {
                "mesh_url": "/assets/robots/unitree_g1/assets/pelvis.STL",
                "pos": [0, 0, 0],
                "quat": [1, 0, 0, 0],
                "scale": [1, 1, 1],
                "rgba": [0.9, 0.9, 0.92, 1]
              }
            ]
          }
        ]
      },
      "controls": [
        {
          "id": "right_shoulder_pitch",
          "label": "R shoulder pitch",
          "joint": "g1/right_shoulder_pitch",
          "min": -2.6,
          "max": 2.6,
          "default": 0.0,
          "unit": "rad"
        }
      ]
    }
  ],
  "environment": {
    "hdri_url": "/assets/hdri/studio_small_03_1k.hdr",
    "background": "#0b0e13",
    "floor": {"size": [18, 18], "color": "#252a31", "grid_color": "#3b4450"},
    "items": [
      {
        "instance_id": "home_table",
        "asset_id": "dining_table",
        "label": "Dining table",
        "gltf_url": "/assets/polyhaven/dining_table/dining_table_2k.gltf",
        "position": [1.3, 0, 0],
        "rotation_y": 0,
        "scale": 1.0,
        "normalize": "ground_center",
        "cast_shadow": true
      }
    ]
  },
  "props": [
    {
      "id": "probe",
      "kind": "sphere",
      "radius": 0.055,
      "color": "#ff7a1a",
      "label": "Gravity probe"
    }
  ],
  "auxiliary": [
    {
      "instance_id": "wh_pallet",
      "kind": "pallet",
      "label": "Staging pallet (auxiliary geometry)",
      "position": [0.65, 0, 0.85],
      "rotation_y": 0,
      "size": [1.15, 0.14, 1.0],
      "color": "#9b7344"
    }
  ],
  "cameras": [
    {"id": "overview", "label": "Overview", "position": [3.4, 2.1, 4.0], "target": [0.5, 0.9, 0], "fov": 40}
  ],
  "attribution": ["Unitree G1 — MuJoCo Menagerie, BSD-3-Clause", "Poly Haven assets — CC0"]
}
```

Notes for `environment.items`:
- `normalize: "ground_center"` means the frontend must compute the GLTF scene's `Box3`, translate the asset so its XZ centre is at the origin and its lowest point is at local y=0, optionally scale uniformly, then apply `rotation_y` and `position`. `position` is the world point where the grounded asset's centre sits.
- This lets one table glTF sit at y=0 while a tea set sits on the table at `position.y = tabletop height`.
- Items may reuse the same `asset_id` several times (e.g. two chairs or three cartons); clones must be independent.
- `cast_shadow` defaults true.

Notes for `props` and `auxiliary`:
- `props` are **dynamic MuJoCo bodies** whose poses arrive in `state.props[id] = [x,y,z,qw,qx,qy,qz]` (body centre/origin pose). `kind: "sphere"` uses `radius` and `color` (optional `emissive`, `emissive_intensity`). `kind: "box"` uses full extents `size: [x,y,z]`, `color`, and optional `gltf_url`: when present, load the glTF, normalise it (centre XZ, bottom y=0) and scale it non-uniformly to fit `size`; otherwise draw a box of `size`. The frontend must update every prop pose from `state.props` each frame, never from baked animation.
- `auxiliary` entries are project-generated helper/development geometry, not third-party final art. For `kind: "pallet"` draw a simple wooden slatted pallet with overall extents `size` and colour `color`, placed at `position` and rotated by `rotation_y` degrees. It must be labelled as auxiliary geometry in the UI attribution.
- `state.props` keys match `manifest.props[].id` one-to-one. Static environment items and auxiliary pallets are not in `state.props`.

### Other HTTP
- `GET /api/assets` — compact registry / license metadata.
- `GET /api/licenses/{license_id}` — license metadata (e.g. `BSD-3-Clause`).
- `GET /api/health` — `{"status":"ok","physics":"MuJoCo","mujoco_version":"4.2.0","scenarios":[...]}`.
- Static: `/assets/...` (robot STL, Poly Haven glTF/bin/textures, HDRIs), `/` (built React app).

## WebSocket: `ws://{host}/ws/sim/{scenario}`

On connect the server resets the scene and immediately sends a `state` message. It then streams `state` at approximately 30–60 Hz while at least one client is connected. The simulation advances at 60 Hz with 8 × 0.002 s MuJoCo steps per tick; the server is authoritative.

### Server → client: `state`
```json
{
  "type": "state",
  "scenario": "home",
  "seq": 142,
  "sim_time": 2.366,
  "paused": false,
  "mode": "idle",
  "robots": {
    "g1": {
      "bodies": {
        "g1/pelvis": [0.0, 0.803, 0.012, 0.9998, 0.0, 0.012, 0.0],
        "g1/left_hip_yaw_link": [0.0, 0.72, 0.0, 1.0, 0.0, 0.0, 0.0]
      }
    }
  },
  "props": {"probe": [1.3, 0.83, 0.0, 1.0, 0.0, 0.0, 0.0]},
  "controls": {"right_shoulder_pitch": 0.0},
  "targets": {"right_shoulder_pitch": 0.0},
  "contacts": {
    "count": 4,
    "robot_robot": 0,
    "pairs": [{"a": "g1/left_ankle_link", "b": "world", "point": [0.0, 0.0, 0.1]}]
  },
  "telemetry": {
    "fps": 60.0,
    "steps": 142,
    "root_height": 0.803,
    "probe_height": 1.006,
    "robot_heights": {"g1": 0.803},
    "gravity": 9.81
  }
}
```
- Every robot body pose is world-space in browser coordinates (Y-up). Use `robots[id].bodies[bodyName]` to set the corresponding Three.js group. Body names in the manifest `visual.bodies[].name` match these state keys exactly. Quaternions are `[w,x,y,z]`.
- `mode` is one of `"idle"`, `"wave"`, `"lunge"`. For arena, a clash may switch to `"lunge"` then back to `"idle"`.
- `contacts.robot_robot` counts contacts whose two geoms belong to different robots; it is the arena collision metric.
- `contacts.pairs` is a short de-duplicated list, possibly capped; `count` is the real raw MuJoCo `ncon`.
- `controls` are actual measured hinge angles (radians) for the exposed controls; `targets` are the current controller targets.
- `telemetry.robot_heights` is root body height for each robot.

### Client → server command
```json
{"type": "command", "action": "set_control", "id": "right_shoulder_pitch", "value": 0.6}
{"type": "command", "action": "wave"}
{"type": "command", "action": "reset"}
{"type": "command", "action": "pause"}
{"type": "command", "action": "resume"}
{"type": "command", "action": "lunge"}
```
- `set_control` is accepted only for ids present in the manifest `controls`; value is clamped to the control's [min, max]. It changes a real MuJoCo position target. Any active wave stops when a manual control is sent.
- `wave` is available when `features.wave` is true. The backend drives real position targets for the G1 right arm for a few seconds (smooth ramp, sine oscillation, return to home), while physics remains live.
- `reset` restores the initial pose and re-arms the gravity probe / carton stack / clash positions. `pause` freezes stepping; `resume` continues.
- `lunge` is only meaningful for arena. It launches a real physical collision between the two robots; the frontend button is labelled "CLASH TEST".
- Server responds with `{"type":"ack","action":"wave","ok":true}` for accepted commands and `{"type":"error","message":"…"}` for bad ones; state continues to arrive.

## Frontend debug hook (for Playwright and reproducibility)
Expose a read-only object `window.__ERSIM__` with getters:
```ts
{
  ready: boolean;          // scene manifest loaded, meshes loaded, first state received
  scenario: string;
  connected: boolean;      // WebSocket open
  stateCount: number;      // number of state messages received
  simTime: number;
  state: any | null;       // last state message (for tests, small)
  meshCount: number;       // robot mesh groups + env GLTF objects built
  cameraPreset: string;    // current camera id
  lastError: string | null;
}
```
Never drive animation from this object; it is for verification only. All physical pose updates must come from WebSocket `state` messages, and the camera may only be changed by user orbit/zoom or camera preset controls.

## UI expectations
- Polished, dark, technical lab aesthetic (graphite + warm orange accents, monospace telemetry). Desktop-first 1440×900, usable at 1280×800; no horizontal overflow.
- Full-bleed Three.js canvas; readable overlay panels; avoid covering the main robot.
- Scene tabs: Home Service / Warehouse / Arena.
- Camera preset buttons: Overview / Front / Side (labels from manifest; must move the real Three.js camera and update `cameraPreset`). Orbit dragging and wheel zoom must work via OrbitControls.
- Manual control: at least one range slider bound to `controls` and a "Wave right arm" button; both send commands. Disable/present fallback gracefully for scenarios without a control.
- Show real telemetry: sim time, contact count, root height, WebSocket rate/FPS; live connection state. Do not invent values.
- Required action buttons: `WAVE RIGHT ARM` (when wave feature), `RESET` (also re-arms probe), `PAUSE`/`RESUME`, and `CLASH TEST` in arena.
- Include concise attribution footer and a "MuJoCo → WebSocket → Three.js · no baked animation" trust line.
- Local fonts only (e.g. @fontsource packages); no runtime CDN dependency. HDRI and glTF must load from `/assets`.
