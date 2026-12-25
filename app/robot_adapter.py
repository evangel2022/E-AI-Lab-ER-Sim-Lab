"""Model Adapter: MuJoCo Menagerie robot -> physics binding + browser visual binding.

Responsibilities
-----------------
* Read one Menagerie MJCF and its keyframe-derived home state.
* Extract a browser-safe visual description: which body owns which STL mesh,
  local geom transform, colour and mesh scale.
* Attach the robot into a larger scenario MjSpec and initialise its joints and
  position targets from the upstream home keyframe.
* Convert MuJoCo world poses into the browser's Y-up frame.

The STL files themselves are served unmodified; the frontend rotates each STL
geometry by -90 degrees about X (documented in docs/API_CONTRACT.md).
"""
from __future__ import annotations

import math
import json
import pathlib
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from typing import Any

import mujoco
import numpy as np

from .paths import ROOT


# --- coordinate conversion (MuJoCo x,y,z-up  ->  Three x,-z,y-up) ----------
def mj_vec_to_browser(v: Any) -> list[float]:
    x, y, z = (float(v[0]), float(v[1]), float(v[2]))
    return [x, z, -y]


def mj_quat_to_browser(q: Any) -> list[float]:
    w, x, y, z = (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
    return [w, x, z, -y]


def browser_vec_to_mj(v: Any) -> list[float]:
    x, y, z = (float(v[0]), float(v[1]), float(v[2]))
    return [x, -z, y]


def browser_quat_to_mj(q: Any) -> list[float]:
    w, x, y, z = (float(q[0]), float(q[1]), float(q[2]), float(q[3]))
    return [w, x, -z, y]


def yaw_quat(yaw_deg: float) -> list[float]:
    """Browser quaternion [w,x,y,z] for a yaw about +Y."""
    a = math.radians(yaw_deg) / 2.0
    return [math.cos(a), 0.0, math.sin(a), 0.0]


def _round_list(values: Any, ndigits: int = 6) -> list[float]:
    return [round(float(v), ndigits) for v in values]


@dataclass
class RobotAdapter:
    id: str
    display_name: str
    license: str
    license_url: str
    prefix: str
    model_path: pathlib.Path
    position: list[float]
    yaw_deg: float
    control_defs: list[dict[str, Any]]
    wave: bool
    standalone: mujoco.MjModel = field(init=False)
    home_qpos: np.ndarray = field(init=False)
    home_ctrl: np.ndarray | None = field(init=False)
    root_joint_name: str = field(init=False)
    root_body_name: str = field(init=False)
    home_root_z: float = field(init=False)
    home_joints: dict[str, float] = field(init=False)
    actuator_home: dict[str, float | None] = field(init=False)
    position_actuators: dict[str, bool] = field(init=False)
    controls: list[dict[str, Any]] = field(init=False)
    visual: dict[str, Any] = field(init=False)
    body_state_names: list[str] = field(init=False)
    joint_count: int = field(init=False)
    mass_kg: float = field(init=False)

    def __post_init__(self) -> None:
        if not self.model_path.is_file():
            raise FileNotFoundError(f"Robot model missing: {self.model_path}")
        m = mujoco.MjModel.from_xml_path(str(self.model_path))
        self.standalone = m
        self.home_qpos = np.array(m.key_qpos[0], dtype=float) if m.nkey else np.zeros(m.nq)
        self.home_ctrl = np.array(m.key_ctrl[0], dtype=float) if m.nkey and m.key_ctrl.shape[1] else None
        # locate the free joint / root body
        free_jids = [j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE]
        if len(free_jids) != 1:
            raise ValueError(f"{self.id}: expected exactly one free joint, got {len(free_jids)}")
        fj = free_jids[0]
        self.root_joint_name = m.joint(fj).name
        self.root_body_name = m.body(m.jnt_bodyid[fj]).name
        self.home_root_z = float(self.home_qpos[m.jnt_qposadr[fj] + 2])
        self.home_joints = {}
        for jid in range(m.njnt):
            if jid == fj:
                continue
            name = m.joint(jid).name
            if name:
                self.home_joints[name] = float(self.home_qpos[m.jnt_qposadr[jid]])
        self.actuator_home = {}
        self.position_actuators = {}
        for aid in range(m.nu):
            an = m.actuator(aid).name
            val = float(self.home_ctrl[aid]) if self.home_ctrl is not None and aid < len(self.home_ctrl) else None
            self.actuator_home[an] = val
            self.position_actuators[an] = bool(int(m.actuator_biastype[aid]) == 1)
        self.joint_count = int(sum(1 for j in range(m.njnt) if m.jnt_type[j] != mujoco.mjtJoint.mjJNT_FREE))
        self.mass_kg = float(np.sum(m.body_mass[1:]))
        self.controls = self._build_controls()
        self.visual = self._build_visual()
        self.body_state_names = [b["name"] for b in self.visual["bodies"]]

    # ---- controls / manifest ------------------------------------------------
    def _build_controls(self) -> list[dict[str, Any]]:
        out = []
        m = self.standalone
        for c in self.control_defs:
            jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, c["joint"])
            if jid < 0:
                raise KeyError(f"{self.id}: control joint not found: {c['joint']}")
            default = float(self.home_qpos[m.jnt_qposadr[jid]])
            lo = float(c.get("min", m.jnt_range[jid][0]))
            hi = float(c.get("max", m.jnt_range[jid][1]))
            out.append({
                "id": c["id"], "label": c["label"], "joint": self.prefix + c["joint"],
                "min": round(lo, 4), "max": round(hi, 4), "default": round(default, 4),
                "unit": c.get("unit", "rad"),
            })
        return out

    def _build_visual(self) -> dict[str, Any]:
        m = self.standalone
        xml_dir = self.model_path.parent
        mesh_map = _collect_meshes(self.model_path)  # name -> {path, scale}
        # MuJoCo recenters/reorients mesh vertices at compile time; the raw
        # Menagerie STLs are therefore NOT in the same local frame as
        # geom_pos/geom_quat.  We serve STL files exported from the compiled
        # mesh arrays (mesh_vert/mesh_face) -- see scripts/compile_visual_meshes.py.
        derived_path = ROOT / "assets" / "derived" / "robot_visual" / "manifest.json"
        if not derived_path.is_file():
            raise FileNotFoundError(
                f"Derived visual mesh manifest missing: {derived_path}. Run scripts/compile_visual_meshes.py first."
            )
        derived_all = json.loads(derived_path.read_text(encoding="utf-8"))
        asset_dir = self.model_path.parent.name
        derived_robot = derived_all["robots"].get(asset_dir)
        if not derived_robot:
            raise KeyError(f"No derived visual meshes for {asset_dir}")
        derived_by_id = {int(e["mesh_id"]): e for e in derived_robot["meshes"]}
        # map compiled mesh names to paths
        compiled_mesh_names = [m.mesh(i).name for i in range(m.nmesh)]
        missing = [n for n in compiled_mesh_names if n not in mesh_map]
        if missing:
            raise KeyError(f"{self.id}: no XML file mapping for meshes: {missing[:8]} (total {len(missing)})")
        bodies: dict[str, dict[str, Any]] = {}
        for gid in range(m.ngeom):
            if int(m.geom_group[gid]) != 2 or int(m.geom_type[gid]) != int(mujoco.mjtGeom.mjGEOM_MESH):
                continue
            bid = int(m.geom_bodyid[gid])
            bname = m.body(bid).name
            meshid = int(m.geom_dataid[gid])
            mname = m.mesh(meshid).name
            info = mesh_map[mname]
            derived = derived_by_id.get(meshid)
            if derived is None:
                raise KeyError(f"{self.id}: no compiled visual mesh for mesh id {meshid} ({mname})")
            url = derived["url"]
            key = self.prefix + bname
            entry = bodies.setdefault(key, {"name": key, "geoms": []})
            # Convert local MuJoCo geom frame to browser frame.  The derived
            # STL vertices are the compiled MuJoCo mesh arrays: mesh scale is
            # already baked into them, so no extra scale is applied.
            rgba = [round(float(v), 4) for v in m.geom_rgba[gid]]
            entry["geoms"].append({
                "key": f"{mname}:{gid}",
                "mesh_url": url,
                "pos": _round_list(mj_vec_to_browser(m.geom_pos[gid])),
                "quat": _round_list(mj_quat_to_browser(m.geom_quat[gid])),
                "scale": [1.0, 1.0, 1.0],
                "rgba": rgba,
            })
        order = {self.prefix + m.body(i).name: i for i in range(m.nbody)}
        body_list = sorted(bodies.values(), key=lambda b: order.get(b["name"], 10**9))
        return {
            "mesh_axes": "mujoco_z_up",
            "mesh_transform": "rotateX(-90deg)",
            "mesh_format": "mujoco_compiled_stl",
            "mesh_derivation": "/assets/derived/robot_visual/manifest.json",
            "bodies": body_list,
            "geom_count": sum(len(b["geoms"]) for b in body_list),
            "mesh_count": len({g["mesh_url"] for b in body_list for g in b["geoms"]}),
        }

    def manifest(self) -> dict[str, Any]:
        return {
            "id": self.id,
            "display_name": self.display_name,
            "license": self.license,
            "license_url": self.license_url,
            "prefix": self.prefix,
            "joint_count": self.joint_count,
            "actuator_count": int(self.standalone.nu),
            "mass_kg": round(self.mass_kg, 3),
            "visual": self.visual,
            "controls": self.controls,
        }

    # ---- MuJoCo binding -----------------------------------------------------
    def prepare_spec(self) -> mujoco.MjSpec:
        """Fresh spec with the robot scene's own floor/lights removed."""
        spec = mujoco.MjSpec.from_file(str(self.model_path))
        for g in list(spec.worldbody.geoms):
            if int(g.type) == int(mujoco.mjtGeom.mjGEOM_PLANE) or g.name == "floor":
                spec.delete(g)
        for light in list(spec.worldbody.lights):
            spec.delete(light)
        # set robot timestep to scenario default to suppress harmless attach warnings
        spec.option.timestep = 0.002
        return spec

    def attach(self, base: mujoco.MjSpec) -> Any:
        frame = base.worldbody.add_frame(name=f"{self.id}_frame", pos=[0, 0, 0])
        return base.attach(self.prepare_spec(), prefix=self.prefix, frame=frame)

    def apply_home(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        """Write the keyframe-derived home state into compiled merged model."""
        bx, _, bz = (float(self.position[0]), float(self.position[1]), float(self.position[2]))
        q_root_b = yaw_quat(self.yaw_deg)
        q_root_mj = browser_quat_to_mj(q_root_b)
        root_value = [bx, -bz, self.home_root_z, *q_root_mj]
        for jid in range(model.njnt):
            jn = model.joint(jid).name
            if not jn.startswith(self.prefix):
                continue
            short = jn[len(self.prefix):]
            if int(model.jnt_type[jid]) == int(mujoco.mjtJoint.mjJNT_FREE):
                adr = int(model.jnt_qposadr[jid])
                data.qpos[adr:adr + 7] = root_value
            elif short in self.home_joints:
                data.qpos[int(model.jnt_qposadr[jid])] = self.home_joints[short]
        for aid in range(model.nu):
            an = model.actuator(aid).name
            if not an.startswith(self.prefix):
                continue
            short = an[len(self.prefix):]
            val = self.actuator_home.get(short)
            if val is None:
                if self.position_actuators.get(short, False):
                    jid = int(model.actuator_trnid[aid, 0])
                    val = float(data.qpos[int(model.jnt_qposadr[jid])])
                else:
                    val = 0.0
            data.ctrl[aid] = float(val)

    def actuator_index_by_joint(self, model: mujoco.MjModel) -> dict[str, int]:
        """Map short joint name -> merged actuator index (only for this robot)."""
        out: dict[str, int] = {}
        for aid in range(model.nu):
            an = model.actuator(aid).name
            if not an.startswith(self.prefix):
                continue
            jid = int(model.actuator_trnid[aid, 0])
            jn = model.joint(jid).name
            if jn.startswith(self.prefix):
                out[jn[len(self.prefix):]] = aid
        return out

    def joint_index(self, model: mujoco.MjModel) -> dict[str, int]:
        out: dict[str, int] = {}
        for jid in range(model.njnt):
            jn = model.joint(jid).name
            if jn.startswith(self.prefix):
                out[jn[len(self.prefix):]] = jid
        return out

    def visual_state(self, model: mujoco.MjModel, data: mujoco.MjData) -> dict[str, Any]:
        bodies: dict[str, list[float]] = {}
        for key in self.body_state_names:
            bid = int(model.body(key).id)
            bodies[key] = _round_list([*mj_vec_to_browser(data.xpos[bid]), *mj_quat_to_browser(data.xquat[bid])], 5)
        return {"bodies": bodies}


def _collect_meshes(xml_path: pathlib.Path) -> dict[str, dict[str, Any]]:
    """Resolve mesh asset names to files, following <include> and meshdir."""
    xml_path = xml_path.resolve()
    pending = [xml_path]
    seen: set[pathlib.Path] = set()
    meshes: dict[str, dict[str, Any]] = {}
    while pending:
        p = pending.pop()
        if p in seen or not p.is_file():
            continue
        seen.add(p)
        root = ET.parse(p).getroot()
        for inc in root.findall("include"):
            f = inc.get("file")
            if f:
                pending.append((p.parent / f).resolve())
        compiler = root.find("compiler")
        meshdir = compiler.get("meshdir", "") if compiler is not None else ""
        asset = root.find("asset")
        if asset is None:
            continue
        for mesh in asset.findall("mesh"):
            file_attr = mesh.get("file")
            if not file_attr:
                continue
            file_path = (p.parent / meshdir / file_attr).resolve()
            name = mesh.get("name") or pathlib.Path(file_attr).stem
            scale_s = mesh.get("scale")
            scale = [float(v) for v in scale_s.split()] if scale_s else [1.0, 1.0, 1.0]
            if len(scale) != 3:
                scale = [1.0, 1.0, 1.0]
            meshes[name] = {"path": file_path, "scale": scale}
    return meshes
