"""P2 visual perception: RGB + depth from the simulated MuJoCo camera.

Everything used by the controller comes from this module's image/depth estimates.
Ground truth is never passed to `estimate()`; the environment computes GT error
separately for evaluation/debug only (see `P2Env`).

Pipeline (real rendered pixels, no GT):
  1. depth -> 3D world points (camera intrinsics/extrinsics from MuJoCo model)
  2. table plane / reachable ROI from depth; report table height
  3. cup: elevation + low-saturation white mask in the cup ROI -> distance-transform
     bowl-centre, handle protrusion angle -> (x, y, z_top, yaw) + confidence
  4. target: teal HSV mask in the target ROI -> centroid, radius, confidence
  5. obstacle: saturated red/orange elevated blob in obstacle ROI -> centroid/top/confidence
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np

from .p2_util import wrap_angle


def _rot_err(R: np.ndarray, Rt: np.ndarray) -> np.ndarray:
    Re = Rt @ R.T
    ang = math.acos(max(-1.0, min(1.0, (float(np.trace(Re)) - 1.0) / 2.0)))
    if ang < 1e-8:
        return np.zeros(3)
    return ang / (2.0 * math.sin(ang)) * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])


@dataclass
class PerceptionResult:
    ok: bool
    cup: dict[str, Any] | None
    target: dict[str, Any] | None
    obstacle: dict[str, Any] | None
    table: dict[str, Any]
    errors: list[str] = field(default_factory=list)
    timing_ms: dict[str, float] = field(default_factory=dict)
    meta: dict[str, Any] = field(default_factory=dict)

    def as_dict(self, debug: bool = False, gt: dict[str, Any] | None = None) -> dict[str, Any]:
        out: dict[str, Any] = {
            "ok": self.ok,
            "cup": self.cup,
            "target": self.target,
            "obstacle": self.obstacle,
            "table": self.table,
            "errors": list(self.errors),
            "timing_ms": {k: round(v, 2) for k, v in self.timing_ms.items()},
        }
        if debug and gt is not None:
            out["gt_debug"] = gt
        return out


def unproject(rgb: np.ndarray, depth: np.ndarray, cam_pos: np.ndarray, cam_R: np.ndarray, fovy_deg: float) -> np.ndarray:
    """Return world points (H,W,3) from a depth image. Depth is along camera -z."""
    h, w = depth.shape
    f = (h / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)
    u = (np.arange(w, dtype=np.float64) - (w - 1) / 2.0)[None, :]
    v = (np.arange(h, dtype=np.float64) - (h - 1) / 2.0)[:, None]
    xc = np.broadcast_to(u, (h, w)) / f
    yc = -np.broadcast_to(v, (h, w)) / f  # image v grows downward; camera y is up
    zc = -np.ones((h, w))
    dirs = np.stack([xc, yc, zc], axis=-1)
    # dirs are unit-z rays; depth is z-distance -> point_cam = depth * dirs
    pc = dirs * depth[:, :, None]
    pw = pc @ cam_R.T + cam_pos[None, None, :]
    return pw


def _hsv(rgb: np.ndarray) -> np.ndarray:
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)


def estimate(
    rgb: np.ndarray,
    depth: np.ndarray,
    cam_pos: np.ndarray,
    cam_R: np.ndarray,
    fovy_deg: float,
    pcfg: dict[str, Any],
    table_z: float,
    expect_cup: bool = True,
    stage: str = "initial",
) -> tuple[PerceptionResult, np.ndarray, dict[str, np.ndarray]]:
    """Estimate cup/target/obstacle from RGB+depth. Returns (result, overlay RGB, masks)."""
    import time

    t0 = time.perf_counter()
    h, w = depth.shape
    pts = unproject(rgb, depth, cam_pos, cam_R, fovy_deg)
    height = pts[:, :, 2] - table_z
    hsv = _hsv(rgb)
    Hc, Sc, Vc = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    X, Y = pts[:, :, 0], pts[:, :, 1]

    def roi_mask(roi: dict[str, Any]) -> np.ndarray:
        return (X >= roi["x"][0]) & (X <= roi["x"][1]) & (Y >= roi["y"][0]) & (Y <= roi["y"][1])

    # ---- table plane (depth-based) ----
    table_roi = roi_mask({"x": [0.42, 0.78], "y": [-0.50, -0.24]})
    table_sel = table_roi & (np.abs(height) < 0.006) & (depth > 0.2) & (depth < 3.0)
    table_est = float(np.median(pts[:, :, 2][table_sel])) if int(table_sel.sum()) > 200 else float("nan")
    table_ok = bool(np.isfinite(table_est) and abs(table_est - table_z) < 0.012)
    table = {"z_est": round(table_est, 5) if np.isfinite(table_est) else None, "z_gt_debug": None,
             "pixels": int(table_sel.sum()), "ok": table_ok}

    # ---- cup: white, elevated, inside cup ROI ----
    cup_roi = roi_mask(pcfg["roi_cup"])
    # porcelain reads as low-saturation bright pixels; exclude table brown/red obstacle/teal target
    white = (Sc < 105) & (Vc > 85)
    cup_mask = cup_roi & white & (height > 0.012) & (height < 0.105) & (depth > 0.2)
    cup_mask = cv2.morphologyEx(cup_mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    cup = None
    cup_err = None
    n_labels, labels, stats, cents = cv2.connectedComponentsWithStats(cup_mask.astype(np.uint8), 8)
    if n_labels > 1:
        k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        area = int(stats[k, cv2.CC_STAT_AREA])
        if area >= int(pcfg["min_cup_pixels"]):
            m = labels == k
            yy, xx = np.where(m)
            xs_w = X[yy, xx]; ys_w = Y[yy, xx]; zs_w = pts[yy, xx, 2]
            z_top = float(np.percentile(zs_w, 95))
            # Bowl centre from the flat top rim: start from the high-pixel centroid, then iterate a
            # radius-gated centroid (r=0.050) to reject the radial handle protrusion.  The top rim is a
            # circle of radius ~0.048 around the bowl centre; this is unbiased by the handle.
            top_sel = zs_w > (z_top - 0.003)
            cx_ref = float(xs_w[top_sel].mean()); cy_ref = float(ys_w[top_sel].mean())
            for _ in range(6):
                rr_i = np.hypot(xs_w - cx_ref, ys_w - cy_ref)
                top_sel = top_sel & (rr_i < 0.050)
                if int(top_sel.sum()) < 50:
                    break
                cx_ref = float(xs_w[top_sel].mean()); cy_ref = float(ys_w[top_sel].mean())
            top_sel = zs_w > (z_top - 0.003)
            for _ in range(6):
                rr_i = np.hypot(xs_w - cx_ref, ys_w - cy_ref)
                top_sel = top_sel & (rr_i < 0.050)
                if int(top_sel.sum()) < 50:
                    break
                cx_ref = float(xs_w[top_sel].mean()); cy_ref = float(ys_w[top_sel].mean())
            # centre z estimate (nominal cup height)
            z_center = z_top - 0.0303
            # handle = mask pixels beyond bowl radius; angle of their centroid around bowl centre
            rr = np.sqrt((X - cx_ref) ** 2 + (Y - cy_ref) ** 2)
            handle_sel = m & (rr > 0.051) & (rr < 0.075)
            han = int(handle_sel.sum())
            hy, hx = np.where(handle_sel)
            yaw_est = None
            handle_conf = 0.0
            if han >= 25:
                hx_w = float(np.mean(X[hy, hx]) - cx_ref)
                hy_w = float(np.mean(Y[hy, hx]) - cy_ref)
                handle_angle = math.atan2(hy_w, hx_w)
                local = math.radians(float(pcfg.get("cup_handle_local_angle_deg", 90.0)))
                yaw_est = wrap_angle(handle_angle - local)
                handle_conf = min(1.0, han / 120.0)
            conf = min(1.0, area / 900.0) * (0.55 + 0.45 * handle_conf) if yaw_est is not None else min(1.0, area / 900.0)
            cup = {
                "x": round(cx_ref, 5), "y": round(cy_ref, 5), "z_center": round(z_center, 5), "z_top": round(z_top, 5),
                "yaw_rad": None if yaw_est is None else round(float(yaw_est), 5),
                "yaw_deg": None if yaw_est is None else round(math.degrees(float(yaw_est)), 2),
                "confidence": round(float(conf), 3), "pixels": area, "handle_pixels": han,
                "handle_confidence": round(float(handle_conf), 3),
                "handles_visible": yaw_est is not None,
            }
            if cup["confidence"] < float(pcfg["min_confidence"]):
                cup_err = f"cup confidence {cup['confidence']} < {pcfg['min_confidence']}"
                cup = None
            elif not (cup_roi.any()):
                cup_err = "cup ROI empty"
    else:
        cup_err = "no cup blob"
    t_cup = time.perf_counter()

    # ---- target: teal marker pixels ----
    tgt_roi = roi_mask(pcfg["roi_target"])
    teal = (Hc >= 72) & (Hc <= 108) & (Sc > 70) & (Vc > 55)
    tgt_mask = tgt_roi & teal & (height > -0.01) & (height < 0.035)
    tgt_mask = cv2.morphologyEx(tgt_mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    target = None
    tgt_err = None
    n_labels, labels, stats, cents = cv2.connectedComponentsWithStats(tgt_mask.astype(np.uint8), 8)
    if n_labels > 1:
        k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        area = int(stats[k, cv2.CC_STAT_AREA])
        if area >= int(pcfg["min_target_pixels"]):
            m = labels == k
            yy, xx = np.where(m)
            tx = float(np.median(X[yy, xx])); ty = float(np.median(Y[yy, xx]))
            tz = float(np.percentile(pts[yy, xx, 2], 80))
            conf = min(1.0, area / 1300.0)
            target = {"x": round(tx, 5), "y": round(ty, 5), "z_top": round(tz, 5), "pixels": area,
                      "radius_est": round(float(math.sqrt(area / math.pi) * 0.00175), 4), "confidence": round(float(conf), 3)}
            if conf < float(pcfg["min_confidence"]):
                tgt_err = f"target confidence {conf} < {pcfg['min_confidence']}"
                target = None
        else:
            tgt_err = "target blob too small"
    else:
        tgt_err = "no target teal blob"
    t_tgt = time.perf_counter()

    # ---- obstacle: red/orange elevated blob ----
    obs_roi = roi_mask(pcfg["roi_obstacle"])
    red = ((Hc <= 18) | (Hc >= 168)) & (Sc > 90) & (Vc > 45)
    obs_mask = obs_roi & red & (height > 0.020) & (height < 0.115)
    obs_mask = cv2.morphologyEx(obs_mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    obstacle = None
    n_labels, labels, stats, cents = cv2.connectedComponentsWithStats(obs_mask.astype(np.uint8), 8)
    if n_labels > 1:
        k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        area = int(stats[k, cv2.CC_STAT_AREA])
        if area >= int(pcfg["min_obstacle_pixels"]):
            m = labels == k
            yy, xx = np.where(m)
            ox = float(np.median(X[yy, xx])); oy = float(np.median(Y[yy, xx]))
            otop = float(np.percentile(pts[yy, xx, 2], 95))
            conf = min(1.0, area / 900.0)
            obstacle = {"x": round(ox, 5), "y": round(oy, 5), "z_top": round(otop, 5), "pixels": area,
                        "confidence": round(float(conf), 3)}

    errors = []
    if cup is None and expect_cup:
        errors.append(cup_err or "cup not detected")
    if target is None:
        errors.append(tgt_err or "target not detected")
    if not table_ok:
        errors.append("table plane estimate out of tolerance")
    # During TARGET_REESTIMATION the cup is in the gripper and therefore not a cup-ROI blob; the
    # re-estimation only requires the target and table.  (Initial observation still requires the cup.)
    ok = (cup is not None or not expect_cup) and target is not None and table_ok
    t_end = time.perf_counter()

    # ---- overlay (real image annotated with perception only) ----
    ov = rgb.copy()
    cam_axes = cam_R
    f = (h / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)

    def project(p_w: np.ndarray) -> tuple[int, int] | None:
        pc = cam_axes.T @ (p_w - cam_pos)
        if pc[2] >= -1e-4:
            return None
        u = int(round(f * pc[0] / (-pc[2]) + (w - 1) / 2.0))
        v = int(round(-f * pc[1] / (-pc[2]) + (h - 1) / 2.0))
        return u, v

    if cup is not None:
        for rr, col, th in [(0.048, (60, 230, 80), 2), (0.054, (60, 230, 80), 1)]:
            c_pts = []
            for a in np.linspace(0, 2 * math.pi, 40):
                p = np.array([cup["x"] + rr * math.cos(a), cup["y"] + rr * math.sin(a), cup["z_top"]])
                pj = project(p)
                if pj:
                    c_pts.append(pj)
            if len(c_pts) > 2:
                cv2.polylines(ov, [np.array(c_pts, np.int32)], True, col, th, cv2.LINE_AA)
        pj = project(np.array([cup["x"], cup["y"], cup["z_top"]]))
        if pj:
            cv2.circle(ov, pj, 4, (60, 230, 80), -1)
            cv2.putText(ov, f"CUP {cup['confidence']:.2f}", (pj[0] + 8, pj[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (245, 255, 245), 1, cv2.LINE_AA)
            if cup["yaw_deg"] is not None:
                ya = math.radians(cup["yaw_deg"] + float(pcfg.get("cup_handle_local_angle_deg", 90.0)))
                pj2 = project(np.array([cup["x"] + 0.075 * math.cos(ya), cup["y"] + 0.075 * math.sin(ya), cup["z_top"]]))
                if pj2:
                    cv2.arrowedLine(ov, pj, pj2, (60, 230, 80), 2, cv2.LINE_AA, tipLength=0.25)
                    cv2.putText(ov, f"yaw {cup['yaw_deg']:.0f}", (pj2[0] + 4, pj2[1]), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (245, 255, 245), 1, cv2.LINE_AA)
    if target is not None:
        pts_t = []
        for a in np.linspace(0, 2 * math.pi, 40):
            p = np.array([target["x"] + 0.055 * math.cos(a), target["y"] + 0.055 * math.sin(a), target["z_top"]])
            pj = project(p)
            if pj:
                pts_t.append(pj)
        if len(pts_t) > 2:
            cv2.polylines(ov, [np.array(pts_t, np.int32)], True, (80, 240, 240), 2, cv2.LINE_AA)
        pj = project(np.array([target["x"], target["y"], target["z_top"]]))
        if pj:
            cv2.circle(ov, pj, 4, (80, 240, 240), -1)
            cv2.putText(ov, f"TARGET {target['confidence']:.2f}", (pj[0] + 8, pj[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (245, 255, 245), 1, cv2.LINE_AA)
    if obstacle is not None:
        pj = project(np.array([obstacle["x"], obstacle["y"], obstacle["z_top"]]))
        if pj:
            cv2.circle(ov, pj, 4, (80, 140, 255), -1)
            cv2.putText(ov, f"OBS {obstacle['confidence']:.2f}", (pj[0] + 8, pj[1] + 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 220, 200), 1, cv2.LINE_AA)
    cap = "P2 perception: RGB+depth (no GT used)" if expect_cup else "P2 target re-estimation: RGB+depth (cup in gripper; no GT used)"
    cv2.putText(ov, cap, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (240, 240, 240), 1, cv2.LINE_AA)
    if not ok:
        cv2.putText(ov, "PERCEPTION FAILED: " + "; ".join(errors)[:70], (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.48, (255, 120, 120), 1, cv2.LINE_AA)

    timing = {"unproject_prep_ms": (t_cup - t0) * 1000.0 - 0.0, "total_ms": (t_end - t0) * 1000.0}
    res = PerceptionResult(ok=ok, cup=cup, target=target, obstacle=obstacle, table=table, errors=errors,
                           timing_ms=timing, meta={"shape": [h, w], "roi_cup_px": int(cup_mask.sum()), "roi_target_px": int(tgt_mask.sum())})
    masks = {"cup": cup_mask, "target": tgt_mask, "obstacle": obs_mask}
    return res, ov, masks
