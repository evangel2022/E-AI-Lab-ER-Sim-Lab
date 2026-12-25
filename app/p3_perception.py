"""P3 RGB-D perception: multi-cup (mug / espresso / tumbler), handle direction (yaw) and in-hand cup.

Estimates come only from rendered RGB + depth (MuJoCo camera), camera pose/intrinsics and the
known cup-class geometry (selected by the task/scene).  Ground truth is never an input; the env
compares against GT only for evaluation/debug.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import cv2
import numpy as np

from .p2_util import wrap_angle


@dataclass
class P3PerceptionResult:
    ok: bool
    cup: dict[str, Any] | None
    target: dict[str, Any] | None
    obstacle: dict[str, Any] | None
    table: dict[str, Any]
    cup_inhand: dict[str, Any] | None = None
    errors: list[str] = field(default_factory=list)
    timing_ms: dict[str, float] = field(default_factory=dict)
    meta: dict[str, Any] = field(default_factory=dict)

    def as_dict(self) -> dict[str, Any]:
        return {"ok": self.ok, "cup": self.cup, "target": self.target, "obstacle": self.obstacle,
                "table": self.table, "cup_inhand": self.cup_inhand, "errors": list(self.errors),
                "timing_ms": {k: round(v, 2) for k, v in self.timing_ms.items()}}


def unproject(rgb: np.ndarray, depth: np.ndarray, cam_pos: np.ndarray, cam_R: np.ndarray, fovy_deg: float) -> np.ndarray:
    h, w = depth.shape
    f = (h / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)
    u = (np.arange(w, dtype=np.float64) - (w - 1) / 2.0)[None, :]
    v = (np.arange(h, dtype=np.float64) - (h - 1) / 2.0)[:, None]
    xc = np.broadcast_to(u, (h, w)) / f
    yc = -np.broadcast_to(v, (h, w)) / f
    dirs = np.stack([xc, yc, -np.ones((h, w))], axis=-1)
    return dirs * depth[:, :, None] @ cam_R.T + cam_pos[None, None, :]


def _centre_from_top(xs: np.ndarray, ys: np.ndarray, zs: np.ndarray, gate: float) -> tuple[float, float, float, int]:
    ztop = float(np.percentile(zs, 95))
    top = zs > (ztop - 0.003)
    cx = float(xs[top].mean()); cy = float(ys[top].mean())
    for _ in range(6):
        rr = np.hypot(xs - cx, ys - cy)
        top = top & (rr < gate)
        if int(top.sum()) < 40:
            break
        cx = float(xs[top].mean()); cy = float(ys[top].mean())
    return cx, cy, ztop, int(top.sum())


def _mask_stats(mask: np.ndarray, min_area: int) -> tuple[np.ndarray | None, int, int]:
    n_labels, labels, stats, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), 8)
    if n_labels <= 1:
        return None, 0, 0
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[k, cv2.CC_STAT_AREA])
    if area < min_area:
        return None, area, k
    return labels == k, area, k


def _fit_circle_xy(pts_xy: np.ndarray, R: float, init_xy: np.ndarray) -> tuple[float, float, int]:
    """Robust fixed-radius circle fit to the outer contour of a cup(+handle) blob (world XY).
    The bowl rim is a circle of radius R; handle protrusions are outliers and are ignored."""
    P = np.asarray(pts_xy, dtype=float)
    if len(P) < 12:
        return float(init_xy[0]), float(init_xy[1]), 0
    if len(P) > 260:
        P = P[np.linspace(0, len(P) - 1, 260).astype(int)]
    best = None
    for dx in np.linspace(-0.040, 0.040, 17):
        for dy in np.linspace(-0.040, 0.040, 17):
            c = np.array([init_xy[0] + dx, init_xy[1] + dy])
            d = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1])
            inl = np.abs(d - R) < 0.0045
            score = int(inl.sum())
            if best is None or score > best[0]:
                best = (score, c, inl)
    score, c, inl = best
    for _ in range(8):
        if int(inl.sum()) < 8:
            break
        Q = P[inl]; d = np.hypot(Q[:, 0] - c[0], Q[:, 1] - c[1]); d = np.maximum(d, 1e-6)
        cand = Q - (R * (Q - c) / d[:, None])
        c = cand.mean(axis=0)
        d = np.hypot(P[:, 0] - c[0], P[:, 1] - c[1])
        inl = np.abs(d - R) < 0.0045
    return float(c[0]), float(c[1]), int(inl.sum())


def _ring_center(X: np.ndarray, Y: np.ndarray, mk: np.ndarray, R: float, init_xy: tuple[float, float]) -> tuple[float, float]:
    """Locate the cup bowl by ring-Hough: candidate centres around the adapter; score = angular coverage
    of bowl-rim pixels at distance R.  Handle and white wrist/link protrusions are NOT on the rim circle
    for the true centre and therefore cannot win."""
    yy, xx = np.where(mk)
    PX = X[yy, xx]; PY = Y[yy, xx]
    if len(PX) > 3500:
        idx = np.linspace(0, len(PX) - 1, 3500).astype(int); PX = PX[idx]; PY = PY[idx]
    best = None
    for step, rad in ((0.0025, 0.036), (0.0008, 0.005)):
        ox, oy = (init_xy if best is None else (best[1], best[2]))
        for dx in np.arange(-rad, rad + 1e-9, step):
            for dy in np.arange(-rad, rad + 1e-9, step):
                c0 = ox + dx; c1 = oy + dy
                d = np.hypot(PX - c0, PY - c1)
                on = np.abs(d - R) < 0.0032
                n = int(on.sum())
                if n < 25:
                    continue
                ang = np.arctan2(PY[on] - c1, PX[on] - c0)
                bins = np.floor((ang + math.pi) / (2 * math.pi) * 48).astype(int) % 48
                occ = len(np.unique(bins))
                score = occ * 1000.0 + n * 0.5
                if best is None or score > best[0]:
                    best = (score, c0, c1, occ, n)
    if best is None:
        return float(init_xy[0]), float(init_xy[1])
    return float(best[1]), float(best[2])


def estimate(rgb: np.ndarray, depth: np.ndarray, cam_pos: np.ndarray, cam_R: np.ndarray, fovy_deg: float,
             pcfg: dict[str, Any], table_z: float, cup_meta: dict[str, Any],
             expect_cup: bool = True, stage: str = "initial",
             inhand_hint: dict[str, Any] | None = None,
             cup_hint_xy: list[float] | None = None) -> tuple[P3PerceptionResult, np.ndarray, dict[str, np.ndarray]]:
    import time
    t0 = time.perf_counter()
    h, w = depth.shape
    pts = unproject(rgb, depth, cam_pos, cam_R, fovy_deg)
    height = pts[:, :, 2] - table_z
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    Hc, Sc, Vc = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    X, Y = pts[:, :, 0], pts[:, :, 1]
    R = float(cup_meta["radius"]); hh = float(cup_meta["half_height"]); has_handle = bool(cup_meta.get("handle", False))

    def roi_mask(roi: dict[str, Any]) -> np.ndarray:
        return (X >= roi["x"][0]) & (X <= roi["x"][1]) & (Y >= roi["y"][0]) & (Y <= roi["y"][1])

    # table plane
    table_roi = roi_mask({"x": [0.42, 0.78], "y": [-0.50, -0.24]})
    table_sel = table_roi & (np.abs(height) < 0.006) & (depth > 0.2) & (depth < 3.0)
    table_est = float(np.median(pts[:, :, 2][table_sel])) if int(table_sel.sum()) > 200 else float("nan")
    table_ok = bool(np.isfinite(table_est) and abs(table_est - table_z) < 0.012)
    table = {"z_est": round(table_est, 5) if np.isfinite(table_est) else None, "pixels": int(table_sel.sum()), "ok": table_ok}

    # cup mask (white, elevated, inside cup ROI)
    cup_roi = roi_mask(pcfg["roi_cup"])
    white = (Sc < 105) & (Vc > 85)
    hmax = min(0.115, 2 * hh * 1.18 + 0.010)
    cup_mask = cup_roi & white & (height > 0.010) & (height < hmax) & (depth > 0.2)
    cup_mask = cv2.morphologyEx(cup_mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    cup = None; cup_err = None
    # Candidate components: choose the round cup blob, biased toward the expected location when a hint
    # (target position) is known.  This rejects white robot links that can enter the wide cup ROI.
    nlab, lab, stats, _ = cv2.connectedComponentsWithStats(cup_mask.astype(np.uint8), 8)
    best = None
    for k in range(1, nlab):
        a = int(stats[k, cv2.CC_STAT_AREA])
        if a < int(pcfg["min_cup_pixels"]):
            continue
        yy0, xx0 = np.where(lab == k)
        bwc = int(stats[k, cv2.CC_STAT_WIDTH]); bhc = int(stats[k, cv2.CC_STAT_HEIGHT])
        if bwc < 18 or bhc < 14 or bwc > 140 or bhc > 140:
            continue
        if bwc / max(1, bhc) < 0.5 or bwc / max(1, bhc) > 2.0:
            continue
        c0, c1, zt0, nt0 = _centre_from_top(X[yy0, xx0], Y[yy0, xx0], pts[yy0, xx0, 2], R * 1.08)
        if has_handle:
            rr0 = np.hypot(X - c0, Y - c1)
            hm0 = (lab == k) & (rr0 > R * 1.10) & (rr0 < R * 1.65)
            hpx0 = int(hm0.sum())
            if hpx0 < 18:
                continue
        else:
            hpx0 = 0
        dist = 0.0 if cup_hint_xy is None else math.hypot(c0 - float(cup_hint_xy[0]), c1 - float(cup_hint_xy[1]))
        if cup_hint_xy is not None and dist > 0.15:
            continue
        score = (0.0 if cup_hint_xy is None else -dist * 100.0) + a * 0.002 + min(hpx0, 200) * 0.002
        if best is None or score > best[0]:
            best = (score, k, a, c0, c1, zt0, hpx0)
    if best is not None:
        _, kbest, area, cx, cy, z_top, _hpx = best
        m = lab == kbest
        yy, xx = np.where(m)
        z_center = z_top - hh
        yaw = None; handle_pixels = 0; handle_conf = 0.0; cap = None
        if has_handle:
            rr = np.hypot(X - cx, Y - cy)
            hm = m & (rr > R * 1.10) & (rr < R * 1.65)
            handle_pixels = int(hm.sum())
            if handle_pixels >= 18:
                hy, hx = np.where(hm)
                ha = math.atan2(float(np.mean(Y[hy, hx]) - cy), float(np.mean(X[hy, hx]) - cx))
                yaw = wrap_angle(ha)
                handle_conf = min(1.0, handle_pixels / 160.0)
                cap = {"x": round(cx, 5), "y": round(cy, 5), "r": round(R, 4),
                       "box": [int(xx.min()), int(yy.min()), int(xx.max() - xx.min()), int(yy.max() - yy.min())]}
            else:
                cup_err = f"handle not detected (pixels={handle_pixels})"
        conf = min(1.0, area / (800.0 * (R / 0.043) ** 2)) * (0.55 + 0.45 * handle_conf if has_handle else 1.0)
        if cup_err is None and conf < float(pcfg["min_confidence"]):
            cup_err = f"cup confidence {conf:.2f} < {pcfg['min_confidence']}"
        if cup_err is None:
            cup = {"x": round(cx, 5), "y": round(cy, 5), "z_center": round(z_center, 5), "z_top": round(z_top, 5),
                   "yaw_deg": None if yaw is None else round(math.degrees(yaw), 2),
                   "handle_angle_deg": None if yaw is None else round(math.degrees(yaw), 2),
                   "yaw_applicable": bool(has_handle),
                   "handle_pixels": handle_pixels, "handles_visible": yaw is not None,
                   "handle_confidence": round(float(handle_conf), 3), "confidence": round(float(conf), 3),
                   "pixels": int(area), "box": cap["box"] if cap else [int(xx.min()), int(yy.min()), int(xx.max() - xx.min()), int(yy.max() - yy.min())]}
    else:
        cup_err = "no cup blob (handle/roundness/location rejected)"
    t_cup = time.perf_counter()

    # target: teal HSV
    tgt_roi = roi_mask(pcfg["roi_target"])
    teal = (Hc >= 72) & (Hc <= 108) & (Sc > 70) & (Vc > 55)
    tgt_mask = tgt_roi & teal & (height > -0.01) & (height < 0.035)
    tgt_mask = cv2.morphologyEx(tgt_mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    target = None; tgt_err = None
    mt, tarea, _ = _mask_stats(tgt_mask, int(pcfg["min_target_pixels"]))
    if mt is not None:
        yy, xx = np.where(mt)
        tx = float(np.median(X[yy, xx])); ty = float(np.median(Y[yy, xx]))
        tz = float(np.percentile(pts[yy, xx, 2], 80))
        # P3.1: robust fixed-radius circle fit to the teal target disc (radius 0.070 m).  The cup /
        # handle / arm can occlude part of the pad; a centroid is then biased, while the visible outer
        # arc still lies on the known circle.  Fall back to centroid only if too few arc inliers.
        tR = 0.070
        try:
            cts_t, _ = cv2.findContours(mt.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
            bpts = np.vstack([c.reshape(-1, 2) for c in cts_t]) if cts_t else np.zeros((0, 2), int)
            if len(bpts) >= 16:
                bxy = np.column_stack([X[bpts[:, 1], bpts[:, 0]], Y[bpts[:, 1], bpts[:, 0]]])
                cxf, cyf, tinl = _fit_circle_xy(bxy, tR, np.array([tx, ty]))
                if tinl >= 12 and math.hypot(cxf - tx, cyf - ty) < 0.05:
                    tx, ty = cxf, cyf
        except Exception:
            pass
        conf = min(1.0, tarea / 1300.0)
        if conf >= float(pcfg["min_confidence"]):
            target = {"x": round(tx, 5), "y": round(ty, 5), "z_top": round(tz, 5), "pixels": int(tarea),
                      "radius_est": round(float(math.sqrt(tarea / math.pi) * 0.00175), 4), "confidence": round(float(conf), 3),
                      "box": [int(xx.min()), int(yy.min()), int(xx.max() - xx.min()), int(yy.max() - yy.min())]}
        else:
            tgt_err = "target confidence low"
    else:
        tgt_err = "no target teal blob"
    t_tgt = time.perf_counter()

    # obstacle: red/orange elevated blob
    obs_roi = roi_mask(pcfg["roi_obstacle"])
    red = ((Hc <= 18) | (Hc >= 168)) & (Sc > 90) & (Vc > 45)
    obs_mask = obs_roi & red & (height > 0.020) & (height < 0.115)
    obs_mask = cv2.morphologyEx(obs_mask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
    obstacle = None
    mo, oarea, _ = _mask_stats(obs_mask, int(pcfg["min_obstacle_pixels"]))
    if mo is not None:
        yy, xx = np.where(mo)
        obstacle = {"x": round(float(np.median(X[yy, xx])), 5), "y": round(float(np.median(Y[yy, xx])), 5),
                    "z_top": round(float(np.percentile(pts[yy, xx, 2], 95)), 5), "pixels": int(oarea),
                    "confidence": round(min(1.0, oarea / 900.0), 3)}

    # in-hand cup estimate at target re-estimation / post-release verify (white blob around hover/adapter)
    cup_inhand = None
    if inhand_hint is not None:
        hint_xy = inhand_hint.get("xy")
        half = float(pcfg.get("inhand_roi_half", 0.095))
        if hint_xy is not None:
            hx0, hy0 = float(hint_xy[0]), float(hint_xy[1])
            win = (np.abs(X - hx0) < half) & (np.abs(Y - hy0) < half)
            # In-hand cup body is BELOW the adapter; white wrist/arm links are at/above adapter z and are
            # excluded by z_world < adapter_z - 4 mm.  This avoids merging the cup with the robot forearm.
            ad_z = float(inhand_hint.get("adapter_z", table_z + 0.20))
            z_w = pts[:, :, 2]
            # Mug/espresso: exclude the white wrist/link just above the cup rim (adapter_z - 6.5 mm);
            # the tall tumbler rim is above the adapter, so for it keep a higher cap (circle fit rejects links).
            # P3.1: stiffer cup/pad contact means the cup stays near its grasp height with its top
            # ABOVE the adapter.  White wrist pixels sit just below the adapter; selecting only the
            # region above the adapter isolates the cup top/rim + handle top for ring-Hough.
            gzo = float(inhand_hint.get("grasp_z_offset", 0.0206))
            top_rel = hh - (gzo + 0.003)   # expected cup rim height relative to adapter after closing
            z_min = ad_z + top_rel - 0.0015
            z_max = ad_z + top_rel + 0.008
            imask = win & white & (z_w < z_max) & (z_w > z_min) & (depth > 0.2)
            imask = cv2.morphologyEx(imask.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)) > 0
            # choose a rounded component near the hint (reject long arm links / tiny noise)
            nlab, lab, st, _ = cv2.connectedComponentsWithStats(imask.astype(np.uint8), 8)
            best = None
            for k in range(1, nlab):
                ar = int(st[k, cv2.CC_STAT_AREA])
                if ar < 450 or ar > 9000:
                    continue
                bw, bh = int(st[k, cv2.CC_STAT_WIDTH]), int(st[k, cv2.CC_STAT_HEIGHT])
                if bw < 20 or bh < 20 or bw > 130 or bh > 130:
                    continue
                asp = bw / max(1, bh)
                if asp < 0.45 or asp > 2.2:
                    continue
                yy, xx = np.where(lab == k)
                cxm, cym = float(X[yy, xx].mean()), float(Y[yy, xx].mean())
                dist = math.hypot(cxm - hx0, cym - hy0)
                if dist > 0.075:
                    continue
                score = ar - dist * 9000.0
                if best is None or score > best[0]:
                    best = (score, k, ar)
            if best is not None:
                mk = lab == best[1]; yy, xx = np.where(mk)
                # Top-band rim radius ~= collision cylinder radius R (the widest visual bulge of the
                # bowl is lower and not in the tight top band).  Use R for the in-hand ring fit.
                Rv = R
                # Ring-Hough centre: robust to the handle, white wrist/link and partial occlusion.
                axy = inhand_hint.get("adapter_xy")
                init = (float(axy[0]), float(axy[1])) if axy is not None else (float(X[yy, xx].mean()), float(Y[yy, xx].mean()))
                cx, cy = _ring_center(X, Y, mk, Rv, init)
                rr_f = np.hypot(X - cx, Y - cy)
                rim = mk & (rr_f > Rv * 0.55) & (rr_f < Rv * 1.12)
                z_top = float(np.percentile(pts[:, :, 2][rim], 95)) if int(rim.sum()) > 30 else float(np.percentile(pts[yy, xx, 2], 95))
                z_center = z_top - hh
                # handle direction in hand if visible (for diagnostics; not required for offset)
                yawh = None; hpx = 0
                if has_handle:
                    rr = np.hypot(X - cx, Y - cy)
                    hm = mk & (rr > Rv * 1.10) & (rr < Rv * 1.65)
                    hpx = int(hm.sum())
                    if hpx >= 18:
                        hy2, hx2 = np.where(hm)
                        yawh = wrap_angle(math.atan2(float(np.mean(Y[hy2, hx2]) - cy), float(np.mean(X[hy2, hx2]) - cx)))
                cup_inhand = {"x": round(cx, 5), "y": round(cy, 5), "z_center": round(z_center, 5), "z_top": round(z_top, 5), "pixels": int(best[2]),
                              "confidence": round(min(1.0, best[2] / 2500.0), 3),
                              "yaw_deg": None if yawh is None else round(math.degrees(yawh), 2), "handle_pixels": hpx,
                              "distance_from_hint_mm": round(math.hypot(cx - hx0, cy - hy0) * 1000.0, 1)}
    t_end = time.perf_counter()

    errors = []
    if cup is None and expect_cup:
        errors.append(cup_err or "cup not detected")
    if target is None:
        errors.append(tgt_err or "target not detected")
    if not table_ok:
        errors.append("table plane estimate out of tolerance")
    ok = (cup is not None or not expect_cup) and target is not None and table_ok

    # ---------------- overlay (annotated pixels; no GT) ----------------
    ov = rgb.copy()
    f = (h / 2.0) / math.tan(math.radians(fovy_deg) / 2.0)

    def project(p_w: np.ndarray):
        pc = cam_R.T @ (p_w - cam_pos)
        if pc[2] >= -1e-4:
            return None
        return int(round(f * pc[0] / (-pc[2]) + (w - 1) / 2.0)), int(round(-f * pc[1] / (-pc[2]) + (h - 1) / 2.0))

    def draw_box(c: dict[str, Any], color, label: str, yaw_deg: float | None):
        bx = c.get("box")
        if bx:
            x0, y0, bw, bh = bx
            cv2.rectangle(ov, (int(x0), int(y0)), (int(x0 + bw), int(y0 + bh)), color, 2)
            cv2.putText(ov, label, (int(x0), max(12, int(y0) - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (245, 255, 245), 1, cv2.LINE_AA)
        for rr, th in [(R, 2), (R * 1.08, 1)]:
            pts_c = []
            for a in np.linspace(0, 2 * math.pi, 40):
                pj = project(np.array([c["x"] + rr * math.cos(a), c["y"] + rr * math.sin(a), c["z_top"]]))
                if pj:
                    pts_c.append(pj)
            if len(pts_c) > 2:
                cv2.polylines(ov, [np.array(pts_c, np.int32)], True, color, th, cv2.LINE_AA)
        pj = project(np.array([c["x"], c["y"], c["z_top"]]))
        if pj:
            cv2.circle(ov, pj, 4, color, -1)
            if yaw_deg is not None:
                ya = math.radians(float(yaw_deg))
                pj2 = project(np.array([c["x"] + 0.075 * math.cos(ya), c["y"] + 0.075 * math.sin(ya), c["z_top"]]))
                if pj2:
                    cv2.arrowedLine(ov, pj, pj2, (255, 200, 60), 2, cv2.LINE_AA, tipLength=0.25)
                    cv2.putText(ov, f"handle {float(yaw_deg):.0f}deg", (pj2[0] + 3, pj2[1] + 10), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 235, 180), 1, cv2.LINE_AA)

    if cup is not None:
        draw_box(cup, (60, 230, 80), f"cup {cup['confidence']:.2f}", cup.get("handle_angle_deg"))
    if cup_inhand is not None:
        ci = dict(cup_inhand); ci["box"] = None
        draw_box(ci, (90, 200, 255), f"in-hand cup {cup_inhand['confidence']:.2f}", cup_inhand.get("yaw_deg"))
        cv2.putText(ov, "IN-HAND", (10, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (90, 200, 255), 1, cv2.LINE_AA)
    if target is not None:
        pts_t = []
        for a in np.linspace(0, 2 * math.pi, 40):
            pj = project(np.array([target["x"] + 0.055 * math.cos(a), target["y"] + 0.055 * math.sin(a), target["z_top"]]))
            if pj:
                pts_t.append(pj)
        if len(pts_t) > 2:
            cv2.polylines(ov, [np.array(pts_t, np.int32)], True, (80, 240, 240), 2, cv2.LINE_AA)
        pj = project(np.array([target["x"], target["y"], target["z_top"]]))
        if pj:
            cv2.putText(ov, f"TARGET {target['confidence']:.2f}", (pj[0] + 8, pj[1] - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (245, 255, 245), 1, cv2.LINE_AA)
    if obstacle is not None:
        pj = project(np.array([obstacle["x"], obstacle["y"], obstacle["z_top"]]))
        if pj:
            cv2.circle(ov, pj, 4, (80, 140, 255), -1)
            cv2.putText(ov, "OBS", (pj[0] + 8, pj[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (255, 220, 200), 1, cv2.LINE_AA)
    cap = {"initial": "P3 perception: RGB-D + cup/handle estimate (no GT used)",
           "reestimate": "P3 target + in-hand cup re-estimation: RGB-D (no GT used)",
           "verify": "P3 post-release verification: RGB-D (no GT used)",
           "recovery": "P3 recovery re-observation: RGB-D (no GT used)"}.get(stage, "P3 perception: RGB-D (no GT used)")
    cv2.putText(ov, cap, (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (240, 240, 240), 1, cv2.LINE_AA)
    if not ok:
        cv2.putText(ov, "PERCEPTION FAILED: " + "; ".join(errors)[:70], (10, h - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (255, 120, 120), 1, cv2.LINE_AA)

    timing = {"total_ms": (t_end - t0) * 1000.0, "cup_ms": (t_cup - t0) * 1000.0, "target_ms": (t_tgt - t_cup) * 1000.0,
              "inhand_ms": (t_end - t_tgt) * 1000.0}
    res = P3PerceptionResult(ok=ok, cup=cup, target=target, obstacle=obstacle, table=table, cup_inhand=cup_inhand,
                             errors=errors, timing_ms=timing, meta={"shape": [h, w], "cup_type_radius": R, "handle": has_handle})
    return res, ov, {"cup": cup_mask, "target": tgt_mask, "obstacle": obs_mask}
