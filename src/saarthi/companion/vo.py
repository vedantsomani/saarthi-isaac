"""Downward visual odometry (companion-computer model). DECLARED ADDITION, not Saarthi firmware.

Method: Shi-Tomasi corners + pyramidal Lucas-Kanade tracking (forward-backward checked)
between consecutive downward nav-camera frames. Each tracked pixel is back-projected onto a
flat ground plane using the firmware's ESTIMATED attitude (from FC telemetry) and the
height above ground from a downward rangefinder (declared TF-Luna addition) or, out of
range, the FC baro altitude. The camera displacement is the robust median of per-feature
ground-point shifts; velocity = displacement / frame interval; position integrates.

What it is not: no IMU pre-integration, no bundle adjustment, no loop closure, no map.
Position drifts with distance travelled; tracking fails over textureless ground, in low
light, or above the rangefinder's range on non-flat terrain. Inputs never include truth.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np

from saarthi.simcore.frames import q_rotate


@dataclass
class VOConfig:
    max_corners: int = 160
    min_tracked: int = 20
    redetect_below: int = 80
    fb_error_px: float = 1.0
    quality_level: float = 0.01
    min_distance: int = 7
    max_height_m: float = 60.0
    # PROVISIONAL image-quality gate (no auto-exposure is modelled). Measured nav-image statistics
    # (2026-11-16, test range, 3-5 m AGL): calm/fog mean 69-90 DN, std 4.5-10.4 DN (asphalt lowest);
    # low light mean 8-10 DN, std 2.2-2.5 DN. Thresholds sit inside that gap.
    min_mean_dn: float = 25.0
    min_contrast_dn: float = 3.0


@dataclass
class VOResult:
    ok: bool
    dt: float
    disp_ned: tuple = (0.0, 0.0)
    vel_ned: tuple = (0.0, 0.0)
    tracked: int = 0
    quality: int = 0
    vel_sigma: float = 9.9
    reason: str = ""


class DownwardVO:
    def __init__(self, intrinsics: dict, config: VOConfig | None = None) -> None:
        self.k = intrinsics
        self.cfg = config or VOConfig()
        self.prev_img = None
        self.prev_pts = None
        self.prev_q = None
        self.prev_h = None
        self.prev_t = None
        self.lk = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))

    def reset(self) -> None:
        self.prev_img = self.prev_pts = None

    def _ground_points(self, pts: np.ndarray, q, h: float) -> np.ndarray:
        """Pixels -> ground-plane offsets (north, east) relative to the camera, metres."""
        f, cx, cy = self.k["fx"], self.k["cx"], self.k["cy"]
        out = np.empty((len(pts), 2))
        for i, (u, v) in enumerate(pts):
            xn, yn = (u - cx) / f, (v - cy) / f
            # Nav camera optical frame: +z = body down, image right = body right, image down = body backward.
            ray_body = (-yn, xn, 1.0)
            r = q_rotate(q, ray_body)
            if r[2] <= 0.05:
                out[i] = (np.nan, np.nan)
                continue
            s = h / r[2]
            out[i] = (r[0] * s, r[1] * s)
        return out

    def process(self, img: np.ndarray, t: float, q_est, height_m: float) -> VOResult:
        c = self.cfg
        # Image-quality precheck: in an underexposed, noise-dominated image LK tracks noise and reports
        # near-zero motion with high confidence (observed in vo_low_light, 2026-11-16). Refuse instead.
        mean, std = float(img.mean()), float(img.std())
        if mean < c.min_mean_dn or std < c.min_contrast_dn:
            self.reset()
            return VOResult(False, 0.0, reason="underexposed")
        if not (0.2 < height_m < c.max_height_m):
            self.reset()
            return VOResult(False, 0.0, reason="height_out_of_range")
        if self.prev_img is None or self.prev_pts is None or len(self.prev_pts) < c.redetect_below:
            pts = cv2.goodFeaturesToTrack(self.prev_img if self.prev_img is not None else img, c.max_corners, c.quality_level, c.min_distance)
            if self.prev_img is None:
                self.prev_img, self.prev_pts, self.prev_q, self.prev_h, self.prev_t = img, pts, q_est, height_m, t
                return VOResult(False, 0.0, reason="initialising")
            self.prev_pts = pts
        if self.prev_pts is None or len(self.prev_pts) < c.min_tracked:
            self.prev_img, self.prev_q, self.prev_h, self.prev_t = img, q_est, height_m, t
            self.prev_pts = cv2.goodFeaturesToTrack(img, c.max_corners, c.quality_level, c.min_distance)
            return VOResult(False, 0.0, reason="low_texture")
        nxt, st, _ = cv2.calcOpticalFlowPyrLK(self.prev_img, img, self.prev_pts, None, **self.lk)
        back, st2, _ = cv2.calcOpticalFlowPyrLK(img, self.prev_img, nxt, None, **self.lk)
        fb = np.linalg.norm((back - self.prev_pts).reshape(-1, 2), axis=1)
        good = (st.ravel() == 1) & (st2.ravel() == 1) & (fb < c.fb_error_px)
        p0, p1 = self.prev_pts.reshape(-1, 2)[good], nxt.reshape(-1, 2)[good]
        dt = t - self.prev_t
        result = VOResult(False, dt, tracked=int(len(p0)))
        if len(p0) >= c.min_tracked and dt > 0:
            g0 = self._ground_points(p0, self.prev_q, self.prev_h)
            g1 = self._ground_points(p1, q_est, height_m)
            shift = g0 - g1               # camera moved by the apparent backward motion of fixed ground points
            shift = shift[np.isfinite(shift).all(axis=1)]
            if len(shift) >= c.min_tracked:
                med = np.median(shift, axis=0)
                mad = np.median(np.abs(shift - med), axis=0) * 1.4826
                inl = np.all(np.abs(shift - med) < 3 * np.maximum(mad, 0.01), axis=1)
                d = shift[inl].mean(axis=0) if inl.sum() >= c.min_tracked else med
                spread = float(np.sqrt((mad ** 2).sum()))
                n = int(inl.sum())
                sigma_v = max(0.02, spread / max(math.sqrt(n), 1.0) / dt + 0.01 * height_m / dt * 0.05)
                quality = int(max(0, min(100, 100 * min(1.0, n / 60) * math.exp(-sigma_v / 0.5))))
                result = VOResult(True, dt, (float(d[0]), float(d[1])), (float(d[0] / dt), float(d[1] / dt)), n, quality, sigma_v)
            else:
                result.reason = "ground_projection"
        else:
            result.reason = "tracking_lost"
        keep = p1.reshape(-1, 1, 2).astype(np.float32)
        if len(keep) < c.redetect_below:
            fresh = cv2.goodFeaturesToTrack(img, c.max_corners, c.quality_level, c.min_distance)
            keep = fresh if fresh is not None else keep
        self.prev_img, self.prev_pts, self.prev_q, self.prev_h, self.prev_t = img, keep, q_est, height_m, t
        return result
