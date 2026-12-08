"""Identify and validate quadrotor force-model structures against real flight data (NeuroBEM dataset).

Data: Bauersfeld, Kaufmann, Loquercio, Scaramuzza, "NeuroBEM: Hybrid Aerodynamic Quadrotor Modeling",
RSS 2021; dataset https://rpg.ifi.uzh.ch/NeuroBEM.html (Vicon at 400 Hz, per-motor speeds, 0.772 kg
quadrotor with 5-inch three-blade propellers, speeds up to 18 m/s). Frames: body FLU, thrust along +z.

Measured force (non-gravitational, body frame) from Newton's law, f = m (a_world - g_world) rotated
into the body, with the dataset's filtered acceleration; whether that column is kinematic or a
specific force is decided from the data itself (`acceleration_kind`).

Candidate model structures, each fitted by linear least squares on the training flights:
  M0 static   F_z = c_T sum w^2                     F_xy = 0
  M1 body     F_a = -d_a v_a - q_a |v_a| v_a per body axis, F_z adds c_T sum w^2: constant linear +
              quadratic body drag (the simulator's `baseline` plant structure)
  M2 rotor    F_xy = -k_d (sum w) v_xy - q |v_a| v_a;  F_z = c_T sum w^2 - k_z (sum w) v_z - q_z |v_z| v_z
              (rotor H-force and a rotor-speed-proportional axial damping)
  M3 inflow   F_xy as M2; F_z = c_T sum w_i^2 tau(x_i, y_i) - q_z |v_z| v_z: the momentum/blade-element
              inflow supplies the axial damping (the simulator's `realistic` structure, rotor_inflow +
              rotor_drag); sigma*a/2 by a 1-D search on training error.
Evaluation: RMSE on the authors' held-out test segments (testset.txt), overall and by airspeed band,
with a segment-level bootstrap CI.
"""
from __future__ import annotations

from dataclasses import dataclass
import io
import math
from pathlib import Path
import zipfile

import numpy as np

G = 9.81
COLS = ["t", "ang_acc_x", "ang_acc_y", "ang_acc_z", "w_x", "w_y", "w_z", "qx", "qy", "qz", "qw",
        "acc_x", "acc_y", "acc_z", "vel_x", "vel_y", "vel_z", "pos_x", "pos_y", "pos_z",
        "mot1", "mot2", "mot3", "mot4", "dmot1", "dmot2", "dmot3", "dmot4", "vbat"]
NEUROBEM_MASS_KG = 0.772          # dataset Readme (the paper's 0.752 kg was later corrected)
NEUROBEM_PROP_RADIUS_M = 0.0635   # 5-inch propellers (paper, Sec. IV-B)


# ------------------------------------------------------------------ vectorised inflow
def solve_inflow_np(x, y, theta3: float, lambda0: float, tau_max: float = 1.8, iterations: int = 40):
    """Vectorised version of `simcore.rotor_aero.solve_inflow` (same equations, safeguarded Newton)."""
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    d = theta3 - lambda0 / 2.0
    c1 = theta3 * (1.0 + 1.5 * lambda0 * lambda0 * y * y) / d
    c2 = lambda0 / (2.0 * d)
    yy = y * y
    lo = np.zeros_like(x)
    hi = np.abs(x) + 3.0
    for _ in range(60):                                    # make sure g(hi) > 0
        s = x + hi
        bad = hi * np.sqrt(yy + s * s) - (c1 - c2 * s) <= 0.0
        if not bad.any():
            break
        hi = np.where(bad, hi * 2.0, hi)
    w = np.clip(np.ones_like(x), lo, hi)
    for _ in range(iterations):
        s = x + w
        root = np.sqrt(yy + s * s)
        g = w * root - (c1 - c2 * s)
        lo = np.where(g < 0.0, w, lo)
        hi = np.where(g > 0.0, w, hi)
        dg = root + np.where(root > 0.0, w * s / np.maximum(root, 1e-300), 0.0) + c2
        step = np.where(dg > 0.0, w - g / np.where(dg > 0.0, dg, 1.0), -1.0)
        inside = (step > lo) & (step < hi)
        w = np.where(inside, step, 0.5 * (lo + hi))
    tau = c1 - c2 * (x + w)
    dead = (c1 - c2 * x) <= 0.0
    tau = np.where(dead, 0.0, np.clip(tau, 0.0, tau_max))
    return tau, np.where(dead, 0.0, w)


def inflow_shape(c_t: float, sigma_a_half: float, *, radius: float, rho: float) -> tuple[float, float]:
    """(theta/3, lambda0) for thrust coefficient c_t [N/(rad/s)^2] at density rho."""
    ct0 = c_t / (rho * math.pi * radius ** 4)
    lambda0 = math.sqrt(ct0 / 2.0)
    return ct0 / sigma_a_half + lambda0 / 2.0, lambda0


# ------------------------------------------------------------------ data
@dataclass
class Segment:
    name: str
    data: np.ndarray            # (n, 29) in COLS order

    def __getitem__(self, key: str) -> np.ndarray:
        return self.data[:, COLS.index(key)]


def load_segments(source: Path, *, decimate: int = 4, names: set[str] | None = None) -> list[Segment]:
    """Read processed_data CSVs from the dataset zip (or an extracted directory)."""
    source = Path(source)
    out = []

    def parse(name: str, text: bytes):
        arr = np.loadtxt(io.BytesIO(text), delimiter=",", skiprows=1)
        if arr.ndim != 2 or arr.shape[1] < 29:
            raise ValueError(f"{name}: expected 29 columns, got {arr.shape}")
        out.append(Segment(name, arr[::decimate, :29]))

    if source.is_file():
        with zipfile.ZipFile(source) as z:
            for info in sorted(z.infolist(), key=lambda i: i.filename):
                stem = Path(info.filename).stem.removeprefix("merged_")   # testset.txt omits the prefix
                if info.filename.endswith(".csv") and (names is None or stem in names):
                    parse(stem, z.read(info))
    else:
        for f in sorted(source.rglob("*.csv")):
            stem = f.stem.removeprefix("merged_")
            if names is None or stem in names:
                parse(stem, f.read_bytes())
    if not out:
        raise FileNotFoundError(f"no processed-data CSV segments found in {source}")
    return out


def rotate_world_to_body(q_xyzw: np.ndarray, v_world: np.ndarray) -> np.ndarray:
    """Apply R(q)^T to world vectors (q rotates body -> world, Hamilton, scalar last)."""
    x, y, z, w = q_xyzw.T
    r = np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)
    return np.einsum("nji,nj->ni", r, v_world)


def acceleration_kind(segs: list[Segment]) -> str:
    """'specific' if the acceleration column carries ~ +g along body z at low speed (IMU-like), else 'kinematic'."""
    az = np.concatenate([s["acc_z"] for s in segs])
    return "specific" if abs(np.median(az) - G) < abs(np.median(az)) else "kinematic"


def measured_force(seg: Segment, kind: str, mass: float = NEUROBEM_MASS_KG) -> np.ndarray:
    acc = np.stack([seg["acc_x"], seg["acc_y"], seg["acc_z"]], -1)
    if kind == "specific":
        return mass * acc
    q = np.stack([seg["qx"], seg["qy"], seg["qz"], seg["qw"]], -1)
    g_body = rotate_world_to_body(q, np.tile([0.0, 0.0, -G], (len(acc), 1)))
    return mass * (acc - g_body)


# ------------------------------------------------------------------ models
@dataclass
class Fitted:
    name: str
    coef_x: np.ndarray | None
    coef_y: np.ndarray | None
    coef_z: np.ndarray
    extra: dict


def _features(seg: Segment, model: str, tau: np.ndarray | None = None):
    w = np.stack([seg[f"mot{i}"] for i in range(1, 5)], -1)
    vx, vy, vz = seg["vel_x"], seg["vel_y"], seg["vel_z"]
    sw = w.sum(-1)
    sw2 = (w * w).sum(-1) if tau is None else (w * w * tau).sum(-1)
    if model == "M0":
        return None, None, np.stack([sw2], -1)
    if model == "M1":
        return (np.stack([vx, np.abs(vx) * vx], -1), np.stack([vy, np.abs(vy) * vy], -1),
                np.stack([sw2, vz, np.abs(vz) * vz], -1))
    fx = np.stack([sw * vx, np.abs(vx) * vx], -1)
    fy = np.stack([sw * vy, np.abs(vy) * vy], -1)
    if model == "M2":
        return fx, fy, np.stack([sw2, sw * vz, np.abs(vz) * vz], -1)
    if model == "M3":
        return fx, fy, np.stack([sw2, np.abs(vz) * vz], -1)
    raise ValueError(f"unknown model {model!r}")


def _hub_inflow_tau(seg: Segment, c_t: float, sigma_a_half: float, *, radius: float, rho: float) -> np.ndarray:
    theta3, lambda0 = inflow_shape(c_t, sigma_a_half, radius=radius, rho=rho)
    w = np.stack([seg[f"mot{i}"] for i in range(1, 5)], -1)
    vxy = np.hypot(seg["vel_x"], seg["vel_y"])
    vc = seg["vel_z"]                       # FLU: moving up along thrust axis = climb into the disc
    vh = np.maximum(w, 1.0) * radius * lambda0
    tau, _ = solve_inflow_np(vc[:, None] / vh, vxy[:, None] / vh, theta3, lambda0)
    return np.where(w > 50.0, tau, 1.0)


def _lstsq(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.linalg.lstsq(a, b, rcond=None)[0]


def fit(train: list[Segment], forces: list[np.ndarray], model: str, *, radius: float = NEUROBEM_PROP_RADIUS_M,
        rho: float = 1.17, sigma_grid=None) -> Fitted:
    def stack(m, taus=None):
        feats = [_features(s, m, None if taus is None else taus[i]) for i, s in enumerate(train)]
        cat = lambda k: None if feats[0][k] is None else np.concatenate([f[k] for f in feats])
        return cat(0), cat(1), cat(2)
    fobs = np.concatenate(forces)
    if model != "M3":
        fx, fy, fz = stack(model)
        cz = _lstsq(fz, fobs[:, 2])
        cx = _lstsq(fx, fobs[:, 0]) if fx is not None else None
        cy = _lstsq(fy, fobs[:, 1]) if fy is not None else None
        return Fitted(model, cx, cy, cz, {})
    # M3: alternate c_T <-> inflow ratios for each candidate sigma*a/2; keep the best training F_z error.
    # A single-value grid fixes the blade loading (no inflow-shape fitting). `profile` records the
    # training error at every candidate so identifiability can be reported.
    base = fit(train, forces, "M2", radius=radius, rho=rho)
    best = None
    profile = []
    for sah in (sigma_grid if sigma_grid is not None else np.geomspace(0.03, 3.0, 25)):
        c_t = float(base.coef_z[0])
        for _ in range(4):
            taus = [_hub_inflow_tau(s, c_t, sah, radius=radius, rho=rho) for s in train]
            fx, fy, fz = stack("M3", taus)
            cz = _lstsq(fz, fobs[:, 2])
            c_t = float(cz[0])
        err = float(np.sqrt(np.mean((fz @ cz - fobs[:, 2]) ** 2)))
        theta3, _ = inflow_shape(c_t, float(sah), radius=radius, rho=rho)
        profile.append({"sigma_a_half": float(sah), "pitch_075R_deg": math.degrees(3 * theta3), "train_rmse_z": err})
        if best is None or err < best[0]:
            best = (err, sah, cz, _lstsq(fx, fobs[:, 0]), _lstsq(fy, fobs[:, 1]))
    _, sah, cz, cx, cy = best
    return Fitted("M3", cx, cy, cz, {"sigma_a_half": float(sah), "radius": radius, "rho": rho, "profile": profile})


def predict(f: Fitted, seg: Segment) -> np.ndarray:
    tau = None
    if f.name == "M3":
        tau = _hub_inflow_tau(seg, float(f.coef_z[0]), f.extra["sigma_a_half"], radius=f.extra["radius"],
                              rho=f.extra["rho"])
    fx, fy, fz = _features(seg, f.name, tau)
    n = len(seg.data)
    px = fx @ f.coef_x if fx is not None else np.zeros(n)
    py = fy @ f.coef_y if fy is not None else np.zeros(n)
    return np.stack([px, py, fz @ f.coef_z], -1)


def errors(pred: np.ndarray, obs: np.ndarray) -> dict:
    e = pred - obs
    return {"rmse_x": float(np.sqrt(np.mean(e[:, 0] ** 2))), "rmse_y": float(np.sqrt(np.mean(e[:, 1] ** 2))),
            "rmse_xy": float(np.sqrt(np.mean(e[:, 0] ** 2 + e[:, 1] ** 2))),
            "rmse_z": float(np.sqrt(np.mean(e[:, 2] ** 2))),
            "rmse_xyz": float(np.sqrt(np.mean(np.sum(e * e, -1)))), "n": int(len(e))}


def paired_segment_bootstrap(sq_a: list[np.ndarray], sq_b: list[np.ndarray], *, resamples: int = 10000,
                             seed: int = 0) -> dict:
    """RMSE(a) - RMSE(b) on the same test samples, with a 95 % CI from resampling whole segments jointly
    (the pairing removes between-flight difficulty) and the bootstrap fraction of resamples with diff >= 0."""
    if len(sq_a) != len(sq_b) or any(len(a) != len(b) for a, b in zip(sq_a, sq_b)):
        raise ValueError("paired comparison needs the same segments and samples")
    rng = np.random.default_rng(seed)
    sa = np.array([s.sum() for s in sq_a])
    sb = np.array([s.sum() for s in sq_b])
    n = np.array([len(s) for s in sq_a])
    idx = rng.integers(0, len(n), size=(resamples, len(n)))
    d = np.sqrt(sa[idx].sum(1) / n[idx].sum(1)) - np.sqrt(sb[idx].sum(1) / n[idx].sum(1))
    point = float(np.sqrt(sa.sum() / n.sum()) - np.sqrt(sb.sum() / n.sum()))
    wins = int(sum(np.sqrt(x.mean()) < np.sqrt(y.mean()) for x, y in zip(sq_a, sq_b)))
    return {"diff": point, "ci": (float(np.quantile(d, 0.025)), float(np.quantile(d, 0.975))),
            "p_boot_ge_0": float(np.mean(d >= 0.0)), "segments_a_better": wins, "segments": int(len(n))}


def segment_bootstrap(per_segment_sq: list[np.ndarray], *, resamples: int = 5000, seed: int = 0) -> tuple[float, float]:
    """95 % CI of the pooled RMSE, resampling whole test segments (accounts for within-flight correlation)."""
    rng = np.random.default_rng(seed)
    sums = np.array([s.sum() for s in per_segment_sq])
    counts = np.array([len(s) for s in per_segment_sq])
    idx = rng.integers(0, len(sums), size=(resamples, len(sums)))
    rm = np.sqrt(sums[idx].sum(1) / counts[idx].sum(1))
    return float(np.quantile(rm, 0.025)), float(np.quantile(rm, 0.975))
