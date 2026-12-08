"""Morris elementary-effects global sensitivity analysis (Morris 1991; mu* of Campolongo et al. 2007).

k uncertain factors are scaled to the unit cube on a p-level grid with step Delta = p / (2 (p - 1)).
Each of r trajectories starts at a random grid point and moves one factor at a time by +/-Delta in a
random order, so one trajectory costs k + 1 model runs and yields one elementary effect per factor:
    EE_i = (f(x after the move of i) - f(x before)) / (signed move of factor i, in physical units).
Reported per factor and output: mu* = mean |EE| (importance), mu = mean EE (direction),
sigma = sd EE (non-linearity / interaction), and a bootstrap 95 % CI of mu* over trajectories.
Effects are also given normalised by the factor's full range (mu*_range = mu* x (high - low)), the
output change a full-range swing would cause, which is comparable across factors with different units.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Factor:
    name: str
    low: float
    high: float
    unit: str = ""

    def __post_init__(self) -> None:
        if not (np.isfinite(self.low) and np.isfinite(self.high) and self.high > self.low):
            raise ValueError(f"factor {self.name}: need finite low < high")

    def scale(self, u: float) -> float:
        return self.low + u * (self.high - self.low)


def trajectories(k: int, r: int, *, levels: int = 4, seed: int = 0) -> np.ndarray:
    """(r, k+1, k) array of unit-cube points; consecutive rows differ in exactly one factor by Delta."""
    if k < 1 or r < 1 or levels < 2 or levels % 2:
        raise ValueError("need k >= 1, r >= 1 and an even number of levels >= 2")
    rng = np.random.default_rng(seed)
    delta = levels / (2.0 * (levels - 1))
    grid = np.arange(levels) / (levels - 1)
    low_starts = grid[grid + delta <= 1.0 + 1e-12]
    out = np.empty((r, k + 1, k))
    for t in range(r):
        up = rng.random(k) < 0.5
        x = rng.choice(low_starts, size=k)
        x = np.where(up, x, x + delta)                 # start low and move up, or start high and move down
        out[t, 0] = x
        for step, i in enumerate(rng.permutation(k)):
            x = x.copy()
            x[i] += delta if up[i] else -delta
            out[t, step + 1] = x
    return out


@dataclass(frozen=True)
class MorrisResult:
    factor: str
    output: str
    mu_star: float
    mu: float
    sigma: float
    mu_star_ci: tuple[float, float]
    mu_star_range: float      # mu* x (high - low): output change for a full-range swing

    def to_dict(self) -> dict:
        return {"factor": self.factor, "output": self.output, "mu_star": self.mu_star, "mu": self.mu,
                "sigma": self.sigma, "mu_star_ci": list(self.mu_star_ci), "mu_star_range": self.mu_star_range}


def analyse(factors: list[Factor], design: np.ndarray, outputs: dict[str, np.ndarray], *, seed: int = 0,
            resamples: int = 5000) -> list[MorrisResult]:
    """`outputs[name]` has shape (r, k+1), the model output at every design point."""
    r, n, k = design.shape
    if k != len(factors) or n != k + 1:
        raise ValueError("design does not match the factor list")
    rng = np.random.default_rng(seed)
    results = []
    for name, y in outputs.items():
        y = np.asarray(y, dtype=float)
        if y.shape != (r, n):
            raise ValueError(f"output {name} must have shape {(r, n)}")
        ee = np.full((r, k), np.nan)
        for t in range(r):
            for s in range(k):
                diff = design[t, s + 1] - design[t, s]
                i = int(np.flatnonzero(diff)[0])
                move = diff[i] * (factors[i].high - factors[i].low)
                ee[t, i] = (y[t, s + 1] - y[t, s]) / move
        for i, f in enumerate(factors):
            e = ee[:, i]
            e = e[np.isfinite(e)]
            if e.size == 0:
                raise ValueError(f"no finite elementary effects for {f.name} on {name}")
            boot = np.abs(e[rng.integers(0, e.size, size=(resamples, e.size))]).mean(axis=1)
            mu_star = float(np.abs(e).mean())
            results.append(MorrisResult(f.name, name, mu_star, float(e.mean()),
                                        float(e.std(ddof=1)) if e.size > 1 else 0.0,
                                        (float(np.quantile(boot, 0.025)), float(np.quantile(boot, 0.975))),
                                        mu_star * (f.high - f.low)))
    return results


def ranking(results: list[MorrisResult], output: str) -> list[MorrisResult]:
    return sorted((r for r in results if r.output == output), key=lambda r: -r.mu_star_range)
