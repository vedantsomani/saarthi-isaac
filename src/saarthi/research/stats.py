"""Paired-comparison statistics for matched simulation experiments.

Each experimental unit is one seed run under two conditions (e.g. two physics-fidelity profiles), so
the analysis is on per-seed paired differences d_i = b_i - a_i:

* mean difference with a percentile bootstrap 95 % CI (resampling seeds, seeded RNG);
* exact two-sided sign-flip permutation test (all 2^n sign patterns for n <= 20, otherwise a seeded
  Monte-Carlo with the +1 correction of Phipson & Smyth 2010), which assumes only that the
  differences are symmetric about zero under H0, not normality;
* paired standardised effect size d_z = mean(d) / sd(d);
* Holm-Bonferroni adjustment across a family of metrics (controls the family-wise error rate).
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np


@dataclass(frozen=True)
class PairedResult:
    metric: str
    n: int
    mean_a: float
    mean_b: float
    mean_diff: float
    ci_low: float
    ci_high: float
    relative_diff: float | None
    effect_size_dz: float | None
    p_value: float
    p_holm: float | None = None

    def to_dict(self) -> dict:
        return asdict(self)


def bootstrap_mean_ci(values, *, level: float = 0.95, resamples: int = 10_000, seed: int = 0) -> tuple[float, float]:
    x = np.asarray(values, dtype=float)
    if x.size == 0:
        raise ValueError("bootstrap needs at least one value")
    if x.size == 1 or np.all(x == x[0]):
        return float(x[0]), float(x[0])
    rng = np.random.default_rng(seed)
    means = x[rng.integers(0, x.size, size=(resamples, x.size))].mean(axis=1)
    alpha = (1.0 - level) / 2.0
    return float(np.quantile(means, alpha)), float(np.quantile(means, 1.0 - alpha))


def sign_flip_p_value(diffs, *, exact_limit: int = 20, samples: int = 200_000, seed: int = 0) -> float:
    """Two-sided p-value for H0: the paired differences are symmetric about zero."""
    d = np.asarray(diffs, dtype=float)
    d = d[d != 0.0]                      # zero differences carry no sign information
    n = d.size
    if n == 0:
        return 1.0
    observed = abs(d.sum())
    tol = 1e-12 * max(1.0, observed)
    if n <= exact_limit:
        # Enumerate all 2^n sign patterns in chunks: pattern k flips element j when bit j of k is set.
        bits = np.arange(n, dtype=np.int64)
        count = 0
        total = 1 << n
        chunk = 1 << 16
        for start in range(0, total, chunk):
            k = np.arange(start, min(total, start + chunk), dtype=np.int64)
            signs = 1.0 - 2.0 * ((k[:, None] >> bits) & 1)
            count += int(np.sum(np.abs(signs @ d) >= observed - tol))
        return count / total
    rng = np.random.default_rng(seed)
    signs = rng.choice((-1.0, 1.0), size=(samples, n))
    count = int(np.sum(np.abs(signs @ d) >= observed - tol))
    return (count + 1) / (samples + 1)


def holm(p_values) -> list[float]:
    """Holm-Bonferroni adjusted p-values (monotone, capped at 1), in the input order."""
    p = list(p_values)
    m = len(p)
    order = sorted(range(m), key=lambda i: p[i])
    adjusted = [0.0] * m
    running = 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, (m - rank) * p[i]))
        adjusted[i] = running
    return adjusted


def paired(metric: str, a, b, *, seed: int = 0) -> PairedResult:
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    if a.shape != b.shape or a.ndim != 1 or a.size < 2:
        raise ValueError("paired comparison needs two equal-length vectors with at least two units")
    if not (np.all(np.isfinite(a)) and np.all(np.isfinite(b))):
        raise ValueError(f"{metric}: non-finite values")
    d = b - a
    lo, hi = bootstrap_mean_ci(d, seed=seed)
    sd = float(np.std(d, ddof=1))
    mean_a = float(a.mean())
    return PairedResult(metric=metric, n=int(a.size), mean_a=mean_a, mean_b=float(b.mean()),
                        mean_diff=float(d.mean()), ci_low=lo, ci_high=hi,
                        relative_diff=float(d.mean() / mean_a) if mean_a != 0 else None,
                        effect_size_dz=float(d.mean() / sd) if sd > 0 else None,
                        p_value=sign_flip_p_value(d, seed=seed))


def paired_family(metrics: dict[str, tuple], *, seed: int = 0) -> list[PairedResult]:
    """Paired results for several metrics with Holm-adjusted p-values across the family."""
    results = [paired(name, a, b, seed=seed) for name, (a, b) in metrics.items()]
    adjusted = holm([r.p_value for r in results])
    return [PairedResult(**{**r.to_dict(), "p_holm": p}) for r, p in zip(results, adjusted)]


def fmt_ci(r: PairedResult, digits: int = 3) -> str:
    return f"{r.mean_diff:+.{digits}f} [{r.ci_low:+.{digits}f}, {r.ci_high:+.{digits}f}]"


def summary_row(values) -> dict:
    x = np.asarray(values, dtype=float)
    return {"n": int(x.size), "mean": float(x.mean()), "sd": float(x.std(ddof=1)) if x.size > 1 else 0.0,
            "min": float(x.min()), "max": float(x.max()), "median": float(np.median(x))}


def is_significant(r: PairedResult, alpha: float = 0.05) -> bool:
    p = r.p_holm if r.p_holm is not None else r.p_value
    return p < alpha and not (r.ci_low <= 0.0 <= r.ci_high)


def ci_excludes_zero(r: PairedResult) -> bool:
    return not (r.ci_low <= 0.0 <= r.ci_high)
