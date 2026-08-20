"""Evaluator-only helpers for exported belief trajectories."""

from __future__ import annotations

import math
from typing import Iterable

from .models import EvaluationSample, finite


def rmse(samples: Iterable[EvaluationSample]) -> dict[str, float]:
    """Compute root-mean-square Euclidean vector error over trajectory samples."""

    count = 0
    position_scale, position_scaled_sum = 0.0, 1.0
    velocity_scale, velocity_scaled_sum = 0.0, 1.0
    for sample in samples:
        if type(sample) is not EvaluationSample:
            raise TypeError("samples must contain EvaluationSample values")
        position_errors = tuple(
            estimate - reference
            for estimate, reference in zip(
                sample.belief.position_enu_m,
                sample.reference_position_enu_m,
                strict=True,
            )
        )
        velocity_errors = tuple(
            estimate - reference
            for estimate, reference in zip(
                sample.belief.velocity_enu_mps,
                sample.reference_velocity_enu_mps,
                strict=True,
            )
        )
        if any(
            not math.isfinite(error)
            for error in position_errors + velocity_errors
        ):
            raise ArithmeticError("RMSE error difference exceeded finite numeric range")
        for error in position_errors:
            position_scale, position_scaled_sum = _scaled_square_add(
                position_scale, position_scaled_sum, error
            )
        for error in velocity_errors:
            velocity_scale, velocity_scaled_sum = _scaled_square_add(
                velocity_scale, velocity_scaled_sum, error
            )
        count += 1
    if count == 0:
        raise ValueError("RMSE requires at least one EvaluationSample")
    position_rmse = position_scale * math.sqrt(position_scaled_sum / count)
    velocity_rmse = velocity_scale * math.sqrt(velocity_scaled_sum / count)
    if not math.isfinite(position_rmse) or not math.isfinite(velocity_rmse):
        raise ArithmeticError("RMSE result exceeded finite numeric range")
    return {
        "position_rmse_m": position_rmse,
        "velocity_rmse_mps": velocity_rmse,
    }


def _scaled_square_add(
    scale: float, scaled_sum: float, value: float
) -> tuple[float, float]:
    magnitude = abs(value)
    if magnitude == 0.0:
        return scale, scaled_sum
    if scale < magnitude:
        return magnitude, 1.0 + scaled_sum * (scale / magnitude) ** 2
    return scale, scaled_sum + (magnitude / scale) ** 2


def trace_plot_data(
    history: Iterable[tuple[float, float]],
) -> tuple[dict[str, float], ...]:
    """Dependency-free CSV/SVG-ready ``timestamp_s, covariance_trace_m2`` points."""

    result = []
    previous = -math.inf
    for timestamp_s, trace_m2 in history:
        timestamp_s = finite(timestamp_s, "timestamp_s")
        trace_m2 = finite(trace_m2, "covariance_trace_m2")
        if timestamp_s < 0.0 or trace_m2 < 0.0 or timestamp_s < previous:
            raise ValueError("trace history must be monotonic with non-negative values")
        result.append({"timestamp_s": timestamp_s, "covariance_trace_m2": trace_m2})
        previous = timestamp_s
    return tuple(result)


def trace_svg(
    history: Iterable[tuple[float, float]],
    *,
    width: int = 720,
    height: int = 320,
) -> str:
    """Render a dependency-free SVG of position-covariance trace versus time."""

    if type(width) is not int or type(height) is not int or width < 160 or height < 120:
        raise ValueError("SVG width and height must be integers of at least 160 by 120")
    points = trace_plot_data(history)
    if not points:
        raise ValueError("SVG rendering requires at least one covariance trace point")
    margin_left, margin_right, margin_top, margin_bottom = 58, 18, 18, 42
    plot_width = width - margin_left - margin_right
    plot_height = height - margin_top - margin_bottom
    t_min = points[0]["timestamp_s"]
    t_max = points[-1]["timestamp_s"]
    trace_max = max(point["covariance_trace_m2"] for point in points)
    t_span = max(t_max - t_min, 1.0)
    y_span = max(trace_max, 1.0)
    polyline = " ".join(
        f"{margin_left + (point['timestamp_s'] - t_min) / t_span * plot_width:.3f},"
        f"{margin_top + (1.0 - point['covariance_trace_m2'] / y_span) * plot_height:.3f}"
        for point in points
    )
    return (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" '
        f'viewBox="0 0 {width} {height}">'
        '<rect width="100%" height="100%" fill="white"/>'
        f'<path d="M {margin_left} {margin_top} V {margin_top + plot_height} H '
        f'{margin_left + plot_width}" fill="none" stroke="#202020"/>'
        f'<polyline points="{polyline}" fill="none" stroke="#2563eb" stroke-width="2"/>'
        f'<text x="{margin_left + plot_width / 2:.1f}" y="{height - 8}" '
        'text-anchor="middle" font-family="sans-serif" font-size="12">time (s)</text>'
        f'<text x="14" y="{margin_top + plot_height / 2:.1f}" text-anchor="middle" '
        'font-family="sans-serif" font-size="12" '
        f'transform="rotate(-90 14 {margin_top + plot_height / 2:.1f})">position covariance trace (m^2)</text>'
        f'<text x="{margin_left}" y="{height - 24}" font-family="sans-serif" font-size="10">{t_min:.3g}</text>'
        f'<text x="{margin_left + plot_width}" y="{height - 24}" text-anchor="end" '
        f'font-family="sans-serif" font-size="10">{t_max:.3g}</text>'
        f'<text x="{margin_left - 6}" y="{margin_top + 4}" text-anchor="end" '
        f'font-family="sans-serif" font-size="10">{trace_max:.3g}</text>'
        '</svg>\n'
    )
