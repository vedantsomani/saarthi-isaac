"""Dependency-free SVG figures generated only from experiment CSV rows."""

from __future__ import annotations

import csv
import html
import math
from pathlib import Path
from typing import Iterable, Mapping


COLORS = {"C": "#1f77b4", "P": "#ff7f0e", "B": "#2ca02c", "BS": "#d62728"}


def load_numeric_rows(path: str | Path) -> list[dict[str, str | float]]:
    rows: list[dict[str, str | float]] = []
    with Path(path).open(encoding="utf-8", newline="") as stream:
        for source in csv.DictReader(stream):
            row: dict[str, str | float] = {}
            for key, value in source.items():
                try:
                    converted = float(value)
                except (TypeError, ValueError):
                    row[key] = value
                else:
                    if not math.isfinite(converted):
                        raise ValueError(f"non-finite plot value {key}")
                    row[key] = converted
            rows.append(row)
    if not rows:
        raise ValueError("plot source contains no rows")
    return rows


def grouped_means(rows: Iterable[Mapping[str, str | float]], metric: str) -> dict[tuple[str, str], float]:
    groups: dict[tuple[str, str], list[float]] = {}
    for row in rows:
        algorithm, scenario, value = row.get("algorithm"), row.get("scenario"), row.get(metric)
        if type(algorithm) is not str or type(scenario) is not str or type(value) is not float:
            raise ValueError(f"rows must contain algorithm, scenario, and numeric {metric}")
        groups.setdefault((scenario, algorithm), []).append(value)
    return {key: sum(values) / len(values) for key, values in groups.items()}


def grouped_bar_svg(rows: Iterable[Mapping[str, str | float]], metric: str, title: str, y_label: str) -> str:
    means = grouped_means(rows, metric)
    scenarios = sorted({key[0] for key in means}, key=lambda value: int(value[1:]))
    algorithms = tuple(value for value in ("C", "P", "B", "BS") if any(key[1] == value for key in means))
    maximum = max(means.values(), default=0.0)
    scale_max = maximum if maximum > 0.0 else 1.0
    width, height = 1100, 620
    left, top, plot_width, plot_height = 90, 70, 960, 450
    group_width = plot_width / len(scenarios)
    bar_width = group_width * 0.75 / len(algorithms)
    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="white"/>',
        f'<text x="{width/2}" y="32" text-anchor="middle" font-family="sans-serif" font-size="22">{html.escape(title)}</text>',
        f'<text x="20" y="{top+plot_height/2}" transform="rotate(-90 20 {top+plot_height/2})" text-anchor="middle" font-family="sans-serif" font-size="14">{html.escape(y_label)}</text>',
        f'<line x1="{left}" y1="{top}" x2="{left}" y2="{top+plot_height}" stroke="#222"/>',
        f'<line x1="{left}" y1="{top+plot_height}" x2="{left+plot_width}" y2="{top+plot_height}" stroke="#222"/>',
    ]
    for tick in range(6):
        value = scale_max * tick / 5
        y = top + plot_height - plot_height * tick / 5
        parts.extend((f'<line x1="{left}" y1="{y:.2f}" x2="{left+plot_width}" y2="{y:.2f}" stroke="#ddd"/>', f'<text x="{left-8}" y="{y+4:.2f}" text-anchor="end" font-family="monospace" font-size="11">{value:.3g}</text>'))
    for scenario_index, scenario in enumerate(scenarios):
        group_x = left + scenario_index * group_width + group_width * 0.125
        for algorithm_index, algorithm in enumerate(algorithms):
            value = means.get((scenario, algorithm), 0.0)
            bar_height = plot_height * value / scale_max
            x = group_x + algorithm_index * bar_width
            y = top + plot_height - bar_height
            parts.append(f'<rect x="{x:.2f}" y="{y:.2f}" width="{bar_width*0.9:.2f}" height="{bar_height:.2f}" fill="{COLORS[algorithm]}"><title>{scenario} {algorithm}: {value:.6g}</title></rect>')
        parts.append(f'<text x="{left+(scenario_index+0.5)*group_width:.2f}" y="{top+plot_height+22}" text-anchor="middle" font-family="sans-serif" font-size="12">{scenario}</text>')
    for index, algorithm in enumerate(algorithms):
        x = left + index * 100
        parts.extend((f'<rect x="{x}" y="{height-38}" width="14" height="14" fill="{COLORS[algorithm]}"/>', f'<text x="{x+20}" y="{height-26}" font-family="sans-serif" font-size="13">{algorithm}</text>'))
    parts.append(f'<text x="{width-10}" y="{height-8}" text-anchor="end" font-family="sans-serif" font-size="10" fill="#555">Source metric: {html.escape(metric)}</text>')
    parts.append("</svg>")
    return "\n".join(parts) + "\n"


FIGURES = (
    ("01_mission_success.svg", "mission_success", "Mission success by algorithm and scenario", "Success rate"),
    ("02_terminal_error.svg", "terminal_position_error", "Terminal error by algorithm and scenario", "Terminal error (m)"),
    ("03_estimator_rmse.svg", "estimator_position_RMSE", "Estimator RMSE by algorithm and scenario", "RMSE (m)"),
    ("04_safety_violations.svg", "safety_violation_rate", "Modeled safety violations", "Violation rate"),
    ("05_path_length.svg", "path_length", "Path length by algorithm and scenario", "Path length (m)"),
    ("06_time_to_goal.svg", "time_to_goal", "Episode time by algorithm and scenario", "Time (s)"),
    ("07_shield_intervention_rate.svg", "shield_intervention_rate", "Shield intervention rate", "Intervention rate"),
)


def generate_core_figures(runs_csv: str | Path, output_directory: str | Path) -> tuple[Path, ...]:
    rows = load_numeric_rows(runs_csv)
    destination = Path(output_directory)
    destination.mkdir(parents=True, exist_ok=False)
    paths = []
    for filename, metric, title, label in FIGURES:
        path = destination / filename
        path.write_text(grouped_bar_svg(rows, metric, title, label), encoding="utf-8")
        paths.append(path)
    return tuple(paths)
