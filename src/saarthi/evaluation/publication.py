"""Publication figures and tables derived exclusively from validated evidence."""

from __future__ import annotations

import csv
import json
import math
from pathlib import Path
from statistics import mean, median, stdev
from typing import Any, Iterable, Mapping

import yaml

from saarthi.reproducibility import sha256_file

from .evidence import ALGORITHMS, SCENARIOS, FinalEvidence


COLORS = {"C": "#3569a8", "P": "#e58b2a", "B": "#3a9d68", "BS": "#b64253"}
FIGURE_FILENAMES = (
    "01_success_vs_denial_duration",
    "02_terminal_error_vs_denial_duration",
    "03_estimator_rmse_vs_denial_duration",
    "04_safety_violations_by_algorithm",
    "05_path_length_by_algorithm",
    "06_time_to_goal_by_algorithm",
    "07_shield_intervention_rate",
    "08_covariance_vs_time",
    "09_true_vs_estimated_trajectory",
    "10_point_vs_belief_trajectory",
    "11_belief_vs_shielded_counterexample",
    "12_localization_vs_surface_texture",
    "13_information_gathering_route_choice",
    "14_wind_robustness",
    "15_unseen_denial_generalization",
    "16_safety_efficiency_tradeoff",
)
TABLE_FILENAMES = (
    "algorithm_comparison.csv",
    "scenario_comparison.csv",
    "ablation_comparison.csv",
    "hardware_performance.csv",
    "formal_properties.csv",
    "sensor_models.csv",
    "limitations.csv",
)


def _matplotlib() -> tuple[Any, Any]:
    try:
        import matplotlib
        matplotlib.use("Agg")
        matplotlib.rcParams["svg.hashsalt"] = "prahari-v1"
        import matplotlib.pyplot as plt
    except ImportError as error:  # pragma: no cover - exercised by deployment environment
        raise RuntimeError("matplotlib is required by the bundled evaluation launcher") from error
    plt.rcParams.update({
        "font.family": "DejaVu Sans",
        "font.size": 9.5,
        "axes.titlesize": 12,
        "axes.labelsize": 10,
        "axes.grid": True,
        "grid.alpha": 0.22,
        "axes.spines.top": False,
        "axes.spines.right": False,
        "legend.frameon": False,
        "figure.facecolor": "white",
        "savefig.facecolor": "white",
    })
    return matplotlib, plt


def _numeric(value: Any, field: str) -> float:
    if type(value) not in (int, float) or type(value) is bool or not math.isfinite(float(value)):
        raise ValueError(f"{field} must be finite numeric evidence")
    return float(value)


def _mean_ci(values: Iterable[float]) -> tuple[float, float, float, int]:
    data = tuple(float(value) for value in values)
    if not data:
        raise ValueError("cannot aggregate an empty evidence group")
    center = mean(data)
    half_width = 1.96 * stdev(data) / math.sqrt(len(data)) if len(data) > 1 else 0.0
    return center, center - half_width, center + half_width, len(data)


def _rate_ci(values: Iterable[float]) -> tuple[float, float, float, int]:
    data = tuple(float(value) for value in values)
    n = len(data)
    if not n or any(value not in (0.0, 1.0) for value in data):
        raise ValueError("rate confidence intervals require Bernoulli values")
    z = 1.96
    successes = sum(data)
    denominator = 1.0 + z * z / n
    center = (successes / n + z * z / (2.0 * n)) / denominator
    half = z * math.sqrt((successes / n * (1.0 - successes / n) + z * z / (4.0 * n)) / n) / denominator
    return successes / n, max(0.0, center - half), min(1.0, center + half), n


def _aggregate(
    rows: Iterable[Mapping[str, Any]],
    *,
    group_fields: tuple[str, ...],
    metric: str,
) -> list[dict[str, Any]]:
    groups: dict[tuple[Any, ...], list[float]] = {}
    for row in rows:
        key = tuple(row[field] for field in group_fields)
        groups.setdefault(key, []).append(_numeric(row[metric], metric))
    output: list[dict[str, Any]] = []
    for key in sorted(groups, key=str):
        center, low, high, count = (
            _rate_ci(groups[key]) if metric in {"mission_success", "safety_violation"}
            else _mean_ci(groups[key])
        )
        values = groups[key]
        output.append({
            **dict(zip(group_fields, key)),
            "metric": metric,
            "mean": center,
            "median": median(values),
            "std": stdev(values) if count > 1 else 0.0,
            "min": min(values),
            "max": max(values),
            "ci95_low": low,
            "ci95_high": high,
            "n": count,
        })
    return output


def _write_csv(path: Path, rows: list[dict[str, Any]]) -> Path:
    if not rows:
        raise ValueError(f"refusing to write empty table {path.name}")
    fields = tuple(dict.fromkeys(field for row in rows for field in row))
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction="raise")
        writer.writeheader()
        writer.writerows(rows)
    return path


def _read_telemetry(path: Path) -> list[dict[str, Any]]:
    rows: list[dict[str, Any]] = []
    with path.open("r", encoding="utf-8", newline="") as stream:
        for source in csv.DictReader(stream):
            row: dict[str, Any] = {}
            for field, value in source.items():
                try:
                    converted = float(value)
                except (TypeError, ValueError):
                    row[field] = value
                else:
                    if not math.isfinite(converted):
                        raise ValueError(f"non-finite telemetry field {field}")
                    row[field] = converted
            rows.append(row)
    if not rows:
        raise ValueError(f"empty telemetry source {path}")
    return rows


def _save_figure(fig: Any, stem: Path, title: str, source_path: Path) -> tuple[Path, Path]:
    svg = stem.with_suffix(".svg")
    png = stem.with_suffix(".png")
    metadata = {
        "Title": title,
        "Description": f"PRAHARI figure; source CSV SHA-256 {sha256_file(source_path)}",
        "Date": "1970-01-01T00:00:00",
    }
    fig.savefig(svg, bbox_inches="tight", metadata=metadata)
    fig.savefig(png, bbox_inches="tight", dpi=220, metadata={"Title": title, "Date": "1970-01-01T00:00:00"})
    fig.clear()
    if svg.stat().st_size < 1000 or png.stat().st_size < 1000:
        raise RuntimeError(f"empty or malformed figure output {stem.name}")
    return svg, png


def _line_by_algorithm(ax: Any, rows: list[dict[str, Any]], x_field: str, y_label: str) -> None:
    for algorithm in ALGORITHMS:
        selected = sorted((row for row in rows if row["algorithm"] == algorithm), key=lambda row: row[x_field])
        x = [row[x_field] for row in selected]
        y = [row["mean"] for row in selected]
        lower = [row["mean"] - row["ci95_low"] for row in selected]
        upper = [row["ci95_high"] - row["mean"] for row in selected]
        ax.errorbar(x, y, yerr=(lower, upper), marker="o", capsize=3, linewidth=1.8,
                    color=COLORS[algorithm], label=algorithm)
    ax.set_xlabel("GNSS denial duration (s)")
    ax.set_ylabel(y_label)
    ax.legend(ncol=4, loc="best")


def _bar_by_algorithm(ax: Any, rows: list[dict[str, Any]], y_label: str) -> None:
    ordered = [next(row for row in rows if row["algorithm"] == algorithm) for algorithm in ALGORITHMS]
    values = [row["mean"] for row in ordered]
    lower = [row["mean"] - row["ci95_low"] for row in ordered]
    upper = [row["ci95_high"] - row["mean"] for row in ordered]
    ax.bar(ALGORITHMS, values, color=[COLORS[value] for value in ALGORITHMS],
           yerr=(lower, upper), capsize=4, width=0.65)
    ax.set_xlabel("Algorithm")
    ax.set_ylabel(y_label)


def _figure_sources(evidence: FinalEvidence, data_directory: Path, figure_directory: Path) -> list[dict[str, Any]]:
    _, plt = _matplotlib()
    rows = list(evidence.rows)
    scenario_records = {item["scenario_id"]: item for item in evidence.batch_manifest["scenarios"]}
    seeds = tuple(evidence.batch_manifest["seeds"])
    representative_seed = seeds[len(seeds) // 2]
    artifacts: list[dict[str, Any]] = []

    denial_rows = [row for row in rows if row["scenario"] in {"S0", "S1", "S2", "S3"}]
    for index, metric, title, label in (
        (1, "mission_success", "Mission success under GNSS denial", "Mission success rate"),
        (2, "terminal_position_error", "Terminal error under GNSS denial", "Terminal position error (m)"),
        (3, "estimator_position_RMSE", "Estimator error under GNSS denial", "Estimator position RMSE (m)"),
    ):
        aggregated = _aggregate(denial_rows, group_fields=("algorithm", "scenario"), metric=metric)
        for row in aggregated:
            row["denial_duration_s"] = scenario_records[row["scenario"]]["denial_duration_s"]
        source = _write_csv(data_directory / f"{FIGURE_FILENAMES[index-1]}.csv", aggregated)
        fig, ax = plt.subplots(figsize=(7.2, 4.4), constrained_layout=True)
        _line_by_algorithm(ax, aggregated, "denial_duration_s", label)
        ax.set_title(title)
        if metric == "mission_success":
            ax.set_ylim(-0.03, 1.03)
        svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[index-1], title, source)
        plt.close(fig)
        artifacts.append({"figure": index, "source": source, "svg": svg, "png": png})

    for index, metric, title, label in (
        (4, "safety_violation", "Safety violations across S0-S13", "Violation rate"),
        (5, "path_length", "Path length across S0-S13", "Mean path length (m)"),
        (6, "time_to_goal", "Episode duration across S0-S13", "Mean duration (s)"),
    ):
        aggregated = _aggregate(rows, group_fields=("algorithm",), metric=metric)
        source = _write_csv(data_directory / f"{FIGURE_FILENAMES[index-1]}.csv", aggregated)
        fig, ax = plt.subplots(figsize=(6.2, 4.3), constrained_layout=True)
        _bar_by_algorithm(ax, aggregated, label)
        ax.set_title(title)
        if metric == "safety_violation":
            ax.set_ylim(0.0, 1.03)
        svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[index-1], title, source)
        plt.close(fig)
        artifacts.append({"figure": index, "source": source, "svg": svg, "png": png})

    shield_rows = _aggregate(
        [row for row in rows if row["algorithm"] == "BS"],
        group_fields=("algorithm", "scenario"), metric="shield_intervention_rate",
    )
    shield_rows.sort(key=lambda row: SCENARIOS.index(row["scenario"]))
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[6]}.csv", shield_rows)
    fig, ax = plt.subplots(figsize=(8.0, 4.3), constrained_layout=True)
    ax.bar([row["scenario"] for row in shield_rows], [row["mean"] for row in shield_rows], color=COLORS["BS"])
    ax.set(title="Shield intervention rate by scenario", xlabel="Scenario", ylabel="Intervention rate")
    ax.tick_params(axis="x", rotation=45)
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[6], "Shield intervention rate", source)
    plt.close(fig)
    artifacts.append({"figure": 7, "source": source, "svg": svg, "png": png})

    recovery_metric = max(
        (
            row for row in rows
            if row["scenario"] == "S13" and row["recovery_period_observed"] == 1
        ),
        key=lambda row: (row["time_to_goal"], row["algorithm"] == "B", -row["seed"]),
    )
    recovery_algorithm = recovery_metric["algorithm"]
    recovery_seed = recovery_metric["seed"]
    recovery_trace = _read_telemetry(
        evidence.run_directories[("S13", recovery_algorithm, recovery_seed)] / "telemetry.csv"
    )
    recovery_data = [{
        "algorithm": recovery_algorithm, "scenario": "S13", "seed": recovery_seed,
        "timestamp_s": row["timestamp_s"], "covariance_trace_m2": row["covariance_trace_m2"],
        "gnss_available": row["gnss_available"],
    } for row in recovery_trace]
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[7]}.csv", recovery_data)
    fig, ax = plt.subplots(figsize=(7.2, 4.5))
    fig.subplots_adjust(left=0.14, right=0.97, bottom=0.17, top=0.84)
    ax.plot(
        [row["timestamp_s"] for row in recovery_data],
        [row["covariance_trace_m2"] for row in recovery_data],
        color=COLORS[recovery_algorithm], linewidth=1.8,
    )
    ax.axvspan(0.5, 6.5, color="#c9c9c9", alpha=0.35, label="GNSS denied")
    ax.axvline(6.5, color="#555555", linestyle=":", linewidth=1.2, label="GNSS available")
    ax.set_title(
        f"Covariance during denial and recovery exposure "
        f"({recovery_algorithm}, S13, seed {recovery_seed})"
    )
    ax.set_ylabel("Position covariance trace (m²)")
    ax.set_xlim(0.0, recovery_data[-1]["timestamp_s"])
    fig.text(0.56, 0.045, "Time (s)", ha="center")
    ax.legend(loc="upper left")
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[7], "Covariance during denial and recovery exposure", source)
    plt.close(fig)
    artifacts.append({"figure": 8, "source": source, "svg": svg, "png": png})

    b_trace = _read_telemetry(evidence.run_directories[("S12", "B", representative_seed)] / "telemetry.csv")
    trajectory_data = [{
        "algorithm": "B", "scenario": "S12", "seed": representative_seed, "timestamp_s": row["timestamp_s"],
        "truth_x_m": row["evaluator_truth_x_m"], "truth_y_m": row["evaluator_truth_y_m"],
        "estimate_x_m": row["estimate_x_m"], "estimate_y_m": row["estimate_y_m"],
    } for row in b_trace]
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[8]}.csv", trajectory_data)
    fig, ax = plt.subplots(figsize=(6.2, 5.2), constrained_layout=True)
    ax.plot([row["truth_x_m"] for row in trajectory_data], [row["truth_y_m"] for row in trajectory_data], label="Evaluator truth", color="#222222", linewidth=2)
    ax.plot([row["estimate_x_m"] for row in trajectory_data], [row["estimate_y_m"] for row in trajectory_data], label="Estimator", color=COLORS["B"], linestyle="--")
    ax.set(title=f"True and estimated trajectory (B, S12, seed {representative_seed})", xlabel="East (m)", ylabel="North (m)")
    ax.axis("equal"); ax.legend()
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[8], "True versus estimated trajectory", source)
    plt.close(fig)
    artifacts.append({"figure": 9, "source": source, "svg": svg, "png": png})

    comparison_data: list[dict[str, Any]] = []
    fig, ax = plt.subplots(figsize=(6.2, 5.2), constrained_layout=True)
    for algorithm in ("P", "B"):
        trace = _read_telemetry(evidence.run_directories[("S12", algorithm, representative_seed)] / "telemetry.csv")
        comparison_data.extend({
            "algorithm": algorithm, "scenario": "S12", "seed": representative_seed,
            "timestamp_s": row["timestamp_s"], "truth_x_m": row["evaluator_truth_x_m"],
            "truth_y_m": row["evaluator_truth_y_m"],
        } for row in trace)
        ax.plot([row["evaluator_truth_x_m"] for row in trace], [row["evaluator_truth_y_m"] for row in trace], color=COLORS[algorithm], label=algorithm)
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[9]}.csv", comparison_data)
    ax.set(title=f"Point vs belief policy trajectory (S12, seed {representative_seed})", xlabel="East (m)", ylabel="North (m)")
    ax.axis("equal"); ax.legend()
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[9], "Point versus belief trajectory", source)
    plt.close(fig)
    artifacts.append({"figure": 10, "source": source, "svg": svg, "png": png})

    by_key = {(row["scenario"], row["algorithm"], row["seed"]): row for row in rows}
    candidate_keys = [(scenario, seed) for scenario in SCENARIOS for seed in seeds]
    counter_scenario, counter_seed = max(candidate_keys, key=lambda item: (
        _numeric(by_key[(item[0], "B", item[1])]["safety_violation"], "safety_violation")
        - _numeric(by_key[(item[0], "BS", item[1])]["safety_violation"], "safety_violation"),
        _numeric(by_key[(item[0], "BS", item[1])]["shield_intervention_rate"], "shield_intervention_rate"),
        -item[1],
    ))
    counter_data: list[dict[str, Any]] = []
    fig, ax = plt.subplots(figsize=(6.2, 5.2), constrained_layout=True)
    for algorithm in ("B", "BS"):
        trace = _read_telemetry(evidence.run_directories[(counter_scenario, algorithm, counter_seed)] / "telemetry.csv")
        counter_data.extend({
            "algorithm": algorithm, "scenario": counter_scenario, "seed": counter_seed,
            "timestamp_s": row["timestamp_s"], "truth_x_m": row["evaluator_truth_x_m"],
            "truth_y_m": row["evaluator_truth_y_m"], "shield_decision": row["shield_decision"],
            "safety_violation": by_key[(counter_scenario, algorithm, counter_seed)]["safety_violation"],
        } for row in trace)
        ax.plot([row["evaluator_truth_x_m"] for row in trace], [row["evaluator_truth_y_m"] for row in trace], color=COLORS[algorithm], label=algorithm)
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[10]}.csv", counter_data)
    difference = int(by_key[(counter_scenario, "B", counter_seed)]["safety_violation"]) - int(by_key[(counter_scenario, "BS", counter_seed)]["safety_violation"])
    ax.set(title=f"Matched B/BS adverse trace ({counter_scenario}, seed {counter_seed}; violation Δ={difference:+d})", xlabel="East (m)", ylabel="North (m)")
    ax.axis("equal"); ax.legend()
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[10], "Belief versus shielded adverse trace", source)
    plt.close(fig)
    artifacts.append({"figure": 11, "source": source, "svg": svg, "png": png})

    texture_rows = [row for row in rows if row["scenario"] in {"S0", "S4", "S12"}]
    texture_data = _aggregate(texture_rows, group_fields=("algorithm", "scenario"), metric="estimator_position_RMSE")
    labels = {"S0": "High", "S4": "Low", "S12": "Featureless*"}
    for row in texture_data:
        row["surface"] = labels[row["scenario"]]
        row["confounded"] = int(row["scenario"] == "S12")
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[11]}.csv", texture_data)
    fig, ax = plt.subplots(figsize=(7.2, 4.4), constrained_layout=True)
    x = range(3); width = 0.19
    for offset, algorithm in enumerate(ALGORITHMS):
        selected = [next(row for row in texture_data if row["algorithm"] == algorithm and row["scenario"] == scenario) for scenario in ("S0", "S4", "S12")]
        ax.bar([value + (offset - 1.5) * width for value in x], [row["mean"] for row in selected], width=width, color=COLORS[algorithm], label=algorithm)
    ax.set_xticks(list(x), ["High (S0)", "Low (S4)", "Featureless* (S12)"])
    ax.set(title="Localization error by surface texture", ylabel="Estimator position RMSE (m)")
    ax.text(0.01, 0.99, "*S12 also includes GNSS denial, degraded flow, and gust", transform=ax.transAxes, va="top", fontsize=8)
    ax.legend(ncol=4)
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[11], "Localization versus surface texture", source)
    plt.close(fig)
    artifacts.append({"figure": 12, "source": source, "svg": svg, "png": png})

    information_rows = list(evidence.information["controls"]) + list(evidence.information["algorithms"])
    information_data = [{
        "series": row.get("strategy", row.get("algorithm")), "seed": row["seed"],
        "route_choice": row["route_choice"], "path_length_m": row["path_length_m"],
        "covariance_after_m2": row["covariance_after_m2"], "terminal_error_m": row["terminal_error_m"],
        "time_in_high_texture_s": row["time_in_high_texture_s"],
    } for row in information_rows]
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[12]}.csv", information_data)
    fig, ax = plt.subplots(figsize=(7.2, 4.8))
    fig.subplots_adjust(left=0.14, right=0.97, bottom=0.18, top=0.86)
    info_colors = {"DIRECT": "#777777", "DETOUR": "#222222", **COLORS}
    for series in ("DIRECT", "DETOUR", *ALGORITHMS):
        selected = [row for row in information_data if row["series"] == series]
        ax.scatter([row["path_length_m"] for row in selected], [row["covariance_after_m2"] for row in selected], label=series, color=info_colors[series], alpha=0.72, s=28)
    ax.set(title="Information-gathering route choice", xlabel="Path length (m)", ylabel="Final covariance trace (m²)")
    ax.legend(ncol=3)
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[12], "Information-gathering route choice", source)
    plt.close(fig)
    artifacts.append({"figure": 13, "source": source, "svg": svg, "png": png})

    wind_rows = [row for row in rows if row["scenario"] in {"S0", "S7", "S8"}]
    wind_data = _aggregate(wind_rows, group_fields=("algorithm", "scenario"), metric="mission_success")
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[13]}.csv", wind_data)
    fig, ax = plt.subplots(figsize=(7.2, 4.4), constrained_layout=True)
    x = range(3); width = 0.19
    for offset, algorithm in enumerate(ALGORITHMS):
        selected = [next(row for row in wind_data if row["algorithm"] == algorithm and row["scenario"] == scenario) for scenario in ("S0", "S7", "S8")]
        ax.bar([value + (offset - 1.5) * width for value in x], [row["mean"] for row in selected], width=width, color=COLORS[algorithm], label=algorithm)
    ax.set_xticks(list(x), ["None (S0)", "Steady (S7)", "Gust (S8)"])
    ax.set(title="Wind robustness", ylabel="Mission success rate", ylim=(0.0, 1.03))
    ax.legend(ncol=4)
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[13], "Wind robustness", source)
    plt.close(fig)
    artifacts.append({"figure": 14, "source": source, "svg": svg, "png": png})

    generalization_rows = [row for row in rows if row["scenario"] in {"S1", "S2", "S3"}]
    generalization_data = _aggregate(generalization_rows, group_fields=("algorithm", "scenario"), metric="terminal_position_error")
    for row in generalization_data:
        row["denial_duration_s"] = scenario_records[row["scenario"]]["denial_duration_s"]
        row["training_support"] = "in-range" if row["denial_duration_s"] <= 6.0 else "unseen"
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[14]}.csv", generalization_data)
    fig, ax = plt.subplots(figsize=(7.2, 4.4), constrained_layout=True)
    ax.axvspan(2.0, 6.0, color="#d9e8f5", alpha=0.55, label="training denial range")
    _line_by_algorithm(ax, generalization_data, "denial_duration_s", "Terminal position error (m)")
    ax.axvline(6.0, color="#555555", linestyle=":", linewidth=1)
    ax.set_title("Generalization beyond the 2–6 s training denial range")
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[14], "Unseen denial generalization", source)
    plt.close(fig)
    artifacts.append({"figure": 15, "source": source, "svg": svg, "png": png})

    tradeoff_path = _aggregate(rows, group_fields=("algorithm", "scenario"), metric="path_length")
    tradeoff_safety = _aggregate(rows, group_fields=("algorithm", "scenario"), metric="safety_violation")
    safety_by_key = {(row["algorithm"], row["scenario"]): row for row in tradeoff_safety}
    tradeoff_data = [{
        "algorithm": row["algorithm"], "scenario": row["scenario"], "path_length_mean_m": row["mean"],
        "safety_violation_rate": safety_by_key[(row["algorithm"], row["scenario"])]["mean"],
        "mission_success_rate": mean(_numeric(item["mission_success"], "mission_success") for item in rows if item["algorithm"] == row["algorithm"] and item["scenario"] == row["scenario"]),
        "n": row["n"],
    } for row in tradeoff_path]
    source = _write_csv(data_directory / f"{FIGURE_FILENAMES[15]}.csv", tradeoff_data)
    fig, ax = plt.subplots(figsize=(7.2, 4.8), constrained_layout=True)
    for algorithm in ALGORITHMS:
        selected = [row for row in tradeoff_data if row["algorithm"] == algorithm]
        ax.scatter([row["path_length_mean_m"] for row in selected], [row["safety_violation_rate"] for row in selected],
                   s=[30.0 + 90.0 * row["mission_success_rate"] for row in selected], color=COLORS[algorithm], label=algorithm, alpha=0.78)
    ax.set_title("Safety–efficiency tradeoff across S0-S13")
    ax.set_ylabel("Safety violation rate")
    ax.set_xlabel("Mean path length (m)", labelpad=10)
    ax.margins(x=0.04)
    ax.legend(ncol=4)
    svg, png = _save_figure(fig, figure_directory / FIGURE_FILENAMES[15], "Safety efficiency tradeoff", source)
    plt.close(fig)
    artifacts.append({"figure": 16, "source": source, "svg": svg, "png": png})
    return artifacts


def _algorithm_table(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    def describe(values: list[float], prefix: str) -> dict[str, float]:
        return {f"{prefix}_{name}": value for name, value in (
            ("mean", mean(values)), ("median", median(values)),
            ("std", stdev(values) if len(values) > 1 else 0.0),
            ("min", min(values)), ("max", max(values)),
        )}
    output = []
    for algorithm in ALGORITHMS:
        selected = [row for row in rows if row["algorithm"] == algorithm]
        record = {
            "algorithm": algorithm, "n": len(selected),
            "mission_success_rate": mean(_numeric(row["mission_success"], "mission_success") for row in selected),
            "safety_violation_rate": mean(_numeric(row["safety_violation"], "safety_violation") for row in selected),
            "terminal_error_mean_m": mean(_numeric(row["terminal_position_error"], "terminal_position_error") for row in selected),
            "estimator_rmse_mean_m": mean(_numeric(row["estimator_position_RMSE"], "estimator_position_RMSE") for row in selected),
            "path_length_mean_m": mean(_numeric(row["path_length"], "path_length") for row in selected),
            "time_mean_s": mean(_numeric(row["time_to_goal"], "time_to_goal") for row in selected),
            "shield_intervention_rate_mean": mean(_numeric(row["shield_intervention_rate"], "shield_intervention_rate") for row in selected),
        }
        record.update(describe([_numeric(row["terminal_position_error"], "terminal_position_error") for row in selected], "terminal_error"))
        record.update(describe([_numeric(row["estimator_position_RMSE"], "estimator_position_RMSE") for row in selected], "estimator_rmse"))
        record.update(describe([_numeric(row["path_length"], "path_length") for row in selected], "path_length"))
        output.append(record)
    return output


def _scenario_table(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    output = []
    for scenario in SCENARIOS:
        selected = [row for row in rows if row["scenario"] == scenario]
        record = {
            "scenario": scenario, "n": len(selected),
            "mission_success_rate": mean(_numeric(row["mission_success"], "mission_success") for row in selected),
            "safety_violation_rate": mean(_numeric(row["safety_violation"], "safety_violation") for row in selected),
            "terminal_error_mean_m": mean(_numeric(row["terminal_position_error"], "terminal_position_error") for row in selected),
            "estimator_rmse_mean_m": mean(_numeric(row["estimator_position_RMSE"], "estimator_position_RMSE") for row in selected),
        }
        for field, prefix in (("terminal_position_error", "terminal_error"), ("estimator_position_RMSE", "estimator_rmse")):
            values = [_numeric(row[field], field) for row in selected]
            record.update({f"{prefix}_{name}": value for name, value in (("mean", mean(values)), ("median", median(values)), ("std", stdev(values) if len(values) > 1 else 0.0), ("min", min(values)), ("max", max(values)))})
        output.append(record)
    return output


def _ablation_table(rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    indexed = {(row["scenario"], row["seed"], row["algorithm"]): row for row in rows}
    output = []
    for baseline, treatment, label in (("P", "B", "belief_minus_point"), ("B", "BS", "shield_minus_belief")):
        for metric in ("mission_success", "safety_violation", "terminal_position_error", "path_length"):
            deltas = [
                _numeric(indexed[(scenario, seed, treatment)][metric], metric)
                - _numeric(indexed[(scenario, seed, baseline)][metric], metric)
                for scenario in SCENARIOS for seed in sorted({row["seed"] for row in rows})
            ]
            center, low, high, count = _mean_ci(deltas)
            output.append({
                "ablation": label, "baseline": baseline, "treatment": treatment,
                "metric": metric, "paired_n": count, "mean_paired_delta": center,
                "ci95_low": low, "ci95_high": high, "median_paired_delta": median(deltas),
            })
    return output


def _hardware_table(evidence: FinalEvidence, rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    professor = evidence.professor_summary
    return [
        {"scope": "S16 clean headless Isaac integration", "metric": "GPU", "value": professor["gpu"], "unit": "model", "claim_boundary": "measured host"},
        {"scope": "S16 clean headless Isaac integration", "metric": "peak GPU memory", "value": professor["peak_gpu_memory_mib"], "unit": "MiB", "claim_boundary": "nvidia-smi whole GPU"},
        {"scope": "S16 clean headless Isaac integration", "metric": "peak GPU utilization", "value": professor["peak_gpu_utilization_percent"], "unit": "%", "claim_boundary": "nvidia-smi sample"},
        {"scope": "S16 clean headless Isaac integration", "metric": "wall time", "value": professor["wall_time_s"], "unit": "s", "claim_boundary": "single run"},
        {"scope": "S0-S13 Kit-free matrix", "metric": "mean simulation FPS", "value": mean(_numeric(row["sim_FPS"], "sim_FPS") for row in rows), "unit": "steps/s", "claim_boundary": "CPU lightweight core"},
        {"scope": "S0-S13 Kit-free matrix", "metric": "median policy/planner latency", "value": median(_numeric(row["inference_latency"], "inference_latency") for row in rows), "unit": "µs", "claim_boundary": "host process timing"},
        {"scope": "S0-S13 Kit-free matrix", "metric": "median shield latency (BS)", "value": median(_numeric(row["shield_latency"], "shield_latency") for row in rows if row["algorithm"] == "BS"), "unit": "µs", "claim_boundary": "host Python; not MCU WCET"},
    ]


def _formal_property_table(repo_root: Path, evidence: FinalEvidence) -> list[dict[str, Any]]:
    config = yaml.safe_load((repo_root / "configs/shield/default.yaml").read_text(encoding="utf-8"))
    descriptions = (
        ("P1_LAND_SEQUENCE", "LAND only in authorized descent and allowed supervisor state", "allowed_land_states"),
        ("P2_HIGH_UNCERTAINTY_SPEED", "limit horizontal speed above covariance threshold", "covariance_high_m2 / safe_horizontal_speed_mps"),
        ("P3_BAD_FLOW_DESCENT", "prohibit descent after sustained low flow", "flow_min_quality / bad_flow_timeout_s"),
        ("P4_CRITICAL_ESTIMATOR_RESPONSE", "bounded fallback response to CRITICAL health", "critical_response_steps"),
        ("P5_FLIGHT_ENVELOPE", "altitude, speed, tilt, yaw, geofence and ground lifecycle", "min/max altitude and speed envelope"),
        ("P6_COLLISION_HORIZON", "swept segment-sphere collision exclusion", "collision_margin_m / lookahead_steps"),
        ("P7_COMMAND_MODE_VALIDITY", "configured finite mode-transition relation", "mode transition table"),
        ("P8_FAILSAFE_REACHABILITY", "finite fallback route from operational states", "fallback_reachable"),
    )
    shielded = evidence.counterexample["shielded"]
    return [{
        "property": identifier,
        "executable_condition": description,
        "configuration": threshold,
        "configured_value": str({key: config.get(key) for key in threshold.replace(" / ", " ").split() if key in config}) or "structural",
        "bounded_evidence": "S14 matched counterexample: 0 residual collision samples" if identifier == "P6_COLLISION_HORIZON" and shielded["collision_steps"] == 0 else "unit/property/equivalence tests",
        "claim_boundary": "finite-state/bounded-lookahead monitor; not a proof of continuous unmodeled dynamics",
    } for identifier, description, threshold in descriptions]


def _sensor_table(repo_root: Path) -> list[dict[str, Any]]:
    config = yaml.safe_load((repo_root / "configs/sensors/default.yaml").read_text(encoding="utf-8"))
    rows = []
    for sensor in ("imu", "optical_flow", "rangefinder", "gnss"):
        values = config[sensor]
        noise = {key: value for key, value in values.items() if "noise" in key or "bias" in key}
        validity = {key: value for key, value in values.items() if key.startswith(("min_", "max_", "degraded_"))}
        rows.append({
            "sensor": sensor,
            "rate_hz": values["rate_hz"],
            "latency_s": values["latency_s"],
            "noise_and_bias": json.dumps(noise, sort_keys=True),
            "validity_and_degradation": json.dumps(validity, sort_keys=True),
            "frame_and_units": "body/SI" if sensor in {"imu", "optical_flow"} else "ENU/SI",
            "claim_boundary": "configured simulation model; not calibrated hardware characterization",
        })
    return rows


def _limitations(evidence: FinalEvidence, algorithm_rows: list[dict[str, Any]]) -> list[dict[str, Any]]:
    success = {row["algorithm"]: row["mission_success_rate"] for row in algorithm_rows}
    limitations = [
        ("L1", "S0-S13 use the Kit-free Phase 8 core, not PhysX or the Bennett world.", "Do not generalize lightweight-core rates to physical flight."),
        ("L2", "P and B each use one trained checkpoint/seed; environment seeds vary, training seeds do not.", "Policy-training uncertainty is not estimated."),
        ("L3", "The S16 clean headless integration is one deterministic single-drone mission; the separate windowed visual gate is blocked.", "It demonstrates integration, not population-level reliability or professional visual/UI acceptance."),
        ("L4", "S12 combines featureless texture, denial, degraded flow, and gust.", "Its texture point is explicitly confounded."),
        ("L5", "The S14 proof obligation is a finite constant-velocity abstraction.", "It is not continuous-dynamics or perception soundness proof."),
        ("L6", "HIL has only mock/UDP transport evidence and embedded timing is host-side.", "No real Saarthi H7 or MCU WCET claim."),
        ("L7", "The Bennett scene uses an OSM boundary with approximate local masses.", "No surveyed digital-twin accuracy claim."),
    ]
    if evidence.professor_summary.get("_provenance_manifest", {}).get("git_dirty") is True:
        limitations.append((
            "L8",
            "The accepted S16 simulator manifest records a dirty worktree.",
            "Treat the run as measured integration evidence, not a clean-commit reproduction; rerun after commit when Kit can write its user directories.",
        ))
    if max(success.values()) == 0.0:
        limitations.append(("L9", "No evaluated algorithm completed an S0-S13 lightweight episode.", "Comparative navigation-success claims are unsupported; report the negative result."))
    return [{"id": identifier, "limitation": statement, "reporting_consequence": consequence} for identifier, statement, consequence in limitations]


def _report(evidence: FinalEvidence, algorithm_rows: list[dict[str, Any]], ablations: list[dict[str, Any]], limitations: list[dict[str, Any]]) -> dict[str, Any]:
    success = {row["algorithm"]: row["mission_success_rate"] for row in algorithm_rows}
    safety = {row["algorithm"]: row["safety_violation_rate"] for row in algorithm_rows}
    shield_delta = next(row for row in ablations if row["ablation"] == "shield_minus_belief" and row["metric"] == "safety_violation")
    belief_delta = next(row for row in ablations if row["ablation"] == "belief_minus_point" and row["metric"] == "terminal_position_error")
    conclusions = [
        f"Observed S0-S13 mission-success rates: " + ", ".join(f"{algorithm}={success[algorithm]:.3f}" for algorithm in ALGORITHMS) + ".",
        f"Observed S0-S13 safety-violation rates: " + ", ".join(f"{algorithm}={safety[algorithm]:.3f}" for algorithm in ALGORITHMS) + ".",
        f"Paired B-P terminal-error delta was {belief_delta['mean_paired_delta']:.6f} m (95% CI {belief_delta['ci95_low']:.6f}, {belief_delta['ci95_high']:.6f}).",
        f"Paired BS-B safety-violation delta was {shield_delta['mean_paired_delta']:.6f} (95% CI {shield_delta['ci95_low']:.6f}, {shield_delta['ci95_high']:.6f}).",
        "The matched S14 finite abstraction prevented its modeled collision; this does not prove continuous-flight safety.",
        "The single S16 Bennett integration run passed all recorded acceptance predicates under the documented approximation boundary.",
    ]
    return {
        "schema_version": 1,
        "status": "COMPLETE_FINAL_EVIDENCE",
        "evidence_tier": "final",
        "evaluation_contract_version": evidence.batch_manifest["evaluation_contract_version"],
        "git_commit": evidence.batch_manifest["git_commit"],
        "paired_seed_count": len(evidence.batch_manifest["seeds"]),
        "s0_s13_trial_count": len(evidence.rows),
        "scenario_coverage": list((*SCENARIOS, "S14", "S15", "S16")),
        "algorithm_summary": algorithm_rows,
        "paired_effects": ablations,
        "s14_counterexample": evidence.counterexample,
        "s15_inspection_metrics": evidence.inspection_report.get("metrics_evaluation_only"),
        "s16_professor_acceptance": evidence.professor_summary["acceptance"],
        "s16_provenance": evidence.professor_summary.get("_provenance_manifest"),
        "conclusions": conclusions,
        "limitations": limitations,
        "input_hashes": evidence.input_hashes,
    }


def generate_publication_outputs(
    evidence: FinalEvidence,
    output_directory: str | Path,
    *,
    repo_root: str | Path,
) -> dict[str, Any]:
    """Generate the 16 figures, seven tables, and an auditable summary."""

    if type(evidence) is not FinalEvidence:
        raise TypeError("evidence must be validated FinalEvidence")
    destination = Path(output_directory)
    if destination.exists():
        raise RuntimeError(f"immutable output directory already exists: {destination}")
    figures = destination / "figures"
    data = destination / "figure_data"
    tables = destination / "tables"
    figures.mkdir(parents=True)
    data.mkdir()
    tables.mkdir()
    rows = list(evidence.rows)
    figure_artifacts = _figure_sources(evidence, data, figures)
    if len(figure_artifacts) != 16:
        raise RuntimeError("publication generator did not produce all 16 figures")

    algorithm_rows = _algorithm_table(rows)
    scenario_rows = _scenario_table(rows)
    ablation_rows = _ablation_table(rows)
    hardware_rows = _hardware_table(evidence, rows)
    formal_rows = _formal_property_table(Path(repo_root), evidence)
    sensor_rows = _sensor_table(Path(repo_root))
    limitation_rows = _limitations(evidence, algorithm_rows)
    table_rows = (
        algorithm_rows, scenario_rows, ablation_rows, hardware_rows,
        formal_rows, sensor_rows, limitation_rows,
    )
    table_paths = [
        _write_csv(tables / filename, content)
        for filename, content in zip(TABLE_FILENAMES, table_rows)
    ]
    report = _report(evidence, algorithm_rows, ablation_rows, limitation_rows)
    report_path = destination / "evaluation_report.json"
    report_path.write_text(json.dumps(report, indent=2, sort_keys=True, allow_nan=False) + "\n", encoding="utf-8")
    output_files = [
        *(item[key] for item in figure_artifacts for key in ("source", "svg", "png")),
        *table_paths,
        report_path,
    ]
    manifest = {
        "schema_version": 1,
        "status": "COMPLETE_FINAL_EVIDENCE",
        "figure_count": len(figure_artifacts),
        "table_count": len(table_paths),
        "source_input_hashes": evidence.input_hashes,
        "generator_source_hash": sha256_file(Path(repo_root) / "src/saarthi/evaluation/publication.py"),
        "outputs": {
            str(path.relative_to(destination)).replace("\\", "/"): sha256_file(path)
            for path in output_files
        },
    }
    manifest_path = destination / "output_manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8")
    return manifest
