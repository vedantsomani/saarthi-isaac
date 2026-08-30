"""Deterministic matched-scenario experiment registry and aggregation."""

from .framework import Scenario, aggregate_results, build_manifest, scenario_registry
from .information import (
    AlgorithmRouteResult,
    RouteResult,
    run_information_algorithm_trial,
    run_information_trial,
    validate_information_evidence_selection,
)
from .runner import (
    run_trial,
    scenario_denial_intervals,
    scenario_environment_config,
    validate_evidence_selection,
)
from .plots import generate_core_figures, grouped_bar_svg, load_numeric_rows

__all__ = [
    "AlgorithmRouteResult", "RouteResult", "Scenario", "aggregate_results", "build_manifest",
    "generate_core_figures", "grouped_bar_svg", "load_numeric_rows",
    "run_information_algorithm_trial", "run_information_trial", "run_trial",
    "scenario_denial_intervals", "scenario_environment_config",
    "scenario_registry", "validate_evidence_selection",
    "validate_information_evidence_selection",
]
