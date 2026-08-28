"""Deterministic matched-scenario experiment registry and aggregation."""

from .framework import Scenario, aggregate_results, build_manifest, scenario_registry
from .information import RouteResult, run_information_trial
from .runner import run_trial, scenario_environment_config

__all__ = [
    "RouteResult", "Scenario", "aggregate_results", "build_manifest",
    "run_information_trial", "run_trial", "scenario_environment_config",
    "scenario_registry",
]
