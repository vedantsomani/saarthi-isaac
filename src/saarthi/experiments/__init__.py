"""Deterministic matched-scenario experiment registry and aggregation."""

from .framework import Scenario, aggregate_results, build_manifest, scenario_registry
from .information import RouteResult, run_information_trial

__all__ = ["RouteResult", "Scenario", "aggregate_results", "build_manifest", "run_information_trial", "scenario_registry"]
