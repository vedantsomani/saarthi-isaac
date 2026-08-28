"""Deterministic matched-scenario experiment registry and aggregation."""

from .framework import Scenario, aggregate_results, build_manifest, scenario_registry

__all__ = ["Scenario", "aggregate_results", "build_manifest", "scenario_registry"]
