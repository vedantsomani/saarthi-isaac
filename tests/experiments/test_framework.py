from saarthi.experiments import aggregate_results, build_manifest, scenario_registry

def test_registry_is_fixed_and_complete():
    scenarios = scenario_registry()
    assert tuple(item.scenario_id for item in scenarios) == tuple(f"S{i}" for i in range(17))
    assert tuple(item.name for item in scenarios) == (
        "nominal GNSS", "short GNSS outage", "medium GNSS outage", "long GNSS outage",
        "low-texture route", "optical-flow degradation", "optical-flow dropout",
        "steady crosswind", "gust event", "sensor noise", "measurement latency",
        "intermittent GNSS", "combined denial, poor texture, and gust", "GNSS recovery",
        "counterexample", "infrastructure inspection", "Bennett demo",
    )
    assert scenarios[12].surface == "FEATURELESS"
    assert scenarios[16].world == "BENNETT"

def test_manifest_hash_is_deterministic():
    scenarios = scenario_registry()
    first = build_manifest(seeds=(29, 31), algorithms=("C", "P", "B", "BS"), scenarios=scenarios)
    assert first == build_manifest(seeds=(29, 31), algorithms=("C", "P", "B", "BS"), scenarios=scenarios)
    assert first["schema_version"] == 2
    assert len(first["manifest_sha256"]) == 64

def test_aggregation_reports_sample_and_spread():
    result = aggregate_results([{"algorithm": "P", "scenario": "S0", "mission_success": 0}, {"algorithm": "P", "scenario": "S0", "mission_success": 1}])
    assert result[0]["n"] == 2
    assert result[0]["mission_success_mean"] == 0.5
    assert result[0]["mission_success_median"] == 0.5
    assert result[0]["mission_success_min"] == 0
    assert result[0]["mission_success_max"] == 1
    assert result[0]["mission_success_stdev"] > 0
    assert result[0]["mission_success_rate"] == 0.5
    assert result[0]["mission_success_ci95_low"] < 0.5 < result[0]["mission_success_ci95_high"]


def test_aggregation_rejects_non_finite_metrics():
    import pytest
    with pytest.raises(ValueError, match="non-finite"):
        aggregate_results([{"algorithm": "P", "scenario": "S0", "path_length": float("nan")}])
