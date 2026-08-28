from saarthi.experiments import aggregate_results, build_manifest, scenario_registry

def test_registry_is_fixed_and_complete():
    scenarios = scenario_registry()
    assert tuple(item.scenario_id for item in scenarios) == tuple(f"S{i}" for i in range(17))

def test_manifest_hash_is_deterministic():
    scenarios = scenario_registry()
    assert build_manifest(seed=29, algorithms=("C", "P", "B", "BS"), scenarios=scenarios) == build_manifest(seed=29, algorithms=("C", "P", "B", "BS"), scenarios=scenarios)

def test_aggregation_reports_sample_and_spread():
    result = aggregate_results([{"algorithm": "P", "scenario": "S0", "success": 0}, {"algorithm": "P", "scenario": "S0", "success": 1}])
    assert result[0]["n"] == 2
    assert result[0]["success_mean"] == 0.5
    assert result[0]["success_stdev"] > 0
