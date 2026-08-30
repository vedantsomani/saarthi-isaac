from pathlib import Path

import pytest

from saarthi.experiments import (
    run_trial,
    scenario_denial_intervals,
    scenario_environment_config,
    scenario_registry,
    validate_evidence_selection,
    validate_information_evidence_selection,
)
from saarthi.rl import load_rl_environment_config
from saarthi.rl import normalize_policy_observation


ROOT = Path(__file__).resolve().parents[2]


def test_scenario_realization_changes_only_declared_factors():
    base = load_rl_environment_config(ROOT / "configs" / "rl" / "lightweight_env.yaml")
    registry = {item.scenario_id: item for item in scenario_registry()}
    nominal = scenario_environment_config(base, registry["S0"], seed=101)
    combined = scenario_environment_config(base, registry["S12"], seed=101)
    assert nominal.gnss_denial_probability == 0.0
    assert nominal.wind_force_n == 0.0
    assert combined.gnss_denial_probability == 1.0
    assert combined.flow_dropout_probability == 1.0
    assert combined.wind_force_n > nominal.wind_force_n
    assert combined.seed == nominal.seed == 101


def test_non_lightweight_scenario_requires_integration_runner():
    base = load_rl_environment_config(ROOT / "configs" / "rl" / "lightweight_env.yaml")
    bennett = scenario_registry()[16]
    with pytest.raises(ValueError, match="BENNETT"):
        scenario_environment_config(base, bennett, seed=29)


def test_scenario_denial_intervals_match_declared_profiles():
    registry = {item.scenario_id: item for item in scenario_registry()}
    assert scenario_denial_intervals(registry["S0"], episode_length_s=20.0) == ()
    assert scenario_denial_intervals(
        registry["S2"],
        episode_length_s=20.0,
    ) == ((0.5, 5.5),)
    intermittent = scenario_denial_intervals(
        registry["S11"],
        episode_length_s=20.0,
    )
    assert intermittent == (
        (0.5, 2.5), (3.5, 5.5), (6.5, 8.5), (9.5, 11.5),
    )
    assert sum(end - start for start, end in intermittent) == 8.0


def test_final_evidence_selection_is_strict_and_paired():
    scenarios = tuple(f"S{index}" for index in range(14))
    seeds = tuple(range(29, 59))
    validate_evidence_selection(
        "final",
        algorithms=("C", "P", "B", "BS"),
        scenario_ids=scenarios,
        seeds=seeds,
    )
    with pytest.raises(ValueError, match="30 unique paired"):
        validate_evidence_selection(
            "final",
            algorithms=("C", "P", "B", "BS"),
            scenario_ids=scenarios,
            seeds=(29,) * 30,
        )
    with pytest.raises(ValueError, match="S0 through S13"):
        validate_evidence_selection(
            "final",
            algorithms=("C", "P", "B", "BS"),
            scenario_ids=scenarios[:-1],
            seeds=seeds,
        )


def test_final_information_selection_is_strict_and_paired():
    validate_information_evidence_selection(
        "final", algorithms=("C", "P", "B", "BS"), seeds=tuple(range(30)),
    )
    with pytest.raises(ValueError, match="30 unique paired"):
        validate_information_evidence_selection(
            "final", algorithms=("C", "P", "B", "BS"), seeds=(1,) * 30,
        )


def test_point_policy_projection_uses_exact_point_prefix():
    import torch
    belief_observation = torch.zeros(1, 32)
    normalized = normalize_policy_observation(belief_observation[:, :28], "point", model_input_size=32)
    assert normalized.shape == (1, 32)
    assert torch.equal(normalized[:, 28:], torch.zeros(1, 4))


def test_classical_trial_writes_mandatory_artifacts(tmp_path):
    base = load_rl_environment_config(ROOT / "configs" / "rl" / "lightweight_env.yaml")
    output = tmp_path / "S0_C_seed29"
    metrics = run_trial(
        algorithm="C", scenario=scenario_registry()[0], seed=29,
        base_config=base, output_directory=output,
        git_commit="1" * 40,
    )
    assert metrics["algorithm"] == "C"
    assert metrics["scenario"] == "S0"
    assert metrics["evaluation_contract_version"] == 2
    assert metrics["mission_success"] == 1
    assert metrics["terminal_safety_violation_count"] == 0
    assert metrics["safety_violation_definition"] == "P1-P8 residual property violation step"
    assert metrics["recovery_time"] is None
    assert metrics["recovery_time_censored"] == 0
    assert metrics["time_to_goal_censored"] == int(not metrics["mission_success"])
    assert metrics["state_dwell_times"] == {"NAVIGATE": metrics["time_to_goal"]}
    assert metrics["GPU_memory"] is None
    assert {path.name for path in output.iterdir()} == {
        "manifest.json", "metrics.json", "telemetry.csv", "events.csv", "transitions.csv",
    }
    assert (output / "telemetry.csv").stat().st_size > 100
