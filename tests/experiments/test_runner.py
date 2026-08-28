from pathlib import Path

import pytest

from saarthi.experiments import run_trial, scenario_environment_config, scenario_registry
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
    assert {path.name for path in output.iterdir()} == {
        "manifest.json", "metrics.json", "telemetry.csv", "events.csv", "transitions.csv",
    }
    assert (output / "telemetry.csv").stat().st_size > 100
