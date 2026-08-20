from __future__ import annotations

from dataclasses import FrozenInstanceError

import pytest

from saarthi.navigation import ClassicalPlannerConfig, load_classical_planner_config


def test_repository_config_loads_and_is_immutable() -> None:
    config = load_classical_planner_config("configs/navigation/classical.yaml")
    assert config == ClassicalPlannerConfig()
    with pytest.raises(FrozenInstanceError):
        config.max_horizontal_speed_mps = 4.0  # type: ignore[misc]


@pytest.mark.parametrize(
    "mapping",
    (
        {"unknown": 1.0},
        {"candidate_heading_offsets_rad": ()},
        {"candidate_speed_scales": (True,)},
        {"candidate_heading_offsets_rad": (0.0,) * 65},
        {"max_obstacles": True},
        {"max_localization_regions": 129},
        {"weight_path": 10**400},
        {"planning_horizon_s": 1e308, "max_horizontal_speed_mps": 1e308},
        {
            "planning_horizon_s": 2.0,
            "flow_uncertainty_reduction_m2_per_s": 1e308,
            "candidate_heading_offsets_rad": (0.0,),
            "candidate_speed_scales": (1.0,),
        },
    ),
)
def test_strict_finite_and_representability_validation(mapping: dict) -> None:
    with pytest.raises(ValueError):
        ClassicalPlannerConfig.from_mapping(mapping)


def test_loader_rejects_duplicate_keys_and_non_mapping(tmp_path) -> None:
    duplicate = tmp_path / "duplicate.yaml"
    duplicate.write_text("weight_path: 1.0\nweight_path: 2.0\n", encoding="utf-8")
    with pytest.raises(ValueError, match="duplicate"):
        load_classical_planner_config(duplicate)
    sequence = tmp_path / "sequence.yaml"
    sequence.write_text("- 1\n- 2\n", encoding="utf-8")
    with pytest.raises(ValueError, match="mapping"):
        load_classical_planner_config(sequence)
