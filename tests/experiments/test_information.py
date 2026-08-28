from saarthi.experiments import run_information_algorithm_trial, run_information_trial

def test_observability_route_buys_information_at_path_cost():
    direct = run_information_trial(seed=29, choose_observability=False)
    detour = run_information_trial(seed=29, choose_observability=True)
    assert detour.path_length_m > direct.path_length_m
    assert detour.time_in_high_texture_s > direct.time_in_high_texture_s
    assert detour.covariance_drop_m2 > direct.covariance_drop_m2
    assert detour.covariance_after_m2 < direct.covariance_after_m2
    assert detour.path_length_penalty_m > direct.path_length_penalty_m
    assert direct.route_choice == "DIRECT_LOW_TEXTURE"
    assert detour.route_choice == "HIGH_TEXTURE_DETOUR"
    assert direct.mission_success and detour.mission_success


def test_information_trial_is_seed_reproducible():
    assert run_information_trial(seed=103, choose_observability=True) == run_information_trial(seed=103, choose_observability=True)


def test_classical_algorithm_trial_is_measured_and_reproducible():
    first = run_information_algorithm_trial(algorithm="C", seed=29)
    second = run_information_algorithm_trial(algorithm="C", seed=29)
    assert first == second
    assert first.algorithm == "C" and first.route.elapsed_s > 0
    assert first.route.route_choice in {"DIRECT_LOW_TEXTURE", "HIGH_TEXTURE_DETOUR"}
