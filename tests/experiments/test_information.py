from saarthi.experiments import run_information_trial

def test_observability_route_buys_information_at_path_cost():
    direct = run_information_trial(seed=29, choose_observability=False)
    detour = run_information_trial(seed=29, choose_observability=True)
    assert detour.path_length_m > direct.path_length_m
    assert detour.time_in_high_texture_s > direct.time_in_high_texture_s
    assert detour.covariance_drop_m2 > direct.covariance_drop_m2
    assert detour.terminal_covariance_m2 < direct.terminal_covariance_m2
