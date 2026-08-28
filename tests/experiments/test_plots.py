from pathlib import Path
from saarthi.experiments import generate_core_figures, grouped_bar_svg

def test_svg_is_derived_from_grouped_real_values():
    rows=[{"algorithm":"P","scenario":"S0","mission_success":0.0},{"algorithm":"P","scenario":"S0","mission_success":1.0}]
    svg=grouped_bar_svg(rows,"mission_success","Title","Rate")
    assert "S0 P: 0.5" in svg and "Source metric: mission_success" in svg

def test_core_figure_generation(tmp_path):
    source=tmp_path/"runs.csv"
    source.write_text("algorithm,scenario,mission_success,terminal_position_error,estimator_position_RMSE,safety_violation_rate,path_length,time_to_goal,shield_intervention_rate\nP,S0,0,1.0,.1,1,2,3,0\n",encoding="utf-8")
    paths=generate_core_figures(source,tmp_path/"figures")
    assert len(paths)==7 and all(path.stat().st_size>500 for path in paths)
