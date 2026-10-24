import importlib.util
from pathlib import Path

spec=importlib.util.spec_from_file_location("factory_loop",Path(__file__).parents[1]/"scripts/run_factory_loop.py")
loop=importlib.util.module_from_spec(spec); spec.loader.exec_module(loop)


def test_loop_requires_real_success_and_matching_fresh_run():
    summary={"run_id":"run_1","mission_success":True,"final_state":"COMPLETE",
             "collision_count":0,"waypoint_success_rate":1,"obstacle_transition_observed":True,
             "avoidance_count":1}
    assert loop.accepted(summary,"run_1")
    assert not loop.accepted(summary,"different_run")
    for key,value in (("mission_success",False),("final_state","FAILSAFE"),("collision_count",1),
                      ("waypoint_success_rate",.67),("obstacle_transition_observed",False)):
        assert not loop.accepted({**summary,key:value},"run_1")
    assert not loop.accepted({},"run_1")
