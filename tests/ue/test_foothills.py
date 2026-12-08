import pytest

from saarthi.simcore import worlds
from saarthi.simcore.foothills import START_NED
from saarthi.simcore.gnss import GnssConfig, GnssReceiver
from saarthi.ue.export import manifest
from saarthi.ue.local_scenario import scenario_from_zones
from saarthi.ue.scenery_world import with_scenery


def test_world_repeatable_shared_terrain_and_clear_launch():
    a,b = worlds.load("foothills"),worlds.load("foothills")
    assert manifest(a) == manifest(b)
    detailed = with_scenery(a)
    assert detailed.terrain is a.terrain
    n,e,d = START_NED
    assert detailed.surface_height(e,n) == 0
    assert detailed.sphere_contact((n,e,d-.5),.5) is None
    assert max(max(row) for row in a.terrain.heights)>150
    assert all(h==0 for h in a.terrain.heights[0]+a.terrain.heights[-1])
    assert all(row[0]==row[-1]==0 for row in a.terrain.heights)


def test_native_zone_export_uses_launch_offset_and_true_metres():
    cfg = GnssConfig.from_dict(scenario_from_zones([
        {"name":"village","location_cm":[-4500,0,1200],"scale":[60,60,60]}]))
    assert cfg.denied[0].radius_m == 30
    assert not cfg.denied[0].contains(cfg.origin)
    local = GnssReceiver(cfg,origin_ned=START_NED)
    point = local.frame.ned_to_geo(65,0,-12)
    assert cfg.denied[0].contains(point)


@pytest.mark.parametrize("scale",[[1,2,1],[0,0,0],[-1,-1,-1],[float("nan")]*3])
def test_invalid_native_region_scale_rejected(scale):
    with pytest.raises(ValueError):
        scenario_from_zones([{"name":"zone","location_cm":[0,0,0],"scale":scale}])


def test_duplicate_region_names_rejected():
    zone = {"name":"zone","location_cm":[0,0,0],"scale":[1,1,1]}
    with pytest.raises(ValueError):
        scenario_from_zones([zone,zone])
