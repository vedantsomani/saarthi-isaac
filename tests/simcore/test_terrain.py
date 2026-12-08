import math
import pytest

from saarthi.simcore.terrain import HeightField
from saarthi.simcore.world import World


def test_triangle_interpolation_is_not_bilinear():
    t = HeightField(0,0,10,((0,0),(0,10)))
    assert t.height(7,3) == pytest.approx(3)
    assert t.height(3,7) == pytest.approx(3)
    assert t.height(10,10) == 10
    assert t.height(11,10) == 0


def test_slope_contact_normal_and_ray_distances():
    t = HeightField(0,0,10,((0,10),(0,10)))
    world = World("slope",[],terrain=t)
    assert world.raycast_down(5,5,-9,10) == 4
    assert world.raycast((5,2,-5),(0,1,0),10) == pytest.approx(3,abs=.11)
    depth,n = world.sphere_contact((5,5,-5.2),.5)
    assert depth == pytest.approx(.5-.2/math.sqrt(2))
    assert n == pytest.approx((0,-1/math.sqrt(2),-1/math.sqrt(2)))
    assert world.sphere_contact((5,5,-7),.5) is None


def test_ridge_neighbor_is_contacted_before_center_crosses_cell():
    terrain = HeightField(0,0,1,((0,1,0),(0,1,0),(0,1,0)))
    depth,n = terrain.sphere_contact(.9,1,1.1,.3)
    assert depth>0 and n[2]>0


def test_flat_cells_preserve_original_landing_gear_contact():
    world = World("flat",[],terrain=HeightField(0,0,1,((0,0),(0,0))))
    assert world.sphere_contact((.5,.5,-.1),.45) is None


@pytest.mark.parametrize("heights",[((0,),),((0,0),(0,)),((0,0),(0,-1)),((0,0),(0,math.nan))])
def test_invalid_heightfield_rejected(heights):
    with pytest.raises(ValueError):
        HeightField(0,0,1,heights)
