"""CPU scene construction only: no window, graphics context, Kit or flight loop."""
import pytest


def test_navigation_geometry_builds_without_graphics_context():
    core = pytest.importorskip("panda3d.core")
    from saarthi.render.scene import WorldView
    from saarthi.simcore import worlds
    from saarthi.ue.scenery_world import with_scenery
    world = with_scenery(worlds.load("foothills"))
    parent = core.NodePath("asset_build")
    view = WorldView(parent,world,shadows=False)
    low,high = view.root.get_tight_bounds()
    assert high.z>150 and low.x<=-3000 and high.x>=3000
    assert view.root.find_all_matches("**/+GeomNode").get_num_paths()>0
