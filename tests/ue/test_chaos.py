"""No Unreal/Kit needed: physics ownership, dimensions and feedback rejection."""
import copy
import math

import pytest

from saarthi.simcore.environment import Environment, EnvironmentConfig, RHO0
from saarthi.simcore.vehicle import AircraftParams, G
from saarthi.ue.chaos import ChaosVehicle, axial_to_ue
from saarthi.ue.export import manifest
from saarthi.ue.scenery import details, leaf_triangles
from saarthi.simcore import worlds


def vehicle():
    return ChaosVehicle(AircraftParams.load(), Environment(EnvironmentConfig(), seed=1), position_ned=(0,0,-10))


def packet(seq=1, t=1., **kw):
    return dict(seq=seq, time_s=t, pos_cm=[100.,200.,1000.], vel_cm_s=[0.,0.,0.],
                q_wxyz=[1.,0.,0.,0.], omega_world_rad_s=[0.,0.,0.], **kw)


def test_only_feedback_moves_the_vehicle():
    v = vehicle()
    v.accept_feedback(packet())
    before = copy.deepcopy(v.s)
    for _ in range(100):
        v.step([.8]*4, True, .001)
    assert v.s == before
    assert sum(v.thrust) > 0
    assert v.force_ned[2] < 0


def test_gravity_is_not_sent_twice_and_hover_uses_newtons_times_100():
    v = vehicle()
    v.step([0.]*4, False, .001)
    assert v.physics_command(1,False)["force"] == pytest.approx([0.,0.,0.],abs=1e-8)
    # Compensate the site's air density; ground effect is negligible at 10 m.
    rho = v.env.air(v.s.pos[2])[2]
    hover = v.p.hover_omega*math.sqrt(RHO0/rho)
    v.rotor_omega = [hover]*4
    v._rotor_start = v._rotor_target = [hover]*4
    _,acc,_,_ = v._derivative(v.s.pos,v.s.vel,v.s.q,v.s.omega)
    thrust = v.p.mass*(G-acc[2])
    assert thrust == pytest.approx(v.p.mass*G, rel=.003)
    v.force_ned = (0,0,-thrust)
    assert v.physics_command(1,False)["force"][2] == pytest.approx(thrust*100)


def test_axial_vectors_use_reflection_parity_and_torque_scale():
    assert axial_to_ue((1,2,3),10000) == (-10000,-20000,30000)
    v = vehicle()
    p = packet()
    p["omega_world_rad_s"] = [-1.,-2.,3.]
    assert v.accept_feedback(p)
    assert v.s.omega == pytest.approx((1,2,3))
    v.torque_body = (1,2,3)
    assert v.physics_command(1,False)["torque"] == [-10000,-20000,30000]


def test_accelerometer_uses_measured_acceleration_not_commanded_thrust():
    v=vehicle()
    assert v.accept_feedback(packet())
    p=packet(2,1.1)
    p["vel_cm_s"]=[100.,0.,0.]
    assert v.accept_feedback(p)
    assert v.specific_force_body == pytest.approx((10,0,-G))


@pytest.mark.parametrize("field,value", [("pos_cm",[math.nan,0,0]),("q_wxyz",[0,0,0,0]),
                                        ("time_s",math.inf),("vel_cm_s",[1,2])])
def test_invalid_feedback_cannot_poison_state(field,value):
    v=vehicle()
    v.accept_feedback(packet())
    before=copy.deepcopy(v.s)
    p=packet(2,2.)
    p[field]=value
    assert not v.accept_feedback(p)
    assert v.s == before


def test_duplicate_and_reordered_feedback_is_ignored():
    v=vehicle()
    assert v.accept_feedback(packet(4,2.))
    assert not v.accept_feedback(packet(3,3.))
    assert not v.accept_feedback(packet(5,1.))
    assert v.feedback_seq == 4


def test_airborne_feedback_updates_the_safety_stage_ground_flag():
    v=vehicle()
    assert v.accept_feedback(packet(1,1.,on_ground=True))
    assert v.on_ground
    assert v.accept_feedback(packet(2,2.,on_ground=False))
    assert not v.on_ground
    assert math.isnan(v.contact_force)


@pytest.mark.parametrize("world",["bennett","test_range","coastal","indoor"])
def test_scene_details_are_deterministic_and_bounded(world):
    m=manifest(worlds.load(world))
    a=details(m)
    assert a == details(m)
    assert len(a["boxes"]) < 50000
    assert all(min(b["size"]) > 0 for b in a["boxes"])
    assert all(b["kind"] in a["palette"] for b in a["boxes"])


def test_coastal_launch_area_is_clear_and_palms_have_leaf_geometry():
    world=worlds.coastal()
    assert world.sphere_contact((-120,8,-1),1) is None
    for palm in (False,True):
        leaves=leaf_triangles(palm)
        assert leaves == leaf_triangles(palm)
        assert len(leaves) > 300
        assert all(math.isfinite(x) for tri in leaves for p in tri for x in p)
