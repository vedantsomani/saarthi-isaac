from saarthi.control.modes import ControlMode, validate_mode_transition
def test_mode_safety():
    assert not validate_mode_transition(ControlMode.DISARMED, ControlMode.AUTO)
    assert validate_mode_transition(ControlMode.AUTO, ControlMode.HOLD)
