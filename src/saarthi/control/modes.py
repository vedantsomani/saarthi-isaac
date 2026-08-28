from __future__ import annotations
from enum import Enum
from dataclasses import dataclass
class ControlMode(str, Enum):
    DISARMED="DISARMED"; MANUAL="MANUAL"; HOLD="HOLD"; AUTO="AUTO"; RTL="RTL"; LAND="LAND"
@dataclass(frozen=True, slots=True)
class ModeCommand:
    mode: ControlMode
    source: str = "operator"
def validate_mode_transition(current: ControlMode, requested: ControlMode) -> bool:
    if current is ControlMode.DISARMED: return requested in {ControlMode.DISARMED, ControlMode.MANUAL}
    if current is ControlMode.AUTO: return requested in {ControlMode.AUTO, ControlMode.HOLD, ControlMode.RTL, ControlMode.LAND}
    return True
