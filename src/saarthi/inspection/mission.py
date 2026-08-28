from __future__ import annotations
from dataclasses import dataclass
@dataclass(frozen=True, slots=True)
class InspectionFinding:
    target_id: str
    detected: bool
    geotag_error_m: float
def inspect_targets(targets: tuple[str, ...], *, detections: tuple[str, ...], geotag_error_m: float = 0.0) -> tuple[InspectionFinding, ...]:
    if geotag_error_m < 0: raise ValueError("geotag_error_m must be non-negative")
    return tuple(InspectionFinding(t, t in detections, geotag_error_m) for t in targets)
