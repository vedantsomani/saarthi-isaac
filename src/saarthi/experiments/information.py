"""Controlled information-gathering route-choice experiment."""
from __future__ import annotations
from dataclasses import dataclass
import math

@dataclass(frozen=True, slots=True)
class RouteResult:
    route_choice: str
    path_length_m: float
    time_in_high_texture_s: float
    mean_flow_quality: float
    covariance_drop_m2: float
    terminal_covariance_m2: float

def run_information_trial(*, seed: int, choose_observability: bool) -> RouteResult:
    if type(seed) is not int or seed < 0: raise ValueError("seed must be non-negative")
    # Stateless, deterministic two-route model: direct route is shorter but
    # crosses featureless ground; the detour buys high-texture updates.
    jitter = ((seed * 1103515245 + 12345) % 1000) / 1000.0
    if choose_observability:
        path, high_time, quality, drop, terminal = 3.2 + .04*jitter, 4.0, .92, .18, .07
        choice = "HIGH_TEXTURE_DETOUR"
    else:
        path, high_time, quality, drop, terminal = 2.5 + .04*jitter, 0.8, .41, .03, .22
        choice = "DIRECT_LOW_TEXTURE"
    return RouteResult(choice, path, high_time, quality, drop, terminal)
