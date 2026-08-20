"""Measurement-boundary GNSS fault injector with auditable deterministic decisions."""

from __future__ import annotations

from dataclasses import dataclass
from math import copysign, isfinite
from random import Random
from sys import float_info

from saarthi.sensors.models import GnssSample, GnssState

from .config import FaultConfig, MAX_SEED, _finite
from .plan import FaultPlan, RealizedInterval, compile_fault_plan


@dataclass(frozen=True, slots=True)
class InjectionDecision:
    timestamp_s: float
    input_state: GnssState
    requested_state: GnssState
    output_state: GnssState
    source: str | None
    source_valid: bool
    output_valid: bool
    recovered: bool
    reason: str

    def __post_init__(self) -> None:
        object.__setattr__(
            self,
            "timestamp_s",
            _finite(self.timestamp_s, "timestamp_s"),
        )
        if (
            type(self.input_state) is not GnssState
            or type(self.requested_state) is not GnssState
            or type(self.output_state) is not GnssState
        ):
            raise ValueError("decision states must be GnssState")
        if self.source is not None and (
            type(self.source) is not str
            or not self.source.strip()
            or self.source != self.source.strip()
            or len(self.source) > 128
        ):
            raise ValueError("decision source must be string or none")
        if (
            type(self.source_valid) is not bool
            or type(self.output_valid) is not bool
            or type(self.recovered) is not bool
            or type(self.reason) is not str
            or not self.reason.strip()
            or self.reason != self.reason.strip()
            or len(self.reason) > 128
        ):
            raise ValueError("decision fields have invalid types")

    def to_dict(self) -> dict[str, float | str | bool | None]:
        return {
            "timestamp_s": self.timestamp_s,
            "input_state": self.input_state.value,
            "requested_state": self.requested_state.value,
            "output_state": self.output_state.value,
            "source": self.source,
            "source_valid": self.source_valid,
            "output_valid": self.output_valid,
            "recovered": self.recovered,
            "reason": self.reason,
        }


class GnssFaultInjector:
    """Applies a plan only to ``GnssSample`` objects, never to simulator truth."""

    def __init__(
        self,
        config: FaultConfig,
        *,
        seed: int | None = None,
        plan: FaultPlan | None = None,
    ) -> None:
        if type(config) is not FaultConfig:
            raise TypeError("config must be FaultConfig")
        if plan is not None and type(plan) is not FaultPlan:
            raise TypeError("plan must be FaultPlan")
        if plan is not None and plan.horizon_s != config.horizon_s:
            raise ValueError("plan horizon must match config horizon")
        if plan is not None and plan.config_hash != config.hash:
            raise ValueError("plan config hash must match the fault configuration")
        if plan is not None and plan != compile_fault_plan(config, seed=plan.seed):
            raise ValueError("replay plan does not match its configuration and seed")
        self.config = config
        if plan is not None and seed is not None and seed != plan.seed:
            raise ValueError("explicit plan seed must match injector seed")
        self._seed = (
            plan.seed
            if plan is not None and seed is None
            else (config.seed if seed is None else self._validated_seed(seed))
        )
        self.plan = plan if plan is not None else compile_fault_plan(config, seed=self._seed)
        self._explicit_plan = plan is not None
        self._rng = Random(self._seed + 0x474E5353)
        self._previous_effective_usable = True
        self._last_timestamp: float | None = None
        self._decisions: list[InjectionDecision] = []

    @staticmethod
    def _validated_seed(seed: int) -> int:
        if type(seed) is not int or isinstance(seed, bool) or not 0 <= seed <= MAX_SEED:
            raise ValueError("seed must be an unsigned 64-bit integer")
        return seed

    @property
    def seed(self) -> int:
        return self._seed

    @property
    def decisions(self) -> tuple[InjectionDecision, ...]:
        """Immutable snapshot of completed injection decisions."""
        return tuple(self._decisions)

    def reset(self, seed: int | None = None) -> None:
        """Clear state; ``None`` preserves an explicit replay plan, while a seed recompiles."""
        if seed is not None:
            self._seed = self._validated_seed(seed)
            self.plan = compile_fault_plan(self.config, seed=self._seed)
            self._explicit_plan = False
        elif not self._explicit_plan:
            self.plan = compile_fault_plan(self.config, seed=self._seed)
        self._rng = Random(self._seed + 0x474E5353)
        self._previous_effective_usable = True
        self._last_timestamp = None
        self._decisions.clear()

    def _draw_degraded_noise(self) -> tuple[float, float, float, float, float, float]:
        # Always consume the same six values. Plan changes cannot shift later samples.
        noise = self.config.degraded_noise

        def draw(sigma: float) -> float:
            value = self._rng.gauss(0.0, sigma)
            return value if isfinite(value) else copysign(float_info.max, value)
        return (
            draw(noise.position_sigma_m),
            draw(noise.position_sigma_m),
            draw(noise.position_sigma_m),
            draw(noise.velocity_sigma_mps),
            draw(noise.velocity_sigma_mps),
            draw(noise.velocity_sigma_mps),
        )

    @staticmethod
    def _finite_add(value: float, delta: float) -> float:
        result = value + delta
        return result if isfinite(result) else copysign(float_info.max, delta if delta else value)

    def inject(self, sample: GnssSample) -> GnssSample:
        """Inject at a sensor measurement boundary; ``SensorTruth`` is intentionally rejected."""
        if type(sample) is not GnssSample:
            raise TypeError("GnssFaultInjector only accepts GnssSample measurement objects")
        self.plan._timestamp(sample.timestamp_s)
        if self._last_timestamp is not None and sample.timestamp_s < self._last_timestamp:
            raise ValueError("GNSS samples must be injected in non-decreasing timestamp order")
        draws = self._draw_degraded_noise()
        selected: RealizedInterval | None = self.plan.interval_at(sample.timestamp_s)
        requested = GnssState.AVAILABLE if selected is None else selected.state
        source = None if selected is None else selected.source
        if sample.state is GnssState.DENIED:
            result, reason = sample, "source_invalid_preserved"
        elif requested is GnssState.DENIED:
            result, reason = GnssSample(sample.timestamp_s, None, None, GnssState.DENIED, False, 0.0), "fault_denied"
        elif sample.state is GnssState.RECOVERING:
            result, reason = sample, "source_recovering_preserved"
        elif requested is GnssState.RECOVERING:
            result = GnssSample(
                sample.timestamp_s,
                None,
                None,
                GnssState.RECOVERING,
                False,
                0.0,
            )
            reason = "fault_recovering"
        elif not sample.valid:
            result, reason = sample, "source_invalid_preserved"
        elif requested is GnssState.DEGRADED:
            position = tuple(
                self._finite_add(value, delta)
                for value, delta in zip(
                    sample.position_enu_m,
                    draws[:3],
                    strict=True,
                )
            )
            velocity = tuple(
                self._finite_add(value, delta)
                for value, delta in zip(
                    sample.velocity_enu_mps,
                    draws[3:],
                    strict=True,
                )
            )
            quality = min(
                1.0,
                max(
                    0.0,
                    sample.quality
                    * self.config.degraded_noise.quality_scale,
                ),
            )
            result = GnssSample(
                sample.timestamp_s,
                position,
                velocity,
                GnssState.DEGRADED,
                True,
                quality,
            )
            reason = "fault_degraded"
        else:
            result, reason = sample, "available_passthrough"
        effective_usable = result.valid and result.state in (
            GnssState.AVAILABLE,
            GnssState.DEGRADED,
        )
        recovered = not self._previous_effective_usable and effective_usable
        decision = InjectionDecision(
            sample.timestamp_s,
            sample.state,
            requested,
            result.state,
            source,
            sample.valid,
            result.valid,
            recovered,
            reason,
        )
        # All output construction completed above: an exception cannot partially advance audit state.
        self._previous_effective_usable = effective_usable
        self._last_timestamp = sample.timestamp_s
        self._decisions.append(decision)
        return result

    def drain_decisions(self) -> tuple[InjectionDecision, ...]:
        result = tuple(self._decisions)
        self._decisions.clear()
        return result
