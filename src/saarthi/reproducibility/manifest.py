"""Immutable, strictly validated run-manifest schema and persistence."""

from __future__ import annotations

import json
import math
import os
import re
import tempfile
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, ClassVar

from .hashing import canonical_json


_HASH_PATTERN = re.compile(r"[0-9a-f]{64}\Z")
_GIT_COMMIT_PATTERN = re.compile(r"(?:[0-9a-f]{40}|[0-9a-f]{64})\Z")
_RUN_ID_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9._-]{0,127}\Z")
_UTC_TIMESTAMP_PATTERN = re.compile(
    r"\d{4}-\d{2}-\d{2}T\d{2}:\d{2}:\d{2}(?:\.\d{1,6})?Z\Z"
)


class ManifestValidationError(ValueError):
    """Raised when run provenance violates the manifest contract."""


def _require_exact_type(value: Any, expected: type, field: str) -> None:
    if type(value) is not expected:
        raise ManifestValidationError(
            f"{field} must be {expected.__name__}, got {type(value).__name__}"
        )


def _require_text(value: Any, field: str, *, max_length: int = 512) -> None:
    _require_exact_type(value, str, field)
    if not value or value != value.strip():
        raise ManifestValidationError(
            f"{field} must be non-empty and have no surrounding whitespace"
        )
    if len(value) > max_length:
        raise ManifestValidationError(
            f"{field} must contain at most {max_length} characters"
        )
    if any(ord(character) < 32 for character in value):
        raise ManifestValidationError(f"{field} must not contain control characters")


def _require_hash(value: Any, field: str, *, optional: bool = False) -> None:
    if optional and value is None:
        return
    _require_exact_type(value, str, field)
    if _HASH_PATTERN.fullmatch(value) is None:
        raise ManifestValidationError(
            f"{field} must be a 64-character lowercase SHA-256 digest"
        )


def _validate_timestamp(value: Any) -> None:
    _require_exact_type(value, str, "timestamp")
    if _UTC_TIMESTAMP_PATTERN.fullmatch(value) is None:
        raise ManifestValidationError(
            "timestamp must be an ISO 8601 UTC timestamp ending in Z"
        )
    try:
        parsed = datetime.fromisoformat(value[:-1] + "+00:00")
    except ValueError as error:
        raise ManifestValidationError("timestamp is not a valid date/time") from error
    if parsed.utcoffset() != timezone.utc.utcoffset(parsed):
        raise ManifestValidationError("timestamp must represent UTC")


def utc_now_timestamp() -> str:
    """Return the current UTC instant in the manifest's canonical format."""

    return datetime.now(timezone.utc).isoformat(timespec="microseconds").replace(
        "+00:00", "Z"
    )


def validate_run_id(value: str) -> str:
    """Validate and return a filesystem-safe manifest run identifier."""

    _require_text(value, "run_id", max_length=128)
    if _RUN_ID_PATTERN.fullmatch(value) is None:
        raise ManifestValidationError(
            "run_id may contain only ASCII letters, digits, '.', '_', and '-' "
            "and must begin with a letter or digit"
        )
    return value


@dataclass(frozen=True, slots=True)
class DenialInterval:
    """A half-open GNSS denial interval measured in seconds from run start."""

    start_s: float
    end_s: float

    def __post_init__(self) -> None:
        for field, value in (("start_s", self.start_s), ("end_s", self.end_s)):
            if type(value) not in (int, float) or type(value) is bool:
                raise ManifestValidationError(f"denial_schedule.{field} must be numeric")
            if not math.isfinite(value):
                raise ManifestValidationError(
                    f"denial_schedule.{field} must be finite"
                )
        if self.start_s < 0.0:
            raise ManifestValidationError("denial_schedule.start_s must be non-negative")
        if self.end_s <= self.start_s:
            raise ManifestValidationError(
                "denial_schedule.end_s must be greater than start_s"
            )

    def to_dict(self) -> dict[str, float]:
        """Return a JSON-compatible representation."""

        return {"start_s": self.start_s, "end_s": self.end_s}

    @classmethod
    def from_dict(cls, data: Any) -> "DenialInterval":
        """Build an interval while rejecting missing or unknown fields."""

        if type(data) is not dict:
            raise ManifestValidationError("denial schedule entries must be objects")
        expected = {"start_s", "end_s"}
        actual = set(data)
        if actual != expected:
            missing = sorted(expected - actual)
            unknown = sorted(actual - expected)
            raise ManifestValidationError(
                f"invalid denial schedule entry; missing={missing}, unknown={unknown}"
            )
        return cls(start_s=data["start_s"], end_s=data["end_s"])


@dataclass(frozen=True, slots=True)
class RunManifest:
    """Complete immutable provenance for one evaluation or training run."""

    SCHEMA_VERSION: ClassVar[int] = 1

    run_id: str
    timestamp: str
    git_commit: str
    git_dirty: bool
    isaac_sim_version: str
    isaac_lab_version: str
    python_version: str
    torch_version: str
    cuda_version: str
    gpu: str
    driver: str
    algorithm: str
    checkpoint_hash: str | None
    scenario: str
    seed: int
    sensor_config_hash: str
    weather_config_hash: str
    shield_config_hash: str
    denial_schedule: tuple[DenialInterval, ...]
    world: str
    success: bool
    failure_reason: str | None = None

    def __post_init__(self) -> None:
        validate_run_id(self.run_id)
        _validate_timestamp(self.timestamp)
        _require_exact_type(self.git_commit, str, "git_commit")
        if _GIT_COMMIT_PATTERN.fullmatch(self.git_commit) is None:
            raise ManifestValidationError(
                "git_commit must be a full lowercase 40- or 64-character commit hash"
            )
        _require_exact_type(self.git_dirty, bool, "git_dirty")

        for field in (
            "isaac_sim_version",
            "isaac_lab_version",
            "python_version",
            "torch_version",
            "cuda_version",
            "gpu",
            "driver",
            "algorithm",
            "scenario",
            "world",
        ):
            _require_text(getattr(self, field), field)

        _require_hash(self.checkpoint_hash, "checkpoint_hash", optional=True)
        _require_hash(self.sensor_config_hash, "sensor_config_hash")
        _require_hash(self.weather_config_hash, "weather_config_hash")
        _require_hash(self.shield_config_hash, "shield_config_hash")

        _require_exact_type(self.seed, int, "seed")
        if not 0 <= self.seed <= (2**64 - 1):
            raise ManifestValidationError("seed must be an unsigned 64-bit integer")

        _require_exact_type(self.denial_schedule, tuple, "denial_schedule")
        previous_end = -math.inf
        for index, interval in enumerate(self.denial_schedule):
            if type(interval) is not DenialInterval:
                raise ManifestValidationError(
                    f"denial_schedule[{index}] must be DenialInterval"
                )
            if interval.start_s < previous_end:
                raise ManifestValidationError(
                    "denial_schedule must be ordered and non-overlapping"
                )
            previous_end = interval.end_s

        _require_exact_type(self.success, bool, "success")
        if self.success:
            if self.failure_reason is not None:
                raise ManifestValidationError(
                    "failure_reason must be null when success is true"
                )
        else:
            _require_text(self.failure_reason, "failure_reason", max_length=2048)

    def to_dict(self) -> dict[str, Any]:
        """Return the canonical JSON-compatible manifest object."""

        return {
            "schema_version": self.SCHEMA_VERSION,
            "run_id": self.run_id,
            "timestamp": self.timestamp,
            "git_commit": self.git_commit,
            "git_dirty": self.git_dirty,
            "isaac_sim_version": self.isaac_sim_version,
            "isaac_lab_version": self.isaac_lab_version,
            "python_version": self.python_version,
            "torch_version": self.torch_version,
            "cuda_version": self.cuda_version,
            "gpu": self.gpu,
            "driver": self.driver,
            "algorithm": self.algorithm,
            "checkpoint_hash": self.checkpoint_hash,
            "scenario": self.scenario,
            "seed": self.seed,
            "sensor_config_hash": self.sensor_config_hash,
            "weather_config_hash": self.weather_config_hash,
            "shield_config_hash": self.shield_config_hash,
            "denial_schedule": [
                interval.to_dict() for interval in self.denial_schedule
            ],
            "world": self.world,
            "success": self.success,
            "failure_reason": self.failure_reason,
        }

    @classmethod
    def from_dict(cls, data: Any) -> "RunManifest":
        """Deserialize a manifest with exact schema and type validation."""

        if type(data) is not dict:
            raise ManifestValidationError("manifest root must be an object")
        expected = {
            "schema_version",
            "run_id",
            "timestamp",
            "git_commit",
            "git_dirty",
            "isaac_sim_version",
            "isaac_lab_version",
            "python_version",
            "torch_version",
            "cuda_version",
            "gpu",
            "driver",
            "algorithm",
            "checkpoint_hash",
            "scenario",
            "seed",
            "sensor_config_hash",
            "weather_config_hash",
            "shield_config_hash",
            "denial_schedule",
            "world",
            "success",
            "failure_reason",
        }
        actual = set(data)
        if actual != expected:
            missing = sorted(expected - actual)
            unknown = sorted(actual - expected)
            raise ManifestValidationError(
                f"invalid manifest fields; missing={missing}, unknown={unknown}"
            )
        _require_exact_type(data["schema_version"], int, "schema_version")
        if data["schema_version"] != cls.SCHEMA_VERSION:
            raise ManifestValidationError(
                f"unsupported schema_version {data['schema_version']!r}"
            )
        if type(data["denial_schedule"]) is not list:
            raise ManifestValidationError("denial_schedule must be an array")
        intervals = tuple(
            DenialInterval.from_dict(interval) for interval in data["denial_schedule"]
        )
        arguments = {key: value for key, value in data.items() if key != "schema_version"}
        arguments["denial_schedule"] = intervals
        return cls(**arguments)


def _reject_json_constant(value: str) -> None:
    raise ManifestValidationError(f"non-finite JSON number {value!r} is forbidden")


def _strict_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, value in pairs:
        if key in result:
            raise ManifestValidationError(f"duplicate JSON key {key!r}")
        result[key] = value
    return result


def load_manifest(path: str | Path) -> RunManifest:
    """Read and strictly validate a UTF-8 JSON manifest from *path*."""

    source = Path(path)
    try:
        with source.open("r", encoding="utf-8") as stream:
            data = json.load(
                stream,
                object_pairs_hook=_strict_object,
                parse_constant=_reject_json_constant,
            )
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ManifestValidationError(f"invalid manifest JSON: {error}") from error
    return RunManifest.from_dict(data)


def write_manifest(manifest: RunManifest, output_directory: str | Path) -> Path:
    """Atomically write ``manifest.json`` inside *output_directory*.

    The temporary file is created in the destination directory, flushed and
    synced, then installed with ``os.replace``. Thus readers observe either the
    old complete manifest or the new complete manifest, never a partial file.
    """

    if type(manifest) is not RunManifest:
        raise TypeError("manifest must be a RunManifest")
    directory = Path(output_directory)
    if directory.exists() and not directory.is_dir():
        raise NotADirectoryError(directory)
    directory.mkdir(parents=True, exist_ok=True)
    destination = directory / "manifest.json"
    temporary_path: Path | None = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w",
            encoding="utf-8",
            newline="\n",
            prefix=".manifest.",
            suffix=".tmp",
            dir=directory,
            delete=False,
        ) as temporary:
            temporary_path = Path(temporary.name)
            temporary.write(canonical_json(manifest.to_dict()))
            temporary.write("\n")
            temporary.flush()
            os.fsync(temporary.fileno())
        os.replace(temporary_path, destination)
    except BaseException:
        if temporary_path is not None:
            try:
                temporary_path.unlink(missing_ok=True)
            except OSError:
                pass
        raise
    return destination
