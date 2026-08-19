from __future__ import annotations

import hashlib
import json
from dataclasses import FrozenInstanceError

import pytest

from saarthi.reproducibility import (
    DenialInterval,
    ManifestValidationError,
    RunManifest,
    canonical_json,
    canonical_json_bytes,
    hash_checkpoint,
    hash_config,
    load_manifest,
    sha256_file,
    utc_now_timestamp,
    validate_run_id,
    validate_json_value,
    write_manifest,
)
from saarthi.reproducibility import manifest as manifest_module


HASH_A = "a" * 64
HASH_B = "b" * 64
HASH_C = "c" * 64
COMMIT = "1" * 40


def valid_manifest(**overrides: object) -> RunManifest:
    values: dict[str, object] = {
        "run_id": "denial-eval_seed-7",
        "timestamp": "2026-08-20T12:34:56.123456Z",
        "git_commit": COMMIT,
        "git_dirty": False,
        "isaac_sim_version": "6.0.1-rc",
        "isaac_lab_version": "2.3.2",
        "python_version": "3.12.10",
        "torch_version": "2.10.0+cu128",
        "cuda_version": "12.8",
        "gpu": "NVIDIA RTX 5070 Laptop GPU",
        "driver": "580.97",
        "algorithm": "classical_uncertainty_aware",
        "checkpoint_hash": None,
        "scenario": "nominal_denial_20s",
        "seed": 7,
        "sensor_config_hash": HASH_A,
        "weather_config_hash": HASH_B,
        "shield_config_hash": HASH_C,
        "denial_schedule": (DenialInterval(10.0, 30.0),),
        "world": "bennett_local_v1",
        "success": True,
        "failure_reason": None,
    }
    values.update(overrides)
    return RunManifest(**values)  # type: ignore[arg-type]


def test_canonical_json_is_order_independent_for_objects_and_utf8() -> None:
    first = {"z": [3, 2, 1], "name": "PRAHARI", "nested": {"β": 2, "a": 1}}
    second = {"nested": {"a": 1, "β": 2}, "name": "PRAHARI", "z": [3, 2, 1]}

    assert canonical_json(first) == canonical_json(second)
    assert canonical_json(first) == (
        '{"name":"PRAHARI","nested":{"a":1,"β":2},"z":[3,2,1]}'
    )
    assert canonical_json_bytes(first) == canonical_json(first).encode("utf-8")
    assert hash_config(first) == hash_config(second)
    assert hash_config({"values": [1, 2]}) != hash_config({"values": [2, 1]})


@pytest.mark.parametrize(
    "value, error",
    [
        ({"bad": float("nan")}, ValueError),
        ({"bad": float("inf")}, ValueError),
        ({1: "not a string key"}, TypeError),
        (("tuple",), TypeError),
        ({"bad": {1, 2}}, TypeError),
    ],
)
def test_canonical_json_rejects_ambiguous_or_non_finite_values(
    value: object, error: type[Exception]
) -> None:
    with pytest.raises(error):
        validate_json_value(value)
    with pytest.raises(error):
        hash_config(value)


def test_file_and_checkpoint_hashing_stream_exact_bytes(tmp_path) -> None:
    payload = bytes(range(256)) * 8193
    checkpoint = tmp_path / "policy.pt"
    checkpoint.write_bytes(payload)
    expected = hashlib.sha256(payload).hexdigest()

    assert sha256_file(checkpoint, chunk_bytes=1) == expected
    assert sha256_file(checkpoint, chunk_bytes=65537) == expected
    assert hash_checkpoint(checkpoint) == expected
    with pytest.raises(ValueError):
        sha256_file(checkpoint, chunk_bytes=0)
    with pytest.raises(ValueError):
        sha256_file(checkpoint, chunk_bytes=True)


def test_manifest_is_deeply_immutable_and_round_trips() -> None:
    manifest = valid_manifest()
    data = manifest.to_dict()
    restored = RunManifest.from_dict(json.loads(json.dumps(data)))

    assert restored == manifest
    assert data["schema_version"] == 1
    assert data["denial_schedule"] == [{"start_s": 10.0, "end_s": 30.0}]
    with pytest.raises(FrozenInstanceError):
        manifest.seed = 8  # type: ignore[misc]
    with pytest.raises(FrozenInstanceError):
        manifest.denial_schedule[0].end_s = 40.0  # type: ignore[misc]
    with pytest.raises(TypeError):
        manifest.denial_schedule[0] = DenialInterval(1.0, 2.0)  # type: ignore[index]


@pytest.mark.parametrize(
    "changes",
    [
        {"run_id": "../escape"},
        {"timestamp": "2026-08-20T12:34:56+00:00"},
        {"timestamp": "2026-02-30T12:34:56Z"},
        {"git_commit": "abc123"},
        {"git_dirty": 0},
        {"seed": True},
        {"seed": -1},
        {"checkpoint_hash": "A" * 64},
        {"sensor_config_hash": "not-a-hash"},
        {"denial_schedule": [DenialInterval(1.0, 2.0)]},
        {
            "denial_schedule": (
                DenialInterval(5.0, 10.0),
                DenialInterval(9.0, 11.0),
            )
        },
        {"success": True, "failure_reason": "unexpected"},
        {"success": False, "failure_reason": None},
    ],
)
def test_manifest_rejects_invalid_fields(changes: dict[str, object]) -> None:
    with pytest.raises(ManifestValidationError):
        valid_manifest(**changes)


def test_failed_manifest_has_required_reason() -> None:
    failed = valid_manifest(success=False, failure_reason="collision horizon violation")

    assert not failed.success
    assert failed.failure_reason == "collision horizon violation"


def test_denial_intervals_are_finite_positive_and_non_overlapping() -> None:
    with pytest.raises(ManifestValidationError):
        DenialInterval(-1.0, 2.0)
    with pytest.raises(ManifestValidationError):
        DenialInterval(2.0, 2.0)
    with pytest.raises(ManifestValidationError):
        DenialInterval(2.0, float("inf"))

    touching = valid_manifest(
        denial_schedule=(DenialInterval(1.0, 2.0), DenialInterval(2.0, 3.0))
    )
    assert len(touching.denial_schedule) == 2


def test_manifest_from_dict_rejects_unknown_missing_and_wrong_schema() -> None:
    data = valid_manifest().to_dict()
    unknown = {**data, "extra": "not allowed"}
    missing = dict(data)
    del missing["world"]
    wrong_schema = {**data, "schema_version": 2}

    for invalid in (unknown, missing, wrong_schema):
        with pytest.raises(ManifestValidationError):
            RunManifest.from_dict(invalid)


def test_atomic_manifest_write_and_strict_load(tmp_path) -> None:
    manifest = valid_manifest()
    run_directory = tmp_path / "runs" / manifest.run_id

    destination = write_manifest(manifest, run_directory)

    assert destination == run_directory / "manifest.json"
    assert destination.read_bytes() == (
        canonical_json(manifest.to_dict()) + "\n"
    ).encode("utf-8")
    assert load_manifest(destination) == manifest
    assert list(run_directory.glob(".manifest.*.tmp")) == []


def test_atomic_write_preserves_existing_manifest_if_replace_fails(
    tmp_path, monkeypatch
) -> None:
    directory = tmp_path / "run"
    destination = write_manifest(valid_manifest(seed=1), directory)
    original = destination.read_bytes()

    def fail_replace(source, target) -> None:
        raise OSError("simulated replace failure")

    monkeypatch.setattr(manifest_module.os, "replace", fail_replace)
    with pytest.raises(OSError, match="simulated replace failure"):
        write_manifest(valid_manifest(seed=2), directory)

    assert destination.read_bytes() == original
    assert list(directory.glob(".manifest.*.tmp")) == []


def test_manifest_loader_rejects_duplicate_keys_and_non_finite_numbers(
    tmp_path,
) -> None:
    duplicate = tmp_path / "duplicate.json"
    duplicate.write_text('{"run_id":"one","run_id":"two"}', encoding="utf-8")
    non_finite = tmp_path / "nonfinite.json"
    non_finite.write_text('{"value":NaN}', encoding="utf-8")

    with pytest.raises(ManifestValidationError, match="duplicate JSON key"):
        load_manifest(duplicate)
    with pytest.raises(ManifestValidationError, match="non-finite JSON number"):
        load_manifest(non_finite)


def test_utc_timestamp_helper_returns_valid_manifest_timestamp() -> None:
    timestamp = utc_now_timestamp()
    manifest = valid_manifest(timestamp=timestamp)

    assert timestamp.endswith("Z")
    assert manifest.timestamp == timestamp


@pytest.mark.parametrize("run_id", ["run", "run-1", "seed_07", "eval.v1"])
def test_validate_run_id_accepts_filesystem_safe_identifiers(run_id: str) -> None:
    assert validate_run_id(run_id) == run_id


@pytest.mark.parametrize("run_id", ["", "../escape", "with space", ".hidden"])
def test_validate_run_id_rejects_unsafe_identifiers(run_id: str) -> None:
    with pytest.raises(ManifestValidationError):
        validate_run_id(run_id)


def test_manifest_module_does_not_import_isaac(monkeypatch) -> None:
    # The package's runtime globals should contain only the standard-library
    # dependencies plus its sibling hashing module.
    imported_roots = {
        value.__name__.split(".", 1)[0]
        for value in manifest_module.__dict__.values()
        if hasattr(value, "__name__") and hasattr(value, "__package__")
    }
    assert "isaaclab" not in imported_roots
    assert "omni" not in imported_roots
