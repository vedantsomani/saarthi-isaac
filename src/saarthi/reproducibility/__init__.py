"""Deterministic provenance primitives for PRAHARI experiments.

This package intentionally depends only on the Python standard library so run
metadata can be created and verified without starting Isaac Sim or Kit.
"""

from .hashing import (
    canonical_json,
    canonical_json_bytes,
    hash_checkpoint,
    hash_config,
    sha256_file,
    validate_json_value,
)
from .manifest import (
    DenialInterval,
    ManifestValidationError,
    RunManifest,
    load_manifest,
    utc_now_timestamp,
    validate_run_id,
    write_manifest,
)

__all__ = [
    "DenialInterval",
    "ManifestValidationError",
    "RunManifest",
    "canonical_json",
    "canonical_json_bytes",
    "hash_checkpoint",
    "hash_config",
    "load_manifest",
    "sha256_file",
    "utc_now_timestamp",
    "validate_run_id",
    "validate_json_value",
    "write_manifest",
]
