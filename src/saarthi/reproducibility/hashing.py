"""Canonical JSON and SHA-256 helpers used by experiment provenance."""

from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Any


_FILE_CHUNK_BYTES = 1024 * 1024


def validate_json_value(value: Any, *, _path: str = "$") -> None:
    """Validate the deliberately small JSON value model used for configs.

    Accepted containers are actual ``dict`` and ``list`` instances. Mapping
    subclasses, tuples, sets, dataclasses, paths, and implicit conversions are
    rejected so hashes cannot depend on library-specific encoder behavior.
    Floats must be finite and all object keys must be strings.
    """

    if value is None or type(value) in (bool, int, str):
        return
    if type(value) is float:
        if not math.isfinite(value):
            raise ValueError(f"{_path} must contain only finite numbers")
        return
    if type(value) is list:
        for index, item in enumerate(value):
            validate_json_value(item, _path=f"{_path}[{index}]")
        return
    if type(value) is dict:
        for key, item in value.items():
            if type(key) is not str:
                raise TypeError(f"{_path} object key {key!r} is not a string")
            validate_json_value(item, _path=f"{_path}.{key}")
        return
    raise TypeError(
        f"{_path} contains unsupported JSON value of type "
        f"{type(value).__name__}"
    )


def canonical_json(value: Any) -> str:
    """Return a deterministic, compact JSON representation of *value*.

    Object keys are sorted, insignificant whitespace is removed, Unicode is
    encoded directly, and non-finite numbers are forbidden. List order remains
    significant because it is part of configuration semantics.
    """

    validate_json_value(value)
    return json.dumps(
        value,
        allow_nan=False,
        ensure_ascii=False,
        separators=(",", ":"),
        sort_keys=True,
    )


def canonical_json_bytes(value: Any) -> bytes:
    """Return :func:`canonical_json` encoded as UTF-8."""

    return canonical_json(value).encode("utf-8")


def hash_config(value: Any) -> str:
    """Return the lowercase SHA-256 digest of a canonical JSON config."""

    return hashlib.sha256(canonical_json_bytes(value)).hexdigest()


def sha256_file(path: str | Path, *, chunk_bytes: int = _FILE_CHUNK_BYTES) -> str:
    """Stream a file and return its lowercase SHA-256 digest.

    ``chunk_bytes`` is exposed for deterministic boundary testing and memory
    tuning. It does not affect the resulting digest.
    """

    if type(chunk_bytes) is not int or chunk_bytes <= 0:
        raise ValueError("chunk_bytes must be a positive integer")
    source = Path(path)
    digest = hashlib.sha256()
    with source.open("rb") as stream:
        while chunk := stream.read(chunk_bytes):
            digest.update(chunk)
    return digest.hexdigest()


def hash_checkpoint(path: str | Path) -> str:
    """Return the SHA-256 digest of a policy checkpoint file."""

    return sha256_file(path)
