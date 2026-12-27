"""Reduce payload values to plain Python types (numpy scalars and arrays, tuples, str enums)."""
from __future__ import annotations

from enum import Enum
from typing import Any


def to_plain(value: Any) -> Any:
    """Return ``value`` built only from dict, list, str, bool, int, float and None."""
    if isinstance(value, dict):
        return {str(k): to_plain(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_plain(v) for v in value]
    if isinstance(value, Enum):
        return value.value
    if value is None or isinstance(value, (bool, str)):
        return value
    if isinstance(value, int):
        return int(value)
    if isinstance(value, float):
        return float(value)
    if hasattr(value, "tolist"):  # numpy scalar or array
        return to_plain(value.tolist())
    raise TypeError(f"value of type {type(value).__name__} cannot be serialised")
