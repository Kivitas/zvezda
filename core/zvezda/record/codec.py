"""JSON message body used in MCAP files: ``Envelope.to_dict()`` as strict JSON.

JSON has no NaN or infinity (Foxglove rejects them), so non-finite floats are written as null and
listed under ``_nonfinite`` as ``[[path..., "nan"|"inf"|"-inf"], ...]``.
"""
from __future__ import annotations

import json
import math
from dataclasses import fields
from typing import Any

from zvezda.ccsds.jsonsafe import to_plain
from zvezda.messages import PAYLOAD_TYPES, Envelope

_NONFINITE = "_nonfinite"


def _strip(value: Any, path: list[Any], found: list[list[Any]]) -> Any:
    if isinstance(value, dict):
        return {k: _strip(v, [*path, k], found) for k, v in value.items()}
    if isinstance(value, list):
        return [_strip(v, [*path, i], found) for i, v in enumerate(value)]
    if isinstance(value, float) and not math.isfinite(value):
        found.append([*path, str(value)])
        return None
    return value


def encode_envelope(env: Envelope) -> bytes:
    """Serialise an envelope to UTF-8 JSON."""
    doc = to_plain(env.to_dict())
    found: list[list[Any]] = []
    doc = _strip(doc, [], found)
    if found:
        doc[_NONFINITE] = found
    return json.dumps(doc, separators=(",", ":"), allow_nan=False).encode()


def decode_envelope(data: bytes) -> Envelope:
    """Inverse of :func:`encode_envelope`. Payload fields unknown to this version are ignored."""
    doc = json.loads(data)
    for *path, last, text in doc.pop(_NONFINITE, []):
        target = doc
        for key in path:
            target = target[key]
        target[last] = float(text)
    known = {f.name for f in fields(PAYLOAD_TYPES[doc["type"]])}
    doc["payload"] = {k: v for k, v in doc["payload"].items() if k in known}
    return Envelope.from_dict(doc)
