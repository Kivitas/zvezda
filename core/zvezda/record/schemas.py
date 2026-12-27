"""Minimal JSON Schemas, one per payload type, so Foxglove can show the fields."""
from __future__ import annotations

from dataclasses import fields
from typing import Any

from zvezda.messages import PAYLOAD_TYPES

_JSON_TYPES = {
    "str": "string", "float": "number", "int": "integer", "bool": "boolean",
    "Severity": "string", "Mode": "string",
}


def _property(annotation: str) -> dict[str, Any]:
    return {"type": _JSON_TYPES.get(annotation, "object")}


def envelope_schema(type_name: str) -> dict[str, Any]:
    """JSON Schema for the envelope carrying payload ``type_name``."""
    cls = PAYLOAD_TYPES[type_name]
    integers = (
        "schema_version", "seq", "t_sample_device_us", "t_host_rx_us", "t_aligned_us",
        "sync_uncertainty_us",
    )
    props: dict[str, Any] = {name: {"type": "integer"} for name in integers}
    props.update({name: {"type": "string"} for name in ("source_id", "kind", "type")})
    props["replayed"] = {"type": "boolean"}
    props["payload"] = {
        "type": "object",
        "properties": {f.name: _property(str(f.type)) for f in fields(cls)},
    }
    return {"title": f"zvezda.Envelope.{type_name}", "type": "object", "properties": props}
