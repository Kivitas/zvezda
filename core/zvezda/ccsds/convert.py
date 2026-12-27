"""Lossless conversion between :class:`zvezda.messages.Envelope` and the protobuf envelope."""
from __future__ import annotations

from dataclasses import fields
from typing import Any

from google.protobuf import struct_pb2

from zvezda.messages import PAYLOAD_TYPES, Envelope, Mode, Severity, SourceKind

from .jsonsafe import to_plain
from .pb import zvezda_pb2 as pb

_ENVELOPE_SCALARS = (
    "schema_version", "source_id", "replayed", "seq", "t_sample_device_us", "t_host_rx_us",
    "t_aligned_us", "sync_uncertainty_us",
)
# payload field name -> (python enum, protobuf enum value prefix, protobuf enum)
_ENUM_FIELDS = {
    "severity": (Severity, "SEVERITY_", pb.Severity),
    "from_mode": (Mode, "MODE_", pb.Mode),
    "to_mode": (Mode, "MODE_", pb.Mode),
}


def _escape(key: str) -> str:
    return key.replace("~", "~0").replace("/", "~1")


def _collect_ints(value: Any, path: str, out: dict[str, int]) -> None:
    if isinstance(value, dict):
        for k, v in value.items():
            _collect_ints(v, f"{path}/{_escape(k)}", out)
    elif isinstance(value, list):
        for i, v in enumerate(value):
            _collect_ints(v, f"{path}/{i}", out)
    elif isinstance(value, int) and not isinstance(value, bool):
        out[path] = value


def _value_from_pb(value: struct_pb2.Value, path: str, ints: Any) -> Any:
    kind = value.WhichOneof("kind")
    if kind == "struct_value":
        return _struct_from_pb(value.struct_value, path, ints)
    if kind == "list_value":
        return [_value_from_pb(v, f"{path}/{i}", ints) for i, v in enumerate(value.list_value.values)]
    if kind == "number_value":
        return ints.get(path, value.number_value)
    if kind == "string_value":
        return value.string_value
    if kind == "bool_value":
        return value.bool_value
    return None


def _struct_from_pb(struct: struct_pb2.Struct, path: str, ints: Any) -> dict[str, Any]:
    return {k: _value_from_pb(v, f"{path}/{_escape(k)}", ints) for k, v in struct.fields.items()}


def to_proto(env: Envelope) -> pb.Envelope:
    """Convert an in-process envelope to its protobuf form.

    Raises ``ValueError``/``TypeError`` if a value does not fit the wire type (e.g. negative time).
    """
    msg = pb.Envelope(kind=pb.SourceKind.Value(f"SOURCE_KIND_{env.kind.value}"))
    for name in _ENVELOPE_SCALARS:
        setattr(msg, name, getattr(env, name))
    body = getattr(msg, env.type)
    body.SetInParent()  # keep the oneof set even if every field is at its default
    for f in fields(env.payload):
        value = getattr(env.payload, f.name)
        if f.name in _ENUM_FIELDS:
            _, prefix, pb_enum = _ENUM_FIELDS[f.name]
            setattr(body, f.name, pb_enum.Value(prefix + value.value))
        elif f.name == "data":
            data = to_plain(value)
            body.data.update(data)
            ints: dict[str, int] = {}
            _collect_ints(data, "", ints)
            body.data_ints.update(ints)
        elif f.name == "params":
            body.params.update(value)
        else:
            setattr(body, f.name, value)
    return msg


def from_proto(msg: pb.Envelope) -> Envelope:
    """Convert a protobuf envelope back to an :class:`Envelope`.

    Raises ``ValueError`` if the payload is missing or an enum is unspecified/unknown.
    """
    type_name = msg.WhichOneof("payload")
    if type_name is None:
        raise ValueError("envelope has no known payload")
    cls = PAYLOAD_TYPES[type_name]
    body = getattr(msg, type_name)
    kwargs: dict[str, Any] = {}
    for f in fields(cls):
        if f.name in _ENUM_FIELDS:
            enum_cls, prefix, pb_enum = _ENUM_FIELDS[f.name]
            kwargs[f.name] = enum_cls(pb_enum.Name(getattr(body, f.name)).removeprefix(prefix))
        elif f.name == "data":
            kwargs[f.name] = _struct_from_pb(body.data, "", body.data_ints)
        elif f.name == "params":
            kwargs[f.name] = dict(body.params)
        else:
            kwargs[f.name] = getattr(body, f.name)
    return Envelope(
        kind=SourceKind(pb.SourceKind.Name(msg.kind).removeprefix("SOURCE_KIND_")),
        payload=cls(**kwargs),
        **{name: getattr(msg, name) for name in _ENVELOPE_SCALARS},
    )
