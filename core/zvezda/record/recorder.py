"""Write envelopes to an MCAP file."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Self

from mcap.writer import Writer

from zvezda.messages import Envelope

from .codec import encode_envelope
from .header import config_hash, git_sha, schema_hash
from .schemas import envelope_schema

METADATA_NAME = "zvezda"
TOPIC_PREFIX = "/zvezda/"


class Recorder:
    """Record envelopes, one MCAP channel ``/zvezda/<type>`` per payload type.

    ``header_meta`` may hold ``seed``, ``scenario``, ``created_by``, ``config_hash`` or
    ``config_paths`` (files to hash), plus any extra keys; all are stored in the file header.
    ``schema_hash`` and ``git_sha`` are filled in here. The file is only complete after
    :meth:`close` (or leaving the ``with`` block).
    """

    def __init__(self, path: str | Path, header_meta: dict[str, Any] | None = None) -> None:
        meta = dict(header_meta or {})
        paths = meta.pop("config_paths", None)
        if not meta.get("config_hash"):
            meta["config_hash"] = config_hash(paths) if paths else "unknown"
        meta.setdefault("seed", "")
        meta.setdefault("scenario", "")
        meta.setdefault("created_by", "zvezda")
        meta["schema_hash"] = schema_hash()
        meta["git_sha"] = git_sha()
        record = {
            k: "" if v is None else v if isinstance(v, str) else json.dumps(v) for k, v in meta.items()
        }

        self._file = open(path, "wb")  # noqa: SIM115 - closed by close()
        self._writer = Writer(self._file)
        self._writer.start(library="zvezda")
        self._writer.add_metadata(METADATA_NAME, record)
        self._channels: dict[str, int] = {}
        self._closed = False

    def _channel(self, type_name: str) -> int:
        if type_name not in self._channels:
            schema_id = self._writer.register_schema(
                name=f"zvezda.Envelope.{type_name}",
                encoding="jsonschema",
                data=json.dumps(envelope_schema(type_name)).encode(),
            )
            self._channels[type_name] = self._writer.register_channel(
                topic=TOPIC_PREFIX + type_name, message_encoding="json", schema_id=schema_id
            )
        return self._channels[type_name]

    def write(self, env: Envelope) -> None:
        """Append one envelope at log time ``env.t_aligned_us``."""
        if self._closed:
            raise ValueError("recorder is closed")
        data = encode_envelope(env)
        time_ns = env.t_aligned_us * 1000
        self._writer.add_message(
            self._channel(env.type), log_time=time_ns, data=data, publish_time=time_ns,
            sequence=env.seq & 0xFFFFFFFF,
        )

    def close(self) -> None:
        """Write the index and footer and close the file. Safe to call twice."""
        if self._closed:
            return
        self._closed = True
        try:
            self._writer.finish()
        finally:
            self._file.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
