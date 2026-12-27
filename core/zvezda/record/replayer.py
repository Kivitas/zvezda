"""Read envelopes back from an MCAP recording."""
from __future__ import annotations

from collections.abc import Iterable, Iterator
from dataclasses import replace
from pathlib import Path
from typing import Any, Self

from mcap.reader import make_reader

from zvezda.messages import PAYLOAD_TYPES, Envelope

from .codec import decode_envelope
from .recorder import METADATA_NAME, TOPIC_PREFIX


class Replayer:
    """Iterate a recording in log-time order (ties keep the order they were written).

    Yielded envelopes have ``replayed=True``; ``kind`` stays the original source. ``types``
    optionally limits iteration to those payload types. The replayer can be iterated repeatedly.
    """

    def __init__(self, path: str | Path, types: Iterable[str] | None = None) -> None:
        if isinstance(types, str):
            types = (types,)
        self._topics: list[str] | None = None
        if types is not None:
            names = set(types)
            unknown = names - PAYLOAD_TYPES.keys()
            if unknown:
                raise ValueError(f"unknown payload types: {sorted(unknown)}")
            self._topics = sorted(TOPIC_PREFIX + n for n in names)
        self._file = open(path, "rb")  # noqa: SIM115 - closed by close()

    def header(self) -> dict[str, Any]:
        """The recording header. Values are strings, except ``seed`` which is an int if numeric."""
        self._file.seek(0)
        for record in make_reader(self._file).iter_metadata():
            if record.name == METADATA_NAME:
                header: dict[str, Any] = dict(record.metadata)
                try:
                    header["seed"] = int(header["seed"])
                except (KeyError, ValueError):
                    pass
                return header
        return {}

    def __iter__(self) -> Iterator[Envelope]:
        self._file.seek(0)
        for _, channel, message in make_reader(self._file).iter_messages(
            topics=self._topics, log_time_order=True
        ):
            if channel.topic.startswith(TOPIC_PREFIX):
                yield replace(decode_envelope(message.data), replayed=True)

    def close(self) -> None:
        """Close the file."""
        self._file.close()

    def __enter__(self) -> Self:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()
