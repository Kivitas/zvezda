"""Streaming / serial ingestion adapter for FPGA CCSDS UART byte streams."""
from __future__ import annotations

from collections import deque
from collections.abc import AsyncIterable, Callable, Iterable, Sequence
from typing import Any, BinaryIO

from zvezda.fpga.decoder import FpgaStreamDecoder, ProbeChunk
from zvezda.fpga.vcd import DEFAULT_PROBE_SIGNALS, ProbeSignal, probe_samples_to_vcd
from zvezda.messages import Envelope


class FpgaStreamIngest:
    """Adapt a raw byte stream into ZVEZDA ``FPGA`` envelopes and a ``logic_probe`` VCD buffer.

    Accepts chunked bytes via :meth:`feed`, a sync iterable via :meth:`ingest_iterable`,
    a file-like object with ``read(n)`` via :meth:`ingest_stream`, or an async iterable
    via :meth:`ingest_async`. Decoded :class:`~zvezda.messages.Envelope` items are both
    returned immediately from :meth:`feed` and queued for :meth:`poll`. ``0x270 PROBE``
    chunks are accumulated by sample index so :meth:`probe_vcd` emits a contiguous waveform.
    """

    def __init__(
        self,
        *,
        max_data_len: int = 1024,
        filter_apids: bool = True,
        queue_max: int = 100_000,
        max_probe_samples: int = 4096,
        max_probe_chunks: int = 256,
        on_envelope: Callable[[Envelope], None] | None = None,
        on_probe: Callable[[ProbeChunk], None] | None = None,
    ) -> None:
        self.decoder = FpgaStreamDecoder(max_data_len=max_data_len, filter_apids=filter_apids)
        self._queue: deque[Envelope] = deque(maxlen=queue_max)
        self._max_probe_samples = max(0, int(max_probe_samples))
        self._probe_buf: dict[int, int] = {}
        self._probe_chunks: deque[ProbeChunk] = deque(maxlen=max(1, int(max_probe_chunks)))
        self.dropped_queue: int = 0
        self.dropped_probe_samples: int = 0
        self._on_envelope = on_envelope
        self._on_probe = on_probe

    @property
    def dropped_bytes(self) -> int:
        return self.decoder.dropped_bytes

    @property
    def crc_errors(self) -> int:
        return self.decoder.crc_errors

    @property
    def decode_errors(self) -> int:
        return self.decoder.decode_errors

    @property
    def packets(self) -> int:
        return self.decoder.packets

    @property
    def probe_chunks(self) -> tuple[ProbeChunk, ...]:
        return tuple(self._probe_chunks)

    def _route(self, items: list[Envelope | ProbeChunk]) -> list[Envelope]:
        envs: list[Envelope] = []
        for item in items:
            if isinstance(item, ProbeChunk):
                self._probe_chunks.append(item)
                for offset, sample in enumerate(item.samples):
                    idx = item.index + offset
                    if 0 <= idx < self._max_probe_samples:
                        self._probe_buf[idx] = sample
                    else:
                        self.dropped_probe_samples += 1
                if self._on_probe is not None:
                    self._on_probe(item)
            else:
                if self._queue.maxlen is not None and len(self._queue) >= self._queue.maxlen:
                    self.dropped_queue += 1
                self._queue.append(item)
                envs.append(item)
                if self._on_envelope is not None:
                    self._on_envelope(item)
        return envs

    def feed(self, chunk: bytes) -> list[Envelope]:
        """Push one chunk of UART bytes and return newly decoded envelopes."""
        return self._route(self.decoder.feed(chunk))

    def flush(self) -> list[Envelope]:
        """Flush buffered bytes at end of stream and return recovered envelopes."""
        return self._route(self.decoder.flush())

    def ingest_iterable(self, chunks: Iterable[bytes]) -> list[Envelope]:
        """Consume a synchronous iterable of byte chunks and flush at EOF."""
        envs: list[Envelope] = []
        for chunk in chunks:
            envs.extend(self.feed(chunk))
        envs.extend(self.flush())
        return envs

    def ingest_stream(self, stream: BinaryIO | Any, *, chunk_size: int = 256) -> list[Envelope]:
        """Read from a file-like binary stream until EOF and return decoded envelopes."""
        envs: list[Envelope] = []
        while True:
            chunk = stream.read(chunk_size)
            if not chunk:
                break
            envs.extend(self.feed(chunk))
        envs.extend(self.flush())
        return envs

    async def ingest_async(self, chunks: AsyncIterable[bytes]) -> list[Envelope]:
        """Consume an async iterable of byte chunks and flush at EOF."""
        envs: list[Envelope] = []
        async for chunk in chunks:
            envs.extend(self.feed(chunk))
        envs.extend(self.flush())
        return envs

    def poll(self, max_items: int = 10_000) -> list[Envelope]:
        """Drain up to ``max_items`` queued envelopes in arrival order."""
        out: list[Envelope] = []
        while self._queue and len(out) < max_items:
            out.append(self._queue.popleft())
        return out

    def probe_samples(self) -> list[int]:
        """Return accumulated ``logic_probe`` samples ordered from index 0 to max index."""
        if not self._probe_buf or self._max_probe_samples <= 0:
            return []
        max_idx = min(max(self._probe_buf), self._max_probe_samples - 1)
        return [self._probe_buf.get(i, 0) for i in range(max_idx + 1)]

    def probe_vcd(
        self,
        signals: Sequence[ProbeSignal | dict[str, Any]] = DEFAULT_PROBE_SIGNALS,
        *,
        timescale: str = "1us",
        period: int = 1,
    ) -> str:
        """Render the accumulated ``0x270 PROBE`` sample buffer as IEEE 1364 VCD text."""
        return probe_samples_to_vcd(
            self.probe_samples(),
            signals=signals,
            timescale=timescale,
            period=period,
        )

    def clear_probe(self) -> None:
        """Discard accumulated ``0x270 PROBE`` chunks and sample buffer."""
        self._probe_buf.clear()
        self._probe_chunks.clear()
        self.dropped_probe_samples = 0

    def stats(self) -> dict[str, int]:
        """Return framing, decoding, queue, and probe buffer counters."""
        return {
            "packets": self.decoder.packets,
            "crc_errors": self.decoder.crc_errors,
            "dropped_bytes": self.decoder.dropped_bytes,
            "decode_errors": self.decoder.decode_errors,
            "queued_envelopes": len(self._queue),
            "dropped_queue": self.dropped_queue,
            "probe_chunks": len(self._probe_chunks),
            "probe_samples": len(self._probe_buf),
            "dropped_probe_samples": self.dropped_probe_samples,
        }

    def reset(self) -> None:
        """Reset decoder state, envelope queue, and probe sample buffer."""
        self.decoder.reset()
        self._queue.clear()
        self.dropped_queue = 0
        self.clear_probe()
