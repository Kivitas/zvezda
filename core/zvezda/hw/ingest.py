"""Node links: MQTT (ESP32 nodes and the virtual rig) and serial (the future FPGA UART).

Received packets are decoded, time-aligned and queued; the consumer drains them with
:meth:`poll`. Envelopes come out with ``kind=HW``, ``t_sample_device_us`` (node clock),
``t_host_rx_us`` and ``t_aligned_us`` (ground timeline) and ``sync_uncertainty_us``.
Before the first time-sync reply, ``t_aligned_us`` is the receive time with
:data:`UNSYNCED_UNCERTAINTY_US`.

A background thread sends the 1 Hz host heartbeat and the time-sync requests.
"""
from __future__ import annotations

import contextlib
import logging
import os
import socket
import threading
import uuid
from collections import deque
from collections.abc import Iterable, Mapping
from dataclasses import asdict, dataclass, replace
from typing import Any

from zvezda.ccsds import (
    APID_BY_TYPE,
    TC,
    TM,
    CrcError,
    Packet,
    PacketError,
    PacketFramer,
    SequenceCounter,
    decode,
    envelope_to_packet,
    packet_to_envelope,
)
from zvezda.messages import Envelope, Event, Housekeeping, SourceKind

from . import wire
from .clock import GroundClock
from .timesync import TimeSync

log = logging.getLogger(__name__)

UNSYNCED_UNCERTAINTY_US = 1_000_000
#: Payload types a node may send; anything else (ground products) is dropped.
NODE_TYPES = ("thermal", "power", "load_cmd", "event", "mode", "housekeeping", "tc_report")
SYNC_BURST = 8


@dataclass
class IngestStats:
    """Per-node link counters."""
    packets: int = 0
    crc_errors: int = 0
    decode_errors: int = 0
    seq_gaps: int = 0        # CCSDS packets missing, from the per-APID sequence count
    rejected: int = 0        # well-formed but not something a node may send
    sync_replies: int = 0
    dropped_queue: int = 0


class _Node:
    def __init__(self) -> None:
        self.sync = TimeSync()
        self.stats = IngestStats()
        self.apid_seq: dict[int, int] = {}
        self.recent: deque[tuple[str, int, int]] = deque(maxlen=64)   # QoS 1 may deliver twice
        self.pending_sync: deque[int] = deque(maxlen=32)
        self.last_rx_us: int | None = None
        self.next_sync_us = 0


def nodelay(client: Any, userdata: Any, sock: Any) -> None:
    """Disable Nagle: small packets held back for an ACK would add tens of ms to the sync round trip."""
    with contextlib.suppress(OSError, AttributeError):
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)


class IngestBase:
    """Decoding, time alignment, statistics and the periodic heartbeat / sync thread."""

    def __init__(self, nodes: Iterable[str], clock: GroundClock | None = None, *,
                 heartbeat_s: float = 1.0, sync_period_s: float = 5.0, queue_max: int = 100_000) -> None:
        self.clock = clock or GroundClock()
        self.nodes = {n: _Node() for n in nodes}
        self.heartbeat_s = float(heartbeat_s)
        self.sync_period_s = float(sync_period_s)
        self.heartbeat_enabled = True
        self._queue: deque[Envelope] = deque()
        self._queue_max = queue_max
        self._lock = threading.RLock()
        self._counter = SequenceCounter()
        self._hb_seq = 0
        self._sync_seq = 0
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    # ------------------------------------------------------------ transport (subclass)
    def _transmit(self, node: str, data: bytes) -> bool:
        raise NotImplementedError

    @property
    def connected(self) -> bool:
        raise NotImplementedError

    # ------------------------------------------------------------ periodic
    def _start_periodic(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._periodic, name="zvezda-ingest", daemon=True)
        self._thread.start()

    def _stop_periodic(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None

    def _periodic(self) -> None:
        next_hb = 0
        while not self._stop.is_set():
            try:
                now = self.clock.now_us()
                if self.connected:
                    if now >= next_hb and self.heartbeat_enabled:
                        next_hb = now + round(self.heartbeat_s * 1e6)
                        for name in self.nodes:
                            self.send_heartbeat(name)
                    for name, st in self.nodes.items():
                        if now >= st.next_sync_us:
                            fast = st.sync.n_samples < SYNC_BURST
                            st.next_sync_us = now + round((0.5 if fast else self.sync_period_s) * 1e6)
                            self.send_sync_request(name)
            except Exception:  # pragma: no cover - keep the heartbeat alive
                log.exception("ingest periodic task failed")
            self._stop.wait(max(0.005, self.clock.wall_s(0.1)))

    # ------------------------------------------------------------ outbound
    def send_tc(self, node: str, envelope: Envelope) -> bool:
        """Publish one telecommand packet to ``node``; False if it could not be sent."""
        data = envelope_to_packet(envelope, packet_type=TC, counter=self._counter)
        return self.connected and self._transmit(node, data)

    def send_heartbeat(self, node: str) -> bool:
        with self._lock:
            self._hb_seq += 1
            seq = self._hb_seq
        return self.send_tc(node, wire.hk(wire.HEARTBEAT_SOURCE, seq, self.clock.now_us(),
                                          {wire.HEARTBEAT_KEY: 1}))

    def send_sync_request(self, node: str) -> bool:
        with self._lock:
            self._sync_seq += 1
            t1 = self.clock.now_us()
            self.nodes[node].pending_sync.append(t1)
            env = wire.hk(wire.SYNC_SOURCE, self._sync_seq, t1, {wire.SYNC_REQ_KEY: t1})
        return self.send_tc(node, env)

    # ------------------------------------------------------------ inbound
    def handle_message(self, node: str, channel: str, data: bytes, t_rx_us: int | None = None) -> None:
        """One MQTT payload (or serial packet bytes) from ``node``."""
        t_rx = self.clock.now_us() if t_rx_us is None else t_rx_us
        with self._lock:
            st = self.nodes.get(node)
            if st is None:
                return
            try:
                pkt = decode(data)
            except CrcError:
                st.stats.crc_errors += 1
                return
            except PacketError:
                st.stats.decode_errors += 1
                return
            self._handle_packet(st, channel, pkt, t_rx)

    def _handle_packet(self, st: _Node, channel: str, pkt: Packet, t_rx: int) -> None:
        if pkt.packet_type != TM:
            st.stats.rejected += 1
            return
        try:
            env = packet_to_envelope(pkt)
        except (PacketError, ValueError):
            st.stats.decode_errors += 1
            return
        st.stats.packets += 1
        st.last_rx_us = t_rx
        expected = st.apid_seq.get(pkt.apid)
        if expected is not None:
            gap = (pkt.seq - expected) & 0x3FFF
            if gap < 0x2000:           # larger = node restarted or a duplicate, not a loss
                st.stats.seq_gaps += gap
        st.apid_seq[pkt.apid] = (pkt.seq + 1) & 0x3FFF
        if env.type not in NODE_TYPES or env.source_id.startswith("ground.") or (
                isinstance(env.payload, Event) and env.payload.code.startswith(("INCIDENT_", "FAULT_"))):
            st.stats.rejected += 1
            return
        t_dev = env.t_sample_device_us or pkt.t_us
        if wire.qos(env):
            key = (env.source_id, env.seq, t_dev)
            if key in st.recent:
                return
            st.recent.append(key)
        if channel == "sync":
            self._handle_sync(st, env, t_rx)
            return
        if st.sync.observe_device_time(t_dev):
            self._on_reboot(st)
        aligned = st.sync.to_aligned(t_dev)
        t_al, unc = aligned if aligned else (t_rx, UNSYNCED_UNCERTAINTY_US)
        if len(self._queue) >= self._queue_max:
            self._queue.popleft()
            st.stats.dropped_queue += 1
        self._queue.append(replace(env, kind=SourceKind.HW, replayed=False, t_sample_device_us=t_dev,
                                   t_host_rx_us=t_rx, t_aligned_us=t_al, sync_uncertainty_us=unc))

    def _handle_sync(self, st: _Node, env: Envelope, t_rx: int) -> None:
        p = env.payload
        if not isinstance(p, Housekeeping):
            st.stats.rejected += 1
            return
        try:
            t1, t2, t3 = (int(p.params[k]) for k in ("t_ground_us", "t_dev_rx_us", "t_dev_tx_us"))
        except (KeyError, ValueError, OverflowError):
            st.stats.rejected += 1
            return
        if t1 not in st.pending_sync:       # stale or unsolicited
            st.stats.rejected += 1
            return
        st.pending_sync.remove(t1)
        resets = st.sync.resets
        if st.sync.add_sample(t1, t2, t3, t_rx):
            st.stats.sync_replies += 1
        if st.sync.resets != resets:
            self._on_reboot(st)

    def _on_reboot(self, st: _Node) -> None:
        st.apid_seq.clear()
        st.next_sync_us = 0

    def poll(self, max_items: int = 10_000) -> list[Envelope]:
        """Envelopes received since the last call, in arrival order."""
        out = []
        with self._lock:
            while self._queue and len(out) < max_items:
                out.append(self._queue.popleft())
        return out

    def link(self, node: str, timeout_s: float = 3.0) -> dict[str, Any]:
        """Link status of one node for ``/api/health``."""
        with self._lock:
            st = self.nodes[node]
            now = self.clock.now_us()
            age = None if st.last_rx_us is None else (now - st.last_rx_us) / 1e6
            offset = aligned = None
            if st.sync.synced and st.sync._max_dev_us is not None:
                offset = st.sync.offset_us(st.sync._max_dev_us)
                aligned = st.sync.to_aligned(st.sync._max_dev_us)
            return {"connected": age is not None and age <= timeout_s,
                    "last_rx_age_s": None if age is None else round(age, 3),
                    "synced": st.sync.synced,
                    "sync_offset_us": None if offset is None else round(offset),
                    "sync_uncertainty_us": None if aligned is None else aligned[1],
                    "drift_ppm": round(st.sync.drift_ppm, 2), "min_rtt_us": st.sync.min_rtt_us,
                    "sync_samples": st.sync.n_samples, "clock_resets": st.sync.resets,
                    "stats": asdict(st.stats)}

    def stats(self, node: str) -> IngestStats:
        return self.nodes[node].stats


class MqttIngest(IngestBase):
    """paho-mqtt client of the ground segment.

    Args:
        nodes: node ids to subscribe to.
        host, port: broker.
        username, password: ground credentials (default: ``ZVEZDA_MQTT_USER`` /
            ``ZVEZDA_MQTT_PASSWORD``). Never put passwords in config files.
        tls: ``{"ca_certs": path, "certfile": path, "keyfile": path}`` to enable TLS (keys optional).
    """

    def __init__(self, nodes: Iterable[str] = ("node1",), host: str = "127.0.0.1", port: int = 1883, *,
                 username: str | None = None, password: str | None = None,
                 tls: Mapping[str, Any] | None = None, clock: GroundClock | None = None,
                 heartbeat_s: float = 1.0, sync_period_s: float = 5.0) -> None:
        super().__init__(nodes, clock, heartbeat_s=heartbeat_s, sync_period_s=sync_period_s)
        import paho.mqtt.client as mqtt

        self.host, self.port = host, int(port)
        username = username or os.environ.get("ZVEZDA_MQTT_USER")
        password = password or os.environ.get("ZVEZDA_MQTT_PASSWORD")
        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                   client_id=f"zvezda-ground-{uuid.uuid4().hex[:8]}")
        if username:
            self._client.username_pw_set(username, password)
        if tls is not None:
            self._client.tls_set(**{k: v for k, v in tls.items() if v})
        self._client.reconnect_delay_set(min_delay=1, max_delay=10)
        self._client.on_connect = self._on_connect
        self._client.on_subscribe = lambda *a: self._subscribed.set()
        self._client.on_disconnect = lambda *a: self._subscribed.clear()
        self._client.on_message = self._on_message
        self._client.on_socket_open = nodelay
        self._subscribed = threading.Event()
        self.last_error = ""

    @property
    def connected(self) -> bool:
        return self._subscribed.is_set()

    def start(self, wait_s: float = 0.0) -> bool:
        """Connect in the background (retrying); returns True if subscribed within ``wait_s``."""
        self._client.connect_async(self.host, self.port, keepalive=30)
        self._client.loop_start()
        self._start_periodic()
        return self._subscribed.wait(wait_s) if wait_s > 0 else self.connected

    def stop(self) -> None:
        self._stop_periodic()
        with contextlib.suppress(Exception):
            self._client.disconnect()
        self._client.loop_stop()
        self._subscribed.clear()

    def _on_connect(self, client: Any, userdata: Any, flags: Any, reason_code: Any, properties: Any) -> None:
        if reason_code.is_failure:
            self.last_error = str(reason_code)
            log.error("MQTT connect refused: %s", reason_code)
            return
        self.last_error = ""
        client.subscribe([(wire.topic(n, c), 1) for n in self.nodes for c in wire.CHANNELS_UP])

    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        parts = msg.topic.split("/")
        if len(parts) != 3 or parts[0] != "zvezda" or msg.retain:     # retained telemetry would be stale
            return
        try:
            self.handle_message(parts[1], parts[2], msg.payload)
        except Exception:  # pragma: no cover - one bad message must not stop the network thread
            log.exception("failed to handle message on %s", msg.topic)

    def _transmit(self, node: str, data: bytes) -> bool:
        periodic = wire.HEARTBEAT_KEY.encode() in data or wire.SYNC_REQ_KEY.encode() in data
        qos = 0 if periodic else 1
        return self._client.publish(wire.topic(node, "tc"), data, qos=qos).rc == 0


class SerialIngest(IngestBase):
    """One node on a byte stream (UART), packets found by :class:`PacketFramer`.

    pyserial is optional: pass ``port`` (needs pyserial) or an open object with
    ``read(n) -> bytes`` and ``write(bytes)`` as ``stream``. Sync replies are recognised by
    their Housekeeping keys, since there are no topics.
    """

    def __init__(self, node: str = "fpga1", port: str | None = None, *, baud: int = 115200,
                 stream: Any | None = None, clock: GroundClock | None = None,
                 heartbeat_s: float = 1.0, sync_period_s: float = 5.0) -> None:
        super().__init__((node,), clock, heartbeat_s=heartbeat_s, sync_period_s=sync_period_s)
        self._owns_stream = stream is None
        if stream is None:
            try:
                import serial  # type: ignore[import-not-found]
            except ImportError as exc:
                raise RuntimeError("SerialIngest needs pyserial (pip install pyserial)") from exc
            stream = serial.Serial(port, baud, timeout=0.05)
        self.node = node
        self.stream = stream
        self.framer = PacketFramer(max_data_len=1024)
        self._write_lock = threading.Lock()
        self._reader: threading.Thread | None = None
        self._open = False

    @property
    def connected(self) -> bool:
        return self._open

    def start(self) -> bool:
        self._open = True
        self._start_periodic()
        self._reader = threading.Thread(target=self._read, name="zvezda-serial", daemon=True)
        self._reader.start()
        return True

    def stop(self) -> None:
        self._open = False
        self._stop_periodic()
        if self._reader is not None:
            self._reader.join(timeout=2.0)
            self._reader = None
        if self._owns_stream:
            with contextlib.suppress(Exception):
                self.stream.close()

    def feed(self, chunk: bytes) -> None:
        """Push received bytes through the framer."""
        t_rx = self.clock.now_us()
        with self._lock:
            st = self.nodes[self.node]
            before = self.framer.crc_errors
            for pkt in self.framer.feed(chunk):
                is_sync = pkt.apid == APID_BY_TYPE["housekeeping"] and b"t_dev_rx_us" in pkt.payload
                self._handle_packet(st, "sync" if is_sync else "tm", pkt, t_rx)
            st.stats.crc_errors += self.framer.crc_errors - before

    def _read(self) -> None:
        while self._open:
            chunk = self.stream.read(512)
            if chunk:
                self.feed(chunk)
            else:
                self._stop.wait(0.01)

    def _transmit(self, node: str, data: bytes) -> bool:
        with self._write_lock:
            self.stream.write(data)
        return True
