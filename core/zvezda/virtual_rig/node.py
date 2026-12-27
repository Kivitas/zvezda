"""MQTT shell around :class:`~.model.RigModel`: real time in, CCSDS packets out."""
from __future__ import annotations

import contextlib
import logging
import os
import threading
import time
import uuid
from collections import deque
from collections.abc import Mapping
from typing import Any

from zvezda.ccsds import TC, PacketError, SequenceCounter, decode, envelope_to_packet, packet_to_envelope
from zvezda.hw import wire
from zvezda.hw.ingest import nodelay
from zvezda.messages import Envelope, Housekeeping
from zvezda.sim.plant import STEP_US

from .model import Out, RigModel, load_config

log = logging.getLogger(__name__)
MAX_CATCHUP_STEPS = 200


class VirtualRig:
    """The emulated node on a broker.

    Args:
        cfg: parsed ``config/hw/virtual_rig.yaml``.
        seed: truth parameters, sensor noise and clock jitter.
        speed: true time per wall time. The ground must use the same speed.

    Credentials: username = node id, password from ``ZVEZDA_MQTT_<NODE>_PASSWORD`` (empty =
    connect anonymously, for test brokers only). The node boots once it is subscribed.
    """

    def __init__(self, cfg: Mapping[str, Any] | None = None, *, seed: int = 1, speed: float = 1.0,
                 password: str | None = None) -> None:
        import paho.mqtt.client as mqtt

        if not speed > 0:
            raise ValueError("speed must be > 0")
        self.cfg = dict(cfg or load_config())
        self.model = RigModel(self.cfg, seed)
        self.node = self.model.node
        self.speed = float(speed)
        self.lock = threading.RLock()        # guards model and publish order
        self._counter = SequenceCounter()
        self._inbox: deque[Envelope] = deque()
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._thread: threading.Thread | None = None
        self._t0: float | None = None
        broker = self.cfg["broker"]
        self._client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                   client_id=f"{self.node}-{uuid.uuid4().hex[:8]}")
        password = password or os.environ.get(f"ZVEZDA_MQTT_{self.node.upper()}_PASSWORD")
        if password:
            self._client.username_pw_set(self.node, password)
        if broker.get("ca_certs"):
            self._client.tls_set(ca_certs=broker["ca_certs"])
        self._client.reconnect_delay_set(min_delay=1, max_delay=10)
        self._client.on_connect = self._on_connect
        self._client.on_subscribe = lambda *a: self._ready.set()
        self._client.on_message = self._on_message
        self._client.on_socket_open = nodelay

    # ------------------------------------------------------------ lifecycle
    def start(self, wait_s: float = 5.0) -> bool:
        """Connect and run in a background thread; True if subscribed within ``wait_s``."""
        broker = self.cfg["broker"]
        self._client.connect_async(broker.get("host", "127.0.0.1"), int(broker.get("port", 1883)), keepalive=30)
        self._client.loop_start()
        self._thread = threading.Thread(target=self.run, name="zvezda-rig", daemon=True)
        self._thread.start()
        return self._ready.wait(wait_s)

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        with contextlib.suppress(Exception):
            self._client.disconnect()
        self._client.loop_stop()

    def run(self) -> None:
        """Step the model in real time x ``speed`` until :meth:`stop`."""
        while not self._ready.wait(0.1):
            if self._stop.is_set():
                return
        steps = 0
        with self.lock:
            self._t0 = time.monotonic()
            self._publish(self.model.boot())
        while not self._stop.is_set():
            with self.lock:
                due = int(self._true_us() / STEP_US)
                if due - steps > MAX_CATCHUP_STEPS:       # the host stalled: slip rather than burst
                    self._t0 += (due - steps - MAX_CATCHUP_STEPS) * STEP_US / 1e6 / self.speed
                    due = steps + MAX_CATCHUP_STEPS
                while self._inbox:
                    self._publish(self.model.handle_tc(self._inbox.popleft()))
                while steps < due:
                    self._publish(self.model.step())
                    steps += 1
            self._stop.wait(min(0.02, STEP_US / 1e6 / self.speed))

    # ------------------------------------------------------------ I/O
    def _true_us(self) -> float:
        return 0.0 if self._t0 is None else (time.monotonic() - self._t0) * 1e6 * self.speed

    def _publish(self, out: Out) -> None:
        for channel, env in out:
            data = envelope_to_packet(env, counter=self._counter)
            self._client.publish(wire.topic(self.node, channel), data, qos=wire.qos(env))

    def _on_connect(self, client: Any, userdata: Any, flags: Any, reason_code: Any, properties: Any) -> None:
        if reason_code.is_failure:
            log.error("MQTT connect refused: %s", reason_code)
            return
        client.subscribe(wire.topic(self.node, "tc"), 1)

    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        t_rx = self._true_us()
        if msg.retain or self._t0 is None:       # never act on a retained (stale) telecommand
            return
        try:
            pkt = decode(msg.payload)
            if pkt.packet_type != TC:
                return
            env = packet_to_envelope(pkt)
        except (PacketError, ValueError):
            log.warning("bad telecommand packet")
            return
        if isinstance(env.payload, Housekeeping) and wire.SYNC_REQ_KEY in env.payload.params:
            with self.lock:     # answer at once: queueing would add to the round trip
                self._publish(self.model.sync_reply(env, t_rx, self._true_us()))
            return
        self._inbox.append(env)
