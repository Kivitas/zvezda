# Hardware in the loop (Stage 2)

`ZVEZDA_SOURCE` selects what feeds Mission Control.

| Source | Data comes from | Onboard supervisor | Twin config |
|---|---|---|---|
| `sim` (default) | plant inside the runner | Python, inside the runner | `spacecraft.yaml` |
| `virtual` | virtual rig over MQTT | Python, inside the rig | `lab_rig.yaml` |
| `hw` | ESP32 node over MQTT | C firmware, on the node | `lab_rig.yaml` |

In `virtual` and `hw` the ground runs TwinStage(lab) → AnomalyStage → correlator → autopsy and no
supervisor; it mirrors mode, loads and the ARM switch from the node.

## Run it

SIM (unchanged): `cd core && uvicorn zvezda.api.app:app`

Virtual, everything started by the API (broker from the next section running on 1883):

```sh
cd core
export ZVEZDA_SOURCE=virtual ZVEZDA_VIRTUAL_SPAWN=1
export ZVEZDA_MQTT_USER=ground
read -rs ZVEZDA_MQTT_PASSWORD && export ZVEZDA_MQTT_PASSWORD
read -rs ZVEZDA_MQTT_NODE1_PASSWORD && export ZVEZDA_MQTT_NODE1_PASSWORD
uvicorn zvezda.api.app:app
```

Virtual, rig in its own process (leave `ZVEZDA_VIRTUAL_SPAWN` unset, start the API first):

```sh
python -m zvezda.virtual_rig --broker localhost:1883 --node node1 --seed 1 --speed 1
```

Real node: `ZVEZDA_SOURCE=hw` with the same ground variables; flash and provision the node as in
`firmware/README.md`.

| Variable | Default | Meaning |
|---|---|---|
| `ZVEZDA_MQTT_HOST`, `ZVEZDA_MQTT_PORT` | 127.0.0.1, 1883 | broker |
| `ZVEZDA_MQTT_USER`, `ZVEZDA_MQTT_PASSWORD` | none | ground credentials |
| `ZVEZDA_MQTT_NODE1_PASSWORD` | none | virtual rig only (user = node id) |
| `ZVEZDA_MQTT_CA` | none | CA file, turns TLS on (rig: `--ca`) |
| `ZVEZDA_NODE` | node1 | node id |
| `ZVEZDA_SPEED` | 1 | virtual only; **must equal the rig's `--speed`** |
| `ZVEZDA_VIRTUAL_SPAWN`, `ZVEZDA_VIRTUAL_SEED` | off, 1 | run the rig inside the API process |
| `ZVEZDA_SHORT_WARMUP` | 1 in virtual/hw | `0` = 30 min detector warm-up |

**Detector warm-up.** The bench has no orbit period to model, so `virtual`/`hw` default to the short
preset (`SHORT_WARMUP_PRESET`: 300 samples at 1 Hz) with the lab thermal model-error inflation
(x12 on the whitener sigma). Residual detectors are blind for the first 5 minutes. Plausibility
checks and the onboard FDIR work at once. The lab model is not calibrated yet, so treat residual
sensitivity and false-alarm rate on hardware as unmeasured.

## Broker: passwords and ACL

Anonymous access stays off. One user per node (user name = node id) and one for the ground.

```sh
mosquitto_passwd -c passwd ground
mosquitto_passwd passwd node1
```

`acl` for the Stage 2 topics:

```
pattern write zvezda/%u/tm
pattern write zvezda/%u/sync
pattern write zvezda/%u/tc_ack
pattern read  zvezda/%u/tc

user ground
topic read  zvezda/+/tm
topic read  zvezda/+/sync
topic read  zvezda/+/tc_ack
topic write zvezda/+/tc
```

`mosquitto.conf`:

```
listener 1883 127.0.0.1        # use the LAN address for a real node
allow_anonymous false
password_file /absolute/path/passwd
acl_file /absolute/path/acl
set_tcp_nodelay true           # without it small packets can wait tens of ms
persistence false
```

`deploy/mosquitto/acl` contains exactly this ACL.
A real node needs the broker on the LAN: enable TLS or keep that
network isolated, because passwords otherwise cross it in clear text.

## What is on the wire

Each MQTT payload is one CCSDS Space Packet: 6-byte primary header, 8-byte µs time (node clock
upward, ground timeline downward), protobuf `zvezda.v1.Envelope`, CRC-16/CCITT-FALSE.

| Topic | Payload | source_id | QoS |
|---|---|---|---|
| `zvezda/<node>/tm` | ThermalReading | `hw.probe.<node id>` | 0 |
| | PowerReading (bus_5v, heater_1) | `hw.power.<group>` | 0 |
| | LoadCommand, Event `FDIR_*`, ModeChange | `onboard.supervisor` | 1 |
| | Housekeeping 1 Hz | `hw.<node>` | 0 |
| `zvezda/<node>/tc` | LoadCommand (already armed and executed) | `ground.tc` | 1 |
| | `{mode_recover: 1}` | `ground.tc` | 1 |
| | `{ground_heartbeat: 1}` 1 Hz | `ground.heartbeat` | 0 |
| | `{time_sync_req: t1}` | `ground.timesync` | 0 |
| `zvezda/<node>/tc_ack` | TcReport | `onboard.tc` | 1 |
| `zvezda/<node>/sync` | `{t_ground_us, t_dev_rx_us, t_dev_tx_us}` | `hw.<node>` | 0 |

* Housekeeping: `mode` (protobuf number, BOOT=1 … SURVIVAL=5), `arm_switch`, `wifi_rssi`, `heap`,
  `uptime_s`, `heater_w`, `sync_offset_us`.
* `tc_id` in a TcReport is the `seq` of the telecommand's envelope.
* The virtual rig also accepts `{"fault_inject.<fault>.<target>": magnitude}` and
  `{"fault_clear.<fault>": 1}` on `tc`. Faults: the SIM plant's plus `heater_stuck_on` (W),
  `wifi_dropout` (s), `probe_crc` (target node), `arm_switch` (0/1). `POST /api/faults` uses these
  in `virtual` and is refused in `hw`.

## Telecommands

`POST /api/tc` runs arm/execute and interlocks on the ground (link up, ARM switch for any load
increase, mode caps), sends the packet and returns `STARTED`. The node checks again and answers
on `tc_ack`; those reports arrive on the WebSocket. No answer in 5 s gives a ground `FAILED`.
Heating needs `{"command": "HEATER_ENABLE", "args": {"on": true}, "step": "arm"}` and then
`"step": "execute"` with the returned `tc_id` within 10 s.

`POST /api/sim/control` accepts only `reset` (restarts the ground segment), and scenarios are
refused. `GET /api/health` shows `source`, link state, sync offset, uncertainty and drift, packet
counters (CRC errors, decode errors, CCSDS sequence gaps) and the ARM switch.

If the node boots and hears no heartbeat for 5 s it goes SAFE. Recover with
`{"command": "MODE_RECOVER"}`.

## Time sync

`zvezda.hw.timesync`: offset from the lowest-round-trip exchanges, drift by regression. The
reported uncertainty includes half the round trip, so a one-sided path delay is covered. In a
simulation (50 ppm drift, one exchange per 5 s; `tests/test_hw_timesync.py`):

| Link (one way) | median error | median uncertainty |
|---|---|---|
| 1.5 ms + exp(2 ms) | 0.16 ms | 2.8 ms |
| 1.5 ms + exp(8 ms) | 0.58 ms | 6.6 ms |
| 10 % 200 ms spikes | 0.18 ms | 3.0 ms |
| constant 6 ms asymmetry | 3.0 ms | 5.9 ms |

These are simulated links, not measured Wi-Fi.

## Tests

`python -m pytest tests/test_hw_*.py tests/test_virtual_rig_*.py`. The end-to-end test starts its
own anonymous mosquitto on a random loopback port and is skipped without the binary.
