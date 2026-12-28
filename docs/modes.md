# Mode state machine

Source of truth: `core/zvezda/fdir/modes.py` (legal transitions and guards), `core/zvezda/fdir/supervisor.py`
(what triggers each transition), `config/fdir/supervisor.yaml` (thresholds) and `config/fdir/modes.yaml`
(load caps per mode). Modes are the values of `messages.Mode`. Every transition is a logged ModeChange
event. The plan's outline is in `docs/plan.md` section 4.1.

```mermaid
stateDiagram-v2
    [*] --> BOOT
    BOOT --> NOMINAL: self-test ok
    BOOT --> SURVIVAL: self-test fail, or critical temperature during BOOT
    NOMINAL --> DEGRADED: channel or thermal source isolated (L1)
    NOMINAL --> SAFE: red limit persists, host lost, overcurrent, blind safe node
    DEGRADED --> SAFE: same SAFE causes
    DEGRADED --> NOMINAL: MODE_RECOVER (ground) or L1 recover_degraded(), no active breach
    SAFE --> SURVIVAL: critical temperature (persisted)
    SAFE --> NOMINAL: MODE_RECOVER (ground), no active breach
    SURVIVAL --> NOMINAL: MODE_RECOVER (ground), no active breach
```

Legal transitions (`LEGAL_TRANSITIONS`): BOOT to NOMINAL or SURVIVAL; NOMINAL to DEGRADED or SAFE;
DEGRADED to NOMINAL or SAFE; SAFE to NOMINAL or SURVIVAL; SURVIVAL to NOMINAL. Nothing goes directly to SAFE
from BOOT; a red or host-lost fault found during BOOT is acted on after the self-test moves the rig to
NOMINAL. A critical temperature in NOMINAL or DEGRADED goes through SAFE to SURVIVAL in the same step.

## Modes

- **BOOT:** caps: bus_3v3 and bus_5v unrestricted, every other group 0 W. The supervisor powers up in this
  state: its commanded loads start at `min(nominal, BOOT cap)` and on the first input it emits a LoadCommand
  for every capped group (heater_1 and payload 0 W) *before* the self-test runs, so heater outputs are off at
  power-up even with `self_test.auto`. The start-up (nominal) loads are switched on afterwards with
  authorised load commands by whoever owns the plant (pipeline, virtual rig, firmware `zv_app_start`).
  With `self_test.auto: false` the BOOT caps hold until the self-test is commanded.
- **NOMINAL:** no mode caps. Loads are limited only by the supervisor's interlocks.
- **DEGRADED:** entered from NOMINAL only, when a channel or a thermal source is isolated (L1). The mission
  continues with no mode caps. A node with no trusted source left is *blind*, see below.
- **SAFE:** caps are 0 W for heater_1 and payload, 1.0 W for bus_5v, unrestricted for bus_3v3, and 0 W for
  the rest. On the lab rig bus_5v is not switchable (see below), so there it stays at its nominal value. Commands above a cap are clamped or blocked and an FDIR_CMD_BLOCKED event is emitted.
- **SURVIVAL:** caps are 0 W for everything except bus_3v3 (unrestricted).

## Entry to SAFE

SAFE is entered from NOMINAL or DEGRADED when any of these holds:

- **Red limit persists.** A node's temperature is at or above its red limit for `thermal.persist_s` (0.5 s of
  message time) on a trusted source. A single sample trips it if the sample period is at least 0.5 s.
- **Host lost.** No `ground_heartbeat` for more than `heartbeat.timeout_s` (5 s). The watchdog starts at boot
  (`require_from_boot: true`).
- **Overcurrent.** A group draws more than its commanded value plus `power.margin_w` (0.5 W) for
  `power.persist_s` (2 s). For a protected group (bus_3v3) the rig goes SAFE. For any other group the load is
  shed to 0 W and the rig goes SAFE.
- **Blind safe node.** A node in `isolation.safe_nodes` (battery) loses every trusted temperature source.

During BOOT, a failed self-test goes to SURVIVAL. A passing self-test goes to NOMINAL, and then to SAFE if a
red limit, a host loss or a blind safe node is already present.

## Entry to SURVIVAL

- **Critical temperature persists.** A node reaches its critical limit (node-level `critical_c` override,
  else `supervisor.yaml` `critical_c` override, otherwise `limit_c + critical_margin_c` = 15.0 °C;
  `battery` is **55.0 °C** via node-level override on `config/thermal/spacecraft.yaml` Li-ion pack vs
  **75.0 °C** inherited from `limit_c: 60.0 °C` on `config/thermal/lab_rig.yaml` battery emulator
  resistor) for `persist_s`. From BOOT it goes straight to SURVIVAL. Otherwise it goes via SAFE.
- **Failed self-test** (see above).

## Recovery

Leaving `SAFE` or `SURVIVAL` for `NOMINAL` strictly requires the ground telecommand `MODE_RECOVER`
(`by_ground=True` in [`ModeMachine`](../core/zvezda/fdir/modes.py)) and is refused while any breach is
active (a node above red, or an overcurrent that has not cleared). Leaving `DEGRADED` for `NOMINAL`
also uses `MODE_RECOVER` in the thermal/power `Supervisor`, **except** for autonomous L1 sensor-recovery
paths via [`ModeMachine.recover_degraded()`](../core/zvezda/fdir/modes.py#L90-L108):

- **Autonomous L1 sensor recovery (`DEGRADED -> NOMINAL`):** L1 subsystems such as
  [`FusionStage`](../core/zvezda/fusion/stage.py) may call `ModeMachine.recover_degraded()` after
  `re_enable_n` consecutive valid, changing, in-range samples clear the isolated sensor channel (with no
  active breach and no remaining isolated channels, per [`docs/plan.md`](plan.md) §4.3 FMECA). Calling
  `recover_degraded()` from any mode other than `DEGRADED` raises `IllegalTransition`; `SAFE` and
  `SURVIVAL` remain strictly gated behind ground `MODE_RECOVER`.
- **Ground `MODE_RECOVER` (`Supervisor.recover()`):**
  - clears all isolations, blind flags and faulted groups;
  - does **not** switch shed loads back on. Ground re-enables them with explicit load commands;
  - keeps the plausibility detectors' state, so a sensor that is still bad is isolated again on its next sample;
  - counts as a ground contact and restarts the host watchdog.

In SURVIVAL the telecommand service accepts only `MODE_RECOVER` (ZV-CMD-012). SAFE-to-SURVIVAL is
autonomous and needs no telecommand.

## Isolation and blind nodes

- **Onboard L0 checks** run on every thermal source: range (-100 to 150 degC), rate (10 degC/s), and stuck
  (an in-range value unchanged for 300 s and at least 30 samples; out-of-range samples neither count
  towards nor reset a stuck run, and are not the reference of the next rate check). A failure isolates that one source, and an FDIR_ISOLATE event is
  emitted. Ground L0 events with the same codes are accepted as advisory.
- **Other sources stay valid.** A node with at least one trusted source is not blind. The red limit still
  trips on any non-isolated source (fail-safe).
- **Blind node.** When every source of a node is isolated, the supervisor sheds every heating group of that
  node except protected groups (bus_3v3 stays on). It also blocks any increase of those groups until
  `MODE_RECOVER`. Nodes listed in `safe_nodes` (battery) go to SAFE instead.

## Non-switchable load groups (lab rig bus_5v)

The heater board (`hardware/heater_board`) has no switch on the 5 V dummy loads (R17/R18, about 2.06 W).
With the generic SAFE cap of 1.0 W the supervisor commanded bus_5v to 1.0 W that it could not deliver,
measured 2.06 W > 1.0 + 0.5 W, raised a false `FDIR_OVERCURRENT` 2 s after SAFE and "shed" a load that
stayed on. Decision (smallest honest change, no new hardware): a thermal config can mark a group
`switchable: false` (`config/thermal/lab_rig.yaml`: bus_5v). For such a group:

- no mode cap applies (`LoadPolicy.cap_w` is unrestricted), so SAFE and SURVIVAL leave it at its commanded
  value and the commanded value stays equal to what the hardware draws;
- it is treated as protected: never shed by a blind node or an overcurrent; an overcurrent on it
  (> commanded + 0.5 W for 2 s, e.g. a short on the 5 V loads) still sends the rig to SAFE;
- the firmware generator (`tools/gen_fw_config.py`) encodes it as `protected_mask` bit set and
  `cap_limited` bit clear, so the C supervisor needs no special case.

The spacecraft config keeps a switchable bus_5v and the 1.0 W SAFE cap. If a load switch is added to the
board later, remove `switchable: false`. Not done: load *requests* on a non-switchable group are still
accepted; a request below what the board draws then shows up as an overcurrent (SAFE).

## Load commands outside the telecommand service

Raw `LoadCommand` envelopes that do not come through the TC service are checked against
`commands` in `supervisor.yaml`. Any load above 10 W is blocked. Any heater_1 increase is blocked. A load
above 1.5 times its nominal value is blocked. Those three requests must go through the TC service
(arm and execute) instead.

## Thresholds

Values from `config/fdir/supervisor.yaml`:

| Item | Value |
|---|---|
| Yellow margin | red minus 10 degC (FDIR_LIMIT_YELLOW, L1, warning only) |
| Red and critical persistence (`thermal.persist_s`) | 0.5 s, tracked per node and source |
| Hysteresis | 2 degC |
| Host watchdog (`heartbeat.timeout_s`) | 5 s |
| Overcurrent margin and persistence | 0.5 W for 2 s |

## Notes on the diagram

- The plan's ASCII diagram does not say which state SAFE is entered from. Both NOMINAL and DEGRADED are shown
  here, because a fault can occur in either.
- The plan text says leaving SAFE is by a ground telecommand. The code makes that `MODE_RECOVER`, and refuses
  it while a breach is active.
- Related requirements: ZV-FDIR-002 (host loss over 5 s goes to SAFE), ZV-FDIR-018 (critical battery goes to
  SURVIVAL via SAFE), ZV-FDIR-021 (recovery only by telecommand with no breach), ZV-FDIR-019 (blind node sheds
  its loads).
