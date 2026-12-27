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
    DEGRADED --> NOMINAL: MODE_RECOVER (ground), no active breach
    SAFE --> SURVIVAL: critical temperature (persisted)
    SAFE --> NOMINAL: MODE_RECOVER (ground), no active breach
    SURVIVAL --> NOMINAL: MODE_RECOVER (ground), no active breach
```

Legal transitions (`LEGAL_TRANSITIONS`): BOOT to NOMINAL or SURVIVAL; NOMINAL to DEGRADED or SAFE;
DEGRADED to NOMINAL or SAFE; SAFE to NOMINAL or SURVIVAL; SURVIVAL to NOMINAL. Nothing goes directly to SAFE
from BOOT; a red or host-lost fault found during BOOT is acted on after the self-test moves the rig to
NOMINAL. A critical temperature in NOMINAL or DEGRADED goes through SAFE to SURVIVAL in the same step.

## Modes

- **BOOT:** self-test runs on the first input. Caps: bus_3v3 and bus_5v unrestricted, every other group 0 W.
- **NOMINAL:** no mode caps. Loads are limited only by the supervisor's interlocks.
- **DEGRADED:** entered from NOMINAL only, when a channel or a thermal source is isolated (L1). The mission
  continues with no mode caps. A node with no trusted source left is *blind*, see below.
- **SAFE:** caps are 0 W for heater_1 and payload, 1.0 W for bus_5v, unrestricted for bus_3v3, and 0 W for
  the rest. Commands above a cap are clamped or blocked and an FDIR_CMD_BLOCKED event is emitted.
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

- **Critical temperature persists.** A node reaches its critical limit (`critical_c` per node, otherwise red +
  `critical_margin_c` = 15 degC; battery is 55 degC) for `persist_s`. From BOOT it goes straight to SURVIVAL.
  Otherwise it goes via SAFE.
- **Failed self-test** (see above).

## Recovery

Leaving SAFE, DEGRADED or SURVIVAL for NOMINAL needs the ground telecommand `MODE_RECOVER`, and it is refused
while any breach is active (a node above red, or an overcurrent that has not cleared). Recovery:

- clears all isolations, blind flags and faulted groups;
- does **not** switch shed loads back on. Ground re-enables them with explicit load commands;
- keeps the plausibility detectors' state, so a sensor that is still bad is isolated again on its next sample;
- counts as a ground contact and restarts the host watchdog.

In SURVIVAL the telecommand service accepts only `MODE_RECOVER` (ZV-CMD-012). SAFE-to-SURVIVAL is
autonomous and needs no telecommand.

## Isolation and blind nodes

- **Onboard L0 checks** run on every thermal source: range (-100 to 150 degC), rate (10 degC/s), and stuck
  (unchanged for 30 s over 10 samples). A failure isolates that one source, and an FDIR_ISOLATE event is
  emitted. Ground L0 events with the same codes are accepted as advisory.
- **Other sources stay valid.** A node with at least one trusted source is not blind. The red limit still
  trips on any non-isolated source (fail-safe).
- **Blind node.** When every source of a node is isolated, the supervisor sheds every heating group of that
  node except protected groups (bus_3v3 stays on). It also blocks any increase of those groups until
  `MODE_RECOVER`. Nodes listed in `safe_nodes` (battery) go to SAFE instead.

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
