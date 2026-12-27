# Lab-rig calibration and TVAC-lite (Stage 2)

Plan: §6.3 (TVAC-lite), §6.4 (calibration), §9 Stage 2 exit ("the twin tracks the real rig within
ZV-TH-001 through a TVAC-lite orbit profile"), §13 (twin tracking error ≤ 1.5 °C, steady state).

Code: `core/zvezda/calib/` (fit, overlay, excitation design), `core/zvezda/tvac/` (profile, controller,
runner, in-process virtual bench). Config: `config/calib/`, `config/tvac/`.

## What is fitted

The lab RC network of `config/thermal/lab_rig.yaml`, with every parameter a log scale factor on its
config value (MAP least squares, log-normal priors from the config's `uncertainty:` section, box bounds
×/÷ 3):

| family | meaning | prior σ |
|---|---|---|
| `C:<node>` | heat capacity | `c_rel` (10 %) |
| `G:<a>-<b>` | conductive link | `g_rel` (15 %) |
| `A:<node>` | exposed area = per-node `h·A` and `ε·A` together | `env_rel` (15 %) |
| `M:<node>` | mount conductance into the bench | 50 % |
| `R:<a>-<b>` | internal radiative coupling | `rad_rel` (10 %) |
| `bias:<node>` | probe offset (°C, additive) | 0.3 °C |
| `room` | room-temperature offset (off by default) | 1 °C |

The model is driven by the loads the node **applied** (supervisor `LoadCommand` echoes, heater from
housekeeping `heater_w`) and the room temperature (a `ThermalReading` on node `room` if you record
one, else `t_room_c`). The fit simulates with the same equations as `ThermalNetwork` (batched, checked
against it to < 1e-3 °C); hold-out numbers are always recomputed with the real `ThermalNetwork`.

Uncertainty: `cov = s²·f_ac·(JᵀJ)⁻¹` (reduced χ², and a lag-1 autocorrelation factor
`(1+ρ)/(1−ρ)` so correlated model error is not counted as independent data). The report warns when a
parameter is poorly constrained (posterior/prior σ > 0.5: the value is mostly the prior), when two
parameters are correlated beyond ±0.95 (only their combination is known, e.g. `G` to the base plate vs.
`A` of a small board), or when a parameter sits at a bound (suspect the model structure, not the number).

## Operator procedure (real rig)

Never leave the rig unattended while the heater can run (plan §15). The hardware thermal fuse and the
ARM switch are the safety; the software checks are a second line.

### 1. Wiring and sanity checks

1. Probes: every node in `config/hw/node1.yaml` has its ROM code (no `0000…`); the node prints them at
   boot. Touch each probe with a finger and check that the right node rises in Mission Control.
   `panel_pz` (heated plate) MUST have a working probe, or the node keeps the heater off.
2. INA226: with the heater off, `power.heater_1` reads ~0 W; `power.bus_5v` matches a bench meter
   within a few %. Fix `cal_gain` in `config/hw/node1.yaml` otherwise.
3. Heater: measure the element resistance cold; `heater.resistance_ohm` and `max_w` in
   `config/hw/node1.yaml` must match. The thermal fuse sits in series on the plate.
4. ARM switch off → `GET /api/health` shows `arm_switch: false`; a heater `SET_LOAD` is REJECTED.
5. Optional but recommended: a DS18B20 in free air ~20 cm from the rig reported as node `room`
   (otherwise the fit assumes `t_room_c` and any room drift ends up in the model error).
6. **Cold soak**: rig off ≥ 1 h, no drafts (close windows, no fan, no sun on the bench). At start all
   probes must agree with room temperature within 0.75 °C: the fit then pins the probe biases
   (`init: auto` detects this; otherwise it falls back to "initial state = first readings").

### 2. Design and run the excitation profile

```sh
cd core
python -m zvezda.calib design            # config/calib/excitation_default.yaml -> config/calib/excitation_lab_rig.yaml
```

The design checks the predicted steady state (rise inflated ×1.3) keeps every node 15 °C below its
limit and caps the heater accordingly, sets every dwell ≥ 3 time constants of the heated plate
(~130 s → 400 s dwells), uses a pseudo-random multi-level heater sequence (up and down steps of
several sizes), and steps the payload dummy load half a dwell out of phase so its effect is separable.
Default: ~80 min. Then, with the API running (`ZVEZDA_SOURCE=hw`, docs/hil.md), ARM switch on:

```sh
python -m zvezda.calib run --profile ../config/calib/excitation_lab_rig.yaml --source api --url http://127.0.0.1:8000
```

Every step is a `SET_LOAD` arm + execute through the ground TC service; the run stops (heater 0) if
the node goes SAFE or the ARM switch is off. The API records the run to `recordings/tmp/run-NNN-hw.mcap`
(note the `run_id` in `/api/health`). Do a **second, different run for hold-out**
(`design --seed 7`, or a TVAC-lite run, step 5) after the rig has cooled.

### 3. Calibrate

```sh
python -m zvezda.calib fit --fit ../recordings/tmp/run-001-hw.mcap --holdout ../recordings/tmp/run-002-hw.mcap \
    --label 20261227 --report ../recordings/calib-20261227.md
```

Writes `config/calib/lab_rig.20261227.yaml`: `calibration:` (label, UTC time, base path + SHA-256,
config hash, git SHA, every recording with its SHA-256 and role, the full report) and `overrides:`
(absolute values of C, G, area, mount, radiative coupling, the post-fit ensemble uncertainty, and the
probe biases for information).

### 4. Review the report

* Hold-out "after" worst-node RMSE well below "before", steady-state max ≤ 1.5 °C (ZV-TH-001).
* Reduced χ² near 1 for `--sigma-y` = real probe noise (DS18B20 ≈ 0.06 °C + 1/16 °C LSB → 0.1 is a
  safe default); χ² ≫ 1 or ρ near 1 = model error (missing node, wrong load mapping, draft).
* No parameter at a bound. Poorly-constrained warnings on nodes the profile hardly moves (radiator,
  −Z plate, base-plate convection) are expected; correlated pairs are fine for tracking but do not
  quote those parameters individually.
* Fitted biases within the DS18B20 spec (±0.5 °C); a larger one = probe not in contact.

### 5. Commit the overlay, then TVAC-lite

Commit `config/calib/lab_rig.<label>.yaml` (and the report) together with the hashes of the
recordings it cites (keep the MCAP files; curated runs belong in `recordings/`). Load it with:

```python
from zvezda.calib import load_calibrated, calibrated_twin, write_merged
cfg = load_calibrated("config/thermal/lab_rig.yaml", "config/calib/lab_rig.20261227.yaml")
twin = calibrated_twin("config/thermal/lab_rig.yaml", "config/calib/lab_rig.20261227.yaml")
path = write_merged(base, overlay, "lab_rig.merged.yaml")     # for code taking a config path, e.g. HilGround
```

The live HIL ground (`zvezda.hw.runner.HilPipeline`) still builds its twin from `lab_rig.yaml`; to
run it calibrated pass the merged file (proposed hook: a `ZVEZDA_CALIB` overlay path, not wired yet).

TVAC-lite on the real rig (ARM on, API running):

```sh
python -m zvezda.tvac --profile ../config/tvac/leo_default.yaml --source api --url http://127.0.0.1:8000
python -m zvezda.tvac --profile ../config/tvac/leo_default.yaml --dry-run       # print the heater schedule
```

and on the virtual rig in-process (no broker), optionally with the calibrated ground twin:

```sh
python -m zvezda.tvac --profile ../config/tvac/leo_default.yaml --source virtual --calib ../config/calib/lab_rig.<label>.yaml
```

## TVAC-lite profile

`config/tvac/leo_default.yaml`: the absorbed heat (sun + albedo + Earth IR,
`OrbitEnvironment.external_heat_w`) of the spacecraft's `panel_pz` over a 90-min orbit (35 % eclipse)
is replayed on `heater_1` (the `panel_pz` plate). Scaling: `peak` (orbit peak → 4 W), `area_ratio`
(flux-preserving, `A_bench/A_spacecraft`; ~60 W, so it clips at the 5 W heater max) or `gain`. Time
compression ×6 → one orbit in 900 s. Updates every 10 s with a 0.05 W deadband.

Safety: the controller only starts on a NOMINAL, armed node with fresh housekeeping; ARM off, link
lost or housekeeping stale > 5 s → heater 0 and HOLD (latched: re-arming never resumes by itself);
node SAFE / SURVIVAL → heater 0 and ABORTED. The onboard supervisor, ARM gate and fuse remain the
real protection.

**Thermal-similarity caveat.** Compression does not scale the bench's own time constants (minutes),
so the plate sees the orbit's power swing much faster than in flight relative to its time constant:
its temperature swing is smaller and lags more than a spacecraft panel's, and the sink is ~22 °C room
air instead of 3 K space. TVAC-lite is a profile replay that exercises the twin with an orbit-shaped,
eclipse-switched load — a valid test of twin tracking (twin and rig see the same applied power), not a
prediction of flight temperatures. Pick the compression so the compressed eclipse is ≥ 2 time constants
of the heated node (×6: 315 s vs. ~130 s) to get visible plateaus.

## Results on the virtual rig

`python -m zvezda.calib demo --seed 1 [--perturbation wide]` runs the whole loop in-process: design →
excitation run (80 min, recorded to MCAP) → separate hold-out run (54 min) → fit from the MCAP files →
overlay → TVAC-lite (3 orbits) with the live HIL ground twin before/after → false-alarm sweep. The rig's
truth plant is perturbed from `lab_rig.yaml` (`config/hw/virtual_rig.yaml`: C 5 %, G 5 %, area 8 %;
`wide` = the config's own prior: 10/15/15 %); probe biases σ 0.15 °C. Fit: 42 parameters, 11–14
evaluations, ~5 s.

| | default rig | wide perturbation |
|---|---|---|
| hold-out worst-node RMSE, raw probe vs twin, before → after | 0.31 → 0.18 °C | 0.71 → 0.18 °C |
| hold-out steady-state max, before → after | 0.61 → 0.41 °C | 1.04 → 0.39 °C |
| hold-out worst-node RMSE after, fitted probe biases removed | 0.064 °C | 0.064 °C |
| TVAC-lite 3 orbits (live ground twin), worst-node RMSE before → after | 0.30 → 0.17 °C | 0.69 → 0.17 °C |
| TVAC-lite max \|error\| before → after | 0.52 → 0.38 °C | 0.94 → 0.39 °C |

ZV-TH-001 passes before and after on this emulator (its perturbation is small); calibration takes the
model to probe-noise level (0.063 °C RMS on every node once biases are removed). The remaining raw
error (~0.17 °C on radio / radiator / panel_pz) is exactly those nodes' probe biases: the twin compares
raw readings. Proposed hook: `TwinStage` subtracts the overlay's `probe_bias_c`.

**False alarms during TVAC-lite** (6 orbits = 1.43 h after the 300 s warm-up, ground restarted on a
settled rig, residual CUSUM/EWMA alarms, one seed):

| thermal whitener inflation | 12 (lab default) | 6 | 4 | 3 | 2 |
|---|---|---|---|---|---|
| uncalibrated twin, default rig | 0 | 0 | 1 | 2 | 4 |
| calibrated twin, default rig | 0 | 0 | 0 | 0 | 0 |
| uncalibrated twin, wide | 0 | 0 | 0 | 4 | 5 |
| calibrated twin, wide | 0 | 0 | 0 | 0 | 0 |
| calibrated + probe biases removed | 0 | 0 | 0 | 0 | 0 |

So with a calibrated twin the lab inflation could come down from 12 to about 3 (keep headroom above 2:
the emulator has no drafts or room drift, and 1.4 h on one seed is far from the ≥ 10 h HW runs of §13).
The default stays 12 for now: the live ground does not load an overlay yet and there is no real-rig
calibration. Proposed rule once both exist: inflation 3 when a calibration overlay is loaded, 12 otherwise,
confirmed on ≥ 10 h of clean HW runs.

Tests: `tests/test_calib_*.py`, `tests/test_tvac_*.py` (incl.
`test_ZV_TH_001_calibrated_twin_tracks_virtual_rig_through_tvac_lite`).
