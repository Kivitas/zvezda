# Calibration overlays (`zvezda.calib`, docs/calibration.md)

* `excitation_default.yaml` -- design parameters of the calibration (excitation) run.
* `excitation_lab_rig.yaml` -- the designed run: timed `SET_LOAD` telecommands
  (`python -m zvezda.calib design`).
* `lab_rig.<label>.yaml` -- a fitted overlay on `config/thermal/lab_rig.yaml`
  (`python -m zvezda.calib fit ... --label <label>`): provenance (recording SHA-256s, base config
  hash, git SHA), the fit report and the parameter overrides. Load with
  `zvezda.calib.load_calibrated("config/thermal/lab_rig.yaml", "config/calib/lab_rig.<label>.yaml")`.

No overlay for the real rig exists yet. Virtual-rig demo overlays go to `recordings/calib_demo/`
(`python -m zvezda.calib demo`), not here: they describe the emulator's hidden truth, not the bench.
