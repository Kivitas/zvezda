# FMECA-lite

Source: `docs/plan.md` section 4.3. This is the starter table. The full table will be extended
here as the fault lab (Stage 3) and the FPGA box (Stage 4) add failure modes.

| Failure mode | Effect | Detection | Isolation | Recovery |
|---|---|---|---|---|
| Sonar stuck-at | Wrong range in fusion | L0 stuck-value check | L1 exclude channel | Re-enable after N good samples |
| Temp probe drift | Wrong thermal picture | L3 residual vs twin + IR cross-check | Mark probe untrusted | Recalibrate / use IR value |
| Parasitic load on 5 V | Extra heat, battery drain | L2 power vs commanded load; L3 power residual | Switch off suspected load group | Bisect load groups on ground command |
| Degraded heatsink contact | Hotspot | L3 thermal residual (power normal) | - | Reduce load on that node |
| Host link lost | No ground control | L2 telemetry watchdog | - | SAFE, wait for contact |
| SEU in pipeline register | Corrupt sample | TMR voter mismatch / duplicate-compare | Voter masks it | Scrub/reset register, S5 event |
| Heater stuck on | Over-temperature | L2 limit check; hardware fuse as last resort | Cut heater power rail | Ground inspection |

FDIR levels referenced above: L0 in the unit, L1 subsystem, L2 onboard supervisor, L3 ground (host).
