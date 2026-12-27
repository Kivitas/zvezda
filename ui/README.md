# ZVEZDA Mission Control

Web UI for the ZVEZDA test rig and digital twin (plan.md section 10). React 18, TypeScript, Vite,
three.js (react-three-fiber), uPlot, Zustand.

## Run

```sh
cd ui
npm install
npm run dev        # http://localhost:5173 , proxies /api and /ws to http://localhost:8000
npm run build      # type check + production bundle in ui/dist
npm test           # Vitest: ring buffer and telemetry store
```

## Mock data

`http://localhost:5173/?mock=1` runs a toy twin in the browser (`src/mock/`). It is also used when
`/api/health` does not answer at page load. A `MOCK DATA` badge is shown either way. The mock starts
with ten minutes of history and a live `heatsink_degraded` fault on the FPGA board. Its physics,
detectors, FDIR and reports are stand-ins and say nothing about how well the real ones perform.

## Layout of the source

| Path | What |
|---|---|
| `src/types.ts` | Wire types (mirrors `messages.py`) and the `DataSource` interface |
| `src/api/client.ts` | HTTP + WebSocket client |
| `src/store/` | Telemetry store; 1 Hz, 15 min ring buffer per channel |
| `src/components/` | One file per panel |
| `src/mock/` | Offline data source |

## Assumptions about the backend

* `TwinPrediction` with `horizon_s == 0` is the now-cast; other horizons are ignored.
* `thermal.<node>` is the primary probe (the first non-IR source seen for the node); other sources are
  stored and plotted as `thermal.<node>@<source>`.
* The IR array covers fpga, regulator, battery and payload (`config/sim/plant.yaml`; the model API
  does not say).
* `seq` is contiguous per `source_id` (used for the gap counter).
* A jump of more than 30 s backwards in `t_aligned_us` means the simulation was reset.
* Hazardous telecommands are executed by sending the same arguments plus `args.tc_id`.
* The orbit period and eclipse fraction are copied from `config/thermal/spacecraft.yaml`.
* The model frame has +Z towards the sun.

## Not built yet

Replay seek from the timeline (no API for it), sensor fields of view in the 3D view, clock offset
in the HIL panel (envelopes carry only sync uncertainty), and report file export.
