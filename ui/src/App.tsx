import { lazy, Suspense, useEffect, useState } from 'react';
import { httpSource } from './api/client';
import { MockSim } from './mock';
import { useStore } from './store/store';
import { FaultLab } from './components/FaultLab';
import { ForecastPanel } from './components/Forecast';
import { FusionView } from './components/FusionView';
import { Header } from './components/Header';
import { HilPanel } from './components/Hil';
import { IncidentsPanel } from './components/Incidents';
import { ModeStrip } from './components/ModeStrip';
import { Panel } from './components/Panel';
import { SensorScopes } from './components/SensorScopes';
import { TelecommandPanel } from './components/Telecommand';
import { TelemetryPanel } from './components/Telemetry';
import { TimelinePanel } from './components/Timeline';
import { VcdViewer } from './components/VcdViewer';
import type { DataSource, FusionSnapshot, Model } from './types';

const Twin3D = lazy(() => import('./components/Twin3D'));

async function pickSource(): Promise<DataSource> {
  if (new URLSearchParams(location.search).get('mock') === '1') return new MockSim();
  try {
    if ((await httpSource.health()).ok) return httpSource;
  } catch {
    // unreachable backend: fall through to the mock
  }
  return new MockSim();
}

function FusionSection() {
  const [fusionSnapshot, setFusionSnapshot] = useState<FusionSnapshot | null>(null);
  return (
    <div
      style={{
        padding: '0 8px 8px',
        display: 'grid',
        gridTemplateColumns: 'repeat(auto-fit, minmax(460px, 1fr))',
        gap: '8px',
      }}
    >
      <FusionView snapshot={fusionSnapshot} onSnapshot={setFusionSnapshot} />
      <SensorScopes snapshot={fusionSnapshot} />
    </div>
  );
}

export function App() {
  const [source, setSource] = useState<DataSource | null>(null);
  const [model, setModel] = useState<Model | null>(null);
  const [error, setError] = useState('');

  useEffect(() => {
    let live = true;
    void pickSource().then((s) => live && setSource(s));
    return () => {
      live = false;
    };
  }, []);

  useEffect(() => {
    if (!source) return;
    const { apply, setLink } = useStore.getState();
    let live = true;
    let retry: ReturnType<typeof setTimeout>;
    const load = () =>
      source.model().then(
        (m) => live && (setModel(m), setError('')),
        (e: Error) => {
          if (!live) return;
          setError(e.message);
          retry = setTimeout(load, 3000);
        },
      );
    void load();
    // the stream only carries changes, so seed the mode from /api/health
    void source.health().then((h) => {
      const { data } = useStore.getState();
      if (live && !data.mode) data.mode = h.mode;
    });
    const stop = source.subscribe(apply, setLink);
    return () => {
      live = false;
      clearTimeout(retry);
      stop();
    };
  }, [source]);

  if (!source || !model) {
    return <div className="boot">{error ? `Cannot load the spacecraft model, retrying. ${error}` : 'Connecting to ZVEZDA'}</div>;
  }
  return (
    <>
      <div className="app">
        <Header mock={source.mock} />
        <ModeStrip />
        <main className="grid">
          <div className="col col-left">
            <ForecastPanel source={source} model={model} />
            <FaultLab source={source} model={model} />
          </div>
          <div className="col col-mid">
            <Panel title="3D twin" className="area-twin" aside={<span className="muted">Drag to orbit, click a part to inspect it</span>}>
              <Suspense fallback={<p className="muted">Loading 3D view.</p>}>
                <Twin3D model={model} />
              </Suspense>
            </Panel>
            <div className="mid-bottom">
              <TimelinePanel />
              <IncidentsPanel source={source} />
            </div>
          </div>
          <div className="col col-right">
            <TelemetryPanel model={model} />
            <TelecommandPanel source={source} model={model} />
            <HilPanel />
          </div>
        </main>
      </div>
      <FusionSection />
      <div style={{ padding: '0 8px 8px' }}>
        <VcdViewer />
      </div>
    </>
  );
}
