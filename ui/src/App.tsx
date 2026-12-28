import { lazy, Suspense, useEffect, useRef, useState, type KeyboardEvent } from 'react';
import { httpSource } from './api/client';
import { useTelemetry } from './lib/hooks';
import { MockSim } from './mock';
import { useStore } from './store/store';
import { FaultLab } from './components/FaultLab';
import { ForecastPanel } from './components/Forecast';
import { FusionErrorBoundary, FusionView } from './components/FusionView';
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

type WorkspaceTab = 'mission' | 'fusion' | 'fpga';

const WORKSPACE_TABS: readonly { id: WorkspaceTab; label: string }[] = [
  { id: 'mission', label: 'Mission Control' },
  { id: 'fusion', label: 'Perception & Fusion' },
  { id: 'fpga', label: 'FPGA & Waveforms' },
];

async function pickSource(): Promise<DataSource> {
  if (new URLSearchParams(location.search).get('mock') === '1') return new MockSim();
  try {
    if ((await httpSource.health()).ok) return httpSource;
  } catch {
    // unreachable backend: fall through to the mock
  }
  return new MockSim();
}

function FusionSection({
  snapshot,
  onSnapshot,
}: {
  snapshot: FusionSnapshot | null;
  onSnapshot: (next: FusionSnapshot) => void;
}) {
  return (
    <div className="fusion-workspace">
      <FusionView snapshot={snapshot} onSnapshot={onSnapshot} />
      <SensorScopes snapshot={snapshot} />
    </div>
  );
}

export function App() {
  const [source, setSource] = useState<DataSource | null>(null);
  const [model, setModel] = useState<Model | null>(null);
  const [error, setError] = useState('');
  const [workspace, setWorkspace] = useState<WorkspaceTab>('mission');
  const [fusionSnapshot, setFusionSnapshot] = useState<FusionSnapshot | null>(null);
  const tabRefs = useRef<Partial<Record<WorkspaceTab, HTMLButtonElement | null>>>({});
  const telemetry = useTelemetry(500);

  useEffect(() => {
    let live = true;
    void pickSource().then((s) => live && setSource(s));
    return () => {
      live = false;
    };
  }, []);

  useEffect(() => {
    if (!source) return;
    const { apply, seedMode, setLink } = useStore.getState();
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
    void source
      .health()
      .then((h) => {
        if (live) seedMode(h.mode);
      })
      .catch(() => {});
    const stop = source.subscribe(apply, setLink);
    return () => {
      live = false;
      clearTimeout(retry);
      stop();
    };
  }, [source]);

  const selectWorkspace = (nextTab: WorkspaceTab) => {
    if (nextTab !== 'fusion') setFusionSnapshot(null);
    setWorkspace(nextTab);
  };

  const handleTabKeyDown = (e: KeyboardEvent<HTMLButtonElement>, index: number) => {
    let nextIdx: number | null = null;
    if (e.key === 'ArrowRight') nextIdx = (index + 1) % WORKSPACE_TABS.length;
    else if (e.key === 'ArrowLeft') nextIdx = (index - 1 + WORKSPACE_TABS.length) % WORKSPACE_TABS.length;
    else if (e.key === 'Home') nextIdx = 0;
    else if (e.key === 'End') nextIdx = WORKSPACE_TABS.length - 1;
    if (nextIdx === null) return;
    e.preventDefault();
    const nextTab = WORKSPACE_TABS[nextIdx].id;
    selectWorkspace(nextTab);
    tabRefs.current[nextTab]?.focus();
  };

  if (!source || !model) {
    return <div className="boot">{error ? `Cannot load the spacecraft model, retrying. ${error}` : 'Connecting to ZVEZDA'}</div>;
  }

  const incidentCount = telemetry.incidentCount;
  const fusionDegraded =
    fusionSnapshot?.mode === 'DEGRADED' ||
    (fusionSnapshot?.isolated_channels?.length ?? 0) > 0 ||
    (telemetry.mode === 'DEGRADED' && telemetry.isolated.some((ch) => ch.includes('sonar')));

  return (
    <div className="app">
      <Header mock={source.mock} />
      <ModeStrip />
      <nav className="workspace-tabs" role="tablist" aria-label="Mission control workspaces">
        {WORKSPACE_TABS.map((t, idx) => {
          const selected = workspace === t.id;
          return (
            <button
              key={t.id}
              ref={(el) => {
                tabRefs.current[t.id] = el;
              }}
              type="button"
              role="tab"
              id={`ws-tab-${t.id}`}
              className="workspace-tab"
              aria-selected={selected}
              aria-controls={`ws-panel-${t.id}`}
              tabIndex={selected ? 0 : -1}
              onClick={() => selectWorkspace(t.id)}
              onKeyDown={(e) => handleTabKeyDown(e, idx)}
            >
              <span>{t.label}</span>
              {t.id === 'mission' && incidentCount > 0 && (
                <span className="tab-badge is-crit" title={`${incidentCount} incident(s)`}>
                  {incidentCount}
                </span>
              )}
              {t.id === 'fusion' && fusionDegraded && (
                <span className="tab-badge is-warn">DEGRADED</span>
              )}
            </button>
          );
        })}
      </nav>

      {workspace === 'mission' && (
        <main id="ws-panel-mission" role="tabpanel" aria-labelledby="ws-tab-mission" className="grid">
          <div className="col col-left">
            <ForecastPanel source={source} model={model} />
            <FaultLab source={source} model={model} />
          </div>
          <div className="col col-mid">
            <FusionErrorBoundary title="3D twin" className="area-twin">
              <Panel title="3D twin" className="area-twin" aside={<span className="muted">Drag to orbit, click a part to inspect it</span>}>
                <Suspense fallback={<p className="muted">Loading 3D view.</p>}>
                  <Twin3D model={model} />
                </Suspense>
              </Panel>
            </FusionErrorBoundary>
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
      )}

      {workspace === 'fusion' && (
        <div id="ws-panel-fusion" role="tabpanel" aria-labelledby="ws-tab-fusion" className="workspace-pane">
          <FusionSection snapshot={fusionSnapshot} onSnapshot={setFusionSnapshot} />
        </div>
      )}

      {workspace === 'fpga' && (
        <div id="ws-panel-fpga" role="tabpanel" aria-labelledby="ws-tab-fpga" className="workspace-pane">
          <VcdViewer />
        </div>
      )}
    </div>
  );
}
