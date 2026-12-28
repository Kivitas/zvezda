import type {
  DataSource,
  Envelope,
  FpgaUtilization,
  FusionFaultRequest,
  FusionFaultResponse,
  FusionSnapshot,
  VcdData,
} from '../types';

async function req<T>(path: string, body?: unknown, timeoutMs = 8000, signal?: AbortSignal): Promise<T> {
  const controller = new AbortController();
  const onParentAbort = () => controller.abort();
  if (signal) {
    if (signal.aborted) controller.abort();
    else signal.addEventListener('abort', onParentAbort, { once: true });
  }
  const timer = setTimeout(() => controller.abort(), timeoutMs);
  try {
    const res = await fetch(path, {
      method: body === undefined ? 'GET' : 'POST',
      headers: body === undefined ? undefined : { 'Content-Type': 'application/json' },
      body: body === undefined ? undefined : JSON.stringify(body),
      signal: controller.signal,
    });
    if (!res.ok) {
      const detail = await res.text().catch(() => '');
      throw new Error(`${path} returned ${res.status} ${detail.slice(0, 200)}`);
    }
    return (await res.json()) as T;
  } finally {
    clearTimeout(timer);
    signal?.removeEventListener('abort', onParentAbort);
  }
}

export const httpSource: DataSource = {
  mock: false,
  health: () => req('/api/health', undefined, 1500),
  model: () => req('/api/model'),
  scenarios: () => req('/api/scenarios'),
  incidents: () => req('/api/incidents'),
  incident: (id, reveal) => req(`/api/incidents/${encodeURIComponent(id)}${reveal ? '?reveal=1' : ''}`),
  forecast: (h) => req(`/api/forecast?horizon_s=${h}`),
  runScenario: (id) => req(`/api/scenarios/${encodeURIComponent(id)}/run`, {}),
  simControl: (action, speed) => req('/api/sim/control', { action, speed }),
  setLoad: (group, power_w) => req('/api/loads', { group, power_w }),
  injectFault: (f) => req('/api/faults', f),
  tc: (r) => req('/api/tc', r),
  subscribe(onBatch, onLink) {
    let ws: WebSocket | null = null;
    let timer: ReturnType<typeof setTimeout> | undefined;
    let closed = false;
    let delay = 500;
    const open = () => {
      if (closed) return;
      const proto = location.protocol === 'https:' ? 'wss' : 'ws';
      ws = new WebSocket(`${proto}://${location.host}/ws/telemetry`);
      ws.onopen = () => {
        if (closed) {
          ws?.close();
          return;
        }
        delay = 500;
        onLink(true);
      };
      ws.onmessage = (m) => {
        if (closed) return;
        try {
          const data = JSON.parse(String(m.data)) as { batch?: Envelope[] };
          if (data.batch) onBatch(data.batch);
        } catch (err) {
          console.warn('bad telemetry frame', err);
        }
      };
      ws.onclose = () => {
        if (closed) return;
        onLink(false);
        timer = setTimeout(open, delay);
        delay = Math.min(delay * 2, 5000);
      };
    };
    open();
    return () => {
      closed = true;
      clearTimeout(timer);
      ws?.close();
    };
  },
};

export function fetchFpgaVcd(signal?: AbortSignal): Promise<VcdData> {
  return req<VcdData>('/api/fpga/vcd', undefined, 8000, signal);
}

export function fetchFpgaUtilization(signal?: AbortSignal): Promise<FpgaUtilization> {
  return req<FpgaUtilization>('/api/fpga/utilization', undefined, 8000, signal);
}

export function fetchFusion(step = 1): Promise<FusionSnapshot> {
  const clamped = Math.max(0, Math.min(20, Math.round(step)));
  return req<FusionSnapshot>(`/api/fusion?step=${clamped}`);
}

export function postFusionFault(body: FusionFaultRequest): Promise<FusionFaultResponse> {
  return req<FusionFaultResponse>('/api/fusion/fault', body);
}

