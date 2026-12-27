import { useEffect, useRef, useState } from 'react';
import { useStore, type Telemetry } from '../store/store';

/** Telemetry snapshot re-read at most every `ms`, so panels do not re-render at 10 Hz. */
export function useTelemetry(ms = 500): Telemetry {
  const [, setV] = useState(useStore.getState().version);
  useEffect(() => {
    const id = setInterval(() => setV(useStore.getState().version), ms);
    return () => clearInterval(id);
  }, [ms]);
  return useStore.getState().data;
}

/** Poll an async getter; keeps the last good value and reports the last error. */
export function usePoll<T>(fn: () => Promise<T>, ms: number, deps: unknown[]) {
  const [value, setValue] = useState<T | null>(null);
  const [error, setError] = useState<string | null>(null);
  const ref = useRef(fn);
  ref.current = fn;
  useEffect(() => {
    let live = true;
    const run = () =>
      ref.current().then(
        (v) => live && (setValue(v), setError(null)),
        (e: Error) => live && setError(e.message),
      );
    void run();
    const id = setInterval(run, ms);
    return () => {
      live = false;
      clearInterval(id);
    };
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [ms, ...deps]);
  return { value, error };
}
