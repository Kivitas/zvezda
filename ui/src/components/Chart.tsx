import { useEffect, useRef } from 'react';
import uPlot from 'uplot';
import { fmtT } from '../lib/theme';

export interface Line {
  label: string;
  color: string;
  dash?: number[];
  width?: number;
  spanGaps?: boolean;
}
export interface Marker {
  t: number;
  color: string;
}

interface Props {
  /** [x seconds, ...one column per line]; NaN = gap */
  data: number[][];
  lines: Line[];
  /** indices (1-based series) of the upper and lower edge of a filled band */
  band?: [number, number];
  bandColor?: string;
  markers?: Marker[];
  range?: [number, number] | null;
}

const AXIS = { stroke: '#7f92b0', grid: { stroke: '#16233a', width: 1 }, ticks: { show: false }, font: '10px "IBM Plex Mono"' };

export function Chart({ data, lines, band, bandColor, markers = [], range }: Props) {
  const host = useRef<HTMLDivElement>(null);
  const plot = useRef<uPlot | null>(null);
  const live = useRef({ markers, range });
  live.current = { markers, range };
  const shape = lines.map((l) => l.label + l.color).join('|');

  useEffect(() => {
    const el = host.current!;
    const u = new uPlot(
      {
        width: el.clientWidth || 300,
        height: el.clientHeight || 120,
        legend: { show: false },
        cursor: { drag: { x: false, y: false }, points: { size: 6 } },
        scales: {
          x: {
            time: false,
            range: (_u, min, max) => {
              if (live.current.range) return live.current.range;
              if (min == null || max == null) return [0, 1];
              return [min, max > min ? max : min + 1];
            },
          },
          y: {
            range: (_u, min, max) => {
              if (min == null || max == null) return [0, 1];
              const pad = Math.max((max - min) * 0.12, 0.2);
              return [min - pad, max + pad];
            },
          },
        },
        axes: [
          { ...AXIS, size: 22, space: 70, values: (_u, v) => v.map((s) => fmtT(s * 1e6).slice(3)) },
          { ...AXIS, size: 40, space: 16 },
        ],
        series: [
          {},
          ...lines.map((l) => ({ label: l.label, stroke: l.color, width: l.width ?? 1.4, dash: l.dash, spanGaps: l.spanGaps, points: { show: false } })),
        ],
        bands: band ? [{ series: band, fill: bandColor }] : [],
        hooks: {
          draw: [
            (p) => {
              const { ctx, bbox } = p;
              ctx.save();
              ctx.lineWidth = 1;
              for (const m of live.current.markers) {
                const x = p.valToPos(m.t, 'x', true);
                if (x < bbox.left || x > bbox.left + bbox.width) continue;
                ctx.strokeStyle = m.color;
                ctx.setLineDash([3, 3]);
                ctx.beginPath();
                ctx.moveTo(x, bbox.top);
                ctx.lineTo(x, bbox.top + bbox.height);
                ctx.stroke();
                ctx.fillStyle = m.color;
                ctx.fillRect(x - 3, bbox.top, 6, 4);
              }
              ctx.restore();
            },
          ],
        },
      },
      data as uPlot.AlignedData,
      el,
    );
    plot.current = u;
    const ro = new ResizeObserver(() => {
      if (el.clientWidth > 0 && el.clientHeight > 0) u.setSize({ width: el.clientWidth, height: el.clientHeight });
    });
    ro.observe(el);
    return () => {
      ro.disconnect();
      u.destroy();
      plot.current = null;
    };
    // the plot is rebuilt only when the set of series changes; data flows through setData
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [shape, bandColor]);

  useEffect(() => {
    plot.current?.setData(data as uPlot.AlignedData);
  });

  return <div className="chart" ref={host} />;
}
