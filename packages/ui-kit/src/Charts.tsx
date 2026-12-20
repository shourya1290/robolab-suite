import React, { useEffect, useRef } from 'react';

export interface SeriesConfig {
  label: string;
  color: string;
  values: readonly number[];
}

export const SparklineChart: React.FC<{
  series: readonly SeriesConfig[];
  height?: number;
  maxValue?: number;
  title?: string;
}> = ({ series, height = 56, maxValue, title }) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const w = canvas.width;
    const h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    ctx.fillStyle = 'rgba(7, 11, 20, 0.72)';
    ctx.fillRect(0, 0, w, h);

    // Subtle baseline grid
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
    ctx.lineWidth = 1;
    for (let g = 1; g < 4; g++) {
      const y = (g / 4) * h;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }

    let yMax = maxValue ?? 1e-3;
    let yMin = 0;
    for (const s of series) {
      for (const v of s.values) {
        if (v > yMax) yMax = v;
        if (v < yMin) yMin = v;
      }
    }
    const span = Math.max(1e-4, yMax - yMin);

    for (const s of series) {
      if (s.values.length < 2) continue;
      ctx.strokeStyle = s.color;
      ctx.lineWidth = 1.6;
      ctx.beginPath();
      for (let i = 0; i < s.values.length; i++) {
        const x = (i / Math.max(1, s.values.length - 1)) * (w - 4) + 2;
        const y = h - 4 - ((s.values[i] - yMin) / span) * (h - 8);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
    }
  }, [series, maxValue]);

  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: 4 }}>
      {title && (
        <div style={{ display: 'flex', justifyContent: 'space-between', alignItems: 'center', fontSize: 10 }}>
          <span style={{ color: 'var(--rs-text-muted)', fontWeight: 700 }}>{title}</span>
          <span style={{ display: 'flex', gap: 8 }}>
            {series.map((s) => (
              <span key={s.label} style={{ color: s.color, fontFamily: 'var(--rs-font-mono)' }}>
                ● {s.label}
              </span>
            ))}
          </span>
        </div>
      )}
      <canvas
        ref={canvasRef}
        width={260}
        height={height}
        style={{ width: '100%', height, borderRadius: 6, border: '1px solid var(--rs-border)' }}
      />
    </div>
  );
};

export interface BarItem {
  label: string;
  value: number;
  color: string;
  max?: number;
}

export const CompactBarChart: React.FC<{
  items: readonly BarItem[];
  unit?: string;
}> = ({ items, unit = '' }) => {
  const maxVal = items.reduce((m, it) => Math.max(m, it.max ?? Math.abs(it.value), 1), 1);

  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: 4 }}>
      {items.map((it) => {
        const pct = Math.min(100, Math.max(0, (Math.abs(it.value) / maxVal) * 100));
        return (
          <div key={it.label} style={{ display: 'grid', gridTemplateColumns: '62px 1fr 52px', alignItems: 'center', gap: 6, fontSize: 11 }}>
            <span className="rs-mono" style={{ color: 'var(--rs-text-muted)', overflow: 'hidden', textOverflow: 'ellipsis', whiteSpace: 'nowrap' }}>
              {it.label}
            </span>
            <div style={{ height: 7, borderRadius: 99, background: 'rgba(148,163,184,0.16)', overflow: 'hidden' }}>
              <div style={{ width: `${pct}%`, height: '100%', background: it.color, borderRadius: 99 }} />
            </div>
            <span className="rs-mono" style={{ textAlign: 'right', color: 'var(--rs-text)' }}>
              {it.value.toFixed(1)}{unit}
            </span>
          </div>
        );
      })}
    </div>
  );
};
