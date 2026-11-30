import { useEffect, useLayoutEffect, useRef, useState } from 'react';

export interface Series {
  label: string;
  color: string;
  y: ArrayLike<number>;
  x?: ArrayLike<number>;
  dashed?: boolean;
  width?: number;
  alpha?: number;
  /** Excluded from hover readout and autoscale. */
  ghost?: boolean;
}

export interface ChartProps {
  x: ArrayLike<number>;
  series: Series[];
  height?: number;
  unit?: string;
  limits?: { y: number; color: string; label?: string }[];
  bands?: { x0: number; x1: number; color: string }[];
  cursor?: number | null;
  hover?: number | null;
  onHover?: (x: number | null, clientX?: number, clientY?: number) => void;
  onSeek?: (x: number) => void;
  yMin?: number;
  yMax?: number;
  symmetric?: boolean;
  format?: (v: number) => string;
  xMax?: number;
}

const PAD = { l: 46, r: 8, t: 6, b: 18 };

function niceTicks(min: number, max: number, count = 5): number[] {
  const span = max - min || 1;
  const step0 = span / count;
  const mag = Math.pow(10, Math.floor(Math.log10(step0)));
  const step = [1, 2, 2.5, 5, 10].map((m) => m * mag).find((s) => s >= step0) ?? step0;
  const out: number[] = [];
  for (let v = Math.ceil(min / step) * step; v <= max + 1e-9; v += step) out.push(Math.abs(v) < 1e-12 ? 0 : v);
  return out;
}

const fmtDefault = (v: number) => (Math.abs(v) >= 1000 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2));

/** Lightweight canvas time-series chart with cursor, hover readout, limit lines and bands. */
export function TimeChart(p: ChartProps) {
  const wrap = useRef<HTMLDivElement>(null);
  const cv = useRef<HTMLCanvasElement>(null);
  const base = useRef<HTMLCanvasElement | null>(null);
  const [w, setW] = useState(400);
  const h = p.height ?? 150;
  const geom = useRef({ x0: 0, x1: 1, y0: 0, y1: 1 });

  useLayoutEffect(() => {
    const el = wrap.current;
    if (!el) return;
    const ro = new ResizeObserver(() => setW(Math.max(120, Math.floor(el.clientWidth))));
    ro.observe(el);
    setW(Math.max(120, Math.floor(el.clientWidth)));
    return () => ro.disconnect();
  }, []);

  // ---- static layer
  useEffect(() => {
    const dpr = window.devicePixelRatio || 1;
    const c = base.current ?? document.createElement('canvas');
    base.current = c;
    c.width = w * dpr; c.height = h * dpr;
    const g = c.getContext('2d')!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    const n = p.x.length;
    const x0 = 0, x1 = (p.xMax ?? (n ? p.x[n - 1] : 1)) || 1;
    let y0 = Infinity, y1 = -Infinity;
    for (const s of p.series) {
      if (s.ghost) continue;
      for (let i = 0; i < s.y.length; i++) { const v = s.y[i]; if (isFinite(v)) { if (v < y0) y0 = v; if (v > y1) y1 = v; } }
    }
    for (const l of p.limits ?? []) { y0 = Math.min(y0, l.y); y1 = Math.max(y1, l.y); }
    if (!isFinite(y0)) { y0 = -1; y1 = 1; }
    if (p.yMin !== undefined) y0 = p.yMin;
    if (p.yMax !== undefined) y1 = p.yMax;
    if (p.symmetric) { const m = Math.max(Math.abs(y0), Math.abs(y1)); y0 = -m; y1 = m; }
    if (y1 - y0 < 1e-9) { y0 -= 1; y1 += 1; }
    const padY = (y1 - y0) * 0.06;
    if (p.yMin === undefined) y0 -= padY;
    if (p.yMax === undefined) y1 += padY;
    geom.current = { x0, x1, y0, y1 };
    const X = (v: number) => PAD.l + ((v - x0) / (x1 - x0)) * (w - PAD.l - PAD.r);
    const Y = (v: number) => PAD.t + (1 - (v - y0) / (y1 - y0)) * (h - PAD.t - PAD.b);

    // bands
    for (const b of p.bands ?? []) { g.fillStyle = b.color; g.fillRect(X(b.x0), PAD.t, Math.max(1, X(b.x1) - X(b.x0)), h - PAD.t - PAD.b); }
    // grid
    g.strokeStyle = '#1e293b'; g.lineWidth = 1; g.fillStyle = '#6b7a92'; g.font = '10px ui-monospace, Menlo, monospace';
    g.textAlign = 'right'; g.textBaseline = 'middle';
    for (const t of niceTicks(y0, y1, Math.max(2, Math.floor(h / 34)))) {
      g.beginPath(); g.moveTo(PAD.l, Y(t) + 0.5); g.lineTo(w - PAD.r, Y(t) + 0.5); g.stroke();
      g.fillText((p.format ?? fmtDefault)(t), PAD.l - 4, Y(t));
    }
    g.textAlign = 'center'; g.textBaseline = 'top';
    for (const t of niceTicks(x0, x1, Math.max(2, Math.floor(w / 80)))) {
      g.beginPath(); g.moveTo(X(t) + 0.5, PAD.t); g.lineTo(X(t) + 0.5, h - PAD.b); g.stroke();
      g.fillText(`${t.toFixed(t < 10 ? 1 : 0)}s`, X(t), h - PAD.b + 3);
    }
    if (y0 < 0 && y1 > 0) { g.strokeStyle = '#334155'; g.beginPath(); g.moveTo(PAD.l, Y(0) + 0.5); g.lineTo(w - PAD.r, Y(0) + 0.5); g.stroke(); }
    if (p.unit) { g.save(); g.fillStyle = '#6b7a92'; g.textAlign = 'left'; g.textBaseline = 'top'; g.fillText(p.unit, 4, 2); g.restore(); }
    // limits
    for (const l of p.limits ?? []) {
      g.strokeStyle = l.color; g.setLineDash([5, 4]); g.lineWidth = 1;
      g.beginPath(); g.moveTo(PAD.l, Y(l.y) + 0.5); g.lineTo(w - PAD.r, Y(l.y) + 0.5); g.stroke(); g.setLineDash([]);
      if (l.label) { g.fillStyle = l.color; g.textAlign = 'right'; g.textBaseline = 'bottom'; g.fillText(l.label, w - PAD.r - 2, Y(l.y) - 1); }
    }
    // series
    g.save();
    g.beginPath(); g.rect(PAD.l, PAD.t, w - PAD.l - PAD.r, h - PAD.t - PAD.b); g.clip();
    for (const s of p.series) {
      const xs = s.x ?? p.x;
      g.strokeStyle = s.color; g.globalAlpha = s.alpha ?? 1; g.lineWidth = s.width ?? 1.5; g.setLineDash(s.dashed ? [4, 3] : []);
      g.beginPath();
      const m = Math.min(xs.length, s.y.length);
      for (let i = 0; i < m; i++) { const px = X(xs[i]), py = Y(s.y[i]); if (i) g.lineTo(px, py); else g.moveTo(px, py); }
      g.stroke();
    }
    g.restore();
    g.globalAlpha = 1; g.setLineDash([]);
    draw();
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [w, h, p.x, p.series, p.limits, p.bands, p.yMin, p.yMax, p.symmetric, p.unit, p.xMax]);

  // ---- overlay (cursor / hover)
  const draw = () => {
    const c = cv.current, b = base.current;
    if (!c || !b) return;
    const dpr = window.devicePixelRatio || 1;
    if (c.width !== w * dpr) { c.width = w * dpr; c.height = h * dpr; }
    const g = c.getContext('2d')!;
    g.setTransform(1, 0, 0, 1, 0, 0);
    g.clearRect(0, 0, c.width, c.height);
    g.drawImage(b, 0, 0);
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const { x0, x1, y0, y1 } = geom.current;
    const X = (v: number) => PAD.l + ((v - x0) / (x1 - x0)) * (w - PAD.l - PAD.r);
    const Y = (v: number) => PAD.t + (1 - (v - y0) / (y1 - y0)) * (h - PAD.t - PAD.b);
    if (p.cursor !== null && p.cursor !== undefined) {
      g.strokeStyle = '#e2e8f0'; g.lineWidth = 1;
      g.beginPath(); g.moveTo(X(p.cursor) + 0.5, PAD.t); g.lineTo(X(p.cursor) + 0.5, h - PAD.b); g.stroke();
    }
    if (p.hover !== null && p.hover !== undefined && p.x.length) {
      const hx = X(p.hover);
      g.strokeStyle = '#38bdf8'; g.setLineDash([3, 3]);
      g.beginPath(); g.moveTo(hx + 0.5, PAD.t); g.lineTo(hx + 0.5, h - PAD.b); g.stroke(); g.setLineDash([]);
      // values at hover
      const n = p.x.length;
      const dt = n > 1 ? (p.x[n - 1] - p.x[0]) / (n - 1) : 1;
      const lines: { c: string; t: string }[] = [];
      for (const s of p.series) {
        if (s.ghost) continue;
        const xs = s.x ?? p.x;
        const i = s.x ? nearestIndex(xs, p.hover) : Math.max(0, Math.min(s.y.length - 1, Math.round((p.hover - p.x[0]) / dt)));
        const v = s.y[i];
        if (v === undefined) continue;
        g.fillStyle = s.color; g.beginPath(); g.arc(hx, Y(v), 2.5, 0, Math.PI * 2); g.fill();
        lines.push({ c: s.color, t: `${s.label} ${(p.format ?? fmtDefault)(v)}` });
      }
      g.font = '10.5px ui-monospace, Menlo, monospace';
      const bw = Math.max(...lines.map((l) => g.measureText(l.t).width), 40) + 16;
      const bh = lines.length * 13 + 6;
      const bx = hx + 8 + bw > w ? hx - 8 - bw : hx + 8;
      g.fillStyle = 'rgba(10,15,22,0.9)'; g.strokeStyle = '#2f3d55';
      g.fillRect(bx, PAD.t + 2, bw, bh); g.strokeRect(bx + 0.5, PAD.t + 2.5, bw, bh);
      g.textAlign = 'left'; g.textBaseline = 'top';
      lines.forEach((l, k) => { g.fillStyle = l.c; g.fillRect(bx + 5, PAD.t + 8 + k * 13, 6, 3); g.fillStyle = '#dbe4f0'; g.fillText(l.t, bx + 14, PAD.t + 5 + k * 13); });
    }
  };
  useEffect(draw);
  // clear a hover state owned by this chart when it unmounts (e.g. tab switch)
  const onHoverRef = useRef(p.onHover);
  onHoverRef.current = p.onHover;
  useEffect(() => () => onHoverRef.current?.(null), []);

  const toX = (clientX: number) => {
    const r = cv.current!.getBoundingClientRect();
    const { x0, x1 } = geom.current;
    const v = x0 + ((clientX - r.left - PAD.l) / (r.width - PAD.l - PAD.r)) * (x1 - x0);
    return Math.max(x0, Math.min(x1, v));
  };

  return (
    <div ref={wrap} style={{ width: '100%', height: h, position: 'relative' }}>
      <canvas
        ref={cv}
        style={{ width: w, height: h, cursor: 'crosshair' }}
        onMouseMove={(e) => p.onHover?.(toX(e.clientX), e.clientX, e.clientY)}
        onMouseLeave={() => p.onHover?.(null)}
        onClick={(e) => p.onSeek?.(toX(e.clientX))}
      />
    </div>
  );
}

function nearestIndex(xs: ArrayLike<number>, x: number) {
  let lo = 0, hi = xs.length - 1;
  while (hi - lo > 1) { const m = (lo + hi) >> 1; if (xs[m] < x) lo = m; else hi = m; }
  return Math.abs(xs[lo] - x) < Math.abs(xs[hi] - x) ? lo : hi;
}
