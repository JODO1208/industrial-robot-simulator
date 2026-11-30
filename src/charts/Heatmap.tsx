import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { SimulationResult } from '../core/sim/simulate';

/** Utilisation colour scale: dark blue (0) -> teal -> amber (85 %) -> red (>= 100 %). */
export function utilToRGB(u: number): [number, number, number] {
  const stops: [number, [number, number, number]][] = [
    [0, [15, 30, 50]], [0.4, [20, 120, 140]], [0.7, [80, 190, 120]], [0.85, [245, 158, 11]], [1.0, [239, 68, 68]], [1.3, [255, 0, 90]],
  ];
  const x = Math.max(0, Math.min(1.3, u));
  for (let i = 1; i < stops.length; i++) {
    if (x <= stops[i][0]) {
      const [a, ca] = stops[i - 1], [b, cb] = stops[i];
      const f = (x - a) / (b - a);
      return [0, 1, 2].map((k) => Math.round(ca[k] + (cb[k] - ca[k]) * f)) as [number, number, number];
    }
  }
  return stops[stops.length - 1][1];
}

export function Heatmap({ result, names, cursor, onSeek, onHover }: { result: SimulationResult; names: string[]; cursor: number; onSeek: (t: number) => void; onHover: (t: number | null, cx?: number, cy?: number) => void }) {
  const wrap = useRef<HTMLDivElement>(null);
  const cv = useRef<HTMLCanvasElement>(null);
  const [w, setW] = useState(400);
  const rowH = 20, padL = 34, padB = 16;
  const h = names.length * rowH + padB + 18;
  useLayoutEffect(() => {
    const ro = new ResizeObserver(() => wrap.current && setW(wrap.current.clientWidth));
    if (wrap.current) ro.observe(wrap.current);
    return () => ro.disconnect();
  }, []);
  useEffect(() => {
    const c = cv.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1;
    c.width = w * dpr; c.height = h * dpr;
    const g = c.getContext('2d')!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    const s = result.samples;
    const T = s[s.length - 1].t || 1;
    const W = w - padL - 4;
    const cols = Math.min(s.length, Math.floor(W));
    for (let r = 0; r < names.length; r++) {
      for (let cI = 0; cI < cols; cI++) {
        const i0 = Math.floor((cI / cols) * s.length), i1 = Math.max(i0 + 1, Math.floor(((cI + 1) / cols) * s.length));
        let u = 0;
        for (let i = i0; i < i1 && i < s.length; i++) u = Math.max(u, s[i].util[r]);
        const [R, G, B] = utilToRGB(u);
        g.fillStyle = `rgb(${R},${G},${B})`;
        g.fillRect(padL + (cI / cols) * W, r * rowH, W / cols + 0.6, rowH - 2);
      }
      g.fillStyle = '#9aa9bf'; g.font = '11px ui-monospace, Menlo, monospace'; g.textAlign = 'right'; g.textBaseline = 'middle';
      g.fillText(names[r], padL - 6, r * rowH + rowH / 2 - 1);
    }
    g.fillStyle = '#e2e8f0';
    g.fillRect(padL + (cursor / T) * W - 1, 0, 2, names.length * rowH);
    // time ticks
    g.fillStyle = '#6b7a92'; g.textAlign = 'center'; g.textBaseline = 'top'; g.font = '10px ui-monospace, Menlo, monospace';
    for (let k = 0; k <= 5; k++) g.fillText(`${((T * k) / 5).toFixed(1)}s`, padL + (W * k) / 5, names.length * rowH + 2);
    // colour legend
    const ly = names.length * rowH + padB + 2;
    for (let k = 0; k < 130; k++) { const [R, G, B] = utilToRGB(k / 100); g.fillStyle = `rgb(${R},${G},${B})`; g.fillRect(padL + k * 1.5, ly, 1.6, 8); }
    g.fillStyle = '#6b7a92'; g.textAlign = 'left'; g.textBaseline = 'top';
    g.fillText('0 %', padL + 200, ly - 1); g.fillText('… 85 % … 100 % … 130 %', padL + 230, ly - 1);
  }, [result, w, h, cursor, names]);

  const tAt = (clientX: number) => {
    const r = cv.current!.getBoundingClientRect();
    const T = result.samples[result.samples.length - 1].t;
    return Math.max(0, Math.min(T, ((clientX - r.left - padL) / (r.width - padL - 4)) * T));
  };
  return (
    <div ref={wrap} style={{ width: '100%' }}>
      <canvas ref={cv} style={{ width: w, height: h, cursor: 'crosshair' }} onClick={(e) => onSeek(tAt(e.clientX))} onMouseMove={(e) => onHover(tAt(e.clientX), e.clientX, e.clientY)} onMouseLeave={() => onHover(null)} />
    </div>
  );
}
