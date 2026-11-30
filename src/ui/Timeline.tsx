import { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { useStore } from '../state/store';

const LEVEL_COLOR: Record<string, string> = { warning: '#f59e0b', critical: '#f97316', collision: '#ef4444', invalid: '#c084fc' };

export function Timeline() {
  const result = useStore((s) => s.result);
  const t = useStore((s) => s.t);
  const run = useStore((s) => s.run);
  const rate = useStore((s) => s.rate);
  const hoverT = useStore((s) => s.hoverT);
  const { play, pause, stopPlayback, reset, step, setRate, setT, setHoverT } = useStore.getState();
  const T = result?.samples.length ? result.samples[result.samples.length - 1].t : 0;
  const cv = useRef<HTMLCanvasElement>(null);
  const wrap = useRef<HTMLDivElement>(null);
  const [w, setW] = useState(600);
  const dragging = useRef(false);

  useLayoutEffect(() => {
    const ro = new ResizeObserver(() => wrap.current && setW(wrap.current.clientWidth));
    if (wrap.current) ro.observe(wrap.current);
    return () => ro.disconnect();
  }, []);

  useEffect(() => {
    const c = cv.current;
    if (!c) return;
    const dpr = window.devicePixelRatio || 1;
    const h = 28;
    c.width = w * dpr; c.height = h * dpr;
    const g = c.getContext('2d')!;
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    g.fillStyle = '#1a2332'; g.fillRect(0, 10, w, 8);
    if (result && T > 0) {
      // safety level strip
      const s = result.samples;
      for (let i = 0; i < s.length - 1; i++) {
        const col = LEVEL_COLOR[s[i].level];
        if (!col) continue;
        g.fillStyle = col;
        g.fillRect((s[i].t / T) * w, 10, Math.max(1, ((s[i + 1].t - s[i].t) / T) * w), 8);
      }
      // phase boundaries of the time scaling
      g.fillStyle = '#475569';
      for (const ph of result.timed?.phases() ?? []) g.fillRect((ph / T) * w, 6, 1, 16);
      // program steps: boundaries + step numbers, gripper actions highlighted
      for (const sg of result.segments ?? []) {
        const x0 = (sg.t0 / T) * w, x1 = (sg.t1 / T) * w;
        if (sg.kind !== 'move') { g.fillStyle = sg.kind === 'wait' ? 'rgba(148,163,184,0.35)' : 'rgba(163,230,53,0.45)'; g.fillRect(x0, 19, Math.max(1, x1 - x0), 3); }
        g.fillStyle = '#64748b'; g.fillRect(x0, 0, 1, 28);
        if (x1 - x0 > 12) { g.fillStyle = '#94a3b8'; g.font = '9px ui-monospace, Menlo, monospace'; g.textAlign = 'left'; g.textBaseline = 'top'; g.fillText(String(sg.index + 1), x0 + 2, 0); }
      }
      // progress
      g.fillStyle = 'rgba(56,189,248,0.35)'; g.fillRect(0, 10, (t / T) * w, 8);
      g.fillStyle = '#e2e8f0'; g.fillRect((t / T) * w - 1, 2, 2, 24);
      if (hoverT !== null) { g.fillStyle = '#38bdf8'; g.fillRect((hoverT / T) * w - 0.5, 4, 1, 20); }
    }
  }, [result, t, w, T, hoverT]);

  const tAt = (clientX: number) => {
    const r = cv.current!.getBoundingClientRect();
    return Math.max(0, Math.min(T, ((clientX - r.left) / r.width) * T));
  };
  const playing = run === 'playing';
  const dt = result?.samples.length && result.samples.length > 1 ? result.samples[1].t - result.samples[0].t : 0.01;

  return (
    <div className="timeline">
      <div className="btn-group">
        <button className="btn icon" title="Zurücksetzen (Home)" onClick={reset}>⏮</button>
        <button className="btn icon" title="Schritt zurück (←)" onClick={() => step(-1)}>◀︎|</button>
        <button className={`btn ${playing ? 'active' : 'primary'}`} style={{ minWidth: 86 }} title="Start / Pause (Leertaste)" onClick={() => (playing ? pause() : play())} disabled={run === 'stopped' || run === 'stopping' || !T}>
          {playing ? '❚❚ Pause' : run === 'paused' ? '▶ Weiter' : '▶ Start'}
        </button>
        <button className="btn icon" title="Schritt vor (→)" onClick={() => step(1)}>|▶︎</button>
        <button className="btn icon" title="Stopp (zurück auf t = 0)" onClick={stopPlayback}>■</button>
      </div>
      <div className="scrub" ref={wrap}>
        <canvas
          ref={cv}
          onMouseDown={(e) => { dragging.current = true; pause(); setT(tAt(e.clientX)); }}
          onMouseMove={(e) => { if (dragging.current) setT(tAt(e.clientX)); else setHoverT(tAt(e.clientX), [e.clientX, e.clientY]); }}
          onMouseUp={() => (dragging.current = false)}
          onMouseLeave={() => { dragging.current = false; setHoverT(null); }}
        />
      </div>
      <span className="time">{t.toFixed(2)} / {T.toFixed(2)} s</span>
      <select value={rate} onChange={(e) => setRate(parseFloat(e.target.value))} style={{ width: 74 }} title="Simulationsgeschwindigkeit">
        {[0.05, 0.1, 0.25, 0.5, 1, 2].map((r) => <option key={r} value={r}>{r}×</option>)}
      </select>
      <span className="hint mono" title="Abtastzeit der Trajektorie">Δt {(dt * 1000).toFixed(0)} ms</span>
    </div>
  );
}
