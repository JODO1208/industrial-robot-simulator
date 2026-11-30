import { ReactNode, useEffect, useState } from 'react';

export function Section({ title, children, defaultOpen = true, right }: { title: string; children: ReactNode; defaultOpen?: boolean; right?: ReactNode }) {
  const key = `robosim.section.${title}`;
  const [open, setOpen] = useState(() => {
    try { const v = localStorage.getItem(key); return v === null ? defaultOpen : v === '1'; } catch { return defaultOpen; }
  });
  useEffect(() => { try { localStorage.setItem(key, open ? '1' : '0'); } catch { /* ignore */ } }, [open, key]);
  return (
    <div className={`section ${open ? '' : 'closed'}`}>
      <header onClick={() => setOpen(!open)}>
        {title}
        {right && <span onClick={(e) => e.stopPropagation()} style={{ marginLeft: 'auto', textTransform: 'none', letterSpacing: 0 }}>{right}</span>}
        <span className="chev" style={right ? { marginLeft: 6 } : undefined}>▾</span>
      </header>
      <div className="body">{children}</div>
    </div>
  );
}

/** Number input that commits on blur / Enter (avoids replanning on every keystroke). */
export function NumberInput({ value, onChange, step = 1, min, max, digits = 1, title }: { value: number; onChange: (v: number) => void; step?: number; min?: number; max?: number; digits?: number; title?: string }) {
  const [text, setText] = useState(value.toFixed(digits));
  useEffect(() => setText(value.toFixed(digits)), [value, digits]);
  const commit = () => {
    const v = parseFloat(text.replace(',', '.'));
    if (!isFinite(v)) { setText(value.toFixed(digits)); return; }
    const c = Math.min(max ?? Infinity, Math.max(min ?? -Infinity, v));
    onChange(c);
    setText(c.toFixed(digits));
  };
  return (
    <input
      type="number"
      title={title}
      value={text}
      step={step}
      min={min}
      max={max}
      onChange={(e) => setText(e.target.value)}
      onBlur={commit}
      onKeyDown={(e) => { if (e.key === 'Enter') (e.target as HTMLInputElement).blur(); }}
    />
  );
}

export function Vec3Input({ value, onChange, labels = ['X', 'Y', 'Z'], scale = 1, digits = 0, step = 10 }: { value: number[]; onChange: (v: [number, number, number]) => void; labels?: string[]; scale?: number; digits?: number; step?: number }) {
  return (
    <div className="grid3">
      {[0, 1, 2].map((k) => (
        <label className="field" key={k}>
          <span>{labels[k]}</span>
          <NumberInput value={value[k] * scale} digits={digits} step={step} onChange={(v) => { const n = [...value] as [number, number, number]; n[k] = v / scale; onChange(n); }} />
        </label>
      ))}
    </div>
  );
}

export function Slider({ label, value, min, max, step, onChange, fmt, title }: { label: string; value: number; min: number; max: number; step: number; onChange: (v: number) => void; fmt?: (v: number) => string; title?: string }) {
  return (
    <div className="slider" title={title}>
      <label>{label}</label>
      <input type="range" min={min} max={max} step={step} value={value} onChange={(e) => onChange(parseFloat(e.target.value))} />
      <output>{fmt ? fmt(value) : value}</output>
    </div>
  );
}

export function Toggle({ label, checked, onChange, title }: { label: string; checked: boolean; onChange: (v: boolean) => void; title?: string }) {
  return (
    <label className="row" style={{ cursor: 'pointer' }} title={title}>
      <input type="checkbox" checked={checked} onChange={(e) => onChange(e.target.checked)} />
      <span>{label}</span>
    </label>
  );
}

export function Seg<T extends string>({ value, options, onChange }: { value: T; options: { v: T; label: string; title?: string }[]; onChange: (v: T) => void }) {
  return (
    <div className="seg">
      {options.map((o) => (
        <button key={o.v} className={o.v === value ? 'on' : ''} title={o.title} onClick={() => onChange(o.v)}>{o.label}</button>
      ))}
    </div>
  );
}

export function UtilBar({ value, limit = 1, color }: { value: number; limit?: number; color?: string }) {
  const pct = Math.min(1.25, Math.max(0, value)) / 1.25;
  const c = color ?? (value > limit ? 'var(--coll)' : value > 0.85 ? 'var(--warn)' : 'var(--ok)');
  return (
    <div className="bar">
      <i style={{ width: `${pct * 100}%`, background: c }} />
      <b style={{ left: `${(limit / 1.25) * 100}%` }} />
    </div>
  );
}

export const JOINT_COLORS = ['#38bdf8', '#f59e0b', '#a3e635', '#f472b6', '#a78bfa', '#2dd4bf'];
export const fmtMs = (s: number) => `${s.toFixed(2)} s`;
