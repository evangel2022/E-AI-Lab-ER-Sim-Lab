export function clamp(value: number, min: number, max: number): number {
  return Math.min(max, Math.max(min, value));
}

export function lerp(a: number, b: number, t: number): number {
  return a + (b - a) * t;
}

/** Format a finite number with fixed decimals; otherwise an em dash. */
export function fixed(value: unknown, digits = 2, fallback = '—'): string {
  return typeof value === 'number' && Number.isFinite(value) ? value.toFixed(digits) : fallback;
}

/** Signed readout, e.g. +0.420 / −0.420 (true minus sign for the mono face). */
export function signed(value: unknown, digits = 3, fallback = '—'): string {
  if (typeof value !== 'number' || !Number.isFinite(value)) return fallback;
  const text = Math.abs(value).toFixed(digits);
  return `${value < 0 ? '−' : '+'}${text}`;
}

export function pad2(value: number | string | undefined, fallback = '00'): string {
  if (value === undefined || value === null) return fallback;
  return String(value).padStart(2, '0');
}

/** "g1/left_ankle_link" → "left_ankle_link", keeps the full string for non-paths. */
export function shortBodyName(name: string | undefined): string {
  if (!name) return '—';
  const parts = name.split('/');
  return parts.length > 1 ? parts.slice(1).join('/') : name;
}

export function pct(value: number, min: number, max: number): number {
  if (!Number.isFinite(value) || max <= min) return 0;
  return clamp((value - min) / (max - min), 0, 1) * 100;
}

export function formatLocalTime(date = new Date()): string {
  return date.toLocaleTimeString('en-GB', { hour12: false });
}

export function easeInOutCubic(t: number): number {
  return t < 0.5 ? 4 * t * t * t : 1 - Math.pow(-2 * t + 2, 3) / 2;
}

export function hexToRgb(hex: string | undefined, fallback = '#ff7a1a'): [number, number, number] {
  const raw = (hex ?? fallback).trim();
  const short = /^#?([0-9a-f]{3})$/i.exec(raw);
  const full = /^#?([0-9a-f]{6})$/i.exec(raw);
  const value = short
    ? short[1]
        .split('')
        .map((c) => c + c)
        .join('')
    : full?.[1] ?? fallback.replace('#', '');
  return [
    parseInt(value.slice(0, 2), 16) / 255,
    parseInt(value.slice(2, 4), 16) / 255,
    parseInt(value.slice(4, 6), 16) / 255,
  ];
}
