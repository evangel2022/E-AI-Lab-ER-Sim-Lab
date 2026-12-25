import { useId } from 'react';

interface SparklineProps {
  values: Array<number | null>;
  width?: number;
  height?: number;
  stroke?: string;
  label?: string;
}

/** Tiny SVG trace built from real state samples — no simulated series. */
export function Sparkline({
  values,
  width = 320,
  height = 38,
  stroke = '#ff7a1a',
  label = 'Root height trend',
}: SparklineProps) {
  const gradientId = useId().replace(/:/g, '');
  const finite = values.filter((value): value is number => typeof value === 'number' && Number.isFinite(value));

  if (finite.length < 2) {
    return (
      <div className="spark spark--empty" style={{ height }}>
        <span>COLLECTING LIVE TRACE</span>
      </div>
    );
  }

  let min = Math.min(...finite);
  let max = Math.max(...finite);
  if (max - min < 1e-5) {
    max = min + 0.02;
    min -= 0.02;
  }
  const span = max - min;
  min -= span * 0.16;
  max += span * 0.16;

  const count = values.length;
  const xAt = (index: number) => (index / Math.max(1, count - 1)) * width;
  const yAt = (value: number) => height - 3 - ((value - min) / (max - min)) * (height - 6);

  let line = '';
  let started = false;
  let firstX: number | null = null;
  let lastX: number | null = null;
  let lastY: number | null = null;
  let hasInnerGap = false;
  let seenValue = false;
  let missingAfterValue = false;

  values.forEach((value, index) => {
    if (typeof value !== 'number' || !Number.isFinite(value)) {
      if (seenValue) missingAfterValue = true;
      started = false;
      return;
    }
    if (missingAfterValue) hasInnerGap = true;
    seenValue = true;
    const x = xAt(index);
    const y = yAt(value);
    line += `${started ? 'L' : 'M'}${x.toFixed(1)},${y.toFixed(1)} `;
    if (firstX === null) firstX = x;
    lastX = x;
    lastY = y;
    started = true;
  });

  const area = hasInnerGap
    ? ''
    : `${line}L${(lastX ?? width).toFixed(1)},${height} L${(firstX ?? 0).toFixed(1)},${height} Z`;

  return (
    <svg
      className="spark"
      viewBox={`0 0 ${width} ${height}`}
      preserveAspectRatio="none"
      role="img"
      aria-label={label}
    >
      <defs>
        <linearGradient id={gradientId} x1="0" y1="0" x2="0" y2="1">
          <stop offset="0%" stopColor={stroke} stopOpacity="0.3" />
          <stop offset="100%" stopColor={stroke} stopOpacity="0" />
        </linearGradient>
      </defs>
      <line x1="0" y1={height - 1} x2={width} y2={height - 1} stroke="rgba(226,234,242,0.12)" strokeWidth="1" />
      <line
        x1="0"
        y1={height / 2}
        x2={width}
        y2={height / 2}
        stroke="rgba(226,234,242,0.07)"
        strokeWidth="1"
        strokeDasharray="2 5"
      />
      {area ? <path d={area} fill={`url(#${gradientId})`} /> : null}
      <path d={line} fill="none" stroke={stroke} strokeWidth="1.7" strokeLinejoin="round" strokeLinecap="round" vectorEffect="non-scaling-stroke" />
      {lastX !== null && lastY !== null ? (
        <circle cx={lastX} cy={lastY} r="2.4" fill={stroke} stroke="#0c1118" strokeWidth="1.2" />
      ) : null}
    </svg>
  );
}
