import type { SVGProps } from 'react';

type IconProps = SVGProps<SVGSVGElement> & { size?: number };

function base({ size = 16, ...rest }: IconProps) {
  return {
    width: size,
    height: size,
    viewBox: '0 0 24 24',
    fill: 'none',
    stroke: 'currentColor',
    strokeWidth: 1.6,
    strokeLinecap: 'round' as const,
    strokeLinejoin: 'round' as const,
    'aria-hidden': true,
    focusable: false as const,
    ...rest,
  };
}

export function BrandGlyph({ size = 30, ...rest }: IconProps) {
  return (
    <svg
      width={size}
      height={size}
      viewBox="0 0 40 40"
      fill="none"
      aria-hidden="true"
      focusable="false"
      {...rest}
    >
      <rect x="0.75" y="0.75" width="38.5" height="38.5" rx="8.5" stroke="currentColor" strokeOpacity="0.26" />
      <circle
        cx="20"
        cy="20"
        r="11.2"
        stroke="currentColor"
        strokeOpacity="0.82"
        strokeWidth="1.5"
        strokeDasharray="48 24"
        strokeLinecap="round"
        transform="rotate(-64 20 20)"
      />
      <path d="M20 8.8a11.2 11.2 0 0 1 10.6 7.7" stroke="#ff7a1a" strokeWidth="2.6" strokeLinecap="round" />
      <path d="M20 14.6v10.8M14.6 20h10.8" stroke="currentColor" strokeWidth="1.4" strokeLinecap="round" />
      <circle cx="20" cy="20" r="2.15" fill="#ff7a1a" />
    </svg>
  );
}

export function WaveIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M4 13c1.5-4.2 4.6-7 8-6.2 2.8.6 4.6 3.1 4.1 5.2-.3 1.6-1.8 2.4-3 1.7" />
      <path d="M4 17.2c2 0 3.4-1 4.5-2.6" />
      <path d="M14.8 15.6c1.8 2.1 3.7 3.1 5.7 3.3" />
      <path d="M16.2 7.4 18 5M19.4 11l2.6-.8" />
    </svg>
  );
}

export function ResetIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M4.6 11.8a7.6 7.6 0 1 1 2.2 6" />
      <path d="M4.2 6.6v5.2h5.2" />
    </svg>
  );
}

export function PauseIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M8.4 5.6v12.8M15.6 5.6v12.8" strokeWidth="2.2" />
    </svg>
  );
}

export function PlayIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M8.2 5.4 18.4 12 8.2 18.6V5.4Z" fill="currentColor" stroke="none" />
    </svg>
  );
}

export function ClashIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M3 12h4.2M16.8 12H21" />
      <path d="m7.6 8 4 4-4 4" />
      <path d="m16.4 8-4 4 4 4" />
      <path d="M12 5.4 9.8 8M12 5.4 14.2 8M12 18.6 9.8 16M12 18.6l2.2-2.4" />
    </svg>
  );
}

export function CameraIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M4 8.4V5.6a1.6 1.6 0 0 1 1.6-1.6h2.8M15.6 4h2.8A1.6 1.6 0 0 1 20 5.6v2.8M20 15.6v2.8a1.6 1.6 0 0 1-1.6 1.6h-2.8M8.4 20H5.6A1.6 1.6 0 0 1 4 18.4v-2.8" />
      <circle cx="12" cy="12" r="3.2" />
    </svg>
  );
}

export function ArrowUpRight(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M7 17 17 7M8.6 7H17v8.4" />
    </svg>
  );
}

export function AlertIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M12 4.4 21 19.6H3L12 4.4Z" />
      <path d="M12 10v4.2M12 16.9v.2" />
    </svg>
  );
}

export function MouseIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <rect x="7.2" y="3.6" width="9.6" height="16.8" rx="4.8" />
      <path d="M12 7v3.2" />
    </svg>
  );
}

export function RotateIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <path d="M5 12a7 7 0 0 1 12-4.9M19 12a7 7 0 0 1-12 4.9" />
      <path d="M17.2 3.4v3.9h-3.9M6.8 20.6v-3.9h3.9" />
    </svg>
  );
}

export function ZoomIcon(props: IconProps) {
  return (
    <svg {...base(props)}>
      <circle cx="10.8" cy="10.8" r="6.4" />
      <path d="m15.6 15.6 4.4 4.4M8.2 10.8h5.2M10.8 8.2v5.2" />
    </svg>
  );
}
