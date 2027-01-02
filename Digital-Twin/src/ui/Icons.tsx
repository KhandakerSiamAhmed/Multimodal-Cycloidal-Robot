import type { SVGProps } from 'react';

interface IconProps extends SVGProps<SVGSVGElement> {
  size?: number;
}

function Svg({ size = 14, children, ...props }: IconProps) {
  return (
    <svg
      width={size}
      height={size}
      viewBox="0 0 16 16"
      fill="none"
      stroke="currentColor"
      strokeWidth={1.5}
      strokeLinecap="round"
      strokeLinejoin="round"
      aria-hidden="true"
      {...props}
    >
      {children}
    </svg>
  );
}

export function IconSidebarLeft(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="2" y="2.5" width="12" height="11" rx="1.5" />
      <line x1="6" y1="2.5" x2="6" y2="13.5" />
    </Svg>
  );
}

export function IconSidebarRight(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="2" y="2.5" width="12" height="11" rx="1.5" />
      <line x1="10" y1="2.5" x2="10" y2="13.5" />
    </Svg>
  );
}

export function IconPanelBottom(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="2" y="2.5" width="12" height="11" rx="1.5" />
      <line x1="2" y1="9.5" x2="14" y2="9.5" />
    </Svg>
  );
}

export function IconClose(props: IconProps) {
  return (
    <Svg {...props}>
      <line x1="4" y1="4" x2="12" y2="12" />
      <line x1="12" y1="4" x2="4" y2="12" />
    </Svg>
  );
}

export function IconSearch(props: IconProps) {
  return (
    <Svg {...props}>
      <circle cx="7" cy="7" r="4.25" />
      <line x1="10.2" y1="10.2" x2="13.2" y2="13.2" />
    </Svg>
  );
}

export function IconCursor(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M4 2.5l8 5.2-3.7.8-1.6 3.5L4 2.5z" />
    </Svg>
  );
}

export function IconMove(props: IconProps) {
  return (
    <Svg {...props}>
      <line x1="8" y1="2" x2="8" y2="14" />
      <line x1="2" y1="8" x2="14" y2="8" />
      <polyline points="6 4 8 2 10 4" />
      <polyline points="6 12 8 14 10 12" />
      <polyline points="4 6 2 8 4 10" />
      <polyline points="12 6 14 8 12 10" />
    </Svg>
  );
}

export function IconRotate(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M12.5 8a4.5 4.5 0 1 1-1.3-3.2" />
      <polyline points="11.5 2.5 11.5 5 9 5" />
    </Svg>
  );
}

export function IconTarget(props: IconProps) {
  return (
    <Svg {...props}>
      <circle cx="8" cy="8" r="5" />
      <circle cx="8" cy="8" r="1.5" />
      <line x1="8" y1="1.5" x2="8" y2="3.5" />
      <line x1="8" y1="12.5" x2="8" y2="14.5" />
      <line x1="1.5" y1="8" x2="3.5" y2="8" />
      <line x1="12.5" y1="8" x2="14.5" y2="8" />
    </Svg>
  );
}

export function IconLayers(props: IconProps) {
  return (
    <Svg {...props}>
      <polygon points="8 2.2 13.5 5.2 8 8.2 2.5 5.2 8 2.2" />
      <polyline points="2.5 8 8 11 13.5 8" />
      <polyline points="2.5 10.8 8 13.8 13.5 10.8" />
    </Svg>
  );
}

export function IconBox(props: IconProps) {
  return (
    <Svg {...props}>
      <polygon points="8 2 13 4.8 13 11.2 8 14 3 11.2 3 4.8 8 2" />
      <polyline points="3 4.8 8 7.6 13 4.8" />
      <line x1="8" y1="7.6" x2="8" y2="14" />
    </Svg>
  );
}

export function IconChevronRight(props: IconProps) {
  return (
    <Svg {...props}>
      <polyline points="6 4 10 8 6 12" />
    </Svg>
  );
}

export function IconChevronDown(props: IconProps) {
  return (
    <Svg {...props}>
      <polyline points="4 6 8 10 12 6" />
    </Svg>
  );
}

export function IconEye(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M1.8 8s2.4-4 6.2-4 6.2 4 6.2 4-2.4 4-6.2 4-6.2-4-6.2-4z" />
      <circle cx="8" cy="8" r="1.75" />
    </Svg>
  );
}

export function IconEyeOff(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M2.5 2.5l11 11" />
      <path d="M6.4 4.3A6.5 6.5 0 0 1 8 4c3.8 0 6.2 4 6.2 4a11 11 0 0 1-2 2.4" />
      <path d="M4.2 5.6A11.5 11.5 0 0 0 1.8 8s2.4 4 6.2 4c1 0 1.9-.2 2.7-.6" />
    </Svg>
  );
}

export function IconLock(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="3.5" y="7" width="9" height="6.5" rx="1.2" />
      <path d="M5.5 7V5.2a2.5 2.5 0 0 1 5 0V7" />
    </Svg>
  );
}

export function IconUnlock(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="3.5" y="7" width="9" height="6.5" rx="1.2" />
      <path d="M5.5 7V5.2a2.5 2.5 0 0 1 4.7-1.1" />
    </Svg>
  );
}

export function IconGrid(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="2.2" y="2.2" width="11.6" height="11.6" rx="1" />
      <line x1="6.1" y1="2.2" x2="6.1" y2="13.8" />
      <line x1="9.9" y1="2.2" x2="9.9" y2="13.8" />
      <line x1="2.2" y1="6.1" x2="13.8" y2="6.1" />
      <line x1="2.2" y1="9.9" x2="13.8" y2="9.9" />
    </Svg>
  );
}

export function IconAxes(props: IconProps) {
  return (
    <Svg {...props}>
      <line x1="5" y1="10.5" x2="5" y2="3" />
      <line x1="5" y1="10.5" x2="12.5" y2="10.5" />
      <line x1="5" y1="10.5" x2="2.5" y2="13" />
      <circle cx="5" cy="10.5" r="0.9" fill="currentColor" stroke="none" />
    </Svg>
  );
}

export function IconCompass(props: IconProps) {
  return (
    <Svg {...props}>
      <circle cx="8" cy="8" r="5.5" />
      <polygon points="10.4 5.6 9 9 5.6 10.4 7 7 10.4 5.6" />
    </Svg>
  );
}

export function IconFit(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M2.5 6V3.5a1 1 0 0 1 1-1H6" />
      <path d="M10 2.5h2.5a1 1 0 0 1 1 1V6" />
      <path d="M13.5 10v2.5a1 1 0 0 1-1 1H10" />
      <path d="M6 13.5H3.5a1 1 0 0 1-1-1V10" />
      <rect x="6" y="6" width="4" height="4" rx="0.6" />
    </Svg>
  );
}

export function IconPlay(props: IconProps) {
  return (
    <Svg {...props}>
      <polygon points="4.5 3.2 12.5 8 4.5 12.8 4.5 3.2" fill="currentColor" stroke="none" />
    </Svg>
  );
}

export function IconStop(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="4" y="4" width="8" height="8" rx="1" fill="currentColor" stroke="none" />
    </Svg>
  );
}

export function IconReset(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M3.5 8a4.5 4.5 0 1 0 1.3-3.2L3 6.5" />
      <polyline points="3 3.2 3 6.5 6.3 6.5" />
    </Svg>
  );
}

export function IconSliders(props: IconProps) {
  return (
    <Svg {...props}>
      <line x1="2.5" y1="4.5" x2="13.5" y2="4.5" />
      <circle cx="6" cy="4.5" r="1.4" fill="var(--bg-surface, #1d1f24)" />
      <line x1="2.5" y1="8" x2="13.5" y2="8" />
      <circle cx="10.5" cy="8" r="1.4" fill="var(--bg-surface, #1d1f24)" />
      <line x1="2.5" y1="11.5" x2="13.5" y2="11.5" />
      <circle cx="5" cy="11.5" r="1.4" fill="var(--bg-surface, #1d1f24)" />
    </Svg>
  );
}

export function IconSwap(props: IconProps) {
  return (
    <Svg {...props}>
      <polyline points="5.5 3.5 3 6 5.5 8.5" />
      <line x1="3" y1="6" x2="13" y2="6" />
      <polyline points="10.5 7.5 13 10 10.5 12.5" />
      <line x1="3" y1="10" x2="13" y2="10" />
    </Svg>
  );
}

export function IconPlus(props: IconProps) {
  return (
    <Svg {...props}>
      <line x1="8" y1="3" x2="8" y2="13" />
      <line x1="3" y1="8" x2="13" y2="8" />
    </Svg>
  );
}

export function IconSave(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M3 2.5h8l2.5 2.5v8.5a1 1 0 0 1-1 1h-9a1 1 0 0 1-1-1v-10a1 1 0 0 1 1-1z" />
      <path d="M5.5 2.5v3.5h5V2.5" />
      <rect x="5" y="9" width="6" height="4.5" />
    </Svg>
  );
}

export function IconFolder(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M2 4a1 1 0 0 1 1-1h3.2l1.4 1.6H13a1 1 0 0 1 1 1v6.4a1 1 0 0 1-1 1H3a1 1 0 0 1-1-1V4z" />
    </Svg>
  );
}

export function IconCpu(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="4.5" y="4.5" width="7" height="7" rx="1" />
      <line x1="6.5" y1="2" x2="6.5" y2="4.5" />
      <line x1="9.5" y1="2" x2="9.5" y2="4.5" />
      <line x1="6.5" y1="11.5" x2="6.5" y2="14" />
      <line x1="9.5" y1="11.5" x2="9.5" y2="14" />
      <line x1="2" y1="6.5" x2="4.5" y2="6.5" />
      <line x1="2" y1="9.5" x2="4.5" y2="9.5" />
      <line x1="11.5" y1="6.5" x2="14" y2="6.5" />
      <line x1="11.5" y1="9.5" x2="14" y2="9.5" />
    </Svg>
  );
}

export function IconSmartphone(props: IconProps) {
  return (
    <Svg {...props}>
      <rect x="4.25" y="1.75" width="7.5" height="12.5" rx="1.4" />
      <line x1="7" y1="11.75" x2="9" y2="11.75" />
    </Svg>
  );
}

export function IconDownload(props: IconProps) {
  return (
    <Svg {...props}>
      <path d="M8 2.5v7.5" />
      <polyline points="5 7.5 8 10.5 11 7.5" />
      <path d="M2.5 11.5v1.5a1 1 0 0 0 1 1h9a1 1 0 0 0 1-1v-1.5" />
    </Svg>
  );
}

export function IconTrash(props: IconProps) {
  return (
    <Svg {...props}>
      <line x1="2.5" y1="4.2" x2="13.5" y2="4.2" />
      <path d="M5.8 4.2V2.8a.8.8 0 0 1 .8-.8h2.8a.8.8 0 0 1 .8.8v1.4" />
      <path d="M4.2 4.2l.7 8.5a1 1 0 0 0 1 .9h4.2a1 1 0 0 0 1-.9l.7-8.5" />
    </Svg>
  );
}
