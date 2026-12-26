/**
 * Deterministic 20-robot high-contrast identity color palette tuned for Industrial Light Theme,
 * strictly separated from robot operational state indicators.
 */

export const ROBOT_IDENTITY_PALETTE: readonly string[] = [
  '#0284C7', // robot_01 - Deep Sky Blue
  '#E11D48', // robot_02 - Crimson Rose
  '#7C3AED', // robot_03 - Vivid Violet
  '#059669', // robot_04 - Deep Emerald
  '#D97706', // robot_05 - Rich Amber
  '#DB2777', // robot_06 - Magenta
  '#0D9488', // robot_07 - Teal
  '#4F46E5', // robot_08 - Indigo
  '#65A30D', // robot_09 - Olive Lime
  '#EA580C', // robot_10 - Deep Orange
  '#0891B2', // robot_11 - Deep Cyan
  '#C026D3', // robot_12 - Fuchsia
  '#CA8A04', // robot_13 - Ochre Gold
  '#2563EB', // robot_14 - Royal Blue
  '#DC2626', // robot_15 - Red
  '#0F766E', // robot_16 - Dark Teal
  '#9333EA', // robot_17 - Purple
  '#15803D', // robot_18 - Forest Green
  '#BE123C', // robot_19 - Ruby
  '#1D4ED8', // robot_20 - Cobalt
];

export function getRobotIndex(robotId: string): number {
  const m = robotId.match(/(\d+)$/);
  if (m) {
    const n = parseInt(m[1], 10);
    if (n >= 1) return n - 1;
  }
  let hash = 0;
  for (let i = 0; i < robotId.length; i++) {
    hash = (hash * 31 + robotId.charCodeAt(i)) >>> 0;
  }
  return hash % ROBOT_IDENTITY_PALETTE.length;
}

export function getRobotColor(robotId: string): string {
  const idx = getRobotIndex(robotId);
  return ROBOT_IDENTITY_PALETTE[idx % ROBOT_IDENTITY_PALETTE.length];
}

export interface RobotStateVisual {
  label: string;
  shortIcon: string;
  ringColor: string;
  badgeClass: string;
}

export const STATE_VISUALS: Record<string, RobotStateVisual> = {
  IDLE: {
    label: 'IDLE',
    shortIcon: '●',
    ringColor: '#64748B',
    badgeClass: 'bg-slate-100 text-slate-700 border-slate-300',
  },
  NAVIGATING: {
    label: 'NAVIGATING',
    shortIcon: '▶',
    ringColor: '#16A34A',
    badgeClass: 'bg-emerald-50 text-emerald-700 border-emerald-300',
  },
  DOCKING: {
    label: 'DOCKING',
    shortIcon: '⌖',
    ringColor: '#0284C7',
    badgeClass: 'bg-sky-50 text-sky-700 border-sky-300',
  },
  ALIGNING: {
    label: 'ALIGNING',
    shortIcon: '↻',
    ringColor: '#2563EB',
    badgeClass: 'bg-blue-50 text-blue-700 border-blue-300',
  },
  DOCKED: {
    label: 'DOCKED',
    shortIcon: '✓',
    ringColor: '#059669',
    badgeClass: 'bg-emerald-50 text-emerald-800 border-emerald-400',
  },
  UNDOCKING: {
    label: 'UNDOCKING',
    shortIcon: '↗',
    ringColor: '#0891B2',
    badgeClass: 'bg-cyan-50 text-cyan-800 border-cyan-300',
  },
  DOCKING_FAILED: {
    label: 'DOCK FAIL',
    shortIcon: '✕',
    ringColor: '#DC2626',
    badgeClass: 'bg-red-100 text-red-800 border-red-400',
  },
  PICKING_UP: {
    label: 'PICKING UP',
    shortIcon: '▲',
    ringColor: '#7C3AED',
    badgeClass: 'bg-violet-50 text-violet-700 border-violet-300',
  },
  DROPPING_OFF: {
    label: 'DROPPING OFF',
    shortIcon: '▼',
    ringColor: '#DB2777',
    badgeClass: 'bg-pink-50 text-pink-700 border-pink-300',
  },
  CHARGING: {
    label: 'CHARGING',
    shortIcon: '⚡',
    ringColor: '#D97706',
    badgeClass: 'bg-amber-50 text-amber-800 border-amber-400',
  },
  WAITING_TRAFFIC: {
    label: 'YIELDING',
    shortIcon: '⏸',
    ringColor: '#EA580C',
    badgeClass: 'bg-orange-50 text-orange-800 border-orange-300',
  },
  SAFE_STOP: {
    label: 'SAFE STOP',
    shortIcon: '■',
    ringColor: '#DC2626',
    badgeClass: 'bg-red-50 text-red-700 border-red-300',
  },
  FAULT: {
    label: 'FAULT',
    shortIcon: '!',
    ringColor: '#B91C1C',
    badgeClass: 'bg-red-100 text-red-800 border-red-400',
  },
};

export function getStateVisual(state: string): RobotStateVisual {
  return STATE_VISUALS[state] || STATE_VISUALS.IDLE;
}
