/**
 * Deterministic 20-robot high-contrast identity color palette and distinct state indicators.
 *
 * Separation of concerns (Phase 7.2 Section 7):
 *   - Robot IDENTITY color is fixed by robot_id across Live Map, Robot Management,
 *     Task Management, Charging, Planned Routes, Actual Trajectories, and Legend.
 *   - Robot STATE (IDLE, NAVIGATING, CHARGING, WAITING_TRAFFIC, SAFE_STOP, FAULT)
 *     is conveyed strictly through distinct state badges, ring indicators, and icons.
 */

export const ROBOT_IDENTITY_PALETTE: readonly string[] = [
  '#38bdf8', // robot_01 - Sky Blue
  '#f43f5e', // robot_02 - Rose Red
  '#a855f7', // robot_03 - Purple
  '#10b981', // robot_04 - Emerald
  '#f59e0b', // robot_05 - Amber Gold
  '#ec4899', // robot_06 - Magenta Pink
  '#14b8a6', // robot_07 - Teal
  '#6366f1', // robot_08 - Indigo
  '#84cc16', // robot_09 - Lime
  '#fb923c', // robot_10 - Tangerine
  '#06b6d4', // robot_11 - Cyan
  '#e879f9', // robot_12 - Fuchsia
  '#facc15', // robot_13 - Yellow
  '#3b82f6', // robot_14 - Royal Blue
  '#ef4444', // robot_15 - Crimson
  '#2dd4bf', // robot_16 - Aqua
  '#c084fc', // robot_17 - Violet
  '#4ade80', // robot_18 - Mint Green
  '#fda4af', // robot_19 - Coral
  '#93c5fd', // robot_20 - Ice Blue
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
    ringColor: '#94a3b8',
    badgeClass: 'bg-slate-700/50 text-slate-200 border-slate-500/50',
  },
  NAVIGATING: {
    label: 'NAVIGATING',
    shortIcon: '▶',
    ringColor: '#22c55e',
    badgeClass: 'bg-emerald-500/20 text-emerald-300 border-emerald-500/40',
  },
  PICKING_UP: {
    label: 'PICKING UP',
    shortIcon: '▲',
    ringColor: '#c084fc',
    badgeClass: 'bg-purple-500/20 text-purple-300 border-purple-500/40',
  },
  DROPPING_OFF: {
    label: 'DROPPING OFF',
    shortIcon: '▼',
    ringColor: '#f472b6',
    badgeClass: 'bg-pink-500/20 text-pink-300 border-pink-500/40',
  },
  CHARGING: {
    label: 'CHARGING',
    shortIcon: '⚡',
    ringColor: '#facc15',
    badgeClass: 'bg-amber-500/20 text-amber-300 border-amber-500/40',
  },
  WAITING_TRAFFIC: {
    label: 'YIELDING',
    shortIcon: '⏸',
    ringColor: '#fb923c',
    badgeClass: 'bg-orange-500/20 text-orange-300 border-orange-500/40',
  },
  SAFE_STOP: {
    label: 'SAFE STOP',
    shortIcon: '■',
    ringColor: '#ef4444',
    badgeClass: 'bg-red-500/20 text-red-300 border-red-500/40',
  },
  FAULT: {
    label: 'FAULT',
    shortIcon: '!',
    ringColor: '#dc2626',
    badgeClass: 'bg-red-600/30 text-red-200 border-red-500/60',
  },
};

export function getStateVisual(state: string): RobotStateVisual {
  return STATE_VISUALS[state] || STATE_VISUALS.IDLE;
}
