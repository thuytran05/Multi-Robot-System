/**
 * Unified Industrial Light Theme Design Tokens & Standardized Warehouse Station Palette (Phase 7.5).
 *
 * Station-type colors are strictly separated so chargers NEVER get confused with sorting stations:
 *   - INBOUND:  #2563EB (Blue)
 *   - SORTING:  #16A34A (Green)
 *   - CHARGER:  #D97706 (Amber/Orange + lightning icon, always retaining charger identity)
 *   - WAIT:     #64748B (Slate Gray)
 */

export const LIGHT_THEME_CANVAS = {
  outerBg: '#F1F5F9',
  warehouseFloor: '#FFFFFF',
  gridMinor: '#F1F5F9',
  gridMajor: '#E2E8F0',
  rulerText: '#64748B',
  rackFill: '#CBD5E1',
  rackStroke: '#94A3B8',
  rackLabel: '#334155',
  boundaryStroke: '#94A3B8',
  obstacleFill: '#FEF3C7',
  obstacleStroke: '#D97706',
  stationLabel: '#334155',
  robotStroke: '#0F172A',
  robotLabelBg: 'rgba(255, 255, 255, 0.94)',
  robotLabelText: '#0F172A',
  badgeBg: '#FFFFFF',
} as const;

export const STATION_TYPE_COLORS: Record<string, { main: string; fill: string; label: string }> = {
  inbound: { main: '#2563EB', fill: 'rgba(37, 99, 235, 0.12)', label: 'Inbound' },
  sorting: { main: '#16A34A', fill: 'rgba(22, 163, 74, 0.12)', label: 'Sorting' },
  charger: { main: '#D97706', fill: 'rgba(217, 119, 6, 0.14)', label: 'Charger' },
  waiting: { main: '#64748B', fill: 'rgba(100, 116, 139, 0.10)', label: 'Waiting Bay' },
};

export interface ChargerVisualStyle {
  fill: string;
  border: string;
  iconColor: string;
  badgeClass: string;
  dotColor: string;
  label: string;
}

/**
 * 6-state Charger visual tokens (Phase 7.5 Section 3):
 * Chargers ALWAYS keep amber/orange identity + lightning icon — NEVER sorting green!
 */
export const CHARGER_STATUS_STYLES: Record<string, ChargerVisualStyle> = {
  AVAILABLE: {
    fill: '#FEF3C7',
    border: '#D97706',
    iconColor: '#B45309',
    badgeClass: 'bg-amber-50 text-amber-800 border-amber-300',
    dotColor: '#D97706',
    label: 'AVAILABLE',
  },
  RESERVED: {
    fill: '#FEF3C7',
    border: '#2563EB',
    iconColor: '#1D4ED8',
    badgeClass: 'bg-blue-50 text-blue-700 border-blue-300',
    dotColor: '#2563EB',
    label: 'RESERVED',
  },
  OCCUPIED: {
    fill: '#FFEDD5',
    border: '#EA580C',
    iconColor: '#C2410C',
    badgeClass: 'bg-orange-100 text-orange-800 border-orange-400',
    dotColor: '#EA580C',
    label: 'OCCUPIED',
  },
  CHARGING: {
    fill: '#FDE68A',
    border: '#B45309',
    iconColor: '#92400E',
    badgeClass: 'bg-amber-200/80 text-amber-950 border-amber-500',
    dotColor: '#B45309',
    label: 'CHARGING',
  },
  VACATING: {
    fill: '#FEF3C7',
    border: '#0D9488',
    iconColor: '#0F766E',
    badgeClass: 'bg-teal-50 text-teal-800 border-teal-400',
    dotColor: '#0D9488',
    label: 'VACATING',
  },
  BLOCKED: {
    fill: '#FEE2E2',
    border: '#DC2626',
    iconColor: '#B91C1C',
    badgeClass: 'bg-red-50 text-red-700 border-red-400',
    dotColor: '#DC2626',
    label: 'BLOCKED',
  },
};

export function getChargerVisual(status: string): ChargerVisualStyle {
  return CHARGER_STATUS_STYLES[status] || CHARGER_STATUS_STYLES.AVAILABLE;
}
