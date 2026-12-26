import React, { useCallback, useEffect, useRef, useState } from 'react';
import {
  Crosshair,
  Eye,
  GitBranch,
  Maximize2,
  Navigation,
  Route,
  Trash2,
  ZoomIn,
  ZoomOut,
} from 'lucide-react';
import type { LiveTelemetryStore } from '../hooks/useFleetStream';
import type { RobotTelemetry, WarehouseLayout } from '../types';
import { getRobotColor, getRobotIndex, getStateVisual } from '../utils/robotPalette';

interface Props {
  layout: WarehouseLayout | null;
  telemetryRef: React.MutableRefObject<LiveTelemetryStore>;
  robots: RobotTelemetry[];
  selectedRobotId: string | null;
  onSelectRobot: (id: string | null) => void;
  onClearTrails?: () => void;
  compact?: boolean;
}

interface ViewTransform {
  zoom: number;
  panX: number;
  panY: number;
}

interface HoverInfo {
  robot: RobotTelemetry;
  screenX: number;
  screenY: number;
}

const STATION_COLORS: Record<string, string> = {
  inbound: '#0ea5e9',
  sorting: '#10b981',
  charger: '#eab308',
  waiting: '#64748b',
};

function shortestAngleDelta(from: number, to: number): number {
  let d = to - from;
  while (d > Math.PI) d -= Math.PI * 2;
  while (d < -Math.PI) d += Math.PI * 2;
  return d;
}

function clamp(v: number, lo: number, hi: number): number {
  return Math.max(lo, Math.min(hi, v));
}

function hexToRgba(hex: string, alpha: number): string {
  const clean = hex.replace('#', '');
  const r = parseInt(clean.slice(0, 2), 16);
  const g = parseInt(clean.slice(2, 4), 16);
  const b = parseInt(clean.slice(4, 6), 16);
  return `rgba(${r}, ${g}, ${b}, ${alpha})`;
}

/**
 * Trim already-passed prefix of a polyline so the planned route always starts cleanly
 * from the robot's current rendered position without drawing backwards segments.
 */
function trimRouteAhead(
  pts: Array<[number, number]>,
  rx: number,
  ry: number,
): Array<[number, number]> {
  if (pts.length === 0) return [];
  if (pts.length === 1) return pts;
  let bestIdx = 0;
  let bestDist = Infinity;
  for (let i = 0; i < pts.length; i++) {
    const d = Math.hypot(pts[i][0] - rx, pts[i][1] - ry);
    if (d < bestDist) {
      bestDist = d;
      bestIdx = i;
    }
  }
  const startIdx = Math.min(pts.length - 1, bestIdx + (bestDist < 0.25 && bestIdx + 1 < pts.length ? 1 : 0));
  return [[rx, ry], ...pts.slice(startIdx)];
}

/**
 * Apply a subtle perpendicular visual lane offset (in screen pixels) to overlapping planned routes
 * so multiple robots sharing a corridor remain visually distinct without altering real robot poses.
 */
function offsetPolylineScreen(
  pts: Array<[number, number]>,
  offsetPx: number,
): Array<[number, number]> {
  if (Math.abs(offsetPx) < 0.2 || pts.length < 2) return pts;
  const out: Array<[number, number]> = [];
  for (let i = 0; i < pts.length; i++) {
    // Keep start (robot pose) and end (target waypoint) anchored to true coordinates!
    if (i === 0 || i === pts.length - 1) {
      out.push(pts[i]);
      continue;
    }
    const prev = pts[i - 1];
    const next = pts[i + 1];
    const dx = next[0] - prev[0];
    const dy = next[1] - prev[1];
    const len = Math.hypot(dx, dy);
    if (len < 1e-3) {
      out.push(pts[i]);
    } else {
      out.push([pts[i][0] + (-dy / len) * offsetPx, pts[i][1] + (dx / len) * offsetPx]);
    }
  }
  return out;
}

declare global {
  interface Window {
    __AMR_MAP_METRICS__?: {
      fps: number;
      avgFrameMs: number;
      telemetryHz: number;
      robotCount: number;
      avgPayloadBytes: number;
      lastSampleAgeMs: number;
    };
  }
}

export const LiveMapCanvas: React.FC<Props> = ({
  layout,
  telemetryRef,
  robots,
  selectedRobotId,
  onSelectRobot,
  onClearTrails,
  compact = false,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const staticCanvasRef = useRef<HTMLCanvasElement | null>(null);

  // Layer & interaction toggles
  const [showRmfRoutes, setShowRmfRoutes] = useState(true);
  const [showNav2Paths, setShowNav2Paths] = useState(true);
  const [showTrails, setShowTrails] = useState(true);
  const [selectedOnly, setSelectedOnly] = useState(false);
  const [view, setView] = useState<ViewTransform>({ zoom: 1, panX: 0, panY: 0 });
  const [hoverInfo, setHoverInfo] = useState<HoverInfo | null>(null);
  const [hudFps, setHudFps] = useState<number>(0);
  const [hudHz, setHudHz] = useState<number>(0);

  // Mutable refs for zero-overhead access inside requestAnimationFrame
  const optionsRef = useRef({
    showRmfRoutes,
    showNav2Paths,
    showTrails,
    selectedOnly,
    selectedRobotId,
    hoveredRobotId: null as string | null,
    view,
  });
  optionsRef.current.showRmfRoutes = showRmfRoutes;
  optionsRef.current.showNav2Paths = showNav2Paths;
  optionsRef.current.showTrails = showTrails;
  optionsRef.current.selectedOnly = selectedOnly;
  optionsRef.current.selectedRobotId = selectedRobotId;
  optionsRef.current.view = view;

  const dragRef = useRef<{ active: boolean; moved: boolean; startX: number; startY: number; origPanX: number; origPanY: number }>({
    active: false,
    moved: false,
    startX: 0,
    startY: 0,
    origPanX: 0,
    origPanY: 0,
  });

  const renderedPosesRef = useRef<Record<string, { sx: number; sy: number; wx: number; wy: number; yaw: number; radiusPx: number }>>({});

  const widthPx = compact ? 680 : 1020;
  const heightPx = compact ? 470 : 680;
  const pad = compact ? 24 : 34;

  const getProjection = useCallback(
    (v: ViewTransform) => {
      const whW = layout?.warehouse.width ?? 20;
      const whH = layout?.warehouse.height ?? 15;
      const baseScale = Math.min((widthPx - 2 * pad) / whW, (heightPx - 2 * pad) / whH);
      const scale = baseScale * v.zoom;
      const offsetX = (widthPx - whW * scale) / 2 + v.panX;
      const offsetY = (heightPx - whH * scale) / 2 + v.panY;
      const toX = (wx: number) => offsetX + wx * scale;
      const toY = (wy: number) => offsetY + (whH - wy) * scale;
      return { whW, whH, baseScale, scale, toX, toY };
    },
    [layout, widthPx, heightPx, pad],
  );

  // Pre-render static warehouse floor, grid, racks, obstacles, base lanes & stations to offscreen canvas
  useEffect(() => {
    if (!layout) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    if (!staticCanvasRef.current) {
      staticCanvasRef.current = document.createElement('canvas');
    }
    const off = staticCanvasRef.current;
    off.width = Math.round(widthPx * dpr);
    off.height = Math.round(heightPx * dpr);
    const ctx = off.getContext('2d');
    if (!ctx) return;

    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const { whW, whH, scale, toX, toY } = getProjection(view);

    // Outer background
    ctx.fillStyle = '#090f1d';
    ctx.fillRect(0, 0, widthPx, heightPx);

    // Warehouse floor
    ctx.fillStyle = '#141e33';
    ctx.fillRect(toX(0), toY(whH), whW * scale, whH * scale);

    // 1m grid lines + subtle 5m major grid
    for (let x = 0; x <= whW; x += 1) {
      ctx.beginPath();
      ctx.moveTo(toX(x), toY(0));
      ctx.lineTo(toX(x), toY(whH));
      ctx.strokeStyle = x % 5 === 0 ? 'rgba(148, 163, 184, 0.16)' : 'rgba(148, 163, 184, 0.06)';
      ctx.lineWidth = x % 5 === 0 ? 1 : 0.75;
      ctx.stroke();
    }
    for (let y = 0; y <= whH; y += 1) {
      ctx.beginPath();
      ctx.moveTo(toX(0), toY(y));
      ctx.lineTo(toX(whW), toY(y));
      ctx.strokeStyle = y % 5 === 0 ? 'rgba(148, 163, 184, 0.16)' : 'rgba(148, 163, 184, 0.06)';
      ctx.lineWidth = y % 5 === 0 ? 1 : 0.75;
      ctx.stroke();
    }

    // Coordinate ruler ticks
    if (!compact) {
      ctx.fillStyle = 'rgba(148, 163, 184, 0.55)';
      ctx.font = '9px monospace';
      ctx.textAlign = 'center';
      for (let x = 0; x <= whW; x += 5) {
        ctx.fillText(`${x}m`, toX(x), toY(0) + 14);
      }
      ctx.textAlign = 'right';
      for (let y = 0; y <= whH; y += 5) {
        ctx.fillText(`${y}m`, toX(0) - 6, toY(y) + 3);
      }
      ctx.textAlign = 'left';
    }

    const verts: Record<string, { x: number; y: number }> = {};
    for (const st of layout.stations) verts[st.id] = { x: st.x, y: st.y };
    for (const wp of layout.waypoints) verts[wp.id] = { x: wp.x, y: wp.y };

    // Base RMF navigation graph lanes
    for (const lane of layout.lanes) {
      const a = verts[lane.from];
      const b = verts[lane.to];
      if (!a || !b) continue;
      ctx.beginPath();
      ctx.moveTo(toX(a.x), toY(a.y));
      ctx.lineTo(toX(b.x), toY(b.y));
      if (lane.narrow_aisle) {
        ctx.strokeStyle = 'rgba(251, 146, 60, 0.28)';
        ctx.lineWidth = 2;
        ctx.setLineDash([5, 4]);
      } else {
        ctx.strokeStyle = 'rgba(100, 116, 139, 0.25)';
        ctx.lineWidth = 1.4;
        ctx.setLineDash([]);
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);

    // Waypoint subtle dots
    ctx.fillStyle = 'rgba(148, 163, 184, 0.28)';
    for (const wp of layout.waypoints) {
      ctx.beginPath();
      ctx.arc(toX(wp.x), toY(wp.y), wp.is_intersection ? 2.8 : 1.8, 0, Math.PI * 2);
      ctx.fill();
    }

    // Storage racks
    for (const r of layout.racks) {
      const rx = toX(r.x_min);
      const ry = toY(r.y_max);
      const rw = (r.x_max - r.x_min) * scale;
      const rh = (r.y_max - r.y_min) * scale;
      ctx.fillStyle = '#243249';
      ctx.strokeStyle = '#475569';
      ctx.lineWidth = 1.5;
      ctx.fillRect(rx, ry, rw, rh);
      ctx.strokeRect(rx, ry, rw, rh);
      if (rw > 34 && rh > 16) {
        ctx.fillStyle = '#94a3b8';
        ctx.font = 'bold 9px monospace';
        ctx.fillText(r.id.toUpperCase(), rx + 5, ry + 13);
      }
    }

    // Static obstacles
    for (const obs of layout.static_obstacles || []) {
      const ox = toX(obs.x - obs.size_x / 2);
      const oy = toY(obs.y + obs.size_y / 2);
      ctx.fillStyle = '#b45309';
      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 1;
      ctx.fillRect(ox, oy, obs.size_x * scale, obs.size_y * scale);
      ctx.strokeRect(ox, oy, obs.size_x * scale, obs.size_y * scale);
    }

    // Dynamic obstacle patrol zones
    for (const dyn of layout.dynamic_obstacles || []) {
      ctx.beginPath();
      ctx.moveTo(toX(dyn.start_x), toY(dyn.start_y));
      ctx.lineTo(toX(dyn.end_x), toY(dyn.end_y));
      ctx.strokeStyle = 'rgba(239, 68, 68, 0.42)';
      ctx.lineWidth = 2;
      ctx.setLineDash([4, 4]);
      ctx.stroke();
      ctx.setLineDash([]);
    }

    // Stations
    for (const st of layout.stations) {
      const cx = toX(st.x);
      const cy = toY(st.y);
      const col = STATION_COLORS[st.type] || '#64748b';
      const sz = Math.max(12, 0.72 * scale);
      ctx.fillStyle = hexToRgba(col, 0.16);
      ctx.strokeStyle = hexToRgba(col, 0.85);
      ctx.lineWidth = 1.5;
      ctx.fillRect(cx - sz / 2, cy - sz / 2, sz, sz);
      ctx.strokeRect(cx - sz / 2, cy - sz / 2, sz, sz);
      if (!compact || view.zoom >= 1.2) {
        ctx.fillStyle = '#cbd5e1';
        ctx.font = 'bold 8.5px monospace';
        ctx.textAlign = 'center';
        ctx.fillText(st.id, cx, cy - sz / 2 - 4);
      }
    }
    ctx.textAlign = 'left';

    // Outer warehouse border
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 2.5;
    ctx.strokeRect(toX(0), toY(whH), whW * scale, whH * scale);
  }, [layout, view, widthPx, heightPx, compact, getProjection]);

  // Independent 60 FPS requestAnimationFrame render loop (ZERO React re-renders per frame!)
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !layout) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    canvas.width = Math.round(widthPx * dpr);
    canvas.height = Math.round(heightPx * dpr);
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const verts: Record<string, { x: number; y: number }> = {};
    for (const st of layout.stations) verts[st.id] = { x: st.x, y: st.y };
    for (const wp of layout.waypoints) verts[wp.id] = { x: wp.x, y: wp.y };

    let rafId = 0;
    let frameCount = 0;
    let frameMsSum = 0;
    let fpsWindowStart = performance.now();

    const renderFrame = (now: number) => {
      const t0 = performance.now();
      const opts = optionsRef.current;
      const store = telemetryRef.current;
      const snap = store.snapshot;
      const { scale, toX, toY } = getProjection(opts.view);

      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      // 1. Blit pre-rendered static map layer in < 0.1ms
      if (staticCanvasRef.current) {
        ctx.drawImage(staticCanvasRef.current, 0, 0, widthPx, heightPx);
      } else {
        ctx.fillStyle = '#090f1d';
        ctx.fillRect(0, 0, widthPx, heightPx);
      }

      // 2. Dynamic traffic overlays (mutex owners, blocked zones, conflicts)
      if (snap) {
        for (const lane of layout.lanes) {
          if (!lane.narrow_aisle || !lane.mutex_group) continue;
          const owner = snap.traffic.mutex_owners?.[lane.mutex_group];
          if (!owner) continue;
          const a = verts[lane.from];
          const b = verts[lane.to];
          if (!a || !b) continue;
          ctx.beginPath();
          ctx.moveTo(toX(a.x), toY(a.y));
          ctx.lineTo(toX(b.x), toY(b.y));
          ctx.strokeStyle = getRobotColor(owner);
          ctx.lineWidth = 4;
          ctx.setLineDash([7, 4]);
          ctx.stroke();
          ctx.setLineDash([]);
        }

        for (const wpId of Object.keys(snap.traffic.blocked_zones || {})) {
          const v = verts[wpId];
          if (!v) continue;
          ctx.beginPath();
          ctx.arc(toX(v.x), toY(v.y), 0.55 * scale, 0, Math.PI * 2);
          ctx.fillStyle = 'rgba(239, 68, 68, 0.22)';
          ctx.fill();
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 2;
          ctx.stroke();
        }

        for (const c of snap.traffic.active_conflicts || []) {
          const v = verts[c.location];
          if (!v) continue;
          ctx.beginPath();
          ctx.arc(toX(v.x), toY(v.y), 0.48 * scale, 0, Math.PI * 2);
          ctx.strokeStyle = '#fb923c';
          ctx.lineWidth = 2;
          ctx.stroke();
        }
      }

      // 3. Interpolate all robot poses (bounded interpolation; proper ±π yaw wrapping)
      const tracks = Object.values(store.tracks).sort((a, b) => a.robotId.localeCompare(b.robotId));
      const focusId = opts.selectedRobotId || opts.hoveredRobotId;
      const interpMap: Record<string, { wx: number; wy: number; yaw: number; sx: number; sy: number }> = {};

      for (const tr of tracks) {
        const elapsed = now - tr.curr.rxTime;
        // Interpolate smoothly from prev -> curr over sample interval, clamped at 1.0 (ZERO unbounded extrapolation!)
        const alpha = clamp(elapsed / Math.max(60, tr.dtMs), 0, 1);
        const wx = tr.prev.x + (tr.curr.x - tr.prev.x) * alpha;
        const wy = tr.prev.y + (tr.curr.y - tr.prev.y) * alpha;
        const dyaw = shortestAngleDelta(tr.prev.yaw, tr.curr.yaw);
        const yaw = tr.prev.yaw + dyaw * alpha;
        interpMap[tr.robotId] = { wx, wy, yaw, sx: toX(wx), sy: toY(wy) };
      }

      // 4. Actual traveled trajectories (solid lines ending strictly at current interpolated robot pose!)
      if (opts.showTrails) {
        for (const tr of tracks) {
          if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;
          const pos = interpMap[tr.robotId];
          if (!pos || tr.trail.length < 1) continue;
          const isFocused = !focusId || focusId === tr.robotId;
          const col = getRobotColor(tr.robotId);

          ctx.save();
          ctx.beginPath();
          const first = tr.trail[0];
          ctx.moveTo(toX(first[0]), toY(first[1]));
          for (let i = 1; i < tr.trail.length; i++) {
            ctx.lineTo(toX(tr.trail[i][0]), toY(tr.trail[i][1]));
          }
          // Guarantee trail always meets the rendered robot pose with zero gap
          ctx.lineTo(pos.sx, pos.sy);
          ctx.strokeStyle = hexToRgba(col, isFocused ? 0.72 : 0.14);
          ctx.lineWidth = focusId === tr.robotId ? 2.8 : 2.0;
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          ctx.stroke();
          ctx.restore();
        }
      }

      // 5. RMF Planned Routes (dashed line) & Target Waypoint Markers
      if (opts.showRmfRoutes) {
        for (const tr of tracks) {
          if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;
          const pos = interpMap[tr.robotId];
          if (!pos) continue;
          const rob = tr.telemetry;
          const isFocused = !focusId || focusId === tr.robotId;
          const col = getRobotColor(tr.robotId);

          // Prefer live Open-RMF itinerary coordinates; fallback to planned graph waypoints
          let rawWorldPts: Array<[number, number]> = [];
          if (rob.rmf_itinerary && rob.rmf_itinerary.length >= 2) {
            rawWorldPts = rob.rmf_itinerary;
          } else if (rob.route_waypoints && rob.route_waypoints.length >= 1) {
            for (const wpId of rob.route_waypoints) {
              const v = verts[wpId];
              if (v) rawWorldPts.push([v.x, v.y]);
            }
          }
          if (rawWorldPts.length < 2 && rob.target_xy) {
            if (Math.hypot(rob.target_xy[0] - pos.wx, rob.target_xy[1] - pos.wy) > 0.35) {
              rawWorldPts = [[pos.wx, pos.wy], rob.target_xy];
            }
          }

          if (rawWorldPts.length >= 2 && rob.state !== 'IDLE' && rob.state !== 'CHARGING') {
            const trimmed = trimRouteAhead(rawWorldPts, pos.wx, pos.wy);
            const screenPts: Array<[number, number]> = trimmed.map(([x, y]) => [toX(x), toY(y)]);
            // Subtle per-robot corridor visual offset (only when multiple routes shown & not isolated)
            const rIdx = getRobotIndex(tr.robotId);
            const offsetPx = tracks.length > 1 && !opts.selectedOnly ? ((rIdx % 5) - 2) * 2.2 : 0;
            const drawnPts = offsetPolylineScreen(screenPts, offsetPx);

            ctx.save();
            ctx.beginPath();
            ctx.moveTo(drawnPts[0][0], drawnPts[0][1]);
            for (let i = 1; i < drawnPts.length; i++) {
              ctx.lineTo(drawnPts[i][0], drawnPts[i][1]);
            }
            ctx.strokeStyle = hexToRgba(col, isFocused ? 0.85 : 0.16);
            ctx.lineWidth = focusId === tr.robotId ? 3.0 : 2.0;
            ctx.setLineDash([9, 5]);
            ctx.lineCap = 'round';
            ctx.lineJoin = 'round';
            ctx.stroke();
            ctx.setLineDash([]);

            // Target waypoint diamond/crosshair marker
            const endPt = drawnPts[drawnPts.length - 1];
            ctx.beginPath();
            ctx.arc(endPt[0], endPt[1], focusId === tr.robotId ? 7.5 : 5.5, 0, Math.PI * 2);
            ctx.strokeStyle = hexToRgba(col, isFocused ? 0.95 : 0.25);
            ctx.lineWidth = 2;
            ctx.stroke();
            ctx.beginPath();
            ctx.arc(endPt[0], endPt[1], 2.5, 0, Math.PI * 2);
            ctx.fillStyle = hexToRgba(col, isFocused ? 1.0 : 0.25);
            ctx.fill();
            ctx.restore();
          }
        }
      }

      // 6. Nav2 Global Planned Path (real /<ns>/plan dotted ribbon)
      if (opts.showNav2Paths) {
        for (const tr of tracks) {
          if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;
          const pos = interpMap[tr.robotId];
          const rob = tr.telemetry;
          if (!pos || !rob.nav2_path || rob.nav2_path.length < 2) continue;
          if (rob.state === 'IDLE' || rob.state === 'CHARGING') continue;

          const isFocused = !focusId || focusId === tr.robotId;
          const col = getRobotColor(tr.robotId);
          const trimmed = trimRouteAhead(rob.nav2_path, pos.wx, pos.wy);

          ctx.save();
          ctx.beginPath();
          ctx.moveTo(toX(trimmed[0][0]), toY(trimmed[0][1]));
          for (let i = 1; i < trimmed.length; i++) {
            ctx.lineTo(toX(trimmed[i][0]), toY(trimmed[i][1]));
          }
          ctx.strokeStyle = hexToRgba(col, isFocused ? 0.95 : 0.18);
          ctx.lineWidth = focusId === tr.robotId ? 2.6 : 1.7;
          ctx.setLineDash([2.5, 4.5]);
          ctx.lineCap = 'round';
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.restore();
        }
      }

      // 7. Robots (fixed unique identity color + separate state ring/badge + true chassis orientation)
      const nextRendered: typeof renderedPosesRef.current = {};
      for (const tr of tracks) {
        if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;
        const pos = interpMap[tr.robotId];
        if (!pos) continue;
        const rob = tr.telemetry;
        const idColor = getRobotColor(tr.robotId);
        const stateVis = getStateVisual(rob.state);
        const isSelected = opts.selectedRobotId === tr.robotId;
        const isHovered = opts.hoveredRobotId === tr.robotId;
        const dimmed = Boolean(focusId && focusId !== tr.robotId);

        const radiusPx = clamp(0.28 * scale, 10, 22);
        const bodyL = clamp(0.42 * scale, 14, 34);
        const bodyW = clamp(0.36 * scale, 12, 28);

        nextRendered[tr.robotId] = {
          sx: pos.sx,
          sy: pos.sy,
          wx: pos.wx,
          wy: pos.wy,
          yaw: pos.yaw,
          radiusPx,
        };

        ctx.save();
        ctx.globalAlpha = dimmed ? 0.25 : 1.0;

        // Selection / hover halo
        if (isSelected || isHovered) {
          ctx.beginPath();
          ctx.arc(pos.sx, pos.sy, radiusPx + 7, 0, Math.PI * 2);
          ctx.fillStyle = hexToRgba(idColor, 0.18);
          ctx.fill();
          ctx.strokeStyle = '#ffffff';
          ctx.lineWidth = isSelected ? 2.2 : 1.4;
          ctx.stroke();
        }

        // Outer state indicator ring (distinct from fixed identity color!)
        ctx.beginPath();
        ctx.arc(pos.sx, pos.sy, radiusPx + 2.8, 0, Math.PI * 2);
        ctx.strokeStyle = stateVis.ringColor;
        ctx.lineWidth = rob.state === 'SAFE_STOP' || rob.state === 'FAULT' ? 3 : 2;
        if (rob.state === 'WAITING_TRAFFIC') ctx.setLineDash([4, 3]);
        ctx.stroke();
        ctx.setLineDash([]);

        // Oriented AMR chassis (0.42m x 0.36m) in fixed robot identity color
        ctx.save();
        ctx.translate(pos.sx, pos.sy);
        ctx.rotate(-pos.yaw); // canvas Y is inverted relative to ROS +Y
        const rCorner = Math.min(5, bodyW * 0.28);
        const x0 = -bodyL / 2;
        const y0 = -bodyW / 2;
        ctx.beginPath();
        ctx.roundRect(x0, y0, bodyL, bodyW, rCorner);
        ctx.fillStyle = idColor;
        ctx.fill();
        ctx.strokeStyle = '#090f1d';
        ctx.lineWidth = 1.8;
        ctx.stroke();

        // Direction nose chevron (front of AMR is +X)
        ctx.beginPath();
        ctx.moveTo(bodyL / 2 - 2, 0);
        ctx.lineTo(bodyL / 2 - 7, -4);
        ctx.lineTo(bodyL / 2 - 7, 4);
        ctx.closePath();
        ctx.fillStyle = '#ffffff';
        ctx.fill();

        // Payload parcel indicator on top deck
        if (rob.has_payload) {
          const ps = Math.max(6, bodyW * 0.42);
          ctx.fillStyle = '#fbbf24';
          ctx.strokeStyle = '#78350f';
          ctx.lineWidth = 1;
          ctx.fillRect(-ps / 2 - 2, -ps / 2, ps, ps);
          ctx.strokeRect(-ps / 2 - 2, -ps / 2, ps, ps);
        }
        ctx.restore();

        // State micro-badge at top-right of robot
        const bx = pos.sx + radiusPx * 0.85;
        const by = pos.sy - radiusPx * 0.85;
        ctx.beginPath();
        ctx.arc(bx, by, 6, 0, Math.PI * 2);
        ctx.fillStyle = '#0f172a';
        ctx.fill();
        ctx.strokeStyle = stateVis.ringColor;
        ctx.lineWidth = 1.4;
        ctx.stroke();
        ctx.fillStyle = stateVis.ringColor;
        ctx.font = 'bold 8px sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(stateVis.shortIcon, bx, by + 0.5);

        // Crisp robot ID pill below robot
        const label = rob.robot_id;
        ctx.font = 'bold 9.5px monospace';
        const tw = ctx.measureText(label).width;
        const lx = pos.sx - tw / 2 - 4;
        const ly = pos.sy + radiusPx + 5;
        ctx.fillStyle = 'rgba(9, 15, 29, 0.86)';
        ctx.beginPath();
        ctx.roundRect(lx, ly, tw + 8, 13, 3);
        ctx.fill();
        ctx.strokeStyle = hexToRgba(idColor, 0.75);
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.fillStyle = '#f8fafc';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'top';
        ctx.fillText(label, pos.sx, ly + 2);

        ctx.restore();
      }
      renderedPosesRef.current = nextRendered;

      // Measure real FPS & frame render cost
      const frameMs = performance.now() - t0;
      frameCount += 1;
      frameMsSum += frameMs;
      const winElapsed = now - fpsWindowStart;
      if (winElapsed >= 1000) {
        const measuredFps = Math.round((frameCount * 1000) / winElapsed);
        const avgMs = Number((frameMsSum / Math.max(1, frameCount)).toFixed(2));
        setHudFps(measuredFps);
        setHudHz(store.telemetryHz);
        window.__AMR_MAP_METRICS__ = {
          fps: measuredFps,
          avgFrameMs: avgMs,
          telemetryHz: store.telemetryHz,
          robotCount: tracks.length,
          avgPayloadBytes: Math.round(store.avgPayloadBytes),
          lastSampleAgeMs: store.lastRxMs > 0 ? Math.round(now - store.lastRxMs) : -1,
        };
        frameCount = 0;
        frameMsSum = 0;
        fpsWindowStart = now;
      }

      rafId = window.requestAnimationFrame(renderFrame);
    };

    rafId = window.requestAnimationFrame(renderFrame);
    return () => window.cancelAnimationFrame(rafId);
  }, [layout, telemetryRef, widthPx, heightPx, getProjection]);

  // Pointer helpers (canvas logical coordinate mapping)
  const getCanvasPoint = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const canvas = canvasRef.current;
    if (!canvas) return null;
    const rect = canvas.getBoundingClientRect();
    return {
      cx: ((e.clientX - rect.left) / rect.width) * widthPx,
      cy: ((e.clientY - rect.top) / rect.height) * heightPx,
      relX: e.clientX - rect.left,
      relY: e.clientY - rect.top,
    };
  };

  const hitTestRobot = (cx: number, cy: number): string | null => {
    let bestId: string | null = null;
    let bestD = 24;
    for (const [rid, p] of Object.entries(renderedPosesRef.current)) {
      const d = Math.hypot(p.sx - cx, p.sy - cy);
      if (d <= Math.max(20, p.radiusPx + 8) && d < bestD) {
        bestD = d;
        bestId = rid;
      }
    }
    return bestId;
  };

  const handleMouseDown = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (e.button !== 0) return;
    dragRef.current = {
      active: true,
      moved: false,
      startX: e.clientX,
      startY: e.clientY,
      origPanX: view.panX,
      origPanY: view.panY,
    };
  };

  const handleMouseMove = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (dragRef.current.active) {
      const dx = e.clientX - dragRef.current.startX;
      const dy = e.clientY - dragRef.current.startY;
      if (Math.hypot(dx, dy) > 4) {
        dragRef.current.moved = true;
        setView((v) => ({ ...v, panX: dragRef.current.origPanX + dx, panY: dragRef.current.origPanY + dy }));
      }
      return;
    }
    const pt = getCanvasPoint(e);
    if (!pt) return;
    const hitId = hitTestRobot(pt.cx, pt.cy);
    optionsRef.current.hoveredRobotId = hitId;
    if (hitId) {
      const tr = telemetryRef.current.tracks[hitId];
      if (tr) {
        setHoverInfo({ robot: tr.telemetry, screenX: pt.relX, screenY: pt.relY });
        return;
      }
    }
    setHoverInfo(null);
  };

  const handleMouseUp = (e: React.MouseEvent<HTMLCanvasElement>) => {
    const wasDrag = dragRef.current.moved;
    dragRef.current.active = false;
    dragRef.current.moved = false;
    if (wasDrag) return;
    const pt = getCanvasPoint(e);
    if (!pt) return;
    const hitId = hitTestRobot(pt.cx, pt.cy);
    if (hitId) {
      onSelectRobot(hitId === selectedRobotId ? null : hitId);
    } else if (!compact) {
      onSelectRobot(null);
    }
  };

  const handleWheel = (e: React.WheelEvent<HTMLCanvasElement>) => {
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.15 : 1 / 1.15;
    setView((v) => ({
      ...v,
      zoom: clamp(Number((v.zoom * factor).toFixed(3)), 0.7, 3.5),
    }));
  };

  const handleFitMap = () => setView({ zoom: 1, panX: 0, panY: 0 });
  const handleClear = () => onClearTrails?.();

  return (
    <div className="space-y-2.5">
      {/* Interactive Toolbar */}
      <div className="flex flex-wrap items-center justify-between gap-2 text-[11px]">
        <div className="flex flex-wrap items-center gap-1.5">
          <ToggleBtn
            active={showRmfRoutes}
            onClick={() => setShowRmfRoutes((v) => !v)}
            icon={<Route className="w-3.5 h-3.5" />}
            label="RMF Planned"
            title="Show/hide Open-RMF planned itineraries (dashed)"
          />
          <ToggleBtn
            active={showNav2Paths}
            onClick={() => setShowNav2Paths((v) => !v)}
            icon={<GitBranch className="w-3.5 h-3.5" />}
            label="Nav2 Path"
            title="Show/hide live Nav2 global planned paths (dotted)"
          />
          <ToggleBtn
            active={showTrails}
            onClick={() => setShowTrails((v) => !v)}
            icon={<Navigation className="w-3.5 h-3.5" />}
            label="Actual Trails"
            title="Show/hide actual traveled trajectories (solid)"
          />
          {!compact && (
            <ToggleBtn
              active={selectedOnly}
              onClick={() => setSelectedOnly((v) => !v)}
              disabled={!selectedRobotId}
              icon={<Eye className="w-3.5 h-3.5" />}
              label="Selected Only"
              title="Isolate only the selected robot and its paths"
            />
          )}
          <button
            type="button"
            onClick={handleClear}
            title="Clear actual trajectory history"
            className="px-2 py-1 rounded-md border border-slate-700 bg-slate-800/80 hover:bg-slate-700 text-slate-300 flex items-center gap-1 transition"
          >
            <Trash2 className="w-3.5 h-3.5" />
            <span>Clear Trails</span>
          </button>
        </div>

        <div className="flex items-center gap-1.5">
          <span
            className="px-2 py-1 rounded-md bg-slate-950 border border-slate-800 font-mono text-[10px] text-slate-300"
            title="Live Canvas FPS & WebSocket telemetry update frequency"
          >
            <span className={hudFps >= 45 ? 'text-emerald-400 font-semibold' : hudFps >= 28 ? 'text-amber-400' : 'text-slate-400'}>
              {hudFps} FPS
            </span>
            <span className="text-slate-600 mx-1">·</span>
            <span className="text-sky-400">{hudHz.toFixed(1)} Hz</span>
          </span>
          <button
            type="button"
            onClick={() => setView((v) => ({ ...v, zoom: clamp(v.zoom * 1.2, 0.7, 3.5) }))}
            title="Zoom in"
            className="p-1.5 rounded-md border border-slate-700 bg-slate-800 hover:bg-slate-700 text-slate-200"
          >
            <ZoomIn className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={() => setView((v) => ({ ...v, zoom: clamp(v.zoom / 1.2, 0.7, 3.5) }))}
            title="Zoom out"
            className="p-1.5 rounded-md border border-slate-700 bg-slate-800 hover:bg-slate-700 text-slate-200"
          >
            <ZoomOut className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={handleFitMap}
            title="Reset zoom & pan to fit warehouse"
            className="px-2 py-1 rounded-md border border-slate-700 bg-slate-800 hover:bg-slate-700 text-slate-200 flex items-center gap-1"
          >
            <Maximize2 className="w-3 h-3" />
            <span>Fit</span>
          </button>
        </div>
      </div>

      {/* Canvas Container + Floating Hover Tooltip */}
      <div ref={containerRef} className="relative select-none">
        <canvas
          ref={canvasRef}
          style={{ aspectRatio: `${widthPx} / ${heightPx}` }}
          onMouseDown={handleMouseDown}
          onMouseMove={handleMouseMove}
          onMouseUp={handleMouseUp}
          onMouseLeave={() => {
            dragRef.current.active = false;
            optionsRef.current.hoveredRobotId = null;
            setHoverInfo(null);
          }}
          onWheel={handleWheel}
          className="w-full h-auto block rounded-lg border border-slate-800 bg-slate-950 cursor-grab active:cursor-grabbing"
        />

        {/* Path Style Legend Overlay (top-left subtle) */}
        <div className="pointer-events-none absolute top-2.5 left-2.5 flex items-center gap-3 px-2.5 py-1 rounded-md bg-slate-950/80 border border-slate-800/90 text-[10px] text-slate-300 backdrop-blur-sm">
          <span className="flex items-center gap-1.5">
            <span className="inline-block w-4 border-t-2 border-dashed border-sky-400" /> RMF Planned
          </span>
          <span className="flex items-center gap-1.5">
            <span className="inline-block w-4 border-t-2 border-dotted border-sky-300" /> Nav2 Path
          </span>
          <span className="flex items-center gap-1.5">
            <span className="inline-block w-4 border-t-2 border-solid border-sky-400" /> Actual Trail
          </span>
          <span className="flex items-center gap-1">
            <Crosshair className="w-3 h-3 text-sky-400" /> Target
          </span>
        </div>

        {/* Hover Tooltip */}
        {hoverInfo && (
          <div
            className="pointer-events-none absolute z-20 w-56 rounded-lg bg-slate-950/95 border border-slate-700 p-2.5 text-[11px] shadow-xl backdrop-blur-sm"
            style={{
              left: Math.min(hoverInfo.screenX + 14, (containerRef.current?.clientWidth ?? 600) - 235),
              top: Math.max(8, hoverInfo.screenY - 12),
            }}
          >
            <div className="flex items-center justify-between mb-1">
              <span className="flex items-center gap-1.5 font-mono font-bold text-white">
                <span
                  className="w-2.5 h-2.5 rounded-full inline-block"
                  style={{ backgroundColor: getRobotColor(hoverInfo.robot.robot_id) }}
                />
                {hoverInfo.robot.robot_id}
              </span>
              <span className={`px-1.5 py-0.5 rounded border text-[9px] font-semibold ${getStateVisual(hoverInfo.robot.state).badgeClass}`}>
                {getStateVisual(hoverInfo.robot.state).shortIcon} {hoverInfo.robot.state}
              </span>
            </div>
            <div className="space-y-0.5 text-slate-300 font-mono text-[10px]">
              <div>Pose: ({hoverInfo.robot.x.toFixed(2)}, {hoverInfo.robot.y.toFixed(2)}) · {(hoverInfo.robot.yaw * 57.3).toFixed(0)}°</div>
              <div>Vel: {hoverInfo.robot.linear_vel.toFixed(2)} m/s · Bat: {hoverInfo.robot.battery_pct.toFixed(1)}%</div>
              <div>Task: {hoverInfo.robot.current_task_id || (hoverInfo.robot.is_vacating ? 'Vacating → WAIT' : 'Idle')}</div>
              <div>Dest: {hoverInfo.robot.destination_station || '—'}</div>
            </div>
          </div>
        )}
      </div>

      {/* Interactive Robot Identity Legend (Unique Fixed Colors + Separate State Indicators) */}
      {robots.length > 0 && (
        <div className="flex flex-wrap items-center gap-1.5 pt-0.5">
          {robots.map((r) => {
            const idCol = getRobotColor(r.robot_id);
            const sv = getStateVisual(r.state);
            const isSel = selectedRobotId === r.robot_id;
            return (
              <button
                key={r.robot_id}
                type="button"
                onClick={() => onSelectRobot(isSel ? null : r.robot_id)}
                className={`px-2 py-1 rounded-md border text-[11px] flex items-center gap-1.5 transition ${
                  isSel
                    ? 'bg-slate-800 border-white text-white shadow'
                    : selectedRobotId
                      ? 'bg-slate-950/60 border-slate-800 text-slate-400 opacity-65 hover:opacity-100'
                      : 'bg-slate-950/80 border-slate-800 text-slate-200 hover:border-slate-600'
                }`}
                title={`Click to highlight ${r.robot_id} (${r.state}, ${r.battery_pct.toFixed(0)}%)`}
              >
                <span className="w-2.5 h-2.5 rounded-full shrink-0" style={{ backgroundColor: idCol }} />
                <span className="font-mono font-semibold">{r.robot_id}</span>
                <span className="text-[10px]" style={{ color: sv.ringColor }} title={sv.label}>
                  {sv.shortIcon}
                </span>
                <span className="text-[10px] text-slate-400 font-mono">{Math.round(r.battery_pct)}%</span>
              </button>
            );
          })}
          {selectedRobotId && (
            <button
              type="button"
              onClick={() => {
                onSelectRobot(null);
                setSelectedOnly(false);
              }}
              className="px-2 py-1 rounded-md border border-slate-700 bg-slate-800/80 text-[10px] text-slate-300 hover:text-white"
            >
              Show All
            </button>
          )}
        </div>
      )}
    </div>
  );
};

function ToggleBtn({
  active,
  disabled,
  onClick,
  icon,
  label,
  title,
}: {
  active: boolean;
  disabled?: boolean;
  onClick: () => void;
  icon: React.ReactNode;
  label: string;
  title: string;
}) {
  return (
    <button
      type="button"
      onClick={onClick}
      disabled={disabled}
      title={title}
      className={`px-2 py-1 rounded-md border flex items-center gap-1 transition disabled:opacity-40 ${
        active
          ? 'bg-sky-500/20 border-sky-500/50 text-sky-200 font-semibold'
          : 'bg-slate-800/70 border-slate-700 text-slate-400 hover:text-slate-200'
      }`}
    >
      {icon}
      <span>{label}</span>
    </button>
  );
}
