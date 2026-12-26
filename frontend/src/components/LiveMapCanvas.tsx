import React, { useCallback, useEffect, useRef, useState } from 'react';
import {
  Crosshair,
  Eye,
  GitBranch,
  Maximize2,
  Route,
  ZoomIn,
  ZoomOut,
} from 'lucide-react';
import type { LiveTelemetryStore } from '../hooks/useFleetStream';
import type { ChargerInfo, RobotTelemetry, WarehouseLayout } from '../types';
import { RouteProgressTracker, type Point2D } from '../utils/pathProjection';
import { getRobotColor, getStateVisual } from '../utils/robotPalette';

interface Props {
  layout: WarehouseLayout | null;
  telemetryRef: React.MutableRefObject<LiveTelemetryStore>;
  robots: RobotTelemetry[];
  selectedRobotId: string | null;
  onSelectRobot: (id: string | null) => void;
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

interface ChargerHoverInfo {
  chargerId: string;
  info: ChargerInfo;
  screenX: number;
  screenY: number;
}

const CHARGER_STATUS_COLORS: Record<string, string> = {
  AVAILABLE: '#10b981',
  RESERVED: '#38bdf8',
  CHARGING: '#eab308',
  OCCUPIED: '#f97316',
  VACATING: '#22d3ee',
  BLOCKED: '#ef4444',
};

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
  compact = false,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const staticCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const routeTrackerRef = useRef<RouteProgressTracker>(new RouteProgressTracker());

  // Phase 7.3 Operational Layer Defaults: RMF Planned ON, Nav2 Path OFF, Actual Trail removed
  const [showRmfRoutes, setShowRmfRoutes] = useState(true);
  const [showNav2Paths, setShowNav2Paths] = useState(false);
  const [selectedOnly, setSelectedOnly] = useState(false);
  const [view, setView] = useState<ViewTransform>({ zoom: 1, panX: 0, panY: 0 });
  const [hoverInfo, setHoverInfo] = useState<HoverInfo | null>(null);
  const [chargerHover, setChargerHover] = useState<ChargerHoverInfo | null>(null);
  const [hudFps, setHudFps] = useState<number>(0);
  const [hudHz, setHudHz] = useState<number>(0);

  // Mutable refs for zero-overhead access inside requestAnimationFrame
  const optionsRef = useRef({
    showRmfRoutes,
    showNav2Paths,
    selectedOnly,
    selectedRobotId,
    hoveredRobotId: null as string | null,
    view,
  });
  optionsRef.current.showRmfRoutes = showRmfRoutes;
  optionsRef.current.showNav2Paths = showNav2Paths;
  optionsRef.current.selectedOnly = selectedOnly;
  optionsRef.current.selectedRobotId = selectedRobotId;
  optionsRef.current.view = view;

  const dragRef = useRef<{
    active: boolean;
    moved: boolean;
    startX: number;
    startY: number;
    origPanX: number;
    origPanY: number;
  }>({
    active: false,
    moved: false,
    startX: 0,
    startY: 0,
    origPanX: 0,
    origPanY: 0,
  });

  const renderedPosesRef = useRef<
    Record<string, { sx: number; sy: number; wx: number; wy: number; yaw: number; radiusPx: number }>
  >({});
  const renderedChargersRef = useRef<
    Record<string, { sx: number; sy: number; halfSz: number }>
  >({});

  const widthPx = compact ? 680 : 1040;
  const heightPx = compact ? 454 : 694;
  const pad = compact ? 22 : 34;

  const getProjection = useCallback(
    (v: ViewTransform) => {
      const whW = layout?.warehouse.width ?? 36;
      const whH = layout?.warehouse.height ?? 24;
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

  // Pre-render clean operational static warehouse map (NO debug graph lanes, NO narrow-aisle dashes,
  // NO dynamic-obstacle patrol lines, NO waypoint dots — Phase 7.3 Supplementary Section 3!)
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
    ctx.fillStyle = '#131c31';
    ctx.fillRect(toX(0), toY(whH), whW * scale, whH * scale);

    // Subtle 2m grid + 6m major grid
    const gridStep = whW > 24 ? 2 : 1;
    const majorStep = whW > 24 ? 6 : 5;
    for (let x = 0; x <= whW; x += gridStep) {
      ctx.beginPath();
      ctx.moveTo(toX(x), toY(0));
      ctx.lineTo(toX(x), toY(whH));
      ctx.strokeStyle = x % majorStep === 0 ? 'rgba(148, 163, 184, 0.12)' : 'rgba(148, 163, 184, 0.045)';
      ctx.lineWidth = x % majorStep === 0 ? 1 : 0.7;
      ctx.stroke();
    }
    for (let y = 0; y <= whH; y += gridStep) {
      ctx.beginPath();
      ctx.moveTo(toX(0), toY(y));
      ctx.lineTo(toX(whW), toY(y));
      ctx.strokeStyle = y % majorStep === 0 ? 'rgba(148, 163, 184, 0.12)' : 'rgba(148, 163, 184, 0.045)';
      ctx.lineWidth = y % majorStep === 0 ? 1 : 0.7;
      ctx.stroke();
    }

    // Coordinate ruler ticks
    if (!compact) {
      ctx.fillStyle = 'rgba(148, 163, 184, 0.5)';
      ctx.font = '9px monospace';
      ctx.textAlign = 'center';
      for (let x = 0; x <= whW; x += majorStep) {
        ctx.fillText(`${x}m`, toX(x), toY(0) + 14);
      }
      ctx.textAlign = 'right';
      for (let y = 0; y <= whH; y += majorStep) {
        ctx.fillText(`${y}m`, toX(0) - 6, toY(y) + 3);
      }
      ctx.textAlign = 'left';
    }

    // Storage racks
    for (const r of layout.racks) {
      const rx = toX(r.x_min);
      const ry = toY(r.y_max);
      const rw = (r.x_max - r.x_min) * scale;
      const rh = (r.y_max - r.y_min) * scale;
      ctx.fillStyle = '#223047';
      ctx.strokeStyle = '#475569';
      ctx.lineWidth = 1.4;
      ctx.fillRect(rx, ry, rw, rh);
      ctx.strokeRect(rx, ry, rw, rh);
      if (rw > 42 && rh > 18) {
        ctx.fillStyle = '#94a3b8';
        ctx.font = 'bold 8.5px monospace';
        ctx.fillText(r.id.toUpperCase(), rx + 5, ry + 13);
      }
    }

    // Static obstacles (e.g., warehouse pallet)
    for (const obs of layout.static_obstacles || []) {
      const ox = toX(obs.x - obs.size_x / 2);
      const oy = toY(obs.y + obs.size_y / 2);
      ctx.fillStyle = '#b45309';
      ctx.strokeStyle = '#f59e0b';
      ctx.lineWidth = 1;
      ctx.fillRect(ox, oy, obs.size_x * scale, obs.size_y * scale);
      ctx.strokeRect(ox, oy, obs.size_x * scale, obs.size_y * scale);
    }

    // Operational stations (Inbound, Sorting, Charger, Waiting)
    for (const st of layout.stations) {
      const cx = toX(st.x);
      const cy = toY(st.y);
      const col = STATION_COLORS[st.type] || '#64748b';
      const sz = clamp(0.85 * scale, 11, 28);
      ctx.fillStyle = hexToRgba(col, 0.16);
      ctx.strokeStyle = hexToRgba(col, 0.85);
      ctx.lineWidth = 1.4;
      ctx.fillRect(cx - sz / 2, cy - sz / 2, sz, sz);
      ctx.strokeRect(cx - sz / 2, cy - sz / 2, sz, sz);
      if (!compact || view.zoom >= 1.2) {
        ctx.fillStyle = '#cbd5e1';
        ctx.font = 'bold 8px monospace';
        ctx.textAlign = 'center';
        const labelY = st.type === 'waiting' ? cy + sz / 2 + 10 : cy - sz / 2 - 4;
        ctx.fillText(st.id, cx, labelY);
      }
    }
    ctx.textAlign = 'left';

    // Outer warehouse walls border
    ctx.strokeStyle = '#64748b';
    ctx.lineWidth = 2.5;
    ctx.strokeRect(toX(0), toY(whH), whW * scale, whH * scale);
  }, [layout, view, widthPx, heightPx, compact, getProjection]);

  // Independent 60 FPS requestAnimationFrame loop:
  // Synchronizes rendered robot pose -> continuous segment-projected remaining RMF & Nav2 paths -> robot drawing!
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

    const tracker = routeTrackerRef.current;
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

      // 1. Blit static warehouse map layer (<0.1ms)
      if (staticCanvasRef.current) {
        ctx.drawImage(staticCanvasRef.current, 0, 0, widthPx, heightPx);
      } else {
        ctx.fillStyle = '#090f1d';
        ctx.fillRect(0, 0, widthPx, heightPx);
      }

      // 2. Live Charger Status Overlay (keeps clean operational map — colors bay pads by physical/logical status)
      const nextChargers: typeof renderedChargersRef.current = {};
      if (snap && snap.chargers) {
        const sz = clamp(0.85 * scale, 11, 28);
        for (const [cid, ch] of Object.entries(snap.chargers)) {
          const sx = toX(ch.x);
          const sy = toY(ch.y);
          nextChargers[cid] = { sx, sy, halfSz: sz / 2 };
          const col = CHARGER_STATUS_COLORS[ch.status] || '#eab308';
          ctx.fillStyle = hexToRgba(col, ch.status === 'AVAILABLE' ? 0.18 : 0.34);
          ctx.strokeStyle = col;
          ctx.lineWidth = ch.status === 'AVAILABLE' ? 1.5 : 2.2;
          ctx.fillRect(sx - sz / 2, sy - sz / 2, sz, sz);
          ctx.strokeRect(sx - sz / 2, sy - sz / 2, sz, sz);
        }
      }
      renderedChargersRef.current = nextChargers;

      // 2b. Safety-blocked zones (only shown if a robot is actually faulted/stopped)
      if (snap) {
        for (const wpId of Object.keys(snap.traffic.blocked_zones || {})) {
          const v = verts[wpId];
          if (!v) continue;
          ctx.beginPath();
          ctx.arc(toX(v.x), toY(v.y), 0.55 * scale, 0, Math.PI * 2);
          ctx.fillStyle = 'rgba(239, 68, 68, 0.20)';
          ctx.fill();
          ctx.strokeStyle = '#ef4444';
          ctx.lineWidth = 2;
          ctx.stroke();
        }
      }

      // 3. Interpolate EVERY robot pose ONCE for this frame (exact synchronization between paths & robots!)
      const tracks = Object.values(store.tracks).sort((a, b) => a.robotId.localeCompare(b.robotId));
      const focusId = opts.selectedRobotId || opts.hoveredRobotId;
      const interpMap: Record<string, { wx: number; wy: number; yaw: number; sx: number; sy: number }> = {};

      for (const tr of tracks) {
        const elapsed = now - tr.curr.rxTime;
        const alpha = clamp(elapsed / Math.max(60, tr.dtMs), 0, 1);
        const wx = tr.prev.x + (tr.curr.x - tr.prev.x) * alpha;
        const wy = tr.prev.y + (tr.curr.y - tr.prev.y) * alpha;
        const dyaw = shortestAngleDelta(tr.prev.yaw, tr.curr.yaw);
        const yaw = tr.prev.yaw + dyaw * alpha;
        interpMap[tr.robotId] = { wx, wy, yaw, sx: toX(wx), sy: toY(wy) };
      }

      // Helper: determine if robot has an active navigating path worth rendering
      const isActivelyRouting = (rob: RobotTelemetry): boolean =>
        rob.state === 'NAVIGATING' || rob.state === 'WAITING_TRAFFIC' || Boolean(rob.is_vacating);

      // 4. Layer 1: RMF Planned Route (dashed line, remaining portion ahead of rendered robot pose)
      for (const tr of tracks) {
        const pos = interpMap[tr.robotId];
        const rob = tr.telemetry;
        const rmfKey = `${tr.robotId}:rmf`;

        if (!pos || !isActivelyRouting(rob)) {
          tracker.clearKey(rmfKey);
          continue;
        }
        if (!opts.showRmfRoutes) continue;
        if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;

        let rawRmfPts: Point2D[] = [];
        if (rob.rmf_itinerary && rob.rmf_itinerary.length >= 2) {
          rawRmfPts = rob.rmf_itinerary;
        } else if (rob.route_waypoints && rob.route_waypoints.length >= 2) {
          for (const wpId of rob.route_waypoints) {
            const v = verts[wpId];
            if (v) rawRmfPts.push([v.x, v.y]);
          }
        }
        if (rawRmfPts.length < 2) {
          tracker.clearKey(rmfKey);
          continue;
        }

        const versionKey = `${rob.current_task_id || (rob.is_vacating ? 'vacate' : 'nav')}:${rob.rmf_itinerary_seq ?? 0}:${rob.destination_station}`;
        const rem = tracker.computeRemainingPath(rmfKey, rawRmfPts, [pos.wx, pos.wy], versionKey);
        if (rem.points.length < 2) continue;

        const isFocused = !focusId || focusId === tr.robotId;
        const col = getRobotColor(tr.robotId);

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(toX(rem.points[0][0]), toY(rem.points[0][1]));
        for (let i = 1; i < rem.points.length; i++) {
          ctx.lineTo(toX(rem.points[i][0]), toY(rem.points[i][1]));
        }
        ctx.strokeStyle = hexToRgba(col, isFocused ? 0.88 : 0.16);
        ctx.lineWidth = focusId === tr.robotId ? 3.2 : 2.2;
        ctx.setLineDash([9, 6]);
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.stroke();
        ctx.setLineDash([]);

        // Target waypoint marker at exact destination end
        const endPt = rem.points[rem.points.length - 1];
        const ex = toX(endPt[0]);
        const ey = toY(endPt[1]);
        ctx.beginPath();
        ctx.arc(ex, ey, focusId === tr.robotId ? 7.0 : 5.2, 0, Math.PI * 2);
        ctx.strokeStyle = hexToRgba(col, isFocused ? 0.95 : 0.22);
        ctx.lineWidth = 2;
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(ex, ey, 2.3, 0, Math.PI * 2);
        ctx.fillStyle = hexToRgba(col, isFocused ? 1.0 : 0.22);
        ctx.fill();
        ctx.restore();
      }

      // 5. Layer 2: Nav2 Navigation Path (solid line from real /<ns>/plan, remaining portion ahead of rendered pose)
      for (const tr of tracks) {
        const pos = interpMap[tr.robotId];
        const rob = tr.telemetry;
        const navKey = `${tr.robotId}:nav2`;

        if (!pos || !isActivelyRouting(rob) || !rob.nav2_path || rob.nav2_path.length < 2) {
          tracker.clearKey(navKey);
          continue;
        }
        if (!opts.showNav2Paths) continue;
        if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;

        const versionKey = `${rob.current_task_id || (rob.is_vacating ? 'vacate' : 'nav')}:${rob.nav2_path_seq ?? 0}`;
        const rem = tracker.computeRemainingPath(navKey, rob.nav2_path, [pos.wx, pos.wy], versionKey);
        if (rem.points.length < 2) continue;

        const isFocused = !focusId || focusId === tr.robotId;
        const col = getRobotColor(tr.robotId);

        ctx.save();
        ctx.beginPath();
        ctx.moveTo(toX(rem.points[0][0]), toY(rem.points[0][1]));
        for (let i = 1; i < rem.points.length; i++) {
          ctx.lineTo(toX(rem.points[i][0]), toY(rem.points[i][1]));
        }
        // Distinct solid line for real Nav2 planner trajectory (clearly distinguishable from dashed RMF route!)
        ctx.strokeStyle = hexToRgba(col, isFocused ? 0.95 : 0.18);
        ctx.lineWidth = focusId === tr.robotId ? 3.8 : 2.8;
        ctx.setLineDash([]);
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';
        ctx.stroke();
        ctx.restore();
      }

      // 6. Robots drawn at the EXACT same rendered pose used to compute remaining paths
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

        const radiusPx = clamp(0.32 * scale, 10, 22);
        const bodyL = clamp(0.48 * scale, 14, 34);
        const bodyW = clamp(0.40 * scale, 12, 28);

        nextRendered[tr.robotId] = {
          sx: pos.sx,
          sy: pos.sy,
          wx: pos.wx,
          wy: pos.wy,
          yaw: pos.yaw,
          radiusPx,
        };

        ctx.save();
        ctx.globalAlpha = dimmed ? 0.24 : 1.0;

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

        // Separate state ring indicator
        ctx.beginPath();
        ctx.arc(pos.sx, pos.sy, radiusPx + 2.8, 0, Math.PI * 2);
        ctx.strokeStyle = stateVis.ringColor;
        ctx.lineWidth = rob.state === 'SAFE_STOP' || rob.state === 'FAULT' ? 3 : 2;
        if (rob.state === 'WAITING_TRAFFIC') ctx.setLineDash([4, 3]);
        ctx.stroke();
        ctx.setLineDash([]);

        // Oriented AMR chassis in fixed robot identity color
        ctx.save();
        ctx.translate(pos.sx, pos.sy);
        ctx.rotate(-pos.yaw);
        const rCorner = Math.min(5, bodyW * 0.28);
        ctx.beginPath();
        ctx.roundRect(-bodyL / 2, -bodyW / 2, bodyL, bodyW, rCorner);
        ctx.fillStyle = idColor;
        ctx.fill();
        ctx.strokeStyle = '#090f1d';
        ctx.lineWidth = 1.8;
        ctx.stroke();

        // Direction nose chevron
        ctx.beginPath();
        ctx.moveTo(bodyL / 2 - 2, 0);
        ctx.lineTo(bodyL / 2 - 7, -4);
        ctx.lineTo(bodyL / 2 - 7, 4);
        ctx.closePath();
        ctx.fillStyle = '#ffffff';
        ctx.fill();

        // Payload parcel badge on deck
        if (rob.has_payload) {
          const ps = Math.max(6, bodyW * 0.42);
          ctx.fillStyle = '#fbbf24';
          ctx.strokeStyle = '#78350f';
          ctx.lineWidth = 1;
          ctx.fillRect(-ps / 2 - 2, -ps / 2, ps, ps);
          ctx.strokeRect(-ps / 2 - 2, -ps / 2, ps, ps);
        }
        ctx.restore();

        // State micro-badge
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

        // Robot ID pill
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

  const hitTestCharger = (cx: number, cy: number): string | null => {
    for (const [cid, p] of Object.entries(renderedChargersRef.current)) {
      const padHit = Math.max(12, p.halfSz + 4);
      if (Math.abs(cx - p.sx) <= padHit && Math.abs(cy - p.sy) <= padHit) {
        return cid;
      }
    }
    return null;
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
        setChargerHover(null);
        setHoverInfo({ robot: tr.telemetry, screenX: pt.relX, screenY: pt.relY });
        return;
      }
    }
    setHoverInfo(null);
    const hitCharger = hitTestCharger(pt.cx, pt.cy);
    if (hitCharger) {
      const info = telemetryRef.current.snapshot?.chargers?.[hitCharger];
      if (info) {
        setChargerHover({ chargerId: hitCharger, info, screenX: pt.relX, screenY: pt.relY });
        return;
      }
    }
    setChargerHover(null);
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

  return (
    <div className="space-y-2.5">
      {/* Minimalist Operational Map Controls (Phase 7.3 Supplementary Section 7) */}
      <div className="flex flex-wrap items-center justify-between gap-2 text-[11px]">
        <div className="flex flex-wrap items-center gap-1.5">
          <ToggleBtn
            active={showRmfRoutes}
            onClick={() => setShowRmfRoutes((v) => !v)}
            icon={<Route className="w-3.5 h-3.5" />}
            label="RMF Planned"
            title="Show/hide Open-RMF coordinated remaining route (dashed)"
          />
          <ToggleBtn
            active={showNav2Paths}
            onClick={() => setShowNav2Paths((v) => !v)}
            icon={<GitBranch className="w-3.5 h-3.5" />}
            label="Nav2 Path"
            title="Show/hide real Nav2 planner remaining path (solid)"
          />
          {!compact && (
            <ToggleBtn
              active={selectedOnly}
              onClick={() => setSelectedOnly((v) => !v)}
              disabled={!selectedRobotId}
              icon={<Eye className="w-3.5 h-3.5" />}
              label="Selected Only"
              title="Isolate only the selected robot and its active routes"
            />
          )}
        </div>

        <div className="flex items-center gap-1.5">
          <span
            className="px-2 py-1 rounded-md bg-slate-950 border border-slate-800 font-mono text-[10px] text-slate-300"
            title="Live Canvas FPS & WebSocket telemetry update rate"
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

      {/* Canvas Container + Hover Tooltip */}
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
            setChargerHover(null);
          }}
          onWheel={handleWheel}
          className="w-full h-auto block rounded-lg border border-slate-800 bg-slate-950 cursor-grab active:cursor-grabbing"
        />

        {/* Two-Layer Path Style Legend (Actual Trail removed) */}
        <div className="pointer-events-none absolute top-2.5 left-2.5 flex items-center gap-3 px-2.5 py-1 rounded-md bg-slate-950/80 border border-slate-800/90 text-[10px] text-slate-300 backdrop-blur-sm">
          <span className="flex items-center gap-1.5">
            <span className="inline-block w-4 border-t-2 border-dashed border-sky-400" /> RMF Planned
          </span>
          <span className="flex items-center gap-1.5">
            <span className="inline-block w-4 border-t-2 border-solid border-sky-400" /> Nav2 Path
          </span>
          <span className="flex items-center gap-1">
            <Crosshair className="w-3 h-3 text-sky-400" /> Target
          </span>
        </div>

        {/* Hover Tooltip (includes real idle_reason diagnostic!) */}
        {hoverInfo && (
          <div
            className="pointer-events-none absolute z-20 w-64 rounded-lg bg-slate-950/95 border border-slate-700 p-2.5 text-[11px] shadow-xl backdrop-blur-sm"
            style={{
              left: Math.min(hoverInfo.screenX + 14, (containerRef.current?.clientWidth ?? 600) - 268),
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
              <div>Task: {hoverInfo.robot.current_task_id || (hoverInfo.robot.is_vacating ? 'Vacating → WAIT' : 'None')}</div>
              <div>Dest: {hoverInfo.robot.destination_station || '—'}</div>
              {hoverInfo.robot.idle_reason && (
                <div className="pt-1 text-amber-300">
                  Status: {hoverInfo.robot.idle_reason}
                  {hoverInfo.robot.idle_reason_detail ? ` (${hoverInfo.robot.idle_reason_detail})` : ''}
                </div>
              )}
            </div>
          </div>
        )}

        {/* Charger Hover Tooltip */}
        {!hoverInfo && chargerHover && (
          <div
            className="pointer-events-none absolute z-20 w-60 rounded-lg bg-slate-950/95 border border-slate-700 p-2.5 text-[11px] shadow-xl backdrop-blur-sm"
            style={{
              left: Math.min(chargerHover.screenX + 14, (containerRef.current?.clientWidth ?? 600) - 252),
              top: Math.max(8, chargerHover.screenY - 12),
            }}
          >
            <div className="flex items-center justify-between mb-1">
              <span className="font-mono font-bold text-white">{chargerHover.chargerId}</span>
              <span
                className="px-1.5 py-0.5 rounded text-[9px] font-semibold border"
                style={{
                  color: CHARGER_STATUS_COLORS[chargerHover.info.status] || '#eab308',
                  borderColor: CHARGER_STATUS_COLORS[chargerHover.info.status] || '#eab308',
                  backgroundColor: hexToRgba(CHARGER_STATUS_COLORS[chargerHover.info.status] || '#eab308', 0.16),
                }}
              >
                {chargerHover.info.status}
              </span>
            </div>
            <div className="space-y-0.5 text-slate-300 font-mono text-[10px]">
              <div>Reserved by: {chargerHover.info.reserved_by || 'None'}</div>
              <div>Occupied by: {chargerHover.info.occupied_by || 'Empty'}</div>
              {chargerHover.info.mission_id && <div>Mission: {chargerHover.info.mission_id}</div>}
              {chargerHover.info.blocked_reason && (
                <div className="text-red-300 pt-0.5">{chargerHover.info.blocked_reason}</div>
              )}
            </div>
          </div>
        )}
      </div>

      {/* Interactive Robot Identity Legend */}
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
                title={`${r.robot_id}: ${r.state}${r.idle_reason ? ` — ${r.idle_reason}` : ''} (${r.battery_pct.toFixed(0)}%)`}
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
