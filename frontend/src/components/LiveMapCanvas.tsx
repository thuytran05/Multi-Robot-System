import React, { useCallback, useEffect, useRef, useState } from 'react';
import {
  Crosshair,
  Eye,
  GitBranch,
  Layers,
  Maximize2,
  Route,
  ZoomIn,
  ZoomOut,
} from 'lucide-react';
import type { LiveTelemetryStore } from '../hooks/useFleetStream';
import type { ChargerInfo, RobotTelemetry, WarehouseLayout } from '../types';
import { RouteProgressTracker, type Point2D } from '../utils/pathProjection';
import { getRobotColor, getStateVisual } from '../utils/robotPalette';
import {
  getChargerVisual,
  LIGHT_THEME_CANVAS,
  STATION_TYPE_COLORS,
} from '../utils/themeTokens';

interface Props {
  layout: WarehouseLayout | null;
  telemetryRef: React.MutableRefObject<LiveTelemetryStore>;
  robots: RobotTelemetry[];
  selectedRobotId: string | null;
  onSelectRobot: (id: string | null) => void;
  compact?: boolean;
  rmfEnabled?: boolean;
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

function formatRouteSource(src?: string): string {
  if (src === 'rmf_itinerary') return 'RMF Scheduled Itinerary';
  if (src === 'rmf_itinerary_plus_graph') return 'RMF Itinerary + Graph Preview';
  if (src === 'graph_preview') return 'Graph Route Preview';
  return 'None';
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
  rmfEnabled = false,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const staticCanvasRef = useRef<HTMLCanvasElement | null>(null);
  const routeTrackerRef = useRef<RouteProgressTracker>(new RouteProgressTracker());

  // Phase 7.9 Nav2-Native controls: Global Path (Nav2) ON by default, optional MPPI Local Trajectory OFF by default.
  // Legacy RMF Planned & Corridor Debug toggles appear ONLY when rmfEnabled=true!
  const [showRmfRoutes, setShowRmfRoutes] = useState(false);
  const [showNav2Paths, setShowNav2Paths] = useState(true);
  const [showLocalTraj, setShowLocalTraj] = useState(false);
  const [showCorridorDebug, setShowCorridorDebug] = useState(false);
  const [selectedOnly, setSelectedOnly] = useState(false);
  const [view, setView] = useState<ViewTransform>({ zoom: 1, panX: 0, panY: 0 });
  const [hoverInfo, setHoverInfo] = useState<HoverInfo | null>(null);
  const [chargerHover, setChargerHover] = useState<ChargerHoverInfo | null>(null);
  const [hudFps, setHudFps] = useState<number>(0);
  const [hudHz, setHudHz] = useState<number>(0);

  const optionsRef = useRef({
    rmfEnabled,
    showRmfRoutes,
    showNav2Paths,
    showLocalTraj,
    showCorridorDebug,
    selectedOnly,
    selectedRobotId,
    hoveredRobotId: null as string | null,
    view,
  });
  optionsRef.current.rmfEnabled = rmfEnabled;
  optionsRef.current.showRmfRoutes = rmfEnabled && showRmfRoutes;
  optionsRef.current.showNav2Paths = showNav2Paths;
  optionsRef.current.showLocalTraj = showLocalTraj;
  optionsRef.current.showCorridorDebug = rmfEnabled && showCorridorDebug;
  optionsRef.current.selectedOnly = selectedOnly;
  optionsRef.current.selectedRobotId = selectedRobotId;
  optionsRef.current.view = view;

  const dragRef = useRef({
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

  // Pre-render Industrial Light Theme static warehouse layer (ZERO debug graph lanes / clutter!)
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

    // Light outer frame
    ctx.fillStyle = LIGHT_THEME_CANVAS.outerBg;
    ctx.fillRect(0, 0, widthPx, heightPx);

    // Bright clean warehouse floor
    ctx.fillStyle = LIGHT_THEME_CANVAS.warehouseFloor;
    ctx.fillRect(toX(0), toY(whH), whW * scale, whH * scale);

    // Subtle 2m minor grid & 6m major grid
    const gridStep = whW > 24 ? 2 : 1;
    const majorStep = whW > 24 ? 6 : 5;
    for (let x = 0; x <= whW; x += gridStep) {
      ctx.beginPath();
      ctx.moveTo(toX(x), toY(0));
      ctx.lineTo(toX(x), toY(whH));
      ctx.strokeStyle = x % majorStep === 0 ? LIGHT_THEME_CANVAS.gridMajor : LIGHT_THEME_CANVAS.gridMinor;
      ctx.lineWidth = x % majorStep === 0 ? 1 : 0.7;
      ctx.stroke();
    }
    for (let y = 0; y <= whH; y += gridStep) {
      ctx.beginPath();
      ctx.moveTo(toX(0), toY(y));
      ctx.lineTo(toX(whW), toY(y));
      ctx.strokeStyle = y % majorStep === 0 ? LIGHT_THEME_CANVAS.gridMajor : LIGHT_THEME_CANVAS.gridMinor;
      ctx.lineWidth = y % majorStep === 0 ? 1 : 0.7;
      ctx.stroke();
    }

    // Coordinate ruler ticks
    if (!compact) {
      ctx.fillStyle = LIGHT_THEME_CANVAS.rulerText;
      ctx.font = '9.5px monospace';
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

    // Storage racks (#CBD5E1 fill, #94A3B8 stroke)
    for (const r of layout.racks) {
      const rx = toX(r.x_min);
      const ry = toY(r.y_max);
      const rw = (r.x_max - r.x_min) * scale;
      const rh = (r.y_max - r.y_min) * scale;
      ctx.fillStyle = LIGHT_THEME_CANVAS.rackFill;
      ctx.strokeStyle = LIGHT_THEME_CANVAS.rackStroke;
      ctx.lineWidth = 1.4;
      ctx.fillRect(rx, ry, rw, rh);
      ctx.strokeRect(rx, ry, rw, rh);
      if (rw > 42 && rh > 18) {
        ctx.fillStyle = LIGHT_THEME_CANVAS.rackLabel;
        ctx.font = 'bold 8.5px monospace';
        ctx.fillText(r.id.toUpperCase(), rx + 5, ry + 13);
      }
    }

    // Static obstacles (e.g. unmapped pallet)
    for (const obs of layout.static_obstacles || []) {
      const ox = toX(obs.x - obs.size_x / 2);
      const oy = toY(obs.y + obs.size_y / 2);
      ctx.fillStyle = LIGHT_THEME_CANVAS.obstacleFill;
      ctx.strokeStyle = LIGHT_THEME_CANVAS.obstacleStroke;
      ctx.lineWidth = 1.3;
      ctx.fillRect(ox, oy, obs.size_x * scale, obs.size_y * scale);
      ctx.strokeRect(ox, oy, obs.size_x * scale, obs.size_y * scale);
    }

    // Operational stations with standardized distinct station-type colors:
    // INBOUND (#2563EB), SORTING (#16A34A), CHARGER (#D97706 + lightning), WAIT (#64748B)
    for (const st of layout.stations) {
      const cx = toX(st.x);
      const cy = toY(st.y);
      const stCol = STATION_TYPE_COLORS[st.type] || STATION_TYPE_COLORS.waiting;
      const sz = clamp(0.85 * scale, 12, 28);
      ctx.fillStyle = stCol.fill;
      ctx.strokeStyle = stCol.main;
      ctx.lineWidth = 1.6;
      ctx.fillRect(cx - sz / 2, cy - sz / 2, sz, sz);
      ctx.strokeRect(cx - sz / 2, cy - sz / 2, sz, sz);

      if (st.type === 'charger') {
        ctx.fillStyle = '#B45309';
        ctx.font = `bold ${clamp(Math.round(sz * 0.56), 9, 14)}px sans-serif`;
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText('⚡', cx, cy + 0.5);
        ctx.textBaseline = 'alphabetic';
      }

      if (!compact || view.zoom >= 1.2) {
        ctx.fillStyle = LIGHT_THEME_CANVAS.stationLabel;
        ctx.font = 'bold 8px monospace';
        ctx.textAlign = 'center';
        const labelY = st.type === 'waiting' ? cy + sz / 2 + 10 : cy - sz / 2 - 4;
        ctx.fillText(st.id, cx, labelY);
      }
    }
    ctx.textAlign = 'left';

    // Warehouse boundary (#94A3B8)
    ctx.strokeStyle = LIGHT_THEME_CANVAS.boundaryStroke;
    ctx.lineWidth = 2.2;
    ctx.strokeRect(toX(0), toY(whH), whW * scale, whH * scale);
  }, [layout, view, widthPx, heightPx, compact, getProjection]);

  // Independent 60 FPS requestAnimationFrame loop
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

      // 1. Blit Light Theme static warehouse layer (<0.1ms)
      if (staticCanvasRef.current) {
        ctx.drawImage(staticCanvasRef.current, 0, 0, widthPx, heightPx);
      } else {
        ctx.fillStyle = LIGHT_THEME_CANVAS.outerBg;
        ctx.fillRect(0, 0, widthPx, heightPx);
      }

      // 2. Live 6-State Charger Status Pads (ALWAYS amber/orange charger identity + lightning icon, NEVER sorting green!)
      // 2a. Optional Corridor Debug Overlay (OFF by default — Phase 7.8): corridor polygons, lane directions, mutexes & holding points
      if (opts.showCorridorDebug && snap?.corridor_network?.corridors) {
        ctx.save();
        for (const corr of snap.corridor_network.corridors) {
          const poly = corr.polygon;
          if (poly && poly.length >= 3) {
            ctx.beginPath();
            ctx.moveTo(toX(poly[0][0]), toY(poly[0][1]));
            for (let i = 1; i < poly.length; i++) {
              ctx.lineTo(toX(poly[i][0]), toY(poly[i][1]));
            }
            ctx.closePath();
            const isNarrow = corr.corridor_type === 'NARROW_CORRIDOR';
            const isBlocked = corr.blockage_state && corr.blockage_state !== 'CLEAR';
            ctx.fillStyle = isBlocked
              ? 'rgba(220, 38, 38, 0.14)'
              : isNarrow
                ? 'rgba(217, 119, 6, 0.13)'
                : 'rgba(16, 185, 129, 0.09)';
            ctx.strokeStyle = isBlocked
              ? 'rgba(220, 38, 38, 0.55)'
              : isNarrow
                ? 'rgba(217, 119, 6, 0.55)'
                : 'rgba(5, 150, 105, 0.38)';
            ctx.lineWidth = isNarrow || isBlocked ? 1.5 : 1.0;
            ctx.fill();
            ctx.stroke();

            // Corridor label & width
            const cx = poly.reduce((acc, p) => acc + p[0], 0) / poly.length;
            const cy = poly.reduce((acc, p) => acc + p[1], 0) / poly.length;
            ctx.fillStyle = isBlocked ? '#B91C1C' : isNarrow ? '#B45309' : '#047857';
            ctx.font = 'bold 8px monospace';
            ctx.textAlign = 'center';
            const tag = isBlocked
              ? `${corr.corridor_id} [${corr.blockage_state}]`
              : `${corr.corridor_id} (${corr.clear_width_m.toFixed(1)}m)`;
            ctx.fillText(tag, toX(cx), toY(cy));
          }

          // Holding area markers
          for (const hWp of corr.holding_areas || []) {
            const hv = verts[hWp];
            if (!hv) continue;
            ctx.beginPath();
            ctx.arc(toX(hv.x), toY(hv.y), clamp(0.28 * scale, 4, 8), 0, Math.PI * 2);
            ctx.fillStyle = 'rgba(37, 99, 235, 0.15)';
            ctx.fill();
            ctx.strokeStyle = '#2563EB';
            ctx.lineWidth = 1.2;
            ctx.stroke();
          }
        }

        // Directed dual-lane arrows from layout lanes
        for (const ln of layout.lanes || []) {
          const u = verts[ln.from];
          const v = verts[ln.to];
          if (!u || !v || ln.bidirectional) continue;
          const ux = toX(u.x);
          const uy = toY(u.y);
          const vx = toX(v.x);
          const vy = toY(v.y);
          const ang = Math.atan2(vy - uy, vx - ux);
          const mx = (ux + vx) / 2;
          const my = (uy + vy) / 2;
          ctx.beginPath();
          ctx.moveTo(ux, uy);
          ctx.lineTo(vx, vy);
          ctx.strokeStyle = ln.narrow_aisle ? 'rgba(217, 119, 6, 0.45)' : 'rgba(37, 99, 235, 0.28)';
          ctx.lineWidth = 1.1;
          ctx.stroke();
          // Arrowhead at midpoint
          ctx.beginPath();
          ctx.moveTo(mx + Math.cos(ang) * 4.5, my + Math.sin(ang) * 4.5);
          ctx.lineTo(mx + Math.cos(ang + 2.5) * 4.5, my + Math.sin(ang + 2.5) * 4.5);
          ctx.lineTo(mx + Math.cos(ang - 2.5) * 4.5, my + Math.sin(ang - 2.5) * 4.5);
          ctx.closePath();
          ctx.fillStyle = ln.narrow_aisle ? '#D97706' : '#2563EB';
          ctx.fill();
        }

        // Active RMF mutex lock badges
        const mxOwners = snap.traffic?.mutex_owners || {};
        for (const [mName, owner] of Object.entries(mxOwners)) {
          const stKey = mName.startsWith('station_') ? mName.slice(8) : mName.startsWith('large_narrow_') ? 'I_X1_NAR_EB' : '';
          const mv = stKey ? verts[stKey] : undefined;
          if (!mv) continue;
          ctx.fillStyle = 'rgba(15, 23, 42, 0.85)';
          ctx.font = 'bold 8px monospace';
          ctx.textAlign = 'center';
          ctx.fillText(`🔒 ${mName}:${owner}`, toX(mv.x), toY(mv.y) - 14);
        }

        // Station target docking orientation arrows (Phase 7.8.1 P0 — visible strictly in debug overlay)
        for (const st of layout.stations) {
          const sx0 = toX(st.x);
          const sy0 = toY(st.y);
          const arrowLen = clamp(0.65 * scale, 10, 20);
          const dxA = Math.cos(st.yaw) * arrowLen;
          const dyA = -Math.sin(st.yaw) * arrowLen;
          const sx1 = sx0 + dxA;
          const sy1 = sy0 + dyA;
          const angA = Math.atan2(dyA, dxA);
          ctx.beginPath();
          ctx.moveTo(sx0, sy0);
          ctx.lineTo(sx1, sy1);
          ctx.strokeStyle = '#0F172A';
          ctx.lineWidth = 1.6;
          ctx.stroke();
          ctx.beginPath();
          ctx.moveTo(sx1, sy1);
          ctx.lineTo(sx1 - Math.cos(angA - 0.45) * 5, sy1 - Math.sin(angA - 0.45) * 5);
          ctx.lineTo(sx1 - Math.cos(angA + 0.45) * 5, sy1 - Math.sin(angA + 0.45) * 5);
          ctx.closePath();
          ctx.fillStyle = '#0F172A';
          ctx.fill();
        }
        ctx.textAlign = 'left';
        ctx.restore();
      }

      const nextChargers: typeof renderedChargersRef.current = {};
      if (snap && snap.chargers) {
        const sz = clamp(0.85 * scale, 12, 28);
        for (const [cid, ch] of Object.entries(snap.chargers)) {
          const sx = toX(ch.x);
          const sy = toY(ch.y);
          nextChargers[cid] = { sx, sy, halfSz: sz / 2 };
          const vis = getChargerVisual(ch.status);
          ctx.fillStyle = vis.fill;
          ctx.strokeStyle = vis.border;
          ctx.lineWidth = ch.status === 'AVAILABLE' ? 1.8 : 2.5;
          ctx.fillRect(sx - sz / 2, sy - sz / 2, sz, sz);
          ctx.strokeRect(sx - sz / 2, sy - sz / 2, sz, sz);

          ctx.fillStyle = vis.iconColor;
          ctx.font = `bold ${clamp(Math.round(sz * 0.56), 9, 14)}px sans-serif`;
          ctx.textAlign = 'center';
          ctx.textBaseline = 'middle';
          ctx.fillText('⚡', sx, sy + 0.5);
          ctx.textBaseline = 'alphabetic';
        }
      }
      renderedChargersRef.current = nextChargers;

      // 2b. Safety-blocked zones & dynamically blocked corridors (faulted robot or LiDAR-detected barricade)
      if (snap) {
        for (const be of snap.traffic.blocked_edges || []) {
          if (!be.from_xy || !be.to_xy) continue;
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(toX(be.from_xy[0]), toY(be.from_xy[1]));
          ctx.lineTo(toX(be.to_xy[0]), toY(be.to_xy[1]));
          ctx.strokeStyle = 'rgba(220, 38, 38, 0.55)';
          ctx.lineWidth = 6;
          ctx.setLineDash([6, 6]);
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.restore();
        }
        for (const wpId of Object.keys(snap.traffic.blocked_zones || {})) {
          const v = verts[wpId];
          if (!v) continue;
          ctx.beginPath();
          ctx.arc(toX(v.x), toY(v.y), 0.55 * scale, 0, Math.PI * 2);
          ctx.fillStyle = 'rgba(220, 38, 38, 0.16)';
          ctx.fill();
          ctx.strokeStyle = '#DC2626';
          ctx.lineWidth = 2;
          ctx.stroke();
        }
      }

      // 3. Interpolate EVERY robot pose ONCE for this frame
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

      const isActivelyRouting = (rob: RobotTelemetry): boolean =>
        rob.state === 'NAVIGATING' ||
        rob.state === 'WAITING_TRAFFIC' ||
        rob.state === 'DOCKING' ||
        rob.state === 'ALIGNING' ||
        rob.state === 'UNDOCKING' ||
        Boolean(rob.is_vacating);

      // 4. Layer 1: Full Mission-Leg RMF Planned Route (dashed line -> exact mission destination!)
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

        // Phase 7.7 P0: Atomic mission-leg route with honest visual separation between
        // confirmed Open-RMF itinerary (crisp dash) vs unconfirmed graph preview suffix (subtle dot)!
        let rawMissionPts: Point2D[] = [];
        if (rob.mission_route && rob.mission_route.length >= 2) {
          rawMissionPts = rob.mission_route;
        } else if (rob.rmf_confirmed_route && rob.rmf_confirmed_route.length >= 2) {
          rawMissionPts = rob.rmf_confirmed_route;
        } else if (rob.graph_preview_route && rob.graph_preview_route.length >= 2) {
          rawMissionPts = rob.graph_preview_route;
        }
        if (rawMissionPts.length < 2) {
          tracker.clearKey(rmfKey);
          continue;
        }

        const destTag = rob.mission_destination || rob.destination_station || '';
        const legTag = rob.mission_leg_id || `${rob.current_task_id || (rob.is_vacating ? 'vacate' : 'nav')}:${destTag}`;
        const versionKey = `${legTag}:${rob.mission_route_seq ?? 0}`;
        const rem = tracker.computeRemainingPath(rmfKey, rawMissionPts, [pos.wx, pos.wy], versionKey);
        if (rem.points.length < 2) continue;

        const isFocused = !focusId || focusId === tr.robotId;
        const col = getRobotColor(tr.robotId);
        const routeSrc = rob.mission_route_source || 'none';

        ctx.save();
        ctx.lineCap = 'round';
        ctx.lineJoin = 'round';

        if (routeSrc === 'rmf_itinerary') {
          // 100% confirmed Open-RMF itinerary all the way to mission destination
          ctx.beginPath();
          ctx.moveTo(toX(rem.points[0][0]), toY(rem.points[0][1]));
          for (let i = 1; i < rem.points.length; i++) {
            ctx.lineTo(toX(rem.points[i][0]), toY(rem.points[i][1]));
          }
          ctx.strokeStyle = hexToRgba(col, isFocused ? 0.94 : 0.18);
          ctx.lineWidth = focusId === tr.robotId ? 3.2 : 2.4;
          ctx.setLineDash([10, 5]);
          ctx.stroke();
        } else if (routeSrc === 'rmf_itinerary_plus_graph' && rob.rmf_confirmed_route && rob.rmf_confirmed_route.length >= 2) {
          // Split honestly: draw RMF-confirmed prefix in crisp dash, unconfirmed graph suffix in lighter dot
          const confTail = rob.rmf_confirmed_route[rob.rmf_confirmed_route.length - 1];
          let splitIdx = 0;
          let bestTailD = Infinity;
          for (let i = 0; i < rem.points.length; i++) {
            const d = Math.hypot(rem.points[i][0] - confTail[0], rem.points[i][1] - confTail[1]);
            if (d < bestTailD) {
              bestTailD = d;
              splitIdx = i;
            }
          }
          if (splitIdx >= 1) {
            ctx.beginPath();
            ctx.moveTo(toX(rem.points[0][0]), toY(rem.points[0][1]));
            for (let i = 1; i <= splitIdx; i++) {
              ctx.lineTo(toX(rem.points[i][0]), toY(rem.points[i][1]));
            }
            ctx.strokeStyle = hexToRgba(col, isFocused ? 0.94 : 0.18);
            ctx.lineWidth = focusId === tr.robotId ? 3.2 : 2.4;
            ctx.setLineDash([10, 5]);
            ctx.stroke();
          }
          if (splitIdx < rem.points.length - 1) {
            ctx.beginPath();
            ctx.moveTo(toX(rem.points[splitIdx][0]), toY(rem.points[splitIdx][1]));
            for (let i = splitIdx + 1; i < rem.points.length; i++) {
              ctx.lineTo(toX(rem.points[i][0]), toY(rem.points[i][1]));
            }
            ctx.strokeStyle = hexToRgba(col, isFocused ? 0.48 : 0.12);
            ctx.lineWidth = focusId === tr.robotId ? 2.4 : 1.9;
            ctx.setLineDash([3, 5]);
            ctx.stroke();
          }
        } else {
          // Pure unconfirmed graph preview (awaiting Open-RMF itinerary publication)
          ctx.beginPath();
          ctx.moveTo(toX(rem.points[0][0]), toY(rem.points[0][1]));
          for (let i = 1; i < rem.points.length; i++) {
            ctx.lineTo(toX(rem.points[i][0]), toY(rem.points[i][1]));
          }
          ctx.strokeStyle = hexToRgba(col, isFocused ? 0.52 : 0.14);
          ctx.lineWidth = focusId === tr.robotId ? 2.5 : 2.0;
          ctx.setLineDash([3, 5]);
          ctx.stroke();
        }
        ctx.setLineDash([]);

        // Target marker strictly at TRUE mission-leg destination (NEVER at an intermediate partial waypoint!)
        const trueDestPt =
          rob.mission_destination_xy && rob.mission_destination_xy.length === 2
            ? rob.mission_destination_xy
            : rem.points[rem.points.length - 1];
        const ex = toX(trueDestPt[0]);
        const ey = toY(trueDestPt[1]);
        ctx.beginPath();
        ctx.arc(ex, ey, focusId === tr.robotId ? 7.5 : 5.6, 0, Math.PI * 2);
        ctx.fillStyle = hexToRgba(col, isFocused ? 0.14 : 0.05);
        ctx.fill();
        ctx.strokeStyle = hexToRgba(col, isFocused ? 0.95 : 0.25);
        ctx.lineWidth = 2.1;
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(ex, ey, 2.5, 0, Math.PI * 2);
        ctx.fillStyle = hexToRgba(col, isFocused ? 1.0 : 0.25);
        ctx.fill();
        ctx.restore();
      }

      // 5. Layer 2: Real Nav2 Global Path (solid line strictly from /<ns>/plan) + Target marker
      for (const tr of tracks) {
        const pos = interpMap[tr.robotId];
        const rob = tr.telemetry;
        const navKey = `${tr.robotId}:nav2`;

        if (!pos || !isActivelyRouting(rob)) {
          tracker.clearKey(navKey);
          continue;
        }
        if (!opts.showNav2Paths) continue;
        if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;

        const isFocused = !focusId || focusId === tr.robotId;
        const col = getRobotColor(tr.robotId);

        if (rob.nav2_path && rob.nav2_path.length >= 2) {
          const versionKey = `${rob.current_task_id || (rob.is_vacating ? 'vacate' : 'nav')}:${rob.nav2_path_seq ?? 0}`;
          const rem = tracker.computeRemainingPath(navKey, rob.nav2_path, [pos.wx, pos.wy], versionKey);
          if (rem.points.length >= 2) {
            ctx.save();
            ctx.beginPath();
            ctx.moveTo(toX(rem.points[0][0]), toY(rem.points[0][1]));
            for (let i = 1; i < rem.points.length; i++) {
              ctx.lineTo(toX(rem.points[i][0]), toY(rem.points[i][1]));
            }
            ctx.strokeStyle = hexToRgba(col, isFocused ? 0.95 : 0.18);
            ctx.lineWidth = focusId === tr.robotId ? 3.6 : 2.6;
            ctx.setLineDash([]);
            ctx.lineCap = 'round';
            ctx.lineJoin = 'round';
            ctx.stroke();
            ctx.restore();
          }
        }

        // Draw target marker at mission destination (when RMF Planned layer is not already drawing it)
        const destPt =
          rob.mission_destination_xy && rob.mission_destination_xy.length === 2
            ? rob.mission_destination_xy
            : rob.target_xy && rob.target_xy.length === 2
              ? rob.target_xy
              : null;
        if (!opts.showRmfRoutes && destPt) {
          const ex = toX(destPt[0]);
          const ey = toY(destPt[1]);
          ctx.save();
          ctx.beginPath();
          ctx.arc(ex, ey, focusId === tr.robotId ? 7.5 : 5.6, 0, Math.PI * 2);
          ctx.fillStyle = hexToRgba(col, isFocused ? 0.14 : 0.05);
          ctx.fill();
          ctx.strokeStyle = hexToRgba(col, isFocused ? 0.95 : 0.25);
          ctx.lineWidth = 2.0;
          ctx.stroke();
          ctx.beginPath();
          ctx.arc(ex, ey, 2.4, 0, Math.PI * 2);
          ctx.fillStyle = hexToRgba(col, isFocused ? 1.0 : 0.25);
          ctx.fill();
          ctx.restore();
        }
      }

      // 5b. Optional MPPI Local Trajectory (real /<ns>/optimal_trajectory, OFF by default for clean map)
      if (opts.showLocalTraj) {
        for (const tr of tracks) {
          const pos = interpMap[tr.robotId];
          const rob = tr.telemetry;
          if (!pos || !isActivelyRouting(rob) || !rob.nav2_local_path || rob.nav2_local_path.length < 2) continue;
          if (opts.selectedOnly && opts.selectedRobotId && tr.robotId !== opts.selectedRobotId) continue;

          const isFocused = !focusId || focusId === tr.robotId;
          ctx.save();
          ctx.beginPath();
          ctx.moveTo(toX(rob.nav2_local_path[0][0]), toY(rob.nav2_local_path[0][1]));
          for (let i = 1; i < rob.nav2_local_path.length; i++) {
            ctx.lineTo(toX(rob.nav2_local_path[i][0]), toY(rob.nav2_local_path[i][1]));
          }
          ctx.strokeStyle = isFocused ? 'rgba(234, 88, 12, 0.92)' : 'rgba(234, 88, 12, 0.22)';
          ctx.lineWidth = focusId === tr.robotId ? 3.0 : 2.2;
          ctx.setLineDash([4, 4]);
          ctx.lineCap = 'round';
          ctx.lineJoin = 'round';
          ctx.stroke();
          ctx.setLineDash([]);
          ctx.restore();
        }
      }

      // 6. Robots drawn at the EXACT same rendered pose used for remaining-path projection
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
          ctx.fillStyle = hexToRgba(idColor, 0.16);
          ctx.fill();
          ctx.strokeStyle = '#0F172A';
          ctx.lineWidth = isSelected ? 2.2 : 1.4;
          ctx.stroke();
        }

        // Separate operational state ring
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
        ctx.strokeStyle = LIGHT_THEME_CANVAS.robotStroke;
        ctx.lineWidth = 1.6;
        ctx.stroke();

        // Direction nose chevron
        ctx.beginPath();
        ctx.moveTo(bodyL / 2 - 2, 0);
        ctx.lineTo(bodyL / 2 - 7, -4);
        ctx.lineTo(bodyL / 2 - 7, 4);
        ctx.closePath();
        ctx.fillStyle = '#FFFFFF';
        ctx.fill();

        // Payload parcel badge on deck
        if (rob.has_payload) {
          const ps = Math.max(6, bodyW * 0.42);
          ctx.fillStyle = '#F59E0B';
          ctx.strokeStyle = '#78350F';
          ctx.lineWidth = 1;
          ctx.fillRect(-ps / 2 - 2, -ps / 2, ps, ps);
          ctx.strokeRect(-ps / 2 - 2, -ps / 2, ps, ps);
        }
        ctx.restore();

        // State micro-badge
        const bx = pos.sx + radiusPx * 0.85;
        const by = pos.sy - radiusPx * 0.85;
        ctx.beginPath();
        ctx.arc(bx, by, 6.2, 0, Math.PI * 2);
        ctx.fillStyle = LIGHT_THEME_CANVAS.badgeBg;
        ctx.fill();
        ctx.strokeStyle = stateVis.ringColor;
        ctx.lineWidth = 1.6;
        ctx.stroke();
        ctx.fillStyle = stateVis.ringColor;
        ctx.font = 'bold 8px sans-serif';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'middle';
        ctx.fillText(stateVis.shortIcon, bx, by + 0.5);

        // Crisp light-theme Robot ID pill
        const label = rob.robot_id;
        ctx.font = 'bold 9.5px monospace';
        const tw = ctx.measureText(label).width;
        const lx = pos.sx - tw / 2 - 4;
        const ly = pos.sy + radiusPx + 5;
        ctx.fillStyle = LIGHT_THEME_CANVAS.robotLabelBg;
        ctx.beginPath();
        ctx.roundRect(lx, ly, tw + 8, 13.5, 3);
        ctx.fill();
        ctx.strokeStyle = hexToRgba(idColor, 0.85);
        ctx.lineWidth = 1.2;
        ctx.stroke();
        ctx.fillStyle = LIGHT_THEME_CANVAS.robotLabelText;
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

  // Native non-passive wheel listener on the map canvas (Phase 7.6 P0):
  // prevents page scrolling & scroll chaining while cursor is over Live Map,
  // supports smooth mouse wheel & trackpad zoom anchored at the cursor position.
  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas) return;
    const onNativeWheel = (e: WheelEvent) => {
      e.preventDefault();
      e.stopPropagation();
      const rect = canvas.getBoundingClientRect();
      if (rect.width <= 0 || rect.height <= 0) return;

      const cx = (e.clientX - rect.left) * (widthPx / rect.width);
      const cy = (e.clientY - rect.top) * (heightPx / rect.height);

      // Normalize wheel delta across mouse notches (deltaMode 0/1) and trackpad gestures
      let deltaPx = e.deltaY;
      if (e.deltaMode === 1) deltaPx *= 28;
      else if (e.deltaMode === 2) deltaPx *= 120;
      const clampedDelta = clamp(deltaPx, -140, 140);
      const factor = Math.exp(-clampedDelta * 0.0018);

      setView((prev) => {
        const nextZoom = clamp(Number((prev.zoom * factor).toFixed(3)), 0.7, 3.5);
        if (Math.abs(nextZoom - prev.zoom) < 1e-4) return prev;
        const proj1 = getProjection(prev);
        const offsetX1 = (widthPx - proj1.whW * proj1.scale) / 2 + prev.panX;
        const offsetY1 = (heightPx - proj1.whH * proj1.scale) / 2 + prev.panY;
        const wx = (cx - offsetX1) / proj1.scale;
        const wy = proj1.whH - (cy - offsetY1) / proj1.scale;

        const scale2 = proj1.baseScale * nextZoom;
        const panX2 = cx - (widthPx - proj1.whW * scale2) / 2 - wx * scale2;
        const panY2 = cy - (heightPx - proj1.whH * scale2) / 2 - (proj1.whH - wy) * scale2;
        return { zoom: nextZoom, panX: panX2, panY: panY2 };
      });
    };

    canvas.addEventListener('wheel', onNativeWheel, { passive: false });
    return () => {
      canvas.removeEventListener('wheel', onNativeWheel);
    };
  }, [getProjection, widthPx, heightPx]);

  const handleFitMap = () => setView({ zoom: 1, panX: 0, panY: 0 });

  return (
    <div className="space-y-2.5">
      {/* Minimalist Operational Map Controls (Light Theme) */}
      <div className="flex flex-wrap items-center justify-between gap-2 text-[11px]">
        <div className="flex flex-wrap items-center gap-1.5">
          <ToggleBtn
            active={showNav2Paths}
            onClick={() => setShowNav2Paths((v) => !v)}
            icon={<GitBranch className="w-3.5 h-3.5" />}
            label="Global Path"
            title="Show/hide real Nav2 Global Path from each robot's planner (solid)"
          />
          <ToggleBtn
            active={showLocalTraj}
            onClick={() => setShowLocalTraj((v) => !v)}
            icon={<Route className="w-3.5 h-3.5" />}
            label="Local Trajectory"
            title="Optional MPPI local avoidance trajectory debug overlay (OFF by default)"
          />
          {rmfEnabled && (
            <ToggleBtn
              active={showRmfRoutes}
              onClick={() => setShowRmfRoutes((v) => !v)}
              icon={<Route className="w-3.5 h-3.5" />}
              label="RMF Planned"
              title="Legacy Open-RMF mission-leg route overlay (dashed)"
            />
          )}
          {!compact && (
            <ToggleBtn
              active={selectedOnly}
              onClick={() => setSelectedOnly((v) => !v)}
              disabled={!selectedRobotId}
              icon={<Eye className="w-3.5 h-3.5" />}
              label="Selected Only"
              title="Isolate only the selected robot and its active path"
            />
          )}
          {!compact && rmfEnabled && (
            <ToggleBtn
              active={showCorridorDebug}
              onClick={() => setShowCorridorDebug((v) => !v)}
              icon={<Layers className="w-3.5 h-3.5" />}
              label="Corridors"
              title="Legacy corridor debug overlay (OFF by default)"
            />
          )}
        </div>

        <div className="flex items-center gap-1.5">
          <span
            className="px-2 py-1 rounded-md bg-slate-50 border border-slate-200 font-mono text-[10px] text-slate-600"
            title="Live Canvas FPS & WebSocket telemetry update rate"
          >
            <span className={hudFps >= 45 ? 'text-emerald-600 font-semibold' : hudFps >= 28 ? 'text-amber-600 font-semibold' : 'text-slate-600'}>
              {hudFps} FPS
            </span>
            <span className="text-slate-300 mx-1">·</span>
            <span className="text-blue-600 font-medium">{hudHz.toFixed(1)} Hz</span>
          </span>
          <button
            type="button"
            onClick={() => setView((v) => ({ ...v, zoom: clamp(v.zoom * 1.2, 0.7, 3.5) }))}
            title="Zoom in"
            className="p-1.5 rounded-md border border-slate-200 bg-white hover:bg-slate-50 text-slate-700 shadow-sm"
          >
            <ZoomIn className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={() => setView((v) => ({ ...v, zoom: clamp(v.zoom / 1.2, 0.7, 3.5) }))}
            title="Zoom out"
            className="p-1.5 rounded-md border border-slate-200 bg-white hover:bg-slate-50 text-slate-700 shadow-sm"
          >
            <ZoomOut className="w-3.5 h-3.5" />
          </button>
          <button
            type="button"
            onClick={handleFitMap}
            title="Reset zoom & pan to fit warehouse"
            className="px-2 py-1 rounded-md border border-slate-200 bg-white hover:bg-slate-50 text-slate-700 shadow-sm flex items-center gap-1"
          >
            <Maximize2 className="w-3 h-3" />
            <span>Fit</span>
          </button>
        </div>
      </div>

      {/* Canvas Container + Light Theme Tooltips (overscroll-contain prevents scroll chaining) */}
      <div ref={containerRef} className="relative select-none overscroll-contain" style={{ overscrollBehavior: 'contain' }}>
        <canvas
          ref={canvasRef}
          style={{ aspectRatio: `${widthPx} / ${heightPx}`, touchAction: 'none' }}
          onMouseDown={handleMouseDown}
          onMouseMove={handleMouseMove}
          onMouseUp={handleMouseUp}
          onMouseLeave={() => {
            dragRef.current.active = false;
            optionsRef.current.hoveredRobotId = null;
            setHoverInfo(null);
            setChargerHover(null);
          }}
          className="w-full h-auto block rounded-lg border border-slate-200 bg-slate-100 cursor-grab active:cursor-grabbing"
        />

        {/* Compact Path + Station Legend */}
        <div className="pointer-events-none absolute top-2.5 left-2.5 flex flex-wrap items-center gap-3 px-2.5 py-1 rounded-md bg-white/95 border border-slate-200 text-[10px] text-slate-700 shadow-sm">
          {rmfEnabled && (
            <>
              <span className="flex items-center gap-1.5 font-medium">
                <span className="inline-block w-4 border-t-2 border-dashed border-blue-600" /> RMF Confirmed
              </span>
              <span className="flex items-center gap-1.5 font-medium text-slate-500">
                <span className="inline-block w-4 border-t-2 border-dotted border-blue-400" /> Preview
              </span>
            </>
          )}
          <span className="flex items-center gap-1.5 font-medium">
            <span className="inline-block w-4 border-t-2 border-solid border-blue-600" /> Global Path
          </span>
          {showLocalTraj && (
            <span className="flex items-center gap-1.5 font-medium text-orange-700">
              <span className="inline-block w-4 border-t-2 border-dashed border-orange-600" /> MPPI Local
            </span>
          )}
          <span className="flex items-center gap-1 font-medium">
            <Crosshair className="w-3 h-3 text-blue-600" /> Target
          </span>
          <span className="text-slate-300">|</span>
          <span className="flex items-center gap-1"><span className="w-2.5 h-2.5 rounded-sm bg-blue-600/20 border border-blue-600 inline-block" /> Inbound</span>
          <span className="flex items-center gap-1"><span className="w-2.5 h-2.5 rounded-sm bg-green-600/20 border border-green-600 inline-block" /> Sorting</span>
          <span className="flex items-center gap-1"><span className="w-2.5 h-2.5 rounded-sm bg-amber-100 border border-amber-600 inline-block" /> ⚡ Charger</span>
          <span className="flex items-center gap-1"><span className="w-2.5 h-2.5 rounded-sm bg-slate-200 border border-slate-500 inline-block" /> Wait</span>
        </div>

        {/* Robot Hover Tooltip */}
        {hoverInfo && (
          <div
            className="pointer-events-none absolute z-20 w-68 rounded-lg bg-white/98 border border-slate-200 p-2.5 text-[11px] shadow-lg"
            style={{
              left: Math.min(hoverInfo.screenX + 14, (containerRef.current?.clientWidth ?? 600) - 275),
              top: Math.max(8, hoverInfo.screenY - 12),
            }}
          >
            <div className="flex items-center justify-between mb-1">
              <span className="flex items-center gap-1.5 font-mono font-bold text-slate-900">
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
            <div className="space-y-0.5 text-slate-600 font-mono text-[10px]">
              <div>Pose: ({hoverInfo.robot.x.toFixed(2)}, {hoverInfo.robot.y.toFixed(2)}) · {(hoverInfo.robot.yaw * 57.3).toFixed(0)}°</div>
              <div>Vel: {hoverInfo.robot.linear_vel.toFixed(2)} m/s · Bat: {hoverInfo.robot.battery_pct.toFixed(1)}%</div>
              <div>Task: {hoverInfo.robot.current_task_id || (hoverInfo.robot.is_vacating ? 'Vacating → WAIT' : 'None')}</div>
              <div>Dest: {hoverInfo.robot.mission_destination || hoverInfo.robot.destination_station || '—'}</div>
              {rmfEnabled && hoverInfo.robot.mission_route_source && hoverInfo.robot.mission_route_source !== 'none' && (
                <div className="text-blue-700">Route: {formatRouteSource(hoverInfo.robot.mission_route_source)}</div>
              )}
              {hoverInfo.robot.docking_state && hoverInfo.robot.docking_state !== 'IDLE' && (
                <div className="text-sky-700 font-semibold">
                  Dock: {hoverInfo.robot.docking_state}
                  {hoverInfo.robot.docking_pos_err_m != null && hoverInfo.robot.docking_yaw_err_deg != null
                    ? ` (Δp=${hoverInfo.robot.docking_pos_err_m.toFixed(3)}m, Δψ=${hoverInfo.robot.docking_yaw_err_deg.toFixed(1)}°)`
                    : ''}
                </div>
              )}
              {rmfEnabled && hoverInfo.robot.negotiation_state && hoverInfo.robot.negotiation_state !== 'NONE' && (
                <div className="text-orange-700 font-semibold">Traffic: {hoverInfo.robot.negotiation_state}</div>
              )}
              {(hoverInfo.robot.blocking_resource || hoverInfo.robot.blocking_robot) && (
                <div className="text-red-700">
                  Blocker: {hoverInfo.robot.blocking_resource || ''}{hoverInfo.robot.blocking_robot ? ` (${hoverInfo.robot.blocking_robot})` : ''}
                </div>
              )}
              {(hoverInfo.robot.replan_count ?? 0) > 0 && (
                <div className="text-slate-500">
                  Replans: {hoverInfo.robot.replan_count} {hoverInfo.robot.last_replan_reason ? `(${hoverInfo.robot.last_replan_reason})` : ''}
                </div>
              )}
              {hoverInfo.robot.idle_reason && (
                <div className="pt-1 text-amber-700 font-semibold">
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
            className="pointer-events-none absolute z-20 w-60 rounded-lg bg-white/98 border border-slate-200 p-2.5 text-[11px] shadow-lg"
            style={{
              left: Math.min(chargerHover.screenX + 14, (containerRef.current?.clientWidth ?? 600) - 252),
              top: Math.max(8, chargerHover.screenY - 12),
            }}
          >
            <div className="flex items-center justify-between mb-1">
              <span className="font-mono font-bold text-slate-900">⚡ {chargerHover.chargerId}</span>
              <span className={`px-1.5 py-0.5 rounded text-[9px] font-semibold border ${getChargerVisual(chargerHover.info.status).badgeClass}`}>
                {chargerHover.info.status}
              </span>
            </div>
            <div className="space-y-0.5 text-slate-600 font-mono text-[10px]">
              <div>Reserved by: <span className="text-slate-900">{chargerHover.info.reserved_by || 'None'}</span></div>
              <div>Occupied by: <span className="text-slate-900">{chargerHover.info.occupied_by || 'Empty'}</span></div>
              {chargerHover.info.mission_id && <div>Mission: {chargerHover.info.mission_id}</div>}
              {chargerHover.info.blocked_reason && (
                <div className="text-red-600 pt-0.5">{chargerHover.info.blocked_reason}</div>
              )}
            </div>
          </div>
        )}
      </div>

      {/* Interactive Robot Identity Legend (Light Theme) */}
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
                    ? 'bg-blue-50 border-blue-600 text-slate-900 shadow-sm font-semibold'
                    : selectedRobotId
                      ? 'bg-slate-50 border-slate-200 text-slate-500 opacity-70 hover:opacity-100'
                      : 'bg-white border-slate-200 text-slate-800 hover:border-slate-400'
                }`}
                title={`${r.robot_id}: ${r.state}${r.idle_reason ? ` — ${r.idle_reason}` : ''} (${r.battery_pct.toFixed(0)}%)`}
              >
                <span className="w-2.5 h-2.5 rounded-full shrink-0" style={{ backgroundColor: idCol }} />
                <span className="font-mono font-semibold">{r.robot_id}</span>
                <span className="text-[10px]" style={{ color: sv.ringColor }} title={sv.label}>
                  {sv.shortIcon}
                </span>
                <span className="text-[10px] text-slate-500 font-mono">{Math.round(r.battery_pct)}%</span>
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
              className="px-2 py-1 rounded-md border border-slate-200 bg-slate-100 text-[10px] text-slate-700 hover:bg-slate-200"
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
      className={`px-2.5 py-1 rounded-md border flex items-center gap-1 transition disabled:opacity-40 ${
        active
          ? 'bg-blue-600 border-blue-600 text-white font-semibold shadow-sm'
          : 'bg-white border-slate-200 text-slate-600 hover:bg-slate-50 hover:text-slate-900'
      }`}
    >
      {icon}
      <span>{label}</span>
    </button>
  );
}
