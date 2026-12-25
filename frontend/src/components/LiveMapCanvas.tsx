import React, { useEffect, useRef } from 'react';
import type { FleetSnapshot, WarehouseLayout } from '../types';

interface Props {
  layout: WarehouseLayout | null;
  snapshot: FleetSnapshot | null;
  selectedRobotId: string | null;
  onSelectRobot: (id: string) => void;
  compact?: boolean;
}

const STATE_COLORS: Record<string, string> = {
  IDLE: '#38bdf8',
  NAVIGATING: '#22c55e',
  PICKING_UP: '#a855f7',
  DROPPING_OFF: '#ec4899',
  CHARGING: '#facc15',
  WAITING_TRAFFIC: '#f97316',
  SAFE_STOP: '#ef4444',
  FAULT: '#dc2626',
};

const STATION_COLORS: Record<string, string> = {
  inbound: '#0ea5e9',
  sorting: '#10b981',
  charger: '#eab308',
  waiting: '#64748b',
};

export const LiveMapCanvas: React.FC<Props> = ({
  layout,
  snapshot,
  selectedRobotId,
  onSelectRobot,
  compact = false,
}) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const widthPx = compact ? 640 : 960;
  const heightPx = compact ? 480 : 720;

  useEffect(() => {
    const canvas = canvasRef.current;
    if (!canvas || !layout) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const pad = 28;
    const whW = layout.warehouse.width;
    const whH = layout.warehouse.height;
    const scale = Math.min((widthPx - 2 * pad) / whW, (heightPx - 2 * pad) / whH);

    const toX = (wx: number) => pad + wx * scale;
    const toY = (wy: number) => heightPx - pad - wy * scale;

    // Background
    ctx.fillStyle = '#0f172a';
    ctx.fillRect(0, 0, widthPx, heightPx);

    // Warehouse floor
    ctx.fillStyle = '#1e293b';
    ctx.fillRect(toX(0), toY(whH), whW * scale, whH * scale);

    // 1m grid lines
    ctx.strokeStyle = 'rgba(148, 163, 184, 0.10)';
    ctx.lineWidth = 1;
    for (let x = 0; x <= whW; x += 1) {
      ctx.beginPath();
      ctx.moveTo(toX(x), toY(0));
      ctx.lineTo(toX(x), toY(whH));
      ctx.stroke();
    }
    for (let y = 0; y <= whH; y += 1) {
      ctx.beginPath();
      ctx.moveTo(toX(0), toY(y));
      ctx.lineTo(toX(whW), toY(y));
      ctx.stroke();
    }

    // Build vertex lookup
    const verts: Record<string, { x: number; y: number }> = {};
    for (const st of layout.stations) verts[st.id] = { x: st.x, y: st.y };
    for (const wp of layout.waypoints) verts[wp.id] = { x: wp.x, y: wp.y };

    // Navigation graph lanes
    for (const lane of layout.lanes) {
      const a = verts[lane.from];
      const b = verts[lane.to];
      if (!a || !b) continue;
      ctx.beginPath();
      ctx.moveTo(toX(a.x), toY(a.y));
      ctx.lineTo(toX(b.x), toY(b.y));
      if (lane.narrow_aisle) {
        const mutexOwner = lane.mutex_group ? snapshot?.traffic.mutex_owners[lane.mutex_group] : undefined;
        ctx.strokeStyle = mutexOwner ? '#f97316' : 'rgba(251, 146, 60, 0.45)';
        ctx.lineWidth = mutexOwner ? 4 : 2.5;
        ctx.setLineDash([6, 4]);
      } else {
        ctx.strokeStyle = 'rgba(100, 116, 139, 0.42)';
        ctx.lineWidth = 1.6;
        ctx.setLineDash([]);
      }
      ctx.stroke();
    }
    ctx.setLineDash([]);

    // Storage racks
    for (const r of layout.racks) {
      ctx.fillStyle = '#334155';
      ctx.strokeStyle = '#64748b';
      ctx.lineWidth = 1.5;
      const rx = toX(r.x_min);
      const ry = toY(r.y_max);
      const rw = (r.x_max - r.x_min) * scale;
      const rh = (r.y_max - r.y_min) * scale;
      ctx.fillRect(rx, ry, rw, rh);
      ctx.strokeRect(rx, ry, rw, rh);
      ctx.fillStyle = '#94a3b8';
      ctx.font = '10px monospace';
      ctx.fillText(r.id.toUpperCase(), rx + 6, ry + 15);
    }

    // Static obstacles
    for (const obs of layout.static_obstacles || []) {
      const ox = toX(obs.x - obs.size_x / 2);
      const oy = toY(obs.y + obs.size_y / 2);
      ctx.fillStyle = '#d97706';
      ctx.fillRect(ox, oy, obs.size_x * scale, obs.size_y * scale);
    }

    // Dynamic obstacle patrol paths
    for (const dyn of layout.dynamic_obstacles || []) {
      ctx.beginPath();
      ctx.moveTo(toX(dyn.start_x), toY(dyn.start_y));
      ctx.lineTo(toX(dyn.end_x), toY(dyn.end_y));
      ctx.strokeStyle = 'rgba(239, 68, 68, 0.55)';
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
      ctx.fillStyle = col + '33';
      ctx.strokeStyle = col;
      ctx.lineWidth = 1.8;
      const sz = 0.72 * scale;
      ctx.fillRect(cx - sz / 2, cy - sz / 2, sz, sz);
      ctx.strokeRect(cx - sz / 2, cy - sz / 2, sz, sz);
      if (!compact) {
        ctx.fillStyle = '#e2e8f0';
        ctx.font = '9px monospace';
        ctx.textAlign = 'center';
        ctx.fillText(st.id, cx, cy - sz / 2 - 4);
      }
    }
    ctx.textAlign = 'left';

    // Blocked zones from traffic coordinator
    if (snapshot) {
      for (const wpId of Object.keys(snapshot.traffic.blocked_zones || {})) {
        const v = verts[wpId];
        if (!v) continue;
        ctx.beginPath();
        ctx.arc(toX(v.x), toY(v.y), 0.55 * scale, 0, Math.PI * 2);
        ctx.fillStyle = 'rgba(239, 68, 68, 0.25)';
        ctx.fill();
        ctx.strokeStyle = '#ef4444';
        ctx.lineWidth = 2;
        ctx.stroke();
      }

      // Active conflict halos
      for (const c of snapshot.traffic.active_conflicts || []) {
        const v = verts[c.location];
        if (!v) continue;
        ctx.beginPath();
        ctx.arc(toX(v.x), toY(v.y), 0.45 * scale, 0, Math.PI * 2);
        ctx.strokeStyle = '#f97316';
        ctx.lineWidth = 2;
        ctx.stroke();
      }

      // Draw robot active routes first
      const robots = Object.values(snapshot.robots || {});
      for (const rob of robots) {
        if (rob.route_waypoints && rob.route_waypoints.length > 0) {
          ctx.beginPath();
          ctx.moveTo(toX(rob.x), toY(rob.y));
          for (const wpId of rob.route_waypoints) {
            const v = verts[wpId];
            if (v) ctx.lineTo(toX(v.x), toY(v.y));
          }
          ctx.strokeStyle = STATE_COLORS[rob.state] || '#38bdf8';
          ctx.lineWidth = rob.robot_id === selectedRobotId ? 3.5 : 2;
          ctx.stroke();

          // Destination ring
          const dest = verts[rob.destination_station];
          if (dest) {
            ctx.beginPath();
            ctx.arc(toX(dest.x), toY(dest.y), 6, 0, Math.PI * 2);
            ctx.strokeStyle = '#f8fafc';
            ctx.lineWidth = 2;
            ctx.stroke();
          }
        }
      }

      // Draw robots
      for (const rob of robots) {
        const rx = toX(rob.x);
        const ry = toY(rob.y);
        const radius = Math.max(9, 0.28 * scale);
        const color = STATE_COLORS[rob.state] || '#38bdf8';

        // Selection ring
        if (rob.robot_id === selectedRobotId) {
          ctx.beginPath();
          ctx.arc(rx, ry, radius + 5, 0, Math.PI * 2);
          ctx.strokeStyle = '#ffffff';
          ctx.lineWidth = 2;
          ctx.stroke();
        }

        // Body circle
        ctx.beginPath();
        ctx.arc(rx, ry, radius, 0, Math.PI * 2);
        ctx.fillStyle = color;
        ctx.fill();
        ctx.strokeStyle = '#0f172a';
        ctx.lineWidth = 2;
        ctx.stroke();

        // Heading vector
        ctx.beginPath();
        ctx.moveTo(rx, ry);
        ctx.lineTo(rx + Math.cos(rob.yaw) * (radius + 6), ry - Math.sin(rob.yaw) * (radius + 6));
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 2.2;
        ctx.stroke();

        // Payload parcel badge
        if (rob.has_payload) {
          ctx.fillStyle = '#fbbf24';
          ctx.fillRect(rx - 4, ry - 4, 8, 8);
        }

        // Robot ID label
        ctx.fillStyle = '#f8fafc';
        ctx.font = 'bold 10px monospace';
        ctx.textAlign = 'center';
        ctx.fillText(rob.robot_id, rx, ry + radius + 12);
      }
      ctx.textAlign = 'left';
    }

    // Outer warehouse border
    ctx.strokeStyle = '#94a3b8';
    ctx.lineWidth = 3;
    ctx.strokeRect(toX(0), toY(whH), whW * scale, whH * scale);
  }, [layout, snapshot, selectedRobotId, compact, widthPx, heightPx]);

  const handleClick = (e: React.MouseEvent<HTMLCanvasElement>) => {
    if (!canvasRef.current || !layout || !snapshot) return;
    const rect = canvasRef.current.getBoundingClientRect();
    const cx = ((e.clientX - rect.left) / rect.width) * widthPx;
    const cy = ((e.clientY - rect.top) / rect.height) * heightPx;
    const pad = 28;
    const scale = Math.min((widthPx - 2 * pad) / layout.warehouse.width, (heightPx - 2 * pad) / layout.warehouse.height);
    const toX = (wx: number) => pad + wx * scale;
    const toY = (wy: number) => heightPx - pad - wy * scale;

    for (const rob of Object.values(snapshot.robots || {})) {
      if (Math.hypot(toX(rob.x) - cx, toY(rob.y) - cy) <= 22) {
        onSelectRobot(rob.robot_id);
        return;
      }
    }
  };

  return (
    <canvas
      ref={canvasRef}
      width={widthPx}
      height={heightPx}
      onClick={handleClick}
      className="w-full h-auto rounded-lg border border-slate-800 bg-slate-950 cursor-pointer"
    />
  );
};
