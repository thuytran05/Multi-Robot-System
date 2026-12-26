import { useCallback, useEffect, useRef, useState } from 'react';
import { api } from '../api';
import type { FleetSnapshot, RobotTelemetry, WarehouseLayout } from '../types';

export interface RobotPoseSample {
  x: number;
  y: number;
  yaw: number;
  rxTime: number; // performance.now() ms
}

export interface RobotLiveTrack {
  robotId: string;
  prev: RobotPoseSample;
  curr: RobotPoseSample;
  dtMs: number;
  telemetry: RobotTelemetry;
  /** Bounded ring buffer of actual traveled world coordinates [x, y] */
  trail: Array<[number, number]>;
}

export interface LiveTelemetryStore {
  snapshot: FleetSnapshot | null;
  tracks: Record<string, RobotLiveTrack>;
  telemetryHz: number;
  lastRxMs: number;
  wsMsgCount: number;
  avgPayloadBytes: number;
}

const MAX_TRAIL_POINTS = 320;
const MIN_TRAIL_STEP_M = 0.08;
const TELEPORT_RESET_M = 2.5;
const UI_STATE_THROTTLE_MS = 280; // ~3.5 Hz React UI table/KPI updates; Canvas runs independently at 60 FPS!

export function useFleetStream() {
  const [layout, setLayout] = useState<WarehouseLayout | null>(null);
  const [snapshot, setSnapshot] = useState<FleetSnapshot | null>(null);
  const [wsConnected, setWsConnected] = useState(false);

  const telemetryRef = useRef<LiveTelemetryStore>({
    snapshot: null,
    tracks: {},
    telemetryHz: 0,
    lastRxMs: 0,
    wsMsgCount: 0,
    avgPayloadBytes: 0,
  });

  const lastUiCommitRef = useRef<number>(0);
  const rxTimestampsRef = useRef<number[]>([]);
  const layoutNameRef = useRef<string>('');

  const ingestSnapshot = useCallback((data: FleetSnapshot, payloadBytes = 0) => {
    const now = performance.now();
    const store = telemetryRef.current;
    store.snapshot = data;
    store.lastRxMs = now;
    store.wsMsgCount += 1;
    if (payloadBytes > 0) {
      store.avgPayloadBytes =
        store.avgPayloadBytes === 0
          ? payloadBytes
          : store.avgPayloadBytes * 0.85 + payloadBytes * 0.15;
    }

    // Compute rolling WebSocket telemetry Hz over last 2 seconds
    const tsList = rxTimestampsRef.current;
    tsList.push(now);
    while (tsList.length > 0 && now - tsList[0] > 2000) {
      tsList.shift();
    }
    if (tsList.length >= 2) {
      const spanS = (tsList[tsList.length - 1] - tsList[0]) / 1000;
      store.telemetryHz = spanS > 0.05 ? Number(((tsList.length - 1) / spanS).toFixed(1)) : 0;
    }

    // Update per-robot interpolation state & actual traveled trajectory ring buffer
    const robots = data.robots || {};
    const activeIds = new Set(Object.keys(robots));
    for (const oldId of Object.keys(store.tracks)) {
      if (!activeIds.has(oldId)) delete store.tracks[oldId];
    }

    for (const [rid, rob] of Object.entries(robots)) {
      const existing = store.tracks[rid];
      const sample: RobotPoseSample = {
        x: rob.x,
        y: rob.y,
        yaw: rob.yaw,
        rxTime: now,
      };
      if (!existing) {
        store.tracks[rid] = {
          robotId: rid,
          prev: sample,
          curr: sample,
          dtMs: 120,
          telemetry: rob,
          trail: [[rob.x, rob.y]],
        };
      } else {
        const moved = Math.hypot(rob.x - existing.curr.x, rob.y - existing.curr.y);
        const yawDiff = Math.abs(rob.yaw - existing.curr.yaw);

        // Only advance interpolation endpoints when pose/yaw actually updated (or after stale interval)
        if (moved > 0.001 || yawDiff > 0.002 || now - existing.curr.rxTime > 180) {
          const dt = Math.min(350, Math.max(60, now - existing.curr.rxTime));
          existing.prev = existing.curr;
          existing.curr = sample;
          existing.dtMs = dt;
        }
        existing.telemetry = rob;

        // Ring buffer for actual traveled trajectory (reset cleanly on teleport/respawn)
        if (moved > TELEPORT_RESET_M) {
          existing.trail = [[rob.x, rob.y]];
        } else {
          const lastPt = existing.trail[existing.trail.length - 1];
          if (!lastPt || Math.hypot(rob.x - lastPt[0], rob.y - lastPt[1]) >= MIN_TRAIL_STEP_M) {
            existing.trail.push([rob.x, rob.y]);
            if (existing.trail.length > MAX_TRAIL_POINTS) {
              existing.trail.shift();
            }
          }
        }
      }
    }

    // Refresh layout if backend switched warehouse map
    if (data.warehouse_layout && data.warehouse_layout !== layoutNameRef.current) {
      layoutNameRef.current = data.warehouse_layout;
      api.getLayout().then(setLayout).catch(() => {});
    }

    // Throttle React state updates to ~3.5 Hz so heavy tables don't cause 10 Hz DOM thrashing
    if (now - lastUiCommitRef.current >= UI_STATE_THROTTLE_MS) {
      lastUiCommitRef.current = now;
      setSnapshot(data);
    }
  }, []);

  const clearTrails = useCallback(() => {
    const tracks = telemetryRef.current.tracks;
    for (const tr of Object.values(tracks)) {
      tr.trail = [[tr.curr.x, tr.curr.y]];
    }
  }, []);

  useEffect(() => {
    api.getLayout().then(setLayout).catch(() => {});
    api.getFleet().then((s) => {
      ingestSnapshot(s);
      setSnapshot(s);
    }).catch(() => {});

    let ws: WebSocket | null = null;
    let closed = false;
    let reconnectTimer: number | null = null;

    const connect = () => {
      const proto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
      ws = new WebSocket(`${proto}//${window.location.host}/ws`);
      ws.onopen = () => {
        setWsConnected(true);
        api.getLayout().then(setLayout).catch(() => {});
        api.getFleet().then((s) => {
          ingestSnapshot(s);
          setSnapshot(s);
        }).catch(() => {});
      };
      ws.onclose = () => {
        setWsConnected(false);
        if (!closed) {
          reconnectTimer = window.setTimeout(connect, 1500);
        }
      };
      ws.onmessage = (evt) => {
        try {
          const raw = typeof evt.data === 'string' ? evt.data : '';
          const parsed = JSON.parse(raw) as FleetSnapshot;
          ingestSnapshot(parsed, raw.length);
        } catch {
          // Ignore malformed WS frame
        }
      };
    };

    connect();
    return () => {
      closed = true;
      if (reconnectTimer !== null) window.clearTimeout(reconnectTimer);
      ws?.close();
    };
  }, [ingestSnapshot]);

  return {
    layout,
    snapshot,
    wsConnected,
    telemetryRef,
    clearTrails,
  };
}
