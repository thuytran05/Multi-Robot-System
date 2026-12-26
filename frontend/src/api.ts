import type { FleetSnapshot, ResourceWindowReport, WarehouseLayout } from './types';

async function postJson(url: string, body?: unknown): Promise<{ success: boolean; message: string }> {
  const res = await fetch(url, {
    method: 'POST',
    headers: { 'Content-Type': 'application/json' },
    body: body ? JSON.stringify(body) : undefined,
  });
  const data = await res.json();
  if (!res.ok) {
    return { success: false, message: data.detail || data.message || `HTTP ${res.status}` };
  }
  return data;
}

export const api = {
  getLayout: async (): Promise<WarehouseLayout> => {
    const res = await fetch('/api/layout');
    return res.json();
  },
  getFleet: async (): Promise<FleetSnapshot> => {
    const res = await fetch('/api/fleet');
    return res.json();
  },
  getSettings: async () => {
    const res = await fetch('/api/settings');
    return res.json();
  },
  getResources: async (windowMin: 5 | 15 | 30 = 5): Promise<ResourceWindowReport> => {
    const res = await fetch(`/api/resources?window_min=${windowMin}`);
    return res.json();
  },
  createTask: (pickup_station: string, dropoff_station: string, priority: number, parcel_id?: string) =>
    postJson('/api/tasks', {
      pickup_station: pickup_station || null,
      dropoff_station: dropoff_station || null,
      priority,
      parcel_id: parcel_id || null,
    }),
  cancelTask: (taskId: string) => postJson(`/api/tasks/${taskId}/cancel`),
  pauseTask: (taskId: string) => postJson(`/api/tasks/${taskId}/pause`),
  resumeTask: (taskId: string) => postJson(`/api/tasks/${taskId}/resume`),
  setAutoTasks: (enabled: boolean, interval_sec: number, seed: number) =>
    postJson('/api/tasks/auto', { enabled, interval_sec, seed }),
  stopRobot: (robotId: string) => postJson(`/api/robots/${robotId}/stop`),
  resumeRobot: (robotId: string) => postJson(`/api/robots/${robotId}/resume`),
  sendToCharger: (robotId: string) => postJson(`/api/robots/${robotId}/charge`),
  setBattery: (robotId: string, battery_pct: number) =>
    postJson(`/api/robots/${robotId}/battery`, { battery_pct }),
  stopFleet: () => postJson('/api/fleet/stop'),
  resumeFleet: () => postJson('/api/fleet/resume'),
  createBatchOrders: (count: 1 | 3 | 5 | 10, seed: number, scenario: string) =>
    postJson(`/api/testing/batch-orders?count=${count}&seed=${seed}&scenario=${encodeURIComponent(scenario)}`),
  resetTestingSession: () => postJson('/api/testing/reset-session?confirm=true'),
};
