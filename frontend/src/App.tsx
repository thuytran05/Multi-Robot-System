import React, { useEffect, useMemo, useState } from 'react';
import {
  Activity,
  AlertTriangle,
  BarChart3,
  BatteryCharging,
  Bot,
  ClipboardList,
  Cpu,
  LayoutDashboard,
  Map as MapIcon,
  OctagonAlert,
  Play,
  Pause,
  ScrollText,
  Settings as SettingsIcon,
  ShieldAlert,
  TrafficCone,
  XCircle,
} from 'lucide-react';
import { api } from './api';
import { LiveMapCanvas } from './components/LiveMapCanvas';
import { SystemResourcesPanel } from './components/SystemResourcesPanel';
import { TestingToolsPanel } from './components/TestingToolsPanel';
import { useFleetStream } from './hooks/useFleetStream';
import { getRobotColor, getStateVisual } from './utils/robotPalette';
import { getChargerVisual } from './utils/themeTokens';

type PageId =
  | 'overview'
  | 'live-map'
  | 'robots'
  | 'tasks'
  | 'traffic'
  | 'charging'
  | 'analytics'
  | 'logs'
  | 'settings';

const NAV_ITEMS: Array<{ id: PageId; label: string; icon: React.ComponentType<{ className?: string }> }> = [
  { id: 'overview', label: 'Overview', icon: LayoutDashboard },
  { id: 'live-map', label: 'Live Map', icon: MapIcon },
  { id: 'robots', label: 'Robot Management', icon: Bot },
  { id: 'tasks', label: 'Task Management', icon: ClipboardList },
  { id: 'traffic', label: 'Traffic Management', icon: TrafficCone },
  { id: 'charging', label: 'Charging Management', icon: BatteryCharging },
  { id: 'analytics', label: 'Analytics', icon: BarChart3 },
  { id: 'logs', label: 'Event Logs', icon: ScrollText },
  { id: 'settings', label: 'Settings', icon: SettingsIcon },
];

export default function App() {
  const [page, setPage] = useState<PageId>('overview');
  const { layout, snapshot, wsConnected, telemetryRef } = useFleetStream();
  const [selectedRobotId, setSelectedRobotId] = useState<string | null>(null);
  const [toast, setToast] = useState<{ ok: boolean; text: string } | null>(null);

  // Task creation form state
  const [pickup, setPickup] = useState('INBOUND_1');
  const [dropoff, setDropoff] = useState('SORTING_A');
  const [priority, setPriority] = useState(2);
  const [parcelId, setParcelId] = useState('');
  const [autoInterval, setAutoInterval] = useState(12);
  const [autoSeed, setAutoSeed] = useState(42);
  const [logFilter, setLogFilter] = useState('ALL');

  const notify = (res: { success: boolean; message: string }) => {
    setToast({ ok: res.success, text: res.message });
    setTimeout(() => setToast(null), 4500);
  };

  const robots = useMemo(
    () =>
      Object.values(snapshot?.robots || {}).sort((a, b) =>
        a.robot_id.localeCompare(b.robot_id),
      ),
    [snapshot],
  );

  const selectedRobot = useMemo(
    () => robots.find((r) => r.robot_id === selectedRobotId) || robots[0] || null,
    [robots, selectedRobotId],
  );

  const inboundStations = useMemo(
    () => (layout?.stations || []).filter((s) => s.type === 'inbound').map((s) => s.id),
    [layout],
  );
  const sortingStations = useMemo(
    () => (layout?.stations || []).filter((s) => s.type === 'sorting').map((s) => s.id),
    [layout],
  );

  useEffect(() => {
    if (inboundStations.length && !inboundStations.includes(pickup)) setPickup(inboundStations[0]);
    if (sortingStations.length && !sortingStations.includes(dropoff)) setDropoff(sortingStations[0]);
  }, [inboundStations, sortingStations, pickup, dropoff]);

  const live = Boolean(snapshot?.simulation_live);
  const fleetStopped = Boolean(snapshot?.fleet_stopped);
  const rmfEnabled = Boolean(snapshot?.rmf_enabled || snapshot?.rmf_adapter_active);

  const handleStopFleet = async () => notify(await api.stopFleet());
  const handleResumeFleet = async () => notify(await api.resumeFleet());
  const handleCreateTask = async (e: React.FormEvent) => {
    e.preventDefault();
    const res = await api.createTask(pickup, dropoff, priority, parcelId);
    notify(res);
    if (res.success) setParcelId('');
  };
  const handleToggleAuto = async () => {
    const next = !snapshot?.auto_tasks_enabled;
    notify(await api.setAutoTasks(next, autoInterval, autoSeed));
  };

  const sm = snapshot?.system_metrics;
  const hostCpuDisp =
    sm?.host_cpu_10s_pct !== null && sm?.host_cpu_10s_pct !== undefined
      ? `${sm.host_cpu_10s_pct.toFixed(1)}%`
      : `${sm?.cpu_pct ?? 0}%`;
  const projCpuDisp =
    sm?.project_cpu_10s_pct !== null && sm?.project_cpu_10s_pct !== undefined
      ? `Proj ${sm.project_cpu_10s_pct.toFixed(1)}%`
      : 'Proj N/A';

  return (
    <div className="min-h-screen flex bg-[#F1F5F9] text-[#0F172A]">
      {/* Industrial Light Sidebar */}
      <aside className="w-64 shrink-0 border-r border-[#E2E8F0] bg-white flex flex-col">
        <div className="p-5 border-b border-[#E2E8F0]">
          <div className="flex items-center gap-2.5">
            <div className="w-9 h-9 rounded-lg bg-blue-50 border border-blue-200 flex items-center justify-center">
              <Bot className="w-5 h-5 text-blue-600" />
            </div>
            <div>
              <h1 className="font-bold text-sm tracking-wide text-slate-900">AMR FLEET OS</h1>
              <p className="text-[11px] text-slate-500">
                {rmfEnabled ? 'Open-RMF · ROS 2 Jazzy' : 'Nav2-Native · ROS 2 Jazzy'}
              </p>
            </div>
          </div>
        </div>

        <nav className="flex-1 p-3 space-y-1">
          {NAV_ITEMS.map(({ id, label, icon: Icon }) => (
            <button
              key={id}
              onClick={() => setPage(id)}
              className={`w-full flex items-center gap-3 px-3 py-2.5 rounded-lg text-sm font-medium transition ${
                page === id
                  ? 'bg-blue-50 text-blue-700 border border-blue-200 font-semibold'
                  : 'text-slate-600 hover:bg-slate-100 hover:text-slate-900 border border-transparent'
              }`}
            >
              <Icon className="w-4 h-4 shrink-0" />
              <span>{label}</span>
            </button>
          ))}
        </nav>

        <div className="p-4 border-t border-[#E2E8F0] space-y-2 text-xs bg-slate-50/70">
          <div className="flex items-center justify-between">
            <span className="text-slate-500">WebSocket</span>
            <span className={wsConnected ? 'text-emerald-600 font-semibold' : 'text-red-600 font-semibold'}>
              {wsConnected ? 'CONNECTED' : 'RECONNECTING'}
            </span>
          </div>
          <div className="flex items-center justify-between">
            <span className="text-slate-500">ROS 2 Fleet</span>
            <span className={live ? 'text-emerald-600 font-semibold' : 'text-amber-600 font-semibold'}>
              {live ? 'LIVE' : 'STANDBY'}
            </span>
          </div>
          <div className="flex items-center justify-between">
            <span className="text-slate-500">Profile</span>
            <span className="font-mono text-slate-800">{snapshot?.profile_name || '—'}</span>
          </div>
          <div className="flex items-center justify-between">
            <span className="text-slate-500">Domain ID</span>
            <span className="font-mono text-slate-800">{snapshot?.ros_domain_id ?? 77}</span>
          </div>
        </div>
      </aside>

      {/* Main Content */}
      <div className="flex-1 flex flex-col min-w-0">
        {/* Top Bar */}
        <header className="h-16 border-b border-[#E2E8F0] bg-white px-6 flex items-center justify-between gap-4">
          <div className="flex items-center gap-3">
            <h2 className="text-lg font-semibold text-slate-900">
              {NAV_ITEMS.find((n) => n.id === page)?.label}
            </h2>
            {!live && (
              <span className="text-xs px-2.5 py-1 rounded-full bg-amber-50 text-amber-800 border border-amber-300">
                Simulation Offline — Run `make run` to stream live ROS 2 telemetry
              </span>
            )}
            {fleetStopped && (
              <span className="text-xs px-2.5 py-1 rounded-full bg-red-50 text-red-700 border border-red-300 font-semibold animate-pulse">
                SOFTWARE STOP ACTIVE
              </span>
            )}
          </div>

          <div className="flex items-center gap-2.5">
            <button
              onClick={handleToggleAuto}
              disabled={!live}
              className={`px-3 py-1.5 rounded-lg text-xs font-semibold flex items-center gap-1.5 border transition disabled:opacity-40 ${
                snapshot?.auto_tasks_enabled
                  ? 'bg-emerald-50 text-emerald-700 border-emerald-300'
                  : 'bg-white text-slate-700 border-slate-300 hover:bg-slate-50'
              }`}
            >
              <Activity className="w-3.5 h-3.5" />
              Auto WMS: {snapshot?.auto_tasks_enabled ? 'ON' : 'OFF'}
            </button>

            {fleetStopped ? (
              <button
                onClick={handleResumeFleet}
                disabled={!live}
                className="px-3.5 py-1.5 rounded-lg text-xs font-semibold bg-emerald-600 hover:bg-emerald-700 text-white flex items-center gap-1.5 disabled:opacity-40 shadow-sm"
              >
                <Play className="w-3.5 h-3.5" /> Resume Fleet
              </button>
            ) : (
              <button
                onClick={handleStopFleet}
                disabled={!live}
                title="Software stop in simulation (does not replace physical hardware E-stop)"
                className="px-3.5 py-1.5 rounded-lg text-xs font-semibold bg-red-600 hover:bg-red-700 text-white flex items-center gap-1.5 disabled:opacity-40 shadow-sm"
              >
                <OctagonAlert className="w-3.5 h-3.5" /> Stop Fleet (SW)
              </button>
            )}
          </div>
        </header>

        {toast && (
          <div
            className={`mx-6 mt-4 px-4 py-2.5 rounded-lg text-sm border flex items-center justify-between shadow-sm ${
              toast.ok
                ? 'bg-emerald-50 border-emerald-300 text-emerald-900'
                : 'bg-red-50 border-red-300 text-red-900'
            }`}
          >
            <span className="font-medium">{toast.text}</span>
            <button onClick={() => setToast(null)} className="text-xs opacity-70 hover:opacity-100 ml-4">
              Dismiss
            </button>
          </div>
        )}

        <main className="flex-1 p-6 overflow-auto space-y-6">
          {/* 1. OVERVIEW */}
          {page === 'overview' && (
            <>
              <div className="grid grid-cols-2 lg:grid-cols-5 gap-4">
                <KpiCard label="Active Robots" value={`${robots.filter((r) => r.connected).length} / ${robots.length}`} sub={snapshot?.sim_engine || 'gazebo'} />
                <KpiCard label="Completed Tasks" value={String(snapshot?.task_metrics.completed_tasks ?? 0)} sub={`Success ${snapshot?.task_metrics.success_rate_pct ?? 0}%`} />
                <KpiCard label="Active / Queued" value={`${snapshot?.task_metrics.active_tasks ?? 0} / ${snapshot?.task_metrics.pending_tasks ?? 0}`} sub={`Avg ${snapshot?.task_metrics.avg_completion_time_s ?? 0}s`} />
                <KpiCard label="Traffic Conflicts" value={String(snapshot?.traffic.active_conflict_count ?? 0)} sub={`Collisions: ${snapshot?.traffic.collision_count ?? 0} · Deadlocks: ${snapshot?.traffic.deadlock_count ?? 0}`} />
                <KpiCard label="CPU (10s Avg)" value={hostCpuDisp} sub={`${projCpuDisp} · RAM ${sm?.ram_pct ?? 0}%`} />
              </div>

              <div className="grid grid-cols-1 xl:grid-cols-3 gap-6">
                <div className="xl:col-span-2 bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm">
                  <div className="flex items-center justify-between mb-3">
                    <h3 className="font-semibold text-sm text-slate-900">
                      Warehouse Live Map ({layout ? `${layout.warehouse.width}m × ${layout.warehouse.height}m` : 'Loading...'})
                    </h3>
                    <button onClick={() => setPage('live-map')} className="text-xs text-blue-600 font-medium hover:underline">
                      Open Full Map →
                    </button>
                  </div>
                  <LiveMapCanvas
                    layout={layout}
                    telemetryRef={telemetryRef}
                    robots={robots}
                    selectedRobotId={selectedRobotId}
                    onSelectRobot={setSelectedRobotId}
                    compact
                    rmfEnabled={rmfEnabled}
                  />
                </div>

                <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm flex flex-col">
                  <h3 className="font-semibold text-sm text-slate-900 mb-3">Recent Fleet Events</h3>
                  <div className="space-y-2 overflow-auto max-h-[440px] text-xs">
                    {(snapshot?.events || []).slice(0, 15).map((ev, i) => (
                      <div key={i} className="p-2.5 rounded-lg bg-slate-50 border border-slate-200">
                        <div className="flex items-center justify-between text-[11px] text-slate-500 mb-0.5">
                          <span className="font-semibold text-blue-600">{ev.category}</span>
                          <span>{new Date(ev.timestamp * 1000).toLocaleTimeString()}</span>
                        </div>
                        <p className="text-slate-800">{ev.message}</p>
                      </div>
                    ))}
                    {(!snapshot?.events || snapshot.events.length === 0) && (
                      <p className="text-slate-500">No fleet events recorded yet.</p>
                    )}
                  </div>
                </div>
              </div>

              {/* Collapsible Testing Tools Panel (collapsed by default — Phase 7.8.1 P1) */}
              <TestingToolsPanel snapshot={snapshot} live={live} onNotify={notify} />

              {/* Decoupled 1 Hz System & Project Resource Trend Card */}
              <SystemResourcesPanel compact />
            </>
          )}

          {/* 2. LIVE MAP */}
          {page === 'live-map' && (
            <div className="grid grid-cols-1 xl:grid-cols-4 gap-6">
              <div className="xl:col-span-3 bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm">
                <div className="flex flex-wrap items-center justify-between gap-2 mb-2.5 text-xs text-slate-500">
                  <span>Click any robot or legend chip to highlight its route &amp; dim others. Hover chargers for bay status.</span>
                  <div className="flex flex-wrap items-center gap-3 text-[11px] text-slate-700">
                    <span className="flex items-center gap-1"><i className="text-emerald-600 font-bold not-italic">▶</i> Navigating</span>
                    <span className="flex items-center gap-1"><i className="text-slate-500 font-bold not-italic">●</i> Idle</span>
                    <span className="flex items-center gap-1"><i className="text-amber-600 font-bold not-italic">⚡</i> Charging</span>
                    <span className="flex items-center gap-1"><i className="text-orange-600 font-bold not-italic">⏸</i> Yielding</span>
                    <span className="flex items-center gap-1"><i className="text-red-600 font-bold not-italic">■</i> Stopped/Fault</span>
                  </div>
                </div>
                <LiveMapCanvas
                  layout={layout}
                  telemetryRef={telemetryRef}
                  robots={robots}
                  selectedRobotId={selectedRobotId}
                  onSelectRobot={setSelectedRobotId}
                  rmfEnabled={rmfEnabled}
                />
              </div>

              <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm space-y-4">
                <h3 className="font-semibold text-sm text-slate-900">Selected Robot Inspector</h3>
                {selectedRobot ? (
                  <div className="space-y-3 text-xs">
                    <div className="flex items-center justify-between">
                      <span className="flex items-center gap-2 text-base font-bold font-mono text-slate-900">
                        <span
                          className="w-3 h-3 rounded-full inline-block ring-2 ring-slate-200"
                          style={{ backgroundColor: getRobotColor(selectedRobot.robot_id) }}
                        />
                        {selectedRobot.robot_id}
                      </span>
                      <span className={`px-2 py-0.5 rounded border text-[11px] font-semibold ${getStateVisual(selectedRobot.state).badgeClass}`}>
                        {getStateVisual(selectedRobot.state).shortIcon} {selectedRobot.state}
                      </span>
                    </div>
                    <InfoRow label="Battery SOC" value={`${selectedRobot.battery_pct.toFixed(1)}% (${selectedRobot.battery_voltage}V)`} />
                    <InfoRow label="Pose (map)" value={`(${selectedRobot.x.toFixed(2)}, ${selectedRobot.y.toFixed(2)}) yaw=${selectedRobot.yaw.toFixed(2)}`} />
                    <InfoRow label="Velocity" value={`v=${selectedRobot.linear_vel.toFixed(2)} m/s · w=${selectedRobot.angular_vel.toFixed(2)} rad/s`} />
                    <InfoRow label="Current Task" value={selectedRobot.current_task_id || 'None'} />
                    <InfoRow label="Task Progress" value={`${Math.round(selectedRobot.task_progress * 100)}%`} />
                    <InfoRow label="Mission Dest" value={selectedRobot.mission_destination || selectedRobot.destination_station || '—'} />
                    {rmfEnabled && (
                      <InfoRow label="Route Source" value={selectedRobot.mission_route_source || 'none'} />
                    )}
                    <InfoRow label="Payload" value={selectedRobot.has_payload ? selectedRobot.payload_id : 'Empty'} />
                    <InfoRow label="Localization" value={selectedRobot.localization_ok ? 'AMCL + EKF OK' : 'Waiting TF'} />
                    <InfoRow label="Nav State" value={selectedRobot.nav_state} />
                    <InfoRow label="Global Planner" value={selectedRobot.global_planner || 'NavfnPlanner (A*)'} />
                    <InfoRow label="Controller" value={(snapshot?.controller_type || 'mppi').toUpperCase()} />
                    <InfoRow
                      label="Docking State"
                      value={
                        selectedRobot.docking_state && selectedRobot.docking_state !== 'IDLE'
                          ? `${selectedRobot.docking_state}${
                              selectedRobot.docking_pos_err_m != null && selectedRobot.docking_yaw_err_deg != null
                                ? ` (Δp=${selectedRobot.docking_pos_err_m.toFixed(3)}m, Δψ=${selectedRobot.docking_yaw_err_deg.toFixed(1)}°)`
                                : ''
                            }`
                          : 'IDLE'
                      }
                    />
                    {rmfEnabled && (
                      <InfoRow label="Negotiation" value={selectedRobot.negotiation_state || 'NONE'} />
                    )}
                    <InfoRow label="Blocker" value={selectedRobot.blocking_resource || selectedRobot.blocking_robot ? `${selectedRobot.blocking_resource || ''} ${selectedRobot.blocking_robot ? `(${selectedRobot.blocking_robot})` : ''}`.trim() : 'None'} />
                    <InfoRow label="Replans" value={`${selectedRobot.replan_count ?? 0}${selectedRobot.last_replan_reason ? ` · ${selectedRobot.last_replan_reason}` : ''}`} />
                    <InfoRow label="Loaded / Empty" value={`${(selectedRobot.loaded_distance_m ?? 0).toFixed(1)}m / ${(selectedRobot.empty_distance_m ?? 0).toFixed(1)}m`} />
                    <InfoRow label="Utilization" value={`${(selectedRobot.utilization_pct ?? 0).toFixed(1)}% · Wait ${selectedRobot.waiting_time_s.toFixed(1)}s`} />
                    <InfoRow label="Diagnostic Reason" value={selectedRobot.idle_reason || 'ACTIVE'} />
                    {selectedRobot.idle_reason_detail && (
                      <div className="p-2 rounded bg-amber-50 border border-amber-200 text-[11px] text-amber-900 font-mono">
                        {selectedRobot.idle_reason_detail}
                      </div>
                    )}
                    <InfoRow label="Connectivity" value={selectedRobot.connected ? 'ONLINE' : 'DISCONNECTED'} />
                    {selectedRobot.error_message && (
                      <div className="p-2 rounded bg-red-50 border border-red-200 text-red-700">
                        {selectedRobot.error_message}
                      </div>
                    )}
                    <div className="pt-2 flex flex-col gap-2">
                      {selectedRobot.software_stopped ? (
                        <button
                          onClick={async () => notify(await api.resumeRobot(selectedRobot.robot_id))}
                          className="w-full py-2 rounded-lg bg-emerald-600 hover:bg-emerald-700 font-semibold text-white shadow-sm"
                        >
                          Resume {selectedRobot.robot_id}
                        </button>
                      ) : (
                        <button
                          onClick={async () => notify(await api.stopRobot(selectedRobot.robot_id))}
                          className="w-full py-2 rounded-lg bg-red-600 hover:bg-red-700 font-semibold text-white shadow-sm"
                        >
                          Stop {selectedRobot.robot_id} (SW)
                        </button>
                      )}
                      <button
                        onClick={async () => notify(await api.sendToCharger(selectedRobot.robot_id))}
                        className="w-full py-2 rounded-lg bg-amber-600 hover:bg-amber-700 font-semibold text-white shadow-sm"
                      >
                        ⚡ Send to Charger
                      </button>
                    </div>
                  </div>
                ) : (
                  <p className="text-xs text-slate-500">No robots connected.</p>
                )}
              </div>
            </div>
          )}

          {/* 3. ROBOT MANAGEMENT */}
          {page === 'robots' && (
            <div className="bg-white border border-[#E2E8F0] rounded-xl shadow-sm overflow-hidden">
              <div className="overflow-x-auto">
                <table className="w-full text-left text-xs">
                  <thead className="bg-slate-50 text-slate-600 uppercase border-b border-[#E2E8F0]">
                    <tr>
                      <th className="p-3">Robot ID</th>
                      <th className="p-3">State &amp; Diagnostic</th>
                      <th className="p-3">Battery</th>
                      <th className="p-3">Task / Progress</th>
                      <th className="p-3">Velocity</th>
                      <th className="p-3">Localization / Nav</th>
                      <th className="p-3">Distance / Wait</th>
                      <th className="p-3 text-right">Controls</th>
                    </tr>
                  </thead>
                  <tbody className="divide-y divide-slate-200">
                    {robots.map((r) => (
                      <tr key={r.robot_id} className="hover:bg-slate-50">
                        <td className="p-3 font-mono font-bold text-slate-900">
                          <div className="flex items-center gap-2">
                            <span
                              className="w-3 h-3 rounded-full shrink-0"
                              style={{ backgroundColor: getRobotColor(r.robot_id) }}
                            />
                            <span>{r.robot_id}</span>
                          </div>
                          <div className="text-[10px] font-normal text-slate-500 pl-5">{r.robot_profile} · {r.connected ? 'Online' : 'Offline'}</div>
                        </td>
                        <td className="p-3">
                          <span className={`px-2 py-0.5 rounded border text-[11px] font-semibold ${getStateVisual(r.state).badgeClass}`}>
                            {getStateVisual(r.state).shortIcon} {r.state}
                          </span>
                          {r.idle_reason && (
                            <div className="text-[10px] font-mono text-amber-800 mt-1" title={r.idle_reason_detail || ''}>
                              {r.idle_reason}
                              {r.idle_reason_detail ? ` · ${r.idle_reason_detail}` : ''}
                            </div>
                          )}
                          {r.error_message && <div className="text-[10px] text-red-600 mt-1">{r.error_message}</div>}
                        </td>
                        <td className="p-3">
                          <div className="font-mono font-semibold text-slate-900">{r.battery_pct.toFixed(1)}%</div>
                          <div className="w-20 h-1.5 bg-slate-200 rounded overflow-hidden mt-1">
                            <div
                              className={`h-full ${r.battery_pct < 25 ? 'bg-red-500' : r.battery_pct < 50 ? 'bg-amber-500' : 'bg-emerald-500'}`}
                              style={{ width: `${Math.min(100, r.battery_pct)}%` }}
                            />
                          </div>
                        </td>
                        <td className="p-3">
                          <div className="font-mono text-slate-900">{r.current_task_id || '—'}</div>
                          <div className="text-[10px] text-slate-500">
                            {r.destination_station ? `→ ${r.destination_station} (${Math.round(r.task_progress * 100)}%)` : 'Idle'}
                          </div>
                        </td>
                        <td className="p-3 font-mono text-slate-700">{r.linear_vel.toFixed(2)} m/s<br />{r.angular_vel.toFixed(2)} r/s</td>
                        <td className="p-3">
                          <span className={r.localization_ok ? 'text-emerald-600 font-semibold' : 'text-amber-600 font-semibold'}>
                            {r.localization_ok ? 'TF OK' : 'NO TF'}
                          </span>
                          <div className="text-[10px] text-slate-500">{r.nav_state}</div>
                        </td>
                        <td className="p-3 font-mono text-slate-700">{r.distance_traveled_m}m / {r.waiting_time_s}s</td>
                        <td className="p-3 text-right space-x-1.5">
                          {r.software_stopped ? (
                            <button onClick={async () => notify(await api.resumeRobot(r.robot_id))} className="px-2.5 py-1 rounded bg-emerald-600 hover:bg-emerald-700 text-white font-medium">Resume</button>
                          ) : (
                            <button onClick={async () => notify(await api.stopRobot(r.robot_id))} className="px-2.5 py-1 rounded bg-red-600 hover:bg-red-700 text-white font-medium">Stop</button>
                          )}
                          <button onClick={async () => notify(await api.sendToCharger(r.robot_id))} className="px-2.5 py-1 rounded bg-amber-600 hover:bg-amber-700 text-white font-medium">Charge</button>
                          <button
                            onClick={async () => notify(await api.setBattery(r.robot_id, 20.0))}
                            title="Simulate low battery (20%) for charging test"
                            className="px-2 py-1 rounded bg-slate-100 hover:bg-slate-200 border border-slate-300 text-slate-700 font-medium"
                          >
                            Test 20%
                          </button>
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </div>
          )}

          {/* 4. TASK MANAGEMENT */}
          {page === 'tasks' && (
            <div className="space-y-6">
              <div className="grid grid-cols-1 lg:grid-cols-2 gap-6">
                <form onSubmit={handleCreateTask} className="bg-white border border-[#E2E8F0] rounded-xl p-5 shadow-sm space-y-4">
                  <h3 className="font-semibold text-sm text-slate-900">Create Sorting Task (Manual WMS Order)</h3>
                  <div className="grid grid-cols-2 gap-3 text-xs">
                    <label className="space-y-1">
                      <span className="text-slate-600 font-medium">Pickup Station (Inbound)</span>
                      <select value={pickup} onChange={(e) => setPickup(e.target.value)} className="w-full bg-white border border-slate-300 rounded-lg p-2 text-slate-900">
                        {(inboundStations.length ? inboundStations : ['INBOUND_1', 'INBOUND_2', 'INBOUND_3']).map((s) => (
                          <option key={s} value={s}>{s}</option>
                        ))}
                      </select>
                    </label>
                    <label className="space-y-1">
                      <span className="text-slate-600 font-medium">Sorting Destination</span>
                      <select value={dropoff} onChange={(e) => setDropoff(e.target.value)} className="w-full bg-white border border-slate-300 rounded-lg p-2 text-slate-900">
                        {(sortingStations.length ? sortingStations : ['SORTING_A', 'SORTING_B', 'SORTING_C', 'SORTING_D']).map((s) => (
                          <option key={s} value={s}>{s}</option>
                        ))}
                      </select>
                    </label>
                    <label className="space-y-1">
                      <span className="text-slate-600 font-medium">Priority</span>
                      <select value={priority} onChange={(e) => setPriority(Number(e.target.value))} className="w-full bg-white border border-slate-300 rounded-lg p-2 text-slate-900">
                        <option value={1}>1 - LOW</option>
                        <option value={2}>2 - NORMAL</option>
                        <option value={3}>3 - HIGH</option>
                        <option value={4}>4 - URGENT</option>
                      </select>
                    </label>
                    <label className="space-y-1">
                      <span className="text-slate-600 font-medium">Parcel ID (optional)</span>
                      <input value={parcelId} onChange={(e) => setParcelId(e.target.value)} placeholder="Auto-generated" className="w-full bg-white border border-slate-300 rounded-lg p-2 text-slate-900" />
                    </label>
                  </div>
                  <button type="submit" disabled={!live} className="px-4 py-2 rounded-lg bg-blue-600 hover:bg-blue-700 text-xs font-semibold text-white disabled:opacity-40 shadow-sm">
                    Dispatch Task
                  </button>
                </form>

                <div className="bg-white border border-[#E2E8F0] rounded-xl p-5 shadow-sm space-y-4">
                  <h3 className="font-semibold text-sm text-slate-900">Automated WMS Task Generator (Seeded)</h3>
                  <div className="grid grid-cols-2 gap-3 text-xs">
                    <label className="space-y-1">
                      <span className="text-slate-600 font-medium">Arrival Interval (sec)</span>
                      <input type="number" min={2} max={120} value={autoInterval} onChange={(e) => setAutoInterval(Number(e.target.value))} className="w-full bg-white border border-slate-300 rounded-lg p-2 text-slate-900" />
                    </label>
                    <label className="space-y-1">
                      <span className="text-slate-600 font-medium">Deterministic Seed</span>
                      <input type="number" value={autoSeed} onChange={(e) => setAutoSeed(Number(e.target.value))} className="w-full bg-white border border-slate-300 rounded-lg p-2 text-slate-900" />
                    </label>
                  </div>
                  <button
                    onClick={handleToggleAuto}
                    disabled={!live}
                    className={`px-4 py-2 rounded-lg text-xs font-semibold text-white disabled:opacity-40 shadow-sm ${
                      snapshot?.auto_tasks_enabled ? 'bg-amber-600 hover:bg-amber-700' : 'bg-emerald-600 hover:bg-emerald-700'
                    }`}
                  >
                    {snapshot?.auto_tasks_enabled ? 'Stop Auto Generation' : 'Enable Auto Generation'}
                  </button>
                </div>
              </div>

              <div className="bg-white border border-[#E2E8F0] rounded-xl shadow-sm overflow-hidden">
                <table className="w-full text-left text-xs">
                  <thead className="bg-slate-50 text-slate-600 uppercase border-b border-[#E2E8F0]">
                    <tr>
                      <th className="p-3">Task / Parcel</th>
                      <th className="p-3">Route</th>
                      <th className="p-3">Priority</th>
                      <th className="p-3">Status</th>
                      <th className="p-3">Robot</th>
                      <th className="p-3">Progress</th>
                      <th className="p-3 text-right">Actions</th>
                    </tr>
                  </thead>
                  <tbody className="divide-y divide-slate-200">
                    {(snapshot?.tasks || []).slice().reverse().map((t) => (
                      <tr key={t.task_id} className="hover:bg-slate-50">
                        <td className="p-3 font-mono">
                          <span className="font-bold text-slate-900">{t.task_id}</span>
                          <div className="text-[10px] text-slate-500">{t.parcel_id} ({t.source})</div>
                        </td>
                        <td className="p-3 font-mono text-slate-800">{t.pickup_station} → {t.dropoff_station}</td>
                        <td className="p-3 font-mono">P{t.priority}</td>
                        <td className="p-3 font-semibold text-slate-800">{t.status}</td>
                        <td className="p-3 font-mono">
                          {t.assigned_robot ? (
                            <span className="inline-flex items-center gap-1.5 px-2 py-0.5 rounded bg-slate-100 border border-slate-200 text-slate-900">
                              <span
                                className="w-2.5 h-2.5 rounded-full shrink-0"
                                style={{ backgroundColor: getRobotColor(t.assigned_robot) }}
                              />
                              {t.assigned_robot}
                            </span>
                          ) : (
                            <span className="text-slate-400">Unassigned</span>
                          )}
                        </td>
                        <td className="p-3 font-mono">{Math.round(t.progress * 100)}%</td>
                        <td className="p-3 text-right space-x-1.5">
                          {t.status === 'PAUSED' ? (
                            <button onClick={async () => notify(await api.resumeTask(t.task_id))} className="px-2 py-1 rounded bg-emerald-600 text-white"><Play className="w-3 h-3 inline" /></button>
                          ) : (
                            ['PENDING', 'ASSIGNED', 'IN_TRANSIT'].includes(t.status) && (
                              <button onClick={async () => notify(await api.pauseTask(t.task_id))} className="px-2 py-1 rounded bg-amber-600 text-white"><Pause className="w-3 h-3 inline" /></button>
                            )
                          )}
                          {!['COMPLETED', 'CANCELLED', 'FAILED'].includes(t.status) && (
                            <button onClick={async () => notify(await api.cancelTask(t.task_id))} className="px-2 py-1 rounded bg-red-600 text-white"><XCircle className="w-3 h-3 inline" /></button>
                          )}
                        </td>
                      </tr>
                    ))}
                  </tbody>
                </table>
              </div>
            </div>
          )}

          {/* 5. TRAFFIC MANAGEMENT */}
          {page === 'traffic' && (
            <div className="space-y-6">
              <div className="grid grid-cols-1 md:grid-cols-5 gap-4">
                {rmfEnabled ? (
                  <>
                    <KpiCard label="RMF Participants" value={String(snapshot?.rmf_metrics?.participants_count ?? 0)} sub={`Itineraries: ${snapshot?.rmf_metrics?.itinerary_updates ?? 0}`} />
                    <KpiCard label="RMF Negotiations" value={String(snapshot?.rmf_metrics?.negotiations_triggered ?? 0)} sub={`Concluded: ${snapshot?.rmf_metrics?.negotiations_concluded ?? 0}`} />
                  </>
                ) : (
                  <>
                    <KpiCard label="Navigation Stack" value="NavFn A* + MPPI" sub="Autonomous per-robot Nav2" />
                    <KpiCard label="Fleet Mode" value="Nav2-Native" sub="Direct dispatch · Zero RMF" />
                  </>
                )}
                <KpiCard label="Active Conflicts" value={String(snapshot?.traffic.active_conflict_count ?? 0)} sub={`No-Progress: ${snapshot?.traffic.no_progress_count ?? 0} · Livelock: ${snapshot?.traffic.livelock_count ?? 0}`} />
                <KpiCard label="Deadlocks / Starv." value={`${snapshot?.traffic.deadlock_count ?? 0} / ${snapshot?.task_metrics.starvation_count ?? 0}`} sub="Cycle + aging monitor" />
                <KpiCard label="Collisions / Near" value={`${snapshot?.traffic.collision_count ?? 0} / ${snapshot?.traffic.near_miss_count ?? 0}`} sub={`Min dist: ${snapshot?.traffic.min_inter_robot_dist_m ?? '—'} m`} />
              </div>

              <div className="grid grid-cols-1 lg:grid-cols-2 gap-6">
                <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm">
                  <h3 className="font-semibold text-sm text-slate-900 mb-3">Active Conflicts &amp; Resolutions</h3>
                  {(snapshot?.traffic.active_conflicts || []).length === 0 ? (
                    <p className="text-xs text-slate-500">All lanes flowing smoothly — no active conflicts.</p>
                  ) : (
                    <div className="space-y-2 text-xs">
                      {snapshot?.traffic.active_conflicts.map((c, idx) => (
                        <div key={idx} className="p-3 rounded-lg bg-orange-50 border border-orange-200">
                          <div className="font-semibold text-orange-800">{c.conflict_type} @ {c.location}</div>
                          <div className="text-slate-700">{c.robot_a} vs {c.robot_b} — {c.resolved_by}</div>
                        </div>
                      ))}
                    </div>
                  )}
                </div>

                <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm space-y-4">
                  {rmfEnabled ? (
                    <div>
                      <h3 className="font-semibold text-sm text-slate-900 mb-2">Open-RMF Mutex Owners (Bays &amp; Aisles)</h3>
                      <pre className="text-xs font-mono bg-slate-50 text-slate-800 p-3 rounded-lg border border-slate-200 overflow-auto max-h-44">
                        {JSON.stringify(snapshot?.traffic.mutex_owners || {}, null, 2)}
                      </pre>
                    </div>
                  ) : (
                    <div>
                      <h3 className="font-semibold text-sm text-slate-900 mb-2">Active Station Reservations (Chargers &amp; Wait Bays)</h3>
                      <pre className="text-xs font-mono bg-slate-50 text-slate-800 p-3 rounded-lg border border-slate-200 overflow-auto max-h-44">
                        {JSON.stringify(
                          Object.fromEntries([
                            ...Object.entries(snapshot?.chargers || {})
                              .filter(([, c]) => c.status !== 'AVAILABLE')
                              .map(([k, c]) => [k, `${c.status} (${c.occupied_by || c.reserved_by || '-'})`]),
                            ...Object.entries(snapshot?.waiting_bays || {})
                              .filter(([, w]) => w.status !== 'AVAILABLE')
                              .map(([k, w]) => [k, `${w.status} (${w.occupied_by || w.reserved_by || '-'})`]),
                          ]),
                          null,
                          2,
                        )}
                      </pre>
                    </div>
                  )}
                  <div>
                    <h3 className="font-semibold text-sm text-slate-900 mb-2">Safety Zones</h3>
                    <pre className="text-xs font-mono bg-slate-50 text-slate-800 p-3 rounded-lg border border-slate-200 overflow-auto max-h-44">
                      {JSON.stringify(
                        {
                          blocked_zones: snapshot?.traffic.blocked_zones || {},
                        },
                        null,
                        2,
                      )}
                    </pre>
                  </div>
                </div>
              </div>

              {snapshot?.work_stations && Object.keys(snapshot.work_stations).length > 0 && (
                <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm">
                  <h3 className="font-semibold text-sm text-slate-900 mb-3">Inbound &amp; Sorting Bay Physical Occupancy (OBB Resource Manager)</h3>
                  <div className="grid grid-cols-2 sm:grid-cols-4 lg:grid-cols-7 gap-2.5 text-xs">
                    {Object.entries(snapshot.work_stations).map(([sid, ws]) => (
                      <div key={sid} className="p-2.5 rounded-lg bg-slate-50 border border-slate-200">
                        <div className="flex items-center justify-between mb-1">
                          <span className="font-mono font-bold text-slate-800 text-[11px]">{sid}</span>
                          <span
                            className={`text-[10px] font-semibold ${
                              ws.status === 'AVAILABLE'
                                ? 'text-emerald-700'
                                : ws.status === 'BLOCKED'
                                  ? 'text-red-600'
                                  : 'text-amber-700'
                            }`}
                          >
                            {ws.status}
                          </span>
                        </div>
                        <div className="text-[10px] font-mono text-slate-500 truncate">
                          {ws.occupied_by ? `Occ: ${ws.occupied_by}` : ws.reserved_by ? `Res: ${ws.reserved_by}` : 'Free'}
                        </div>
                      </div>
                    ))}
                  </div>
                </div>
              )}
            </div>
          )}

          {/* 6. CHARGING MANAGEMENT (Standardized Amber Charger Identity + 6 Status Borders/Badges) */}
          {page === 'charging' && (
            <div className="space-y-6">
              <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-4">
                {Object.entries(snapshot?.chargers || {}).map(([cid, ch]) => {
                  const vis = getChargerVisual(ch.status);
                  return (
                    <div
                      key={cid}
                      className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm space-y-1.5"
                      style={{ borderTopWidth: 3, borderTopColor: vis.border }}
                    >
                      <div className="flex items-center justify-between">
                        <span className="font-mono font-bold text-slate-900 flex items-center gap-1.5">
                          <span className="text-amber-600">⚡</span> {cid}
                        </span>
                        <span className={`text-[11px] px-2 py-0.5 rounded border font-semibold ${vis.badgeClass}`}>
                          {ch.status}
                        </span>
                      </div>
                      <p className="text-xs text-slate-500 font-mono">Coord: ({ch.x.toFixed(1)}, {ch.y.toFixed(1)})</p>
                      <p className="text-xs text-slate-700">
                        Reserved: <span className="font-mono font-semibold text-blue-700">{ch.reserved_by || 'None'}</span>
                      </p>
                      <p className="text-xs text-slate-700">
                        Physical Occupant: <span className="font-mono font-semibold text-amber-800">{ch.occupied_by || 'Empty'}</span>
                      </p>
                      {ch.mission_id && (
                        <p className="text-[11px] text-slate-500 font-mono">Mission: {ch.mission_id}</p>
                      )}
                      {ch.blocked_reason && (
                        <p className="text-[11px] text-red-600 font-medium">{ch.blocked_reason}</p>
                      )}
                    </div>
                  );
                })}
              </div>

              {(snapshot?.charging_queue || []).length > 0 && (
                <div className="bg-amber-50 border border-amber-300 rounded-xl p-4 shadow-sm">
                  <h3 className="font-semibold text-sm text-amber-900 mb-2">
                    Charging Queue ({snapshot?.charging_queue?.length} waiting)
                  </h3>
                  <div className="flex flex-wrap gap-2 text-xs font-mono">
                    {snapshot?.charging_queue?.map((q) => (
                      <span key={q.robot_id} className="px-2.5 py-1 rounded-lg bg-white border border-amber-300 text-slate-800">
                        #{q.position} {q.robot_id} · {q.battery_pct.toFixed(1)}% · {q.is_manual ? 'manual' : 'auto'} · {q.waited_s.toFixed(0)}s
                      </span>
                    ))}
                  </div>
                </div>
              )}

              <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm">
                <h3 className="font-semibold text-sm text-slate-900 mb-3">Fleet Battery Health &amp; Charging Controls</h3>
                <div className="grid grid-cols-1 md:grid-cols-2 lg:grid-cols-3 gap-3">
                  {robots.map((r) => (
                    <div key={r.robot_id} className="p-3 rounded-lg bg-slate-50 border border-slate-200 flex items-center justify-between gap-2">
                      <div>
                        <div className="font-mono font-bold text-sm text-slate-900 flex items-center gap-2">
                          <span
                            className="w-2.5 h-2.5 rounded-full shrink-0"
                            style={{ backgroundColor: getRobotColor(r.robot_id) }}
                          />
                          {r.robot_id}
                        </div>
                        <div className="text-xs text-slate-600">
                          {r.battery_pct.toFixed(1)}% · {r.battery_voltage}V · {r.is_charging ? 'CHARGING' : r.state}
                        </div>
                        {r.idle_reason && (
                          <div className="text-[10px] font-mono text-amber-800 mt-0.5">{r.idle_reason}</div>
                        )}
                      </div>
                      <button
                        onClick={async () => notify(await api.sendToCharger(r.robot_id))}
                        disabled={!live}
                        className="px-3 py-1.5 rounded-lg bg-amber-600 hover:bg-amber-700 text-xs font-semibold text-white disabled:opacity-40 shadow-sm"
                      >
                        Charge
                      </button>
                    </div>
                  ))}
                </div>
              </div>

              {snapshot?.waiting_bays && Object.keys(snapshot.waiting_bays).length > 0 && (
                <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm">
                  <h3 className="font-semibold text-sm text-slate-900 mb-3">Waiting Bays Resource Status</h3>
                  <div className="grid grid-cols-2 sm:grid-cols-3 lg:grid-cols-6 gap-2.5 text-xs">
                    {Object.entries(snapshot.waiting_bays).map(([wid, wb]) => (
                      <div key={wid} className="p-2.5 rounded-lg bg-slate-50 border border-slate-200">
                        <div className="flex items-center justify-between mb-1">
                          <span className="font-mono font-bold text-slate-800">{wid}</span>
                          <span
                            className={`text-[10px] font-semibold ${
                              wb.status === 'AVAILABLE'
                                ? 'text-slate-600'
                                : wb.status === 'BLOCKED'
                                  ? 'text-red-600'
                                  : wb.status === 'VACATING'
                                    ? 'text-teal-700'
                                    : 'text-blue-700'
                            }`}
                          >
                            {wb.status}
                          </span>
                        </div>
                        <div className="text-[10px] font-mono text-slate-500 truncate">
                          {wb.occupied_by ? `Occ: ${wb.occupied_by}` : wb.reserved_by ? `Res: ${wb.reserved_by}` : 'Free'}
                        </div>
                      </div>
                    ))}
                  </div>
                </div>
              )}
            </div>
          )}

          {/* 7. ANALYTICS */}
          {page === 'analytics' && (
            <div className="space-y-6">
              <div className="grid grid-cols-2 lg:grid-cols-5 gap-4">
                <KpiCard label="Throughput" value={`${snapshot?.amr_metrics?.throughput_tasks_per_hr ?? 0} /hr`} sub={`${snapshot?.task_metrics.completed_tasks ?? 0} completed (${snapshot?.task_metrics.success_rate_pct ?? 0}%)`} />
                <KpiCard label="Avg Completion" value={`${snapshot?.task_metrics.avg_completion_time_s ?? 0}s`} sub={`Mode: ${snapshot?.coordination_mode || 'amr_intelligent'}`} />
                <KpiCard label="Loaded / Empty Dist" value={`${snapshot?.amr_metrics?.loaded_distance_m ?? 0} / ${snapshot?.amr_metrics?.empty_distance_m ?? 0} m`} sub={`Deadhead: ${snapshot?.amr_metrics?.deadhead_ratio_pct ?? 0}%`} />
                <KpiCard label="Fleet Utilization" value={`${snapshot?.amr_metrics?.fleet_utilization_pct ?? 0}%`} sub={`Total replans: ${snapshot?.amr_metrics?.total_replans ?? 0}`} />
                <KpiCard label="Total Waiting Time" value={`${snapshot?.amr_metrics?.total_waiting_time_s ?? robots.reduce((s, r) => s + r.waiting_time_s, 0).toFixed(1)} s`} sub={`Blocked aisles: ${snapshot?.amr_metrics?.blocked_aisle_count ?? 0}`} />
              </div>

              {/* Full 1 Hz System Resource Trend Chart (5m / 15m / 30m) */}
              <SystemResourcesPanel />

              <div className="bg-white border border-[#E2E8F0] rounded-xl p-5 shadow-sm">
                <h3 className="font-semibold text-sm text-slate-900 mb-3">Per-Robot Productivity &amp; Odometer Breakdown</h3>
                <div className="grid grid-cols-1 md:grid-cols-2 lg:grid-cols-3 gap-3 text-xs">
                  {robots.map((r) => (
                    <div key={r.robot_id} className="p-3 rounded-lg bg-slate-50 border border-slate-200 flex items-center justify-between font-mono">
                      <span className="flex items-center gap-2 font-bold text-slate-900">
                        <span
                          className="w-2.5 h-2.5 rounded-full shrink-0"
                          style={{ backgroundColor: getRobotColor(r.robot_id) }}
                        />
                        {r.robot_id}
                      </span>
                      <span className="text-slate-700">
                        {snapshot?.task_metrics.per_robot_completed?.[r.robot_id] ?? 0} tasks · L:{(r.loaded_distance_m ?? 0).toFixed(1)}m E:{(r.empty_distance_m ?? 0).toFixed(1)}m · util {(r.utilization_pct ?? 0).toFixed(0)}% · replans {r.replan_count ?? 0}
                      </span>
                    </div>
                  ))}
                </div>
              </div>
            </div>
          )}

          {/* 8. EVENT LOGS */}
          {page === 'logs' && (
            <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm space-y-4">
              <div className="flex flex-wrap items-center gap-2">
                {(rmfEnabled
                  ? ['ALL', 'TASK', 'TRAFFIC', 'CHARGING', 'SAFETY', 'RMF', 'SYSTEM']
                  : ['ALL', 'TASK', 'TRAFFIC', 'CHARGING', 'DOCKING', 'SAFETY', 'SYSTEM']
                ).map((cat) => (
                  <button
                    key={cat}
                    onClick={() => setLogFilter(cat)}
                    className={`px-3 py-1 rounded-lg text-xs font-semibold border transition ${
                      logFilter === cat
                        ? 'bg-blue-600 text-white border-blue-600'
                        : 'bg-white text-slate-600 border-slate-200 hover:bg-slate-50'
                    }`}
                  >
                    {cat}
                  </button>
                ))}
              </div>
              <div className="space-y-1.5 font-mono text-xs max-h-[600px] overflow-auto">
                {(snapshot?.events || [])
                  .filter((e) => logFilter === 'ALL' || e.category === logFilter)
                  .map((ev, i) => (
                    <div key={i} className="p-2.5 rounded bg-slate-50 border border-slate-200 flex items-start gap-3">
                      <span className="text-slate-500 shrink-0">{new Date(ev.timestamp * 1000).toLocaleTimeString()}</span>
                      <span
                        className={`px-1.5 py-0.5 rounded text-[10px] font-bold shrink-0 border ${
                          ev.level === 'WARN'
                            ? 'bg-amber-50 text-amber-800 border-amber-300'
                            : ev.level === 'ERROR'
                              ? 'bg-red-50 text-red-700 border-red-300'
                              : 'bg-blue-50 text-blue-700 border-blue-200'
                        }`}
                      >
                        {ev.category}
                      </span>
                      <span className="text-slate-800">{ev.message}</span>
                    </div>
                  ))}
              </div>
            </div>
          )}

          {/* 9. SETTINGS */}
          {page === 'settings' && (
            <div className="grid grid-cols-1 lg:grid-cols-2 gap-6">
              <div className="bg-white border border-[#E2E8F0] rounded-xl p-5 shadow-sm space-y-3 text-xs">
                <h3 className="font-semibold text-sm text-slate-900 flex items-center gap-2">
                  <Cpu className="w-4 h-4 text-blue-600" /> Active System Configuration
                </h3>
                <InfoRow label="Fleet Name" value={snapshot?.fleet_name || 'warehouse_amr_fleet'} />
                <InfoRow label="Active Profile" value={snapshot?.profile_name || 'standard_5'} />
                <InfoRow label="Warehouse Layout" value={snapshot?.warehouse_layout || 'warehouse_large'} />
                <InfoRow label="Simulation Engine" value={snapshot?.sim_engine || 'gazebo'} />
                <InfoRow label="ROS_DOMAIN_ID" value={String(snapshot?.ros_domain_id ?? 77)} />
                <InfoRow
                  label="Navigation Architecture"
                  value={rmfEnabled ? 'Open-RMF Legacy Mode' : 'Nav2-Native (RMF Off)'}
                />
                <InfoRow
                  label="Global Planner / Controller"
                  value={`${(snapshot?.planner_type || 'navfn').toUpperCase()} / ${(snapshot?.controller_type || 'mppi').toUpperCase()}`}
                />
                {rmfEnabled && (
                  <>
                    <InfoRow
                      label="Open-RMF EasyFullControl"
                      value={
                        snapshot?.rmf_adapter_active
                          ? `ACTIVE (${snapshot?.rmf_metrics?.participants_count ?? 0} participants, ${snapshot?.rmf_metrics?.itinerary_updates ?? 0} itineraries)`
                          : 'STANDBY'
                      }
                    />
                    <InfoRow label="RMF Tasks Dispatched" value={`${snapshot?.rmf_metrics?.tasks_dispatched ?? 0} (bids: ${snapshot?.rmf_metrics?.bids_received ?? 0})`} />
                  </>
                )}
                <InfoRow label="Task RNG Seed" value={String(snapshot?.task_seed ?? 42)} />
                <InfoRow label="UI Theme" value="Industrial Light (Default)" />
              </div>

              <div className="bg-white border border-[#E2E8F0] rounded-xl p-5 shadow-sm space-y-4 text-xs">
                <h3 className="font-semibold text-sm text-slate-900 flex items-center gap-2">
                  <ShieldAlert className="w-4 h-4 text-amber-600" /> Safety &amp; Hardware Notice
                </h3>
                <div className="p-3 rounded-lg bg-amber-50 border border-amber-300 text-amber-900 space-y-1">
                  <div className="font-semibold flex items-center gap-1.5">
                    <AlertTriangle className="w-4 h-4 text-amber-600" /> Software Stop ≠ Hardware E-Stop
                  </div>
                  <p>
                    Stop Robot and Stop Fleet controls execute software navigation stops in simulation.
                    Real AMR deployment (Phase 8+) requires dedicated physical SIL/PL-rated emergency stop hardware.
                  </p>
                </div>

                <div className="space-y-2 pt-2 border-t border-slate-200">
                  <div className="text-slate-600 font-semibold">Operational Profile Notice</div>
                  <button disabled className="w-full py-2 px-3 rounded-lg bg-slate-100 border border-slate-200 text-slate-500 cursor-not-allowed flex items-center justify-between">
                    <span>Switch Profile (5-Robot Standard / 1-Robot Debug)</span>
                    <span className="text-[10px]">Use CLI: make demo-5-gpu / demo-1-gpu</span>
                  </button>
                  <button disabled className="w-full py-2 px-3 rounded-lg bg-slate-100 border border-slate-200 text-slate-500 cursor-not-allowed flex items-center justify-between">
                    <span>Real Hardware ESP32-S3 Firmware Control</span>
                    <span className="text-[10px]">Phase 8 Deferred</span>
                  </button>
                </div>
              </div>
            </div>
          )}
        </main>
      </div>
    </div>
  );
}

function KpiCard({ label, value, sub }: { label: string; value: string; sub: string }) {
  return (
    <div className="bg-white border border-[#E2E8F0] rounded-xl p-4 shadow-sm">
      <div className="text-xs text-slate-500 font-medium">{label}</div>
      <div className="text-2xl font-bold text-slate-900 mt-1 font-mono">{value}</div>
      <div className="text-[11px] text-slate-500 mt-1">{sub}</div>
    </div>
  );
}

function InfoRow({ label, value }: { label: string; value: string }) {
  return (
    <div className="flex items-center justify-between py-1 border-b border-slate-100">
      <span className="text-slate-500">{label}</span>
      <span className="font-mono text-slate-900">{value}</span>
    </div>
  );
}
