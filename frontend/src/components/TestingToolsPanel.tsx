import React, { useState } from 'react';
import { ChevronDown, ChevronRight, Download, FlaskConical, Play, RotateCcw } from 'lucide-react';
import { api } from '../api';
import type { FleetSnapshot } from '../types';

interface TestingToolsPanelProps {
  snapshot: FleetSnapshot | null;
  live: boolean;
  onNotify: (res: { success: boolean; message: string }) => void;
}

const SCENARIO_OPTIONS = [
  { id: 'standard', label: 'Standard Seeded Orders' },
  { id: 'wide_passing', label: 'S3 — Wide Corridor Passing' },
  { id: 'narrow_aisle', label: 'S4 — Narrow Corridor Coordination' },
  { id: 'intersection', label: 'S6 — Intersection Conflict' },
];

export const TestingToolsPanel: React.FC<TestingToolsPanelProps> = ({ snapshot, live, onNotify }) => {
  // Collapsed by default so operational Dashboard stays clean and uncluttered
  const [open, setOpen] = useState(false);
  const [scenario, setScenario] = useState('standard');
  const [seed, setSeed] = useState(42);
  const [busy, setBusy] = useState(false);
  const [confirmReset, setConfirmReset] = useState(false);

  const tm = snapshot?.task_metrics;
  const totalTasks = tm?.total_tasks ?? 0;
  const completedTasks = tm?.completed_tasks ?? 0;
  const progressPct = totalTasks > 0 ? Math.min(100, Math.round((completedTasks / totalTasks) * 100)) : 0;

  const collisions = snapshot?.traffic?.collision_count ?? 0;
  const navDetours = (snapshot?.traffic as { nav_detour_count?: number } | undefined)?.nav_detour_count ?? 0;
  const dockRecs = snapshot?.docking_records ?? [];
  const dockVerified = dockRecs.filter((r) => r.verified).length;
  const maxYawErr = dockRecs.reduce((acc, r) => Math.max(acc, Math.abs(r.yaw_err_deg)), 0);
  const dockFails = Object.values(snapshot?.robots || {}).filter((r) => r.state === 'DOCKING_FAILED').length;
  const anomalyCount = collisions + navDetours + dockFails;

  const handleCreateBatch = async (count: 1 | 3 | 5 | 10) => {
    setBusy(true);
    try {
      const res = await api.createBatchOrders(count, seed, scenario);
      onNotify(res);
    } finally {
      setBusy(false);
    }
  };

  const handleReset = async () => {
    setBusy(true);
    try {
      const res = await api.resetTestingSession();
      onNotify(res);
      setConfirmReset(false);
    } finally {
      setBusy(false);
    }
  };

  const handleExport = () => {
    if (!snapshot) return;
    const payload = {
      exported_at: new Date().toISOString(),
      scenario,
      seed,
      sim_time_s: snapshot.sim_time_s,
      task_metrics: snapshot.task_metrics,
      amr_metrics: snapshot.amr_metrics,
      traffic: {
        collision_count: snapshot.traffic.collision_count,
        deadlock_count: snapshot.traffic.deadlock_count,
        min_obb_clearance_m: snapshot.traffic.min_obb_clearance_m,
        active_conflict_count: snapshot.traffic.active_conflict_count,
      },
      docking_records: dockRecs,
      system_metrics: snapshot.system_metrics,
    };
    const blob = new Blob([JSON.stringify(payload, null, 2)], { type: 'application/json' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `amr_test_run_${scenario}_s${seed}_${Date.now()}.json`;
    a.click();
    URL.revokeObjectURL(url);
    onNotify({ success: true, message: 'Exported test session JSON.' });
  };

  return (
    <div className="bg-white border border-[#E2E8F0] rounded-xl shadow-sm overflow-hidden">
      <button
        type="button"
        onClick={() => setOpen((v) => !v)}
        className="w-full px-4 py-2.5 flex items-center justify-between text-xs font-semibold text-slate-800 hover:bg-slate-50 transition"
      >
        <span className="flex items-center gap-2">
          {open ? <ChevronDown className="w-3.5 h-3.5 text-slate-500" /> : <ChevronRight className="w-3.5 h-3.5 text-slate-500" />}
          <FlaskConical className="w-3.5 h-3.5 text-blue-600" />
          <span>Testing Tools</span>
          <span className="text-[10px] font-normal text-slate-500">
            (Quick Orders 1/3/5/10 · Docking &amp; Anomaly Summary · Export)
          </span>
        </span>
        <span className="flex items-center gap-2 font-mono text-[10px]">
          <span className="px-1.5 py-0.5 rounded bg-slate-100 text-slate-700">
            Tasks {completedTasks}/{totalTasks}
          </span>
          {dockRecs.length > 0 && (
            <span className="px-1.5 py-0.5 rounded bg-emerald-50 text-emerald-700 border border-emerald-200">
              Dock {dockVerified}/{dockRecs.length} (max {maxYawErr.toFixed(1)}°)
            </span>
          )}
          <span
            className={`px-1.5 py-0.5 rounded ${
              anomalyCount > 0 ? 'bg-red-50 text-red-700 border border-red-200' : 'bg-slate-100 text-slate-600'
            }`}
          >
            Anomalies {anomalyCount}
          </span>
        </span>
      </button>

      {open && (
        <div className="px-4 py-3 border-t border-[#E2E8F0] bg-slate-50/60 space-y-3 text-xs">
          <div className="grid grid-cols-1 md:grid-cols-4 gap-3 items-end">
            <div>
              <label className="block text-[10px] uppercase font-semibold text-slate-500 mb-1">Scenario Preset</label>
              <select
                value={scenario}
                onChange={(e) => setScenario(e.target.value)}
                className="w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 text-xs text-slate-800"
              >
                {SCENARIO_OPTIONS.map((opt) => (
                  <option key={opt.id} value={opt.id}>
                    {opt.label}
                  </option>
                ))}
              </select>
            </div>

            <div>
              <label className="block text-[10px] uppercase font-semibold text-slate-500 mb-1">Reproducible Seed</label>
              <input
                type="number"
                value={seed}
                onChange={(e) => setSeed(Number(e.target.value) || 42)}
                className="w-full rounded-lg border border-slate-300 bg-white px-2.5 py-1.5 text-xs font-mono text-slate-800"
              />
            </div>

            <div className="md:col-span-2">
              <label className="block text-[10px] uppercase font-semibold text-slate-500 mb-1">
                Quick-Create Orders (Inject onto Running Sim)
              </label>
              <div className="flex flex-wrap gap-1.5">
                {([1, 3, 5, 10] as const).map((cnt) => (
                  <button
                    key={cnt}
                    type="button"
                    disabled={!live || busy}
                    onClick={() => handleCreateBatch(cnt)}
                    className="px-3 py-1.5 rounded-lg bg-blue-600 hover:bg-blue-700 text-white font-semibold text-xs flex items-center gap-1 disabled:opacity-40 shadow-sm"
                  >
                    <Play className="w-3 h-3" />+{cnt} Order{cnt > 1 ? 's' : ''}
                  </button>
                ))}
              </div>
            </div>
          </div>

          <div className="flex flex-wrap items-center justify-between gap-3 pt-1">
            <div className="flex-1 min-w-[200px]">
              <div className="flex justify-between text-[11px] text-slate-600 mb-1 font-mono">
                <span>Completion Progress: {completedTasks}/{totalTasks} ({progressPct}%)</span>
                <span>
                  OBB Col: {collisions} · Detours: {navDetours} · Dock Fails: {dockFails}
                </span>
              </div>
              <div className="w-full h-2 rounded-full bg-slate-200 overflow-hidden">
                <div
                  className="h-full bg-blue-600 transition-all duration-300"
                  style={{ width: `${progressPct}%` }}
                />
              </div>
            </div>

            <div className="flex items-center gap-2">
              <button
                type="button"
                disabled={!snapshot}
                onClick={handleExport}
                className="px-3 py-1.5 rounded-lg border border-slate-300 bg-white hover:bg-slate-100 text-slate-700 font-medium flex items-center gap-1.5 disabled:opacity-40"
              >
                <Download className="w-3.5 h-3.5" />
                Export JSON
              </button>

              {!confirmReset ? (
                <button
                  type="button"
                  disabled={!live || busy}
                  onClick={() => setConfirmReset(true)}
                  className="px-3 py-1.5 rounded-lg border border-amber-300 bg-amber-50 hover:bg-amber-100 text-amber-800 font-medium flex items-center gap-1.5 disabled:opacity-40"
                >
                  <RotateCcw className="w-3.5 h-3.5" />
                  Reset Session
                </button>
              ) : (
                <div className="flex items-center gap-1.5 px-2 py-1 rounded-lg bg-red-50 border border-red-300">
                  <span className="text-[11px] text-red-700 font-semibold">Cancel active tasks?</span>
                  <button
                    type="button"
                    disabled={busy}
                    onClick={handleReset}
                    className="px-2 py-0.5 rounded bg-red-600 text-white text-[11px] font-semibold hover:bg-red-700"
                  >
                    Confirm
                  </button>
                  <button
                    type="button"
                    onClick={() => setConfirmReset(false)}
                    className="px-2 py-0.5 rounded bg-white border border-slate-300 text-slate-600 text-[11px]"
                  >
                    Cancel
                  </button>
                </div>
              )}
            </div>
          </div>
        </div>
      )}
    </div>
  );
};
