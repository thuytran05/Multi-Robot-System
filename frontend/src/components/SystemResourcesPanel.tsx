import React, { useEffect, useState } from 'react';
import { Cpu, Gauge, HardDrive, Monitor } from 'lucide-react';
import { api } from '../api';
import type { ResourceHistoryPoint, ResourceWindowReport } from '../types';

function fmtPct(v: number | null | undefined): string {
  return v === null || v === undefined ? 'N/A' : `${v.toFixed(1)}%`;
}

function fmtGb(v: number | null | undefined): string {
  return v === null || v === undefined ? 'N/A' : `${v.toFixed(2)} GB`;
}

function buildSvgPath(
  pts: ResourceHistoryPoint[],
  accessor: (p: ResourceHistoryPoint) => number | null | undefined,
  xMin: number,
  xSpan: number,
  plotX: number,
  plotY: number,
  plotW: number,
  plotH: number,
): string {
  const cmds: string[] = [];
  let inSeg = false;
  let prevTs = -1;
  for (const p of pts) {
    const val = accessor(p);
    if (val === null || val === undefined) {
      inSeg = false;
      continue;
    }
    const nx = Math.max(0, Math.min(1, (p.ts - xMin) / Math.max(1, xSpan)));
    const ny = Math.max(0, Math.min(1, val / 100));
    const sx = plotX + nx * plotW;
    const sy = plotY + plotH - ny * plotH;
    // Break line cleanly across >12s telemetry gaps so stopped periods never draw fake ramps
    const gapBreak = prevTs > 0 && p.ts - prevTs > 12;
    cmds.push(`${!inSeg || gapBreak ? 'M' : 'L'}${sx.toFixed(1)},${sy.toFixed(1)}`);
    inSeg = true;
    prevTs = p.ts;
  }
  return cmds.join(' ');
}

export const SystemResourcesPanel: React.FC<{ compact?: boolean }> = ({ compact = false }) => {
  const [windowMin, setWindowMin] = useState<5 | 15 | 30>(5);
  const [report, setReport] = useState<ResourceWindowReport | null>(null);

  useEffect(() => {
    let active = true;
    const load = () => {
      api
        .getResources(windowMin)
        .then((res) => {
          if (active) setReport(res);
        })
        .catch(() => {});
    };
    load();
    const timer = window.setInterval(load, 1000); // Independent 1 Hz refresh (decoupled from 10 Hz WS!)
    return () => {
      active = false;
      window.clearInterval(timer);
    };
  }, [windowMin]);

  const sum = report?.summary;
  const stats = report?.stats;
  const history = report?.history || [];

  const svgW = compact ? 580 : 820;
  const svgH = compact ? 175 : 220;
  const padL = 36;
  const padR = 14;
  const padT = 12;
  const padB = 24;
  const plotW = svgW - padL - padR;
  const plotH = svgH - padT - padB;

  const nowSec = history.length > 0 ? history[history.length - 1].ts : Date.now() / 1000;
  const xSpan = windowMin * 60;
  const xMin = nowSec - xSpan;

  const hostCpuPath = buildSvgPath(history, (p) => p.host_cpu_pct, xMin, xSpan, padL, padT, plotW, plotH);
  const projCpuPath = buildSvgPath(history, (p) => p.project_cpu_pct, xMin, xSpan, padL, padT, plotW, plotH);
  const hostRamPath = buildSvgPath(history, (p) => p.host_ram_pct, xMin, xSpan, padL, padT, plotW, plotH);
  const gpuUtilPath = buildSvgPath(history, (p) => p.gpu_util_pct, xMin, xSpan, padL, padT, plotW, plotH);
  const simLive = Boolean(sum?.simulation_live);

  const vramStr =
    sum?.gpu_vram_used_mib !== null && sum?.gpu_vram_used_mib !== undefined
      ? `${Math.round(sum.gpu_vram_used_mib)} / ${Math.round(sum.gpu_vram_total_mib ?? 0)} MiB`
      : 'N/A';

  return (
    <div className="bg-white border border-slate-200 rounded-xl p-4 shadow-sm space-y-3.5">
      <div className="flex flex-wrap items-center justify-between gap-2">
        <div>
          <h3 className="font-semibold text-sm text-slate-900 flex items-center gap-2">
            <Cpu className="w-4 h-4 text-blue-600" />
            System &amp; Docker Project Resources
            <span
              className={`px-2 py-0.5 rounded-full text-[10px] font-semibold border ${
                simLive
                  ? 'bg-emerald-50 text-emerald-700 border-emerald-200'
                  : 'bg-slate-100 text-slate-600 border-slate-200'
              }`}
            >
              {simLive ? 'SIM LIVE' : 'SIM STOPPED'}
            </span>
          </h3>
          <p className="text-[11px] text-slate-500">
            1 Hz per-source monotonic sampler · 10s rolling average shown with raw {windowMin}m peaks preserved
          </p>
        </div>

        <div className="flex items-center gap-1 bg-slate-100 p-0.5 rounded-lg border border-slate-200 text-xs">
          {([5, 15, 30] as const).map((m) => (
            <button
              key={m}
              type="button"
              onClick={() => setWindowMin(m)}
              className={`px-2.5 py-1 rounded-md font-medium transition ${
                windowMin === m
                  ? 'bg-white text-blue-600 shadow-sm border border-slate-200'
                  : 'text-slate-600 hover:text-slate-900'
              }`}
            >
              {m}m
            </button>
          ))}
        </div>
      </div>

      {/* Stable 10s Rolling Average + Raw Peak KPI Grid */}
      <div className="grid grid-cols-2 lg:grid-cols-5 gap-2.5 text-xs">
        <MetricPill
          icon={<Cpu className="w-3.5 h-3.5 text-blue-600" />}
          label="Host CPU (10s)"
          value={fmtPct(sum?.host_cpu_10s_pct)}
          sub={`Avg ${fmtPct(stats?.host_cpu_avg)} · Peak ${fmtPct(stats?.host_cpu_peak)}`}
          accentColor="#2563EB"
        />
        <MetricPill
          icon={<Cpu className="w-3.5 h-3.5 text-violet-600" />}
          label="Project CPU (10s)"
          value={simLive ? fmtPct(sum?.project_cpu_10s_pct) : `Idle ${fmtPct(sum?.project_cpu_current_pct)}`}
          sub={
            simLive
              ? `Avg ${fmtPct(stats?.project_cpu_avg)} · Peak ${fmtPct(stats?.project_cpu_peak)}`
              : 'Simulation stopped (backend only)'
          }
          accentColor="#7C3AED"
        />
        <MetricPill
          icon={<HardDrive className="w-3.5 h-3.5 text-teal-600" />}
          label="RAM (Host / Proj)"
          value={fmtPct(sum?.host_ram_10s_pct)}
          sub={`${fmtGb(sum?.ram_used_gb)} host · ${fmtGb(sum?.project_ram_gb)} proj`}
          accentColor="#0D9488"
        />
        <MetricPill
          icon={<Monitor className="w-3.5 h-3.5 text-amber-600" />}
          label="NVIDIA GPU (10s)"
          value={fmtPct(sum?.gpu_util_10s_pct)}
          sub={`Peak ${fmtPct(stats?.gpu_util_peak)} · VRAM ${vramStr}`}
          accentColor="#D97706"
        />
        <MetricPill
          icon={<Gauge className="w-3.5 h-3.5 text-emerald-600" />}
          label="Gazebo RTF"
          value={
            simLive && sum?.gazebo_rtf !== null && sum?.gazebo_rtf !== undefined
              ? `${sum.gazebo_rtf.toFixed(3)}×`
              : simLive
                ? 'N/A'
                : 'STOPPED'
          }
          sub={
            simLive
              ? history.length > 0
                ? `${stats?.samples ?? history.length} samples @ 1 Hz`
                : 'Collecting...'
              : 'Simulation not running'
          }
          accentColor={simLive ? '#16A34A' : '#64748B'}
        />
      </div>

      {/* Fixed 0–100% Y-Axis Trend Chart */}
      <div className="rounded-lg border border-slate-200 bg-slate-50/70 p-2">
        <div className="flex flex-wrap items-center justify-between gap-2 px-1 mb-1.5 text-[11px] text-slate-600">
          <div className="flex flex-wrap items-center gap-3">
            <LegendDot color="#2563EB" label="Host CPU %" />
            <LegendDot color="#7C3AED" label="Project CPU %" />
            <LegendDot color="#0D9488" label="Host RAM %" />
            <LegendDot color="#D97706" label="GPU Util %" />
          </div>
          <span className="font-mono text-[10px] text-slate-500">Y-Axis: 0–100% · Window: {windowMin}m</span>
        </div>

        <svg viewBox={`0 0 ${svgW} ${svgH}`} className="w-full h-auto block">
          {/* Plot background */}
          <rect x={padL} y={padT} width={plotW} height={plotH} fill="#FFFFFF" stroke="#E2E8F0" strokeWidth={1} rx={4} />

          {/* Fixed 0-100% horizontal gridlines */}
          {[0, 25, 50, 75, 100].map((pct) => {
            const y = padT + plotH - (pct / 100) * plotH;
            return (
              <g key={pct}>
                <line x1={padL} y1={y} x2={padL + plotW} y2={y} stroke="#E2E8F0" strokeWidth={1} strokeDasharray={pct === 0 || pct === 100 ? undefined : '3,3'} />
                <text x={padL - 5} y={y + 3} textAnchor="end" fontSize={9.5} fill="#64748B" fontFamily="monospace">
                  {pct}%
                </text>
              </g>
            );
          })}

          {/* Time axis labels */}
          {[0, 0.25, 0.5, 0.75, 1].map((frac) => {
            const x = padL + frac * plotW;
            const ts = xMin + frac * xSpan;
            const lbl = frac === 1 ? 'Now' : `-${Math.round((1 - frac) * windowMin * 10) / 10}m`;
            return (
              <g key={frac}>
                <line x1={x} y1={padT} x2={x} y2={padT + plotH} stroke="#F1F5F9" strokeWidth={1} />
                <text x={x} y={svgH - 6} textAnchor="middle" fontSize={9} fill="#64748B" fontFamily="monospace" data-ts={Math.round(ts)}>
                  {lbl}
                </text>
              </g>
            );
          })}

          {/* Series Paths (broken cleanly across stopped/null intervals) */}
          {hostRamPath && (
            <path fill="none" stroke="#0D9488" strokeWidth={1.6} strokeLinejoin="round" d={hostRamPath} />
          )}
          {gpuUtilPath && (
            <path fill="none" stroke="#D97706" strokeWidth={1.6} strokeLinejoin="round" d={gpuUtilPath} />
          )}
          {hostCpuPath && (
            <path fill="none" stroke="#2563EB" strokeWidth={2.0} strokeLinejoin="round" d={hostCpuPath} />
          )}
          {projCpuPath && (
            <path fill="none" stroke="#7C3AED" strokeWidth={2.0} strokeDasharray="5,3" strokeLinejoin="round" d={projCpuPath} />
          )}
        </svg>
      </div>
    </div>
  );
};

function MetricPill({
  icon,
  label,
  value,
  sub,
  accentColor,
}: {
  icon: React.ReactNode;
  label: string;
  value: string;
  sub: string;
  accentColor: string;
}) {
  return (
    <div
      className="rounded-lg bg-slate-50 border border-slate-200 px-3 py-2"
      style={{ borderLeftWidth: 3, borderLeftColor: accentColor }}
    >
      <div className="flex items-center gap-1.5 text-[11px] text-slate-500 font-medium">
        {icon}
        <span className="truncate">{label}</span>
      </div>
      <div className="text-base font-bold font-mono text-slate-900 mt-0.5">{value}</div>
      <div className="text-[10px] text-slate-500 font-mono truncate">{sub}</div>
    </div>
  );
}

function LegendDot({ color, label }: { color: string; label: string }) {
  return (
    <span className="flex items-center gap-1.5 font-medium">
      <span className="w-2.5 h-2.5 rounded-full inline-block" style={{ backgroundColor: color }} />
      {label}
    </span>
  );
}
