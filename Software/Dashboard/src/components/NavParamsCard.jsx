import React, { useState, useEffect, useCallback } from "react";
import {
  SlidersHorizontal,
  ChevronDown,
  ChevronRight,
  Save,
  RotateCcw,
  RefreshCw,
  AlertTriangle,
} from "lucide-react";

const MECANUM_DEFAULTS = {
  half_length_x: 0.12,
  half_width_y: 0.125,
  footprint: "[[0.12, 0.125], [0.12, -0.125], [-0.12, -0.125], [-0.12, 0.125]]",
  local_inflation_radius: 0.18,
  global_inflation_radius: 0.18,
  cost_scaling_factor: 3.0,
  max_vel_x: 0.22,
  max_vel_theta: 0.8,
  xy_goal_tolerance: 0.15,
  yaw_goal_tolerance: 0.2,
};

function buildRectFootprint(hx, hy) {
  const x = Number(hx);
  const y = Number(hy);
  if (!Number.isFinite(x) || !Number.isFinite(y)) return MECANUM_DEFAULTS.footprint;
  const rx = Math.round(x * 10000) / 10000;
  const ry = Math.round(y * 10000) / 10000;
  return JSON.stringify([
    [rx, ry],
    [rx, -ry],
    [-rx, -ry],
    [-rx, ry],
  ]);
}

export default function NavParamsCard({ backendUrl, isNavActive = false }) {
  const [expanded, setExpanded] = useState(false);
  const [params, setParams] = useState(MECANUM_DEFAULTS);
  const [applyLive, setApplyLive] = useState(true);
  const [loading, setLoading] = useState(false);
  const [saving, setSaving] = useState(false);
  const [feedback, setFeedback] = useState(null);

  const fetchParams = useCallback(async () => {
    setLoading(true);
    try {
      const res = await fetch(`${backendUrl}/api/nav_params?t=${Date.now()}`);
      const data = await res.json();
      if (res.ok && data.success && data.params) {
        setParams((prev) => ({ ...prev, ...data.params }));
      }
    } catch (err) {
      setFeedback({ type: "error", text: "Could not load navigation_real.yaml: " + err.message });
    } finally {
      setLoading(false);
    }
  }, [backendUrl]);

  useEffect(() => {
    fetchParams();
  }, [fetchParams]);

  function handleHalfExtentChange(field, rawValue) {
    const num = parseFloat(rawValue);
    setParams((prev) => {
      const next = { ...prev, [field]: rawValue };
      const hx = field === "half_length_x" ? num : parseFloat(prev.half_length_x);
      const hy = field === "half_width_y" ? num : parseFloat(prev.half_width_y);
      if (Number.isFinite(hx) && Number.isFinite(hy) && hx > 0 && hy > 0) {
        next.footprint = buildRectFootprint(hx, hy);
      }
      return next;
    });
  }

  function handleFootprintStringChange(val) {
    setParams((prev) => {
      const next = { ...prev, footprint: val };
      try {
        const pts = JSON.parse(val);
        if (Array.isArray(pts) && pts.length >= 3) {
          const xs = pts.map((p) => Math.abs(Number(p[0]))).filter(Number.isFinite);
          const ys = pts.map((p) => Math.abs(Number(p[1]))).filter(Number.isFinite);
          if (xs.length && ys.length) {
            next.half_length_x = Math.max(...xs);
            next.half_width_y = Math.max(...ys);
          }
        }
      } catch (_) {}
      return next;
    });
  }

  function handleResetMecanum() {
    setParams((prev) => ({ ...prev, ...MECANUM_DEFAULTS }));
    setFeedback({ type: "info", text: "Loaded Mecanum defaults in form. Click Save to apply to YAML." });
  }

  async function handleSave(e) {
    e.preventDefault();
    setSaving(true);
    setFeedback(null);
    try {
      const payload = {
        footprint: params.footprint,
        half_length_x: parseFloat(params.half_length_x),
        half_width_y: parseFloat(params.half_width_y),
        local_inflation_radius: parseFloat(params.local_inflation_radius),
        global_inflation_radius: parseFloat(params.global_inflation_radius),
        cost_scaling_factor: parseFloat(params.cost_scaling_factor),
        max_vel_x: parseFloat(params.max_vel_x),
        max_vel_theta: parseFloat(params.max_vel_theta),
        xy_goal_tolerance: parseFloat(params.xy_goal_tolerance),
        yaw_goal_tolerance: parseFloat(params.yaw_goal_tolerance),
        apply_live: applyLive,
      };
      const res = await fetch(`${backendUrl}/api/nav_params`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      const data = await res.json();
      if (res.ok && data.success) {
        if (data.params) setParams((prev) => ({ ...prev, ...data.params }));
        setFeedback({ type: "success", text: data.message || "Parameters saved." });
      } else {
        setFeedback({ type: "error", text: data.error || "Failed to save parameters." });
      }
    } catch (err) {
      setFeedback({ type: "error", text: "Save error: " + err.message });
    } finally {
      setSaving(false);
    }
  }

  const hx = parseFloat(params.half_length_x) || 0;
  const hy = parseFloat(params.half_width_y) || 0;
  const inscribedRadius = Math.min(hx, hy);
  const circumscribedRadius = Math.hypot(hx, hy);
  const localInf = parseFloat(params.local_inflation_radius) || 0;
  const globalInf = parseFloat(params.global_inflation_radius) || 0;
  const inflationWarning =
    inscribedRadius > 0 && (localInf < inscribedRadius || globalInf < inscribedRadius);

  return (
    <section className="card-minimal bg-dark-900/75 border-slate-800/90">
      {/* Collapsible Header */}
      <button
        type="button"
        onClick={() => setExpanded((v) => !v)}
        className="w-full flex items-center justify-between gap-3 text-left group"
        aria-expanded={expanded}
      >
        <div className="flex items-center gap-2.5 min-w-0">
          <div className="p-1.5 rounded-lg bg-cyan-500/10 border border-cyan-500/25 text-cyan-400">
            <SlidersHorizontal className="w-4 h-4" />
          </div>
          <div className="min-w-0">
            <div className="flex items-center gap-2 flex-wrap">
              <h3 className="text-sm font-semibold text-slate-100 group-hover:text-cyan-300 transition-colors">
                Nav2 Footprint &amp; Costmap Parameters
              </h3>
              <span className="pill-cyan text-[10px] py-0.5 px-2">navigation_real.yaml</span>
            </div>
            <p className="text-xs text-slate-400 truncate mt-0.5">
              Footprint: {(hx * 2).toFixed(2)}×{(hy * 2).toFixed(2)} m · Local Inf: {localInf.toFixed(2)} m · Global Inf: {globalInf.toFixed(2)} m · Max Vel: {Number(params.max_vel_x).toFixed(2)} m/s
            </p>
          </div>
        </div>

        <div className="flex items-center gap-2 shrink-0">
          <span className="text-xs text-slate-400 hidden sm:inline">
            {expanded ? "Hide" : "Edit Params"}
          </span>
          {expanded ? (
            <ChevronDown className="w-4 h-4 text-slate-400 group-hover:text-white" />
          ) : (
            <ChevronRight className="w-4 h-4 text-slate-400 group-hover:text-white" />
          )}
        </div>
      </button>

      {/* Collapsible Body */}
      {expanded && (
        <form onSubmit={handleSave} className="mt-4 pt-4 border-t border-slate-800/80 flex flex-col gap-4">
          {/* Footprint Geometry */}
          <div className="p-3.5 rounded-xl bg-dark-950/60 border border-slate-800/80 flex flex-col gap-3">
            <div className="flex flex-wrap items-center justify-between gap-2">
              <div>
                <h4 className="text-xs font-semibold text-slate-200 uppercase tracking-wider">
                  Robot Footprint (base_link)
                </h4>
                <p className="text-[11px] text-slate-400 mt-0.5">
                  Inscribed: <span className="font-mono text-cyan-300">{inscribedRadius.toFixed(3)} m</span> · Circumscribed:{" "}
                  <span className="font-mono text-cyan-300">{circumscribedRadius.toFixed(3)} m</span> · Box:{" "}
                  <span className="font-mono text-slate-200">{(hx * 2).toFixed(3)} × {(hy * 2).toFixed(3)} m</span>
                </p>
              </div>
              <button
                type="button"
                onClick={handleResetMecanum}
                className="btn-secondary text-xs py-1 px-2.5"
                title="Reset to calibrated mecanum dimensions"
              >
                <RotateCcw className="w-3 h-3" />
                <span>Mecanum Defaults</span>
              </button>
            </div>

            <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-3">
              <div>
                <label className="text-xs text-slate-400 block mb-1">Half-Length X (m)</label>
                <input
                  type="number"
                  step="0.005"
                  min="0.03"
                  max="1.0"
                  value={params.half_length_x}
                  onChange={(e) => handleHalfExtentChange("half_length_x", e.target.value)}
                  className="input-minimal text-xs font-mono"
                />
              </div>

              <div>
                <label className="text-xs text-slate-400 block mb-1">Half-Width Y (m)</label>
                <input
                  type="number"
                  step="0.005"
                  min="0.03"
                  max="1.0"
                  value={params.half_width_y}
                  onChange={(e) => handleHalfExtentChange("half_width_y", e.target.value)}
                  className="input-minimal text-xs font-mono"
                />
              </div>

              <div className="sm:col-span-2">
                <label className="text-xs text-slate-400 block mb-1">Footprint Polygon (JSON)</label>
                <input
                  type="text"
                  value={params.footprint}
                  onChange={(e) => handleFootprintStringChange(e.target.value)}
                  className="input-minimal text-xs font-mono"
                />
              </div>
            </div>
          </div>

          {/* Costmap Inflation & Controller Limits */}
          <div className="grid grid-cols-1 sm:grid-cols-2 lg:grid-cols-4 gap-3">
            <div>
              <label className="text-xs text-slate-400 block mb-1">Local Inflation Radius (m)</label>
              <input
                type="number"
                step="0.01"
                min="0.05"
                max="2.0"
                value={params.local_inflation_radius}
                onChange={(e) => setParams({ ...params, local_inflation_radius: e.target.value })}
                className="input-minimal text-xs font-mono"
              />
            </div>

            <div>
              <label className="text-xs text-slate-400 block mb-1">Global Inflation Radius (m)</label>
              <input
                type="number"
                step="0.01"
                min="0.05"
                max="2.0"
                value={params.global_inflation_radius}
                onChange={(e) => setParams({ ...params, global_inflation_radius: e.target.value })}
                className="input-minimal text-xs font-mono"
              />
            </div>

            <div>
              <label className="text-xs text-slate-400 block mb-1">Cost Scaling Factor</label>
              <input
                type="number"
                step="0.5"
                min="0.1"
                max="20.0"
                value={params.cost_scaling_factor}
                onChange={(e) => setParams({ ...params, cost_scaling_factor: e.target.value })}
                className="input-minimal text-xs font-mono"
              />
            </div>

            <div>
              <label className="text-xs text-slate-400 block mb-1">Max Linear Vel X (m/s)</label>
              <input
                type="number"
                step="0.02"
                min="0.05"
                max="1.5"
                value={params.max_vel_x}
                onChange={(e) => setParams({ ...params, max_vel_x: e.target.value })}
                className="input-minimal text-xs font-mono"
              />
            </div>

            <div>
              <label className="text-xs text-slate-400 block mb-1">Max Angular Vel (rad/s)</label>
              <input
                type="number"
                step="0.05"
                min="0.1"
                max="3.5"
                value={params.max_vel_theta}
                onChange={(e) => setParams({ ...params, max_vel_theta: e.target.value })}
                className="input-minimal text-xs font-mono"
              />
            </div>

            <div>
              <label className="text-xs text-slate-400 block mb-1">XY Goal Tolerance (m)</label>
              <input
                type="number"
                step="0.01"
                min="0.02"
                max="1.0"
                value={params.xy_goal_tolerance}
                onChange={(e) => setParams({ ...params, xy_goal_tolerance: e.target.value })}
                className="input-minimal text-xs font-mono"
              />
            </div>

            <div>
              <label className="text-xs text-slate-400 block mb-1">Yaw Goal Tolerance (rad)</label>
              <input
                type="number"
                step="0.05"
                min="0.02"
                max="3.14"
                value={params.yaw_goal_tolerance}
                onChange={(e) => setParams({ ...params, yaw_goal_tolerance: e.target.value })}
                className="input-minimal text-xs font-mono"
              />
            </div>
          </div>

          {inflationWarning && (
            <div className="p-2.5 rounded-lg bg-amber-500/10 border border-amber-500/30 text-amber-300 text-xs flex items-center gap-2">
              <AlertTriangle className="w-4 h-4 shrink-0" />
              <span>
                Inflation radius should be greater than inscribed radius ({inscribedRadius.toFixed(3)} m) — recommended ≥{" "}
                {(circumscribedRadius + 0.01).toFixed(2)} m.
              </span>
            </div>
          )}

          {/* Footer Controls */}
          <div className="flex flex-wrap items-center justify-between gap-3 pt-1">
            <label className="flex items-center gap-2 text-xs text-slate-300 cursor-pointer select-none">
              <input
                type="checkbox"
                checked={applyLive}
                onChange={(e) => setApplyLive(e.target.checked)}
                className="rounded bg-dark-850 border-slate-700 text-cyan-500 focus:ring-0"
              />
              <span>
                Apply live via <code className="text-cyan-300">ros2 param set</code> if Nav2 is active
                {isNavActive ? " (Active)" : ""}
              </span>
            </label>

            <div className="flex items-center gap-2">
              <button
                type="button"
                onClick={fetchParams}
                disabled={loading || saving}
                className="btn-secondary text-xs py-1.5 px-3"
              >
                <RefreshCw className={`w-3.5 h-3.5 ${loading ? "animate-spin" : ""}`} />
                <span>Reload</span>
              </button>

              <button
                type="submit"
                disabled={saving}
                className="btn-primary text-xs py-1.5 px-4"
              >
                <Save className="w-3.5 h-3.5" />
                <span>{saving ? "Saving..." : "Save & Apply"}</span>
              </button>
            </div>
          </div>

          {feedback && (
            <div
              className={`p-2.5 rounded-lg text-xs font-medium border ${
                feedback.type === "success"
                  ? "bg-emerald-500/10 border-emerald-500/30 text-emerald-300"
                  : feedback.type === "info"
                  ? "bg-cyan-500/10 border-cyan-500/30 text-cyan-300"
                  : "bg-rose-500/10 border-rose-500/30 text-rose-300"
              }`}
            >
              {feedback.text}
            </div>
          )}
        </form>
      )}
    </section>
  );
}
