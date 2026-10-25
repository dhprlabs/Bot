import React, { useState, useEffect } from "react";
import {
  Gauge,
  Play,
  Square,
  ArrowUp,
  ArrowDown,
  ArrowLeftRight,
  RotateCcw,
  RotateCw,
  Box,
  Terminal,
} from "lucide-react";

export default function MotionTestTab({ backendUrl }) {
  const [running, setRunning] = useState(false);
  const [testType, setTestType] = useState("forward");
  const [testValue, setTestValue] = useState(0.5);
  const [logs, setLogs] = useState([]);
  const [actionLoading, setActionLoading] = useState(false);

  useEffect(() => {
    const interval = setInterval(async () => {
      try {
        const res = await fetch(`${backendUrl}/api/status`);
        if (res.ok) {
          const data = await res.json();
          setRunning(data.apps?.motion_test || false);
        }
        const logRes = await fetch(`${backendUrl}/api/logs/motion_test`);
        if (logRes.ok) {
          const logData = await logRes.json();
          setLogs(logData.logs || []);
        }
      } catch (e) {}
    }, 1200);
    return () => clearInterval(interval);
  }, [backendUrl]);

  async function handleStartTest(type = testType, val = testValue) {
    setActionLoading(true);
    try {
      const res = await fetch(`${backendUrl}/api/motion_test/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ test: type, value: parseFloat(val) }),
      });
      const data = await res.json();
      if (!res.ok) alert(data.message || "Failed to start test");
      else setRunning(true);
    } catch (err) {
      alert("Error starting motion test: " + err.message);
    } finally {
      setActionLoading(false);
    }
  }

  async function handleStopTest() {
    setActionLoading(true);
    try {
      await fetch(`${backendUrl}/api/motion_test/stop`, { method: "POST" });
      setRunning(false);
    } catch (err) {
      alert("Error stopping test: " + err.message);
    } finally {
      setActionLoading(false);
    }
  }

  return (
    <div className="flex flex-col gap-6">
      {/* Top Banner Control Panel */}
      <section className="card-minimal bg-dark-900/80 border-cyan-500/30">
        <div className="flex flex-col md:flex-row justify-between items-start md:items-center gap-4 pb-4 border-b border-slate-800">
          <div>
            <div className="flex items-center gap-2">
              <Gauge className="w-5 h-5 text-cyan-400" />
              <h2 className="text-base font-semibold text-white">Automated Mecanum Motion &amp; Calibration Tool</h2>
            </div>
            <p className="text-xs text-slate-400 mt-1">
              Closed-loop displacement and rotation verification tests using /cmd_vel and /odom (motion_test.py)
            </p>
          </div>

          <span className={`pill-badge ${running ? "pill-online" : "pill-offline"}`}>
            <span className={`w-1.5 h-1.5 rounded-full ${running ? "bg-emerald-400 animate-pulse" : "bg-slate-500"}`} />
            <span>{running ? "Test Executing" : "Standby / Ready"}</span>
          </span>
        </div>

        {/* Quick Test Presets */}
        <div className="pt-2">
          <h4 className="text-xs font-semibold text-slate-300 uppercase tracking-wider mb-2.5">
            Quick One-Click Test Presets:
          </h4>
          <div className="flex flex-wrap gap-2.5">
            <button
              className="btn-secondary text-xs"
              disabled={running}
              onClick={() => { setTestType("forward"); setTestValue(0.5); handleStartTest("forward", 0.5); }}
            >
              <ArrowUp className="w-3.5 h-3.5 text-cyan-400" />
              <span>Forward 0.5m</span>
            </button>

            <button
              className="btn-secondary text-xs"
              disabled={running}
              onClick={() => { setTestType("forward"); setTestValue(1.0); handleStartTest("forward", 1.0); }}
            >
              <ArrowUp className="w-3.5 h-3.5 text-cyan-400" />
              <span>Forward 1.0m</span>
            </button>

            <button
              className="btn-secondary text-xs"
              disabled={running}
              onClick={() => { setTestType("strafe"); setTestValue(0.5); handleStartTest("strafe", 0.5); }}
            >
              <ArrowLeftRight className="w-3.5 h-3.5 text-emerald-400" />
              <span>Strafe Left 0.5m</span>
            </button>

            <button
              className="btn-secondary text-xs"
              disabled={running}
              onClick={() => { setTestType("strafe"); setTestValue(-0.5); handleStartTest("strafe", -0.5); }}
            >
              <ArrowLeftRight className="w-3.5 h-3.5 text-emerald-400" />
              <span>Strafe Right 0.5m</span>
            </button>

            <button
              className="btn-secondary text-xs"
              disabled={running}
              onClick={() => { setTestType("rotate"); setTestValue(180); handleStartTest("rotate", 180); }}
            >
              <RotateCcw className="w-3.5 h-3.5 text-amber-400" />
              <span>Rotate 180°</span>
            </button>

            <button
              className="btn-secondary text-xs"
              disabled={running}
              onClick={() => { setTestType("rotate"); setTestValue(360); handleStartTest("rotate", 360); }}
            >
              <RotateCw className="w-3.5 h-3.5 text-amber-400" />
              <span>Rotate 360° (Full Loop)</span>
            </button>

            <button
              className="btn-secondary text-xs"
              disabled={running}
              onClick={() => { setTestType("square"); setTestValue(1.0); handleStartTest("square", 1.0); }}
            >
              <Box className="w-3.5 h-3.5 text-cyan-400" />
              <span>1.0m Square Pattern</span>
            </button>
          </div>
        </div>

        {/* Custom Test Config */}
        <div className="pt-3 border-t border-slate-800 flex flex-wrap items-end gap-3">
          <div className="flex-1 min-w-[200px]">
            <label htmlFor="test-type-select" className="text-xs text-slate-400 block mb-1">
              Motion Type:
            </label>
            <select
              id="test-type-select"
              value={testType}
              onChange={(e) => setTestType(e.target.value)}
              disabled={running}
              className="input-minimal text-xs"
            >
              <option value="forward">Drive Forward</option>
              <option value="backward">Drive Backward</option>
              <option value="strafe">Lateral Strafe (+ Left, - Right)</option>
              <option value="rotate">In-Place Rotation (Degrees)</option>
              <option value="square">Square Pattern Loop</option>
            </select>
          </div>

          <div className="flex-1 min-w-[160px]">
            <label htmlFor="test-val-input" className="text-xs text-slate-400 block mb-1">
              {testType === "rotate" ? "Angle (degrees):" : "Displacement (meters):"}
            </label>
            <input
              id="test-val-input"
              type="number"
              step={testType === "rotate" ? "15" : "0.1"}
              value={testValue}
              onChange={(e) => setTestValue(parseFloat(e.target.value))}
              disabled={running}
              className="input-minimal text-xs font-mono"
            />
          </div>

          <div className="flex items-center gap-2">
            {!running ? (
              <button
                id="run-motion-test-btn"
                onClick={() => handleStartTest()}
                disabled={actionLoading}
                className="btn-primary"
              >
                <Play className="w-4 h-4" />
                <span>Execute Test</span>
              </button>
            ) : (
              <button
                id="stop-motion-test-btn"
                onClick={handleStopTest}
                disabled={actionLoading}
                className="btn-danger"
              >
                <Square className="w-4 h-4" />
                <span>Abort / Stop Test</span>
              </button>
            )}
          </div>
        </div>
      </section>

      {/* Terminal Logs Output */}
      <article className="card-minimal">
        <div className="flex items-center justify-between pb-3 border-b border-slate-800">
          <div className="flex items-center gap-2">
            <Terminal className="w-4 h-4 text-cyan-400" />
            <h3 className="text-sm font-semibold text-slate-200">
              Motion Test Real-Time Feedback &amp; Encoder Ticks
            </h3>
          </div>
          <span className="pill-badge bg-slate-800 text-slate-400 border-slate-700">motion_test.py</span>
        </div>

        <div className="mt-3 bg-black/90 border border-slate-800/90 rounded-lg p-3 font-mono text-xs text-cyan-300/90 h-52 overflow-y-auto flex flex-col-reverse space-y-reverse space-y-1">
          {logs.length === 0 ? (
            <div className="text-slate-500 text-center my-auto">
              Select a motion preset or execute a custom test above to view encoder and IMU feedback.
            </div>
          ) : (
            logs.map((line, idx) => (
              <div key={idx} className="leading-relaxed break-all">
                {line}
              </div>
            ))
          )}
        </div>
      </article>
    </div>
  );
}
