import React, { useState, useEffect } from "react";

export default function MotionTestTab({ backendUrl }) {
  const [running, setRunning] = useState(false);
  const [testType, setTestType] = useState("forward");
  const [testValue, setTestValue] = useState(0.5);
  const [logs, setLogs] = useState([]);
  const [actionLoading, setActionLoading] = useState(false);

  // Poll status & logs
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
    <div className="tab-pane">
      {/* Test Runner Panel */}
      <section className="panel highlight-panel">
        <div className="panel-header">
          <div>
            <h2>Automated Mecanum Motion &amp; Calibration Tool</h2>
            <p className="subtext">
              Closed-loop displacement and rotation tests using /cmd_vel and /odom (motion_test.py)
            </p>
          </div>
          <div className={`status-badge ${running ? "active" : "idle"}`}>
            <span className="dot" />
            {running ? "TEST EXECUTING" : "IDLE"}
          </div>
        </div>

        {/* Quick Presets */}
        <div className="presets-section">
          <h4>Quick One-Click Test Presets:</h4>
          <div className="presets-row">
            <button
              className="btn btn-secondary"
              disabled={running}
              onClick={() => { setTestType("forward"); setTestValue(0.5); handleStartTest("forward", 0.5); }}
            >
              ▲ Drive 0.5m Forward
            </button>
            <button
              className="btn btn-secondary"
              disabled={running}
              onClick={() => { setTestType("forward"); setTestValue(1.0); handleStartTest("forward", 1.0); }}
            >
              ▲ Drive 1.0m Forward
            </button>
            <button
              className="btn btn-secondary"
              disabled={running}
              onClick={() => { setTestType("strafe"); setTestValue(0.5); handleStartTest("strafe", 0.5); }}
            >
              ◀ Strafe 0.5m Left
            </button>
            <button
              className="btn btn-secondary"
              disabled={running}
              onClick={() => { setTestType("strafe"); setTestValue(-0.5); handleStartTest("strafe", -0.5); }}
            >
              ▶ Strafe 0.5m Right
            </button>
            <button
              className="btn btn-secondary"
              disabled={running}
              onClick={() => { setTestType("rotate"); setTestValue(180); handleStartTest("rotate", 180); }}
            >
              ↺ Rotate 180°
            </button>
            <button
              className="btn btn-secondary"
              disabled={running}
              onClick={() => { setTestType("rotate"); setTestValue(360); handleStartTest("rotate", 360); }}
            >
              🔄 Rotate 360° (Full Turn)
            </button>
            <button
              className="btn btn-secondary"
              disabled={running}
              onClick={() => { setTestType("square"); setTestValue(1.0); handleStartTest("square", 1.0); }}
            >
              ⏹️ 1.0m Square Box Pattern
            </button>
          </div>
        </div>

        {/* Custom Test Config */}
        <div className="custom-test-row">
          <div className="input-group-item">
            <label htmlFor="test-type-select">Motion Type:</label>
            <select
              id="test-type-select"
              value={testType}
              onChange={(e) => setTestType(e.target.value)}
              disabled={running}
            >
              <option value="forward">Drive Forward</option>
              <option value="backward">Drive Backward</option>
              <option value="strafe">Lateral Strafe (+ Left, - Right)</option>
              <option value="rotate">In-Place Rotation (Degrees)</option>
              <option value="square">Square Pattern Loop</option>
            </select>
          </div>

          <div className="input-group-item">
            <label htmlFor="test-val-input">
              {testType === "rotate" ? "Angle (degrees):" : "Displacement (meters):"}
            </label>
            <input
              id="test-val-input"
              type="number"
              step={testType === "rotate" ? "15" : "0.1"}
              value={testValue}
              onChange={(e) => setTestValue(parseFloat(e.target.value))}
              disabled={running}
            />
          </div>

          <div className="test-action-buttons">
            {!running ? (
              <button
                id="run-motion-test-btn"
                className="btn btn-primary"
                onClick={() => handleStartTest()}
                disabled={actionLoading}
              >
                ▶️ Execute Test
              </button>
            ) : (
              <button
                id="stop-motion-test-btn"
                className="btn btn-danger"
                onClick={handleStopTest}
                disabled={actionLoading}
              >
                ⏹️ Abort / Stop Motion Test
              </button>
            )}
          </div>
        </div>
      </section>

      {/* Terminal Logs Output */}
      <article className="panel console-panel">
        <div className="panel-title">
          <h3>Motion Test Output &amp; Encoder Feedback</h3>
          <span className="pill">motion_test.py</span>
        </div>
        <div className="terminal-box" id="motion-test-logs">
          {logs.length === 0 ? (
            <div className="term-empty">Select a test preset or configure a custom motion test above.</div>
          ) : (
            logs.map((line, idx) => <div key={idx} className="log-line">{line}</div>)
          )}
        </div>
      </article>
    </div>
  );
}
