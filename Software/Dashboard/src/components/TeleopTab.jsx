import React, { useState, useEffect, useCallback } from "react";

export default function TeleopTab({ backendUrl, odom, publishCmdVel }) {
  const [linearSpeed, setLinearSpeed] = useState(0.20);
  const [angularSpeed, setAngularSpeed] = useState(0.40);
  const [activeCmd, setActiveCmd] = useState({ vx: 0, vy: 0, wz: 0 });
  const [keyboardActive, setKeyboardActive] = useState(true);

  const sendVel = useCallback((vx, vy, wz) => {
    setActiveCmd({ vx, vy, wz });
    if (publishCmdVel) {
      publishCmdVel(vx, vy, wz);
    } else {
      fetch(`${backendUrl}/api/teleop/cmd_vel`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ linear_x: vx, linear_y: vy, angular_z: wz }),
      }).catch(() => {});
    }
  }, [backendUrl, publishCmdVel]);

  const stopRobot = useCallback(() => {
    sendVel(0, 0, 0);
  }, [sendVel]);

  // Keyboard navigation handler
  useEffect(() => {
    if (!keyboardActive) return;

    function handleKeyDown(e) {
      if (["INPUT", "TEXTAREA"].includes(e.target.tagName)) return;
      const key = e.key.toLowerCase();

      if (key === "w") {
        sendVel(linearSpeed, 0, 0); // Forward
        e.preventDefault();
      } else if (key === "s") {
        sendVel(-linearSpeed, 0, 0); // Backward
        e.preventDefault();
      } else if (key === "a") {
        sendVel(0, linearSpeed, 0); // Strafe Left
        e.preventDefault();
      } else if (key === "d") {
        sendVel(0, -linearSpeed, 0); // Strafe Right
        e.preventDefault();
      } else if (key === "q") {
        sendVel(0, 0, angularSpeed); // Turn Left
        e.preventDefault();
      } else if (key === "e") {
        sendVel(0, 0, -angularSpeed); // Turn Right
        e.preventDefault();
      } else if (key === " " || key === "escape") {
        stopRobot();
        e.preventDefault();
      }
    }

    function handleKeyUp(e) {
      if (["INPUT", "TEXTAREA"].includes(e.target.tagName)) return;
      const key = e.key.toLowerCase();
      if (["w", "s", "a", "d", "q", "e"].includes(key)) {
        stopRobot();
      }
    }

    window.addEventListener("keydown", handleKeyDown);
    window.addEventListener("keyup", handleKeyUp);
    return () => {
      window.removeEventListener("keydown", handleKeyDown);
      window.removeEventListener("keyup", handleKeyUp);
    };
  }, [keyboardActive, linearSpeed, angularSpeed, sendVel, stopRobot]);

  return (
    <div className="tab-pane teleop-container">
      {/* Top Controls: Speed & Safety */}
      <section className="panel">
        <div className="panel-title">
          <div>
            <h2>Holonomic Mecanum Drive Control</h2>
            <p className="subtext">
              Direct /cmd_vel publishing with forward, backward, lateral strafing, and rotation
            </p>
          </div>
          <div className="teleop-safety-pill">
            <span className="dot active" />
            <span>MECANUM ACTIVE</span>
          </div>
        </div>

        <div className="slider-row">
          <div className="slider-group">
            <div className="flex-between">
              <label htmlFor="linear-speed-slider">Linear Velocity (m/s):</label>
              <span className="slider-val">{linearSpeed.toFixed(2)} m/s</span>
            </div>
            <input
              id="linear-speed-slider"
              type="range"
              min="0.05"
              max="0.50"
              step="0.01"
              value={linearSpeed}
              onChange={(e) => setLinearSpeed(parseFloat(e.target.value))}
            />
          </div>

          <div className="slider-group">
            <div className="flex-between">
              <label htmlFor="angular-speed-slider">Angular Velocity (rad/s):</label>
              <span className="slider-val">{angularSpeed.toFixed(2)} rad/s</span>
            </div>
            <input
              id="angular-speed-slider"
              type="range"
              min="0.10"
              max="1.00"
              step="0.05"
              value={angularSpeed}
              onChange={(e) => setAngularSpeed(parseFloat(e.target.value))}
            />
          </div>
        </div>
      </section>

      {/* Main Teleop Layout */}
      <div className="split-grid">
        {/* Virtual Directional Pad */}
        <article className="panel dpad-panel">
          <div className="panel-title">
            <h3>Virtual Mecanum Motion Pad</h3>
            <span className="pill cyan">HOLONOMIC</span>
          </div>

          <div className="mecanum-pad">
            {/* Row 1: Diagonals + Forward */}
            <div className="pad-row">
              <button
                className="pad-btn diag"
                onMouseDown={() => sendVel(linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Forward-Left"
              >
                ↖
              </button>
              <button
                className="pad-btn main-dir"
                onMouseDown={() => sendVel(linearSpeed, 0, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(linearSpeed, 0, 0)}
                onTouchEnd={stopRobot}
                title="Forward (W)"
              >
                ▲<br /><small>FORWARD</small>
              </button>
              <button
                className="pad-btn diag"
                onMouseDown={() => sendVel(linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Forward-Right"
              >
                ↗
              </button>
            </div>

            {/* Row 2: Strafe Left + STOP + Strafe Right */}
            <div className="pad-row">
              <button
                className="pad-btn strafe"
                onMouseDown={() => sendVel(0, linearSpeed, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, linearSpeed, 0)}
                onTouchEnd={stopRobot}
                title="Strafe Left (A)"
              >
                ◀<br /><small>STRAFE L</small>
              </button>
              <button
                id="emergency-stop-btn"
                className="pad-btn stop-btn"
                onClick={stopRobot}
                title="Emergency Zero Velocity (Space)"
              >
                🛑<br />STOP
              </button>
              <button
                className="pad-btn strafe"
                onMouseDown={() => sendVel(0, -linearSpeed, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, -linearSpeed, 0)}
                onTouchEnd={stopRobot}
                title="Strafe Right (D)"
              >
                ▶<br /><small>STRAFE R</small>
              </button>
            </div>

            {/* Row 3: Diagonals + Backward */}
            <div className="pad-row">
              <button
                className="pad-btn diag"
                onMouseDown={() => sendVel(-linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(-linearSpeed * 0.7, linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Backward-Left"
              >
                ↙
              </button>
              <button
                className="pad-btn main-dir"
                onMouseDown={() => sendVel(-linearSpeed, 0, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(-linearSpeed, 0, 0)}
                onTouchEnd={stopRobot}
                title="Reverse (S)"
              >
                ▼<br /><small>REVERSE</small>
              </button>
              <button
                className="pad-btn diag"
                onMouseDown={() => sendVel(-linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(-linearSpeed * 0.7, -linearSpeed * 0.7, 0)}
                onTouchEnd={stopRobot}
                title="Diagonal Backward-Right"
              >
                ↘
              </button>
            </div>

            {/* Rotation Controls */}
            <div className="rotation-row">
              <button
                className="pad-btn rotate"
                onMouseDown={() => sendVel(0, 0, angularSpeed)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, 0, angularSpeed)}
                onTouchEnd={stopRobot}
                title="Rotate Left CCW (Q)"
              >
                ↺ Turn Left (Q)
              </button>
              <button
                className="pad-btn rotate"
                onMouseDown={() => sendVel(0, 0, -angularSpeed)}
                onMouseUp={stopRobot}
                onTouchStart={() => sendVel(0, 0, -angularSpeed)}
                onTouchEnd={stopRobot}
                title="Rotate Right CW (E)"
              >
                ↻ Turn Right (E)
              </button>
            </div>
          </div>
        </article>

        {/* Right: Keyboard Mapping & Active Velocity Feed */}
        <div className="side-column">
          <article className="panel">
            <div className="panel-title">
              <h3>Active Velocity Command</h3>
              <span className="pill">/cmd_vel</span>
            </div>
            <div className="stats-row">
              <div className="stat-item">
                <span className="stat-label">Linear X</span>
                <span className="stat-val">{activeCmd.vx.toFixed(2)} m/s</span>
              </div>
              <div className="stat-item">
                <span className="stat-label">Linear Y (Strafe)</span>
                <span className="stat-val">{activeCmd.vy.toFixed(2)} m/s</span>
              </div>
              <div className="stat-item">
                <span className="stat-label">Angular Z</span>
                <span className="stat-val">{activeCmd.wz.toFixed(2)} rad/s</span>
              </div>
            </div>
          </article>

          <article className="panel">
            <div className="panel-title">
              <h3>Keyboard Teleop Shortcuts</h3>
              <label className="toggle-label">
                <input
                  type="checkbox"
                  checked={keyboardActive}
                  onChange={(e) => setKeyboardActive(e.target.checked)}
                />
                Enabled
              </label>
            </div>

            <div className="keyboard-shortcuts-table">
              <div className="key-item"><kbd>W</kbd> <span>Drive Forward</span></div>
              <div className="key-item"><kbd>S</kbd> <span>Drive Backward</span></div>
              <div className="key-item"><kbd>A</kbd> <span>Strafe Left</span></div>
              <div className="key-item"><kbd>D</kbd> <span>Strafe Right</span></div>
              <div className="key-item"><kbd>Q</kbd> <span>Turn Counter-Clockwise</span></div>
              <div className="key-item"><kbd>E</kbd> <span>Turn Clockwise</span></div>
              <div className="key-item"><kbd>Space</kbd> <span>Instant Emergency Stop</span></div>
            </div>
            <p className="note" style={{ marginTop: "1rem" }}>
              Make sure the browser window has focus to capture keystrokes.
            </p>
          </article>
        </div>
      </div>
    </div>
  );
}
