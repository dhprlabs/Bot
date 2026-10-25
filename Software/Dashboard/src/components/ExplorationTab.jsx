import React, { useState, useEffect, useRef } from "react";

export default function ExplorationTab({ backendUrl, rosConnected, odom, mapMeta, mapCanvasRef }) {
  const [running, setRunning] = useState(false);
  const [mapName, setMapName] = useState("");
  const [savingMap, setSavingMap] = useState(false);
  const [saveFeedback, setSaveFeedback] = useState(null);
  const [mapsList, setMapsList] = useState([]);
  const [logs, setLogs] = useState([]);
  const [actionLoading, setActionLoading] = useState(false);

  // Poll status & maps
  useEffect(() => {
    fetchMaps();
    const interval = setInterval(async () => {
      try {
        const res = await fetch(`${backendUrl}/api/status`);
        if (res.ok) {
          const data = await res.json();
          setRunning(data.apps?.exploration || false);
        }
        const logRes = await fetch(`${backendUrl}/api/logs/exploration`);
        if (logRes.ok) {
          const logData = await logRes.json();
          setLogs(logData.logs || []);
        }
      } catch (err) {}
    }, 1500);
    return () => clearInterval(interval);
  }, [backendUrl]);

  async function fetchMaps() {
    try {
      const res = await fetch(`${backendUrl}/api/maps`);
      if (res.ok) {
        const data = await res.json();
        setMapsList(data.maps || []);
      }
    } catch (e) {}
  }

  async function handleStartExploration() {
    setActionLoading(true);
    try {
      const res = await fetch(`${backendUrl}/api/app/exploration/start`, { method: "POST" });
      const data = await res.json();
      if (!res.ok) alert(data.message || "Failed to start exploration");
      else setRunning(true);
    } catch (e) {
      alert("Error starting exploration: " + e.message);
    } finally {
      setActionLoading(false);
    }
  }

  async function handleStopExploration() {
    setActionLoading(true);
    try {
      await fetch(`${backendUrl}/api/app/exploration/stop`, { method: "POST" });
      setRunning(false);
    } catch (e) {
      alert("Error stopping exploration: " + e.message);
    } finally {
      setActionLoading(false);
    }
  }

  async function handlePauseResume(resume) {
    try {
      await fetch(`${backendUrl}/api/app/exploration/pause_resume`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ resume }),
      });
    } catch (e) {
      alert("Action failed: " + e.message);
    }
  }

  async function handleSaveMap(e) {
    e.preventDefault();
    if (!mapName.trim()) {
      setSaveFeedback({ type: "error", text: "Please enter a valid map name." });
      return;
    }
    setSavingMap(true);
    setSaveFeedback({ type: "info", text: `Saving map as "${mapName.trim()}..."` });
    try {
      const res = await fetch(`${backendUrl}/api/map/save`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ name: mapName.trim() }),
      });
      const data = await res.json();
      if (res.ok && data.success) {
        setSaveFeedback({ type: "success", text: data.message });
        setMapName("");
        fetchMaps();
      } else {
        setSaveFeedback({ type: "error", text: data.message || "Map saving failed" });
      }
    } catch (err) {
      setSaveFeedback({ type: "error", text: "Save request error: " + err.message });
    } finally {
      setSavingMap(false);
      setTimeout(() => setSaveFeedback(null), 5000);
    }
  }

  return (
    <div className="tab-pane">
      {/* Top Banner Control */}
      <section className="panel highlight-panel">
        <div className="panel-header">
          <div>
            <h2>Autonomous Frontier Exploration &amp; SLAM</h2>
            <p className="subtext">
              Real SLAM Toolbox mapping + Nav2 autonomous frontier exploration (real_navigation_with_slam.launch.py &amp; real_explore.launch.py)
            </p>
          </div>
          <div className={`status-badge ${running ? "active" : "idle"}`}>
            <span className="dot" />
            {running ? "EXPLORATION ACTIVE" : "IDLE"}
          </div>
        </div>

        <div className="action-button-row">
          {!running ? (
            <button
              id="start-explore-btn"
              className="btn btn-primary btn-large"
              onClick={handleStartExploration}
              disabled={actionLoading}
            >
              🚀 Start Autonomous Exploration
            </button>
          ) : (
            <button
              id="stop-explore-btn"
              className="btn btn-danger btn-large"
              onClick={handleStopExploration}
              disabled={actionLoading}
            >
              ⏹️ Stop Exploration &amp; SLAM
            </button>
          )}

          <button
            id="pause-explore-btn"
            className="btn btn-secondary"
            onClick={() => handlePauseResume(false)}
            disabled={!running}
          >
            ⏸️ Pause Frontier Search
          </button>
          <button
            id="resume-explore-btn"
            className="btn btn-secondary"
            onClick={() => handlePauseResume(true)}
            disabled={!running}
          >
            ▶️ Resume Frontier Search
          </button>
        </div>
      </section>

      {/* Grid: Map View & Telemetry */}
      <div className="split-grid">
        {/* Left: Live Canvas Map */}
        <article className="panel map-card">
          <div className="panel-title">
            <div>
              <h3>Live Occupancy Grid Map</h3>
              <p className="subtext">Topic: /map · SLAM 2D Floor Plan</p>
            </div>
            <span className="pill cyan">/map</span>
          </div>

          <div className="canvas-wrapper">
            <canvas ref={mapCanvasRef} id="slam-map-canvas" />
            {!mapMeta && (
              <div className="canvas-placeholder">
                Waiting for ROS 2 /map occupancy grid messages...
              </div>
            )}
          </div>

          <div className="card-footer">
            {mapMeta ? (
              <span>
                {mapMeta.width} × {mapMeta.height} px · {mapMeta.resolution.toFixed(3)} m/px · Frame: {mapMeta.frame}
              </span>
            ) : (
              <span>No map stream detected</span>
            )}
          </div>
        </article>

        {/* Right: Map Saver & Telemetry */}
        <div className="side-column">
          {/* Telemetry Card */}
          <article className="panel">
            <div className="panel-title">
              <h3>Live Robot Odometry</h3>
              <span className="pill">/odom</span>
            </div>
            <div className="stats-row">
              <div className="stat-item">
                <span className="stat-label">Position X</span>
                <span className="stat-val">{odom.x.toFixed(2)} m</span>
              </div>
              <div className="stat-item">
                <span className="stat-label">Position Y</span>
                <span className="stat-val">{odom.y.toFixed(2)} m</span>
              </div>
              <div className="stat-item">
                <span className="stat-label">Heading</span>
                <span className="stat-val">{odom.yaw.toFixed(1)}°</span>
              </div>
              <div className="stat-item">
                <span className="stat-label">Speed</span>
                <span className="stat-val">{odom.linear.toFixed(2)} m/s</span>
              </div>
            </div>
          </article>

          {/* Map Saver Card */}
          <article className="panel">
            <div className="panel-title">
              <h3>Save SLAM Map</h3>
              <span className="pill green">map_saver_cli</span>
            </div>
            <form onSubmit={handleSaveMap} className="map-saver-form">
              <label htmlFor="map-name-input">Map Filename:</label>
              <div className="input-group">
                <input
                  id="map-name-input"
                  type="text"
                  placeholder="e.g. room_map_1"
                  value={mapName}
                  onChange={(e) => setMapName(e.target.value)}
                  disabled={savingMap}
                />
                <button
                  id="save-map-btn"
                  type="submit"
                  className="btn btn-success"
                  disabled={savingMap || !mapName.trim()}
                >
                  {savingMap ? "Saving..." : "💾 Save Map"}
                </button>
              </div>
              {saveFeedback && (
                <div className={`feedback-alert ${saveFeedback.type}`}>
                  {saveFeedback.text}
                </div>
              )}
            </form>

            <div className="saved-maps-section">
              <div className="flex-between">
                <h4>Saved Maps in ~/jetbot/maps/</h4>
                <button className="btn-icon" onClick={fetchMaps} title="Refresh map list">🔄</button>
              </div>
              <ul className="maps-list">
                {mapsList.length === 0 ? (
                  <li className="empty-li">No maps found in ~/jetbot/maps/</li>
                ) : (
                  mapsList.map((m) => (
                    <li key={m.name} className="map-item">
                      <span className="map-name">🗺️ {m.name}</span>
                      <span className="map-date">{m.modified}</span>
                    </li>
                  ))
                )}
              </ul>
            </div>
          </article>
        </div>
      </div>

      {/* Exploration Process Logs */}
      <article className="panel console-panel">
        <div className="panel-title">
          <h3>Exploration Process Logs</h3>
          <span className="pill">STDOUT</span>
        </div>
        <div className="terminal-box" id="exploration-logs">
          {logs.length === 0 ? (
            <div className="term-empty">Exploration logs will appear here when launched.</div>
          ) : (
            logs.map((line, idx) => <div key={idx} className="log-line">{line}</div>)
          )}
        </div>
      </article>
    </div>
  );
}
