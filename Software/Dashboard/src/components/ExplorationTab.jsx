import React, { useState, useEffect } from "react";
import {
  Play,
  Square,
  Pause,
  Save,
  MapPin,
  RefreshCw,
  Compass,
  Activity,
  FolderOpen,
  Terminal,
  Home,
} from "lucide-react";
import NavParamsCard from "./NavParamsCard.jsx";

export default function ExplorationTab({ backendUrl, rosConnected, odom, mapMeta, mapCanvasRef }) {
  const [running, setRunning] = useState(false);
  const [mapName, setMapName] = useState("");
  const [savingMap, setSavingMap] = useState(false);
  const [saveFeedback, setSaveFeedback] = useState(null);
  const [mapsList, setMapsList] = useState([]);
  const [logs, setLogs] = useState([]);
  const [actionLoading, setActionLoading] = useState(false);
  const [returnHomeOnFinish, setReturnHomeOnFinish] = useState(true);
  const [returningHome, setReturningHome] = useState(false);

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
      const res = await fetch(`${backendUrl}/api/app/exploration/start`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ return_home: returnHomeOnFinish }),
      });
      const data = await res.json();
      if (!res.ok) alert(data.message || "Failed to start exploration");
      else setRunning(true);
    } catch (e) {
      alert("Error starting exploration: " + e.message);
    } finally {
      setActionLoading(false);
    }
  }

  async function handleReturnHome() {
    setReturningHome(true);
    try {
      const res = await fetch(`${backendUrl}/api/nav/return_home`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ source: "exploration" }),
      });
      const data = await res.json();
      if (!res.ok) alert(data.message || "Failed to send return-home goal");
    } catch (e) {
      alert("Error returning home: " + e.message);
    } finally {
      setTimeout(() => setReturningHome(false), 1000);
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
    <div className="flex flex-col gap-6">
      {/* Top Banner Control Panel */}
      <section className="card-minimal bg-dark-900/80 border-cyan-500/30">
        <div className="flex flex-col md:flex-row justify-between items-start md:items-center gap-4 pb-4 border-b border-slate-800">
          <div>
            <div className="flex items-center gap-2">
              <Compass className="w-5 h-5 text-cyan-400" />
              <h2 className="text-base font-semibold text-white">Autonomous Frontier Exploration &amp; SLAM</h2>
            </div>
            <p className="text-xs text-slate-400 mt-1">
              Online asynchronous SLAM Toolbox mapping + Nav2 frontier exploration nodes
            </p>
          </div>

          <div className="flex items-center gap-3">
            <span className={`pill-badge ${running ? "pill-online" : "pill-offline"}`}>
              <span className={`w-1.5 h-1.5 rounded-full ${running ? "bg-emerald-400 animate-pulse" : "bg-slate-500"}`} />
              <span>{running ? "Exploration Active" : "Standby / Idle"}</span>
            </span>
          </div>
        </div>

        {/* Action Controls */}
        <div className="flex flex-wrap items-center gap-3 pt-2">
          {!running ? (
            <button
              id="start-explore-btn"
              onClick={handleStartExploration}
              disabled={actionLoading}
              className="btn-primary"
            >
              <Play className="w-4 h-4" />
              <span>Start Autonomous Exploration</span>
            </button>
          ) : (
            <button
              id="stop-explore-btn"
              onClick={handleStopExploration}
              disabled={actionLoading}
              className="btn-danger"
            >
              <Square className="w-4 h-4" />
              <span>Stop Exploration &amp; SLAM</span>
            </button>
          )}

          <button
            id="pause-explore-btn"
            onClick={() => handlePauseResume(false)}
            disabled={!running}
            className="btn-secondary"
          >
            <Pause className="w-4 h-4" />
            <span>Pause Search</span>
          </button>

          <button
            id="resume-explore-btn"
            onClick={() => handlePauseResume(true)}
            disabled={!running}
            className="btn-secondary"
          >
            <Play className="w-4 h-4" />
            <span>Resume Search</span>
          </button>

          <button
            id="return-home-explore-btn"
            onClick={handleReturnHome}
            disabled={!running || returningHome}
            className="btn-secondary"
            title="Pause frontier search and navigate back to starting home pose"
          >
            <Home className="w-4 h-4 text-cyan-400" />
            <span>{returningHome ? "Sending Home..." : "Return to Home"}</span>
          </button>
        </div>

        <div className="pt-3 text-xs text-slate-300">
          <label className="inline-flex items-center gap-2 cursor-pointer select-none">
            <input
              type="checkbox"
              checked={returnHomeOnFinish}
              onChange={(e) => setReturnHomeOnFinish(e.target.checked)}
              disabled={running}
              className="rounded bg-dark-850 border-slate-700 text-cyan-500 focus:ring-0"
            />
            <span>Return to Home automatically when frontier exploration finishes</span>
          </label>
        </div>
      </section>

      {/* Collapsible Nav2 Footprint & Costmap Parameters */}
      <NavParamsCard backendUrl={backendUrl} isNavActive={running} />

      {/* Main Grid: Occupancy Grid Map & Telemetry/Saver */}
      <div className="grid grid-cols-1 lg:grid-cols-12 gap-6">
        {/* Left Column: Live Canvas Map (7 cols) */}
        <article className="lg:col-span-7 card-minimal flex flex-col justify-between">
          <div className="flex items-center justify-between pb-3 border-b border-slate-800">
            <div>
              <h3 className="text-sm font-semibold text-slate-200">Live 2D Occupancy Grid Map</h3>
              <p className="text-xs text-slate-400">nav_msgs/OccupancyGrid on /map</p>
            </div>
            <span className="pill-cyan">/map</span>
          </div>

          <div className="my-3 bg-black/90 rounded-lg border border-slate-800/80 overflow-hidden flex items-center justify-center min-h-[420px] relative">
            <canvas ref={mapCanvasRef} id="slam-map-canvas" className="w-full h-full max-h-[500px] object-contain" />
            {!mapMeta && (
              <div className="absolute text-center text-xs text-slate-500 px-4">
                Waiting for ROS 2 /map occupancy grid messages...
              </div>
            )}
          </div>

          <div className="pt-2 border-t border-slate-800/80 text-xs font-mono text-slate-400 flex justify-between items-center">
            {mapMeta ? (
              <span>
                {mapMeta.width} × {mapMeta.height} px · {mapMeta.resolution.toFixed(3)} m/px · {mapMeta.frame}
              </span>
            ) : (
              <span>No active map stream</span>
            )}
            <span className="text-slate-500">Origin: (0,0)</span>
          </div>
        </article>

        {/* Right Column: Telemetry & Map Saver (5 cols) */}
        <div className="lg:col-span-5 flex flex-col gap-6">
          {/* Telemetry Card */}
          <article className="card-minimal">
            <div className="flex items-center justify-between pb-3 border-b border-slate-800">
              <div className="flex items-center gap-2">
                <Activity className="w-4 h-4 text-cyan-400" />
                <h3 className="text-sm font-semibold text-slate-200">Live Robot Telemetry</h3>
              </div>
              <span className="pill-badge bg-slate-800 text-slate-300 border-slate-700">/odom</span>
            </div>

            <div className="grid grid-cols-2 gap-3 pt-3">
              <div className="p-3 bg-dark-950/60 border border-slate-800/80 rounded-lg">
                <div className="text-[10px] uppercase font-bold text-slate-400 tracking-wider">Position X</div>
                <div className="text-lg font-bold font-mono text-white mt-0.5">{odom.x.toFixed(2)} m</div>
              </div>

              <div className="p-3 bg-dark-950/60 border border-slate-800/80 rounded-lg">
                <div className="text-[10px] uppercase font-bold text-slate-400 tracking-wider">Position Y</div>
                <div className="text-lg font-bold font-mono text-white mt-0.5">{odom.y.toFixed(2)} m</div>
              </div>

              <div className="p-3 bg-dark-950/60 border border-slate-800/80 rounded-lg">
                <div className="text-[10px] uppercase font-bold text-slate-400 tracking-wider">Heading</div>
                <div className="text-lg font-bold font-mono text-cyan-400 mt-0.5">{odom.yaw.toFixed(1)}°</div>
              </div>

              <div className="p-3 bg-dark-950/60 border border-slate-800/80 rounded-lg">
                <div className="text-[10px] uppercase font-bold text-slate-400 tracking-wider">Linear Speed</div>
                <div className="text-lg font-bold font-mono text-emerald-400 mt-0.5">{odom.linear.toFixed(2)} m/s</div>
              </div>
            </div>
          </article>

          {/* Map Saver Card */}
          <article className="card-minimal">
            <div className="flex items-center justify-between pb-3 border-b border-slate-800">
              <div className="flex items-center gap-2">
                <Save className="w-4 h-4 text-emerald-400" />
                <h3 className="text-sm font-semibold text-slate-200">Save Current SLAM Map</h3>
              </div>
              <span className="text-[11px] font-mono text-slate-400">~/jetbot/maps/</span>
            </div>

            <form onSubmit={handleSaveMap} className="pt-3 flex flex-col gap-2.5">
              <label htmlFor="map-name-input" className="text-xs text-slate-400">
                New Map Filename:
              </label>
              <div className="flex gap-2">
                <input
                  id="map-name-input"
                  type="text"
                  placeholder="e.g. lab_room_map"
                  value={mapName}
                  onChange={(e) => setMapName(e.target.value)}
                  disabled={savingMap}
                  className="input-minimal text-xs"
                />
                <button
                  id="save-map-btn"
                  type="submit"
                  disabled={savingMap || !mapName.trim()}
                  className="btn-success text-xs px-3.5 whitespace-nowrap"
                >
                  <Save className="w-3.5 h-3.5" />
                  <span>{savingMap ? "Saving..." : "Save"}</span>
                </button>
              </div>

              {saveFeedback && (
                <div
                  className={`p-2.5 rounded-lg text-xs font-medium border ${
                    saveFeedback.type === "success"
                      ? "bg-emerald-500/10 border-emerald-500/30 text-emerald-300"
                      : saveFeedback.type === "info"
                      ? "bg-cyan-500/10 border-cyan-500/30 text-cyan-300"
                      : "bg-rose-500/10 border-rose-500/30 text-rose-300"
                  }`}
                >
                  {saveFeedback.text}
                </div>
              )}
            </form>

            <div className="mt-4 pt-3 border-t border-slate-800/80">
              <div className="flex items-center justify-between pb-2">
                <div className="flex items-center gap-1.5 text-xs font-semibold text-slate-300">
                  <FolderOpen className="w-3.5 h-3.5 text-slate-400" />
                  <span>Saved Maps Directory</span>
                </div>
                <button
                  onClick={fetchMaps}
                  className="p-1 rounded hover:bg-slate-800 text-slate-400 hover:text-white transition-colors"
                  title="Refresh map list"
                >
                  <RefreshCw className="w-3 h-3" />
                </button>
              </div>

              <div className="max-h-36 overflow-y-auto space-y-1 pr-1">
                {mapsList.length === 0 ? (
                  <div className="text-xs text-slate-500 text-center py-3">No maps found in ~/jetbot/maps/</div>
                ) : (
                  mapsList.map((m) => (
                    <div
                      key={m.name}
                      className="flex items-center justify-between p-2 rounded-lg bg-dark-950/60 border border-slate-800/60 text-xs"
                    >
                      <span className="font-mono text-slate-200 truncate">{m.name}</span>
                      <span className="text-[11px] text-slate-500 whitespace-nowrap ml-2">{m.modified}</span>
                    </div>
                  ))
                )}
              </div>
            </div>
          </article>
        </div>
      </div>

      {/* Exploration Process Logs */}
      <article className="card-minimal">
        <div className="flex items-center justify-between pb-3 border-b border-slate-800">
          <div className="flex items-center gap-2">
            <Terminal className="w-4 h-4 text-cyan-400" />
            <h3 className="text-sm font-semibold text-slate-200">Exploration &amp; SLAM Process Logs</h3>
          </div>
          <span className="pill-badge bg-slate-800 text-slate-400 border-slate-700">STDOUT</span>
        </div>

        <div className="mt-3 bg-black/90 border border-slate-800/90 rounded-lg p-3 font-mono text-xs text-cyan-300/90 h-44 overflow-y-auto flex flex-col-reverse space-y-reverse space-y-1">
          {logs.length === 0 ? (
            <div className="text-slate-500 text-center my-auto">Exploration logs will appear here when launched.</div>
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
